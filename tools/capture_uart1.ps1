param(
    [string]$Port,
    [ValidateRange(5,600)]
    [int]$Seconds = 120,
    [switch]$ListPorts,
    [switch]$StopAfterOpenLoop
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'uart_capture_state.ps1')
$openLoopState = [pscustomobject]@{Pending=''; SeenRunning=$false; Stopped=$false}
$available = @([System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object)
if ($ListPorts) {
    $available
    return
}
if ([string]::IsNullOrWhiteSpace($Port)) {
    throw ('Select the UART1 USB serial port with -Port COMx. Available: ' + ($available -join ', '))
}
if ($Port -notmatch '^COM[0-9]+$') { throw 'Use a serial port name such as COM3.' }

# Receive only. No reset, handshake or motor command is sent to the board.
$serial = [System.IO.Ports.SerialPort]::new($Port,115200,
    [System.IO.Ports.Parity]::None,8,[System.IO.Ports.StopBits]::One)
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.Encoding = [System.Text.Encoding]::ASCII
$serial.ReadBufferSize = 65536
$writer = $null
$stream = $null
$capturePath = $null
$seenFoc = $false
$seenLegacy = $false
$seenTrace = $false
$received = 0L
try {
    try { $serial.Open() }
    catch {
        throw ('Cannot open ' + $Port + '. Disconnect it in VOFA+/other serial tools, verify the port and retry. ' + $_.Exception.Message)
    }
    $captureDir = Join-Path (Split-Path -Parent $PSScriptRoot) 'docs/measurements'
    [System.IO.Directory]::CreateDirectory($captureDir) | Out-Null
    $chinaStamp = [DateTime]::UtcNow.AddHours(8).ToString('yyyyMMdd_HHmmss_fff')
    $capturePath = Join-Path $captureDir ('uart1_' + $chinaStamp + '_' + $Port + '.txt')
    $stream = [System.IO.File]::Open($capturePath,[System.IO.FileMode]::CreateNew,
        [System.IO.FileAccess]::Write,[System.IO.FileShare]::Read)
    $writer = [System.IO.StreamWriter]::new($stream,[System.Text.UTF8Encoding]::new($false))
    $writer.AutoFlush = $true
    Write-Host ('Receiving ' + $Port + ', 115200 8N1. Log: ' + $capturePath)
    Write-Host 'Start one motor test now. Capture stops after trace_end or the time limit. Ctrl+C also saves received data.'
    if ($StopAfterOpenLoop) { Write-Host 'Open-loop capture: saves automatically 1 second after the running motor mask becomes zero.' }
    $watch = [System.Diagnostics.Stopwatch]::StartNew()
    $tail = ''
    $stopAt = 0.0
    while ($watch.Elapsed.TotalSeconds -lt $Seconds) {
        $chunk = $serial.ReadExisting()
        if ($chunk.Length -gt 0) {
            $writer.Write($chunk)
            $received += $chunk.Length
            $tail += $chunk
            if ($StopAfterOpenLoop) {
                Update-UartOpenLoopState -State $openLoopState -Chunk $chunk
                if ($stopAt -eq 0.0 -and $openLoopState.Stopped) {
                    $stopAt = $watch.Elapsed.TotalSeconds + 1.0
                    Write-Host 'Open-loop stop detected. Saving the normal telemetry.'
                }
            }
            if (-not $seenFoc -and $tail -match '(?m)^foc:') {
                $seenFoc = $true
                Write-Host 'Detected foc diagnostics.'
            }
            if (-not $seenLegacy -and $tail -match '(?m)^(motor|current):') {
                $seenLegacy = $true
                Write-Host 'Detected legacy motor/current frames. Verify UART wiring and firmware version.'
            }
            if (-not $seenTrace -and $tail -match '(?m)^trace_begin:') {
                $seenTrace = $true
                Write-Host 'Receiving frozen FOC trace. Leave the motor stopped.'
            }
            if ($stopAt -eq 0.0 -and $tail -match '(?m)^trace_end:[0-9]+\r?\n') {
                $stopAt = $watch.Elapsed.TotalSeconds + 0.75
                Write-Host 'trace_end received.'
            }
            if ($tail.Length -gt 4096) { $tail = $tail.Substring($tail.Length - 4096) }
        }
        if ($stopAt -gt 0.0 -and $watch.Elapsed.TotalSeconds -ge $stopAt) { break }
        Start-Sleep -Milliseconds 20
    }
}
finally {
    if ($null -ne $writer) { $writer.Dispose() }
    elseif ($null -ne $stream) { $stream.Dispose() }
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
    if ($null -ne $capturePath) {
        Write-Host ('Saved ' + $received + ' characters: ' + $capturePath)
        if (-not $seenTrace -and -not $openLoopState.SeenRunning) { Write-Host 'No trace_begin was received. The complete raw text is saved for diagnosis.' }
    }
}
