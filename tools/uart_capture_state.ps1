# Receive-only stream state for one open-loop experiment. Consume complete
# lines once, so retained pre-start IDLE records cannot trigger an early stop.
function Update-UartOpenLoopState {
    param([object]$State, [string]$Chunk)
    $State.Pending += $Chunk
    while (($newlineIndex = $State.Pending.IndexOf([char]10)) -ge 0) {
        $line = $State.Pending.Substring(0,$newlineIndex).TrimEnd([char]13)
        $State.Pending = $State.Pending.Substring($newlineIndex+1)
        if (-not [regex]::IsMatch($line,'^foc:(-?\d+,){25}-?\d+$')) { continue }
        $fields = $line.Substring(4).Split(',')
        $modeValue = 0
        $maskValue = 0
        if (-not [int]::TryParse($fields[1],[ref]$modeValue) -or
            -not [int]::TryParse($fields[21],[ref]$maskValue)) { continue }
        if ($modeValue -eq 3 -and $maskValue -gt 0) { $State.SeenRunning = $true }
        elseif ($State.SeenRunning -and $maskValue -eq 0) { $State.Stopped = $true }
    }
    if ($State.Pending.Length -gt 8192) {
        $State.Pending = $State.Pending.Substring($State.Pending.Length-4096)
    }
}
