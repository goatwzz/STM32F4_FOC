$ErrorActionPreference = 'Stop'
. (Join-Path (Split-Path -Parent $PSScriptRoot) 'tools/uart_capture_state.ps1')
$checks = 0
function Check([bool]$condition) {
    if (-not $condition) { throw 'UART capture stream-state assertion failed' }
    $script:checks++
}
function New-State {
    return [pscustomobject]@{Pending=''; SeenRunning=$false; Stopped=$false}
}
function New-FocRecord([int]$mode,[int]$mask) {
    $fields = @(0..25 | ForEach-Object { '0' })
    $fields[1] = [string]$mode
    $fields[21] = [string]$mask
    return 'foc:'+($fields -join ',')
}
$state = New-State
$idle = New-FocRecord 1 0
$running = New-FocRecord 3 3
Update-UartOpenLoopState $state ($idle+"`r`n"+$running.Substring(0,20))
Check (-not $state.SeenRunning -and -not $state.Stopped)
Update-UartOpenLoopState $state ($running.Substring(20)+"`r")
Check (-not $state.SeenRunning)
Update-UartOpenLoopState $state "`n"
Check ($state.SeenRunning -and -not $state.Stopped)
Update-UartOpenLoopState $state ($running+"`n")
Check (-not $state.Stopped)
Update-UartOpenLoopState $state ("foc:0,3,0`nroute_status:0`n")
Check (-not $state.Stopped)
Update-UartOpenLoopState $state ($idle+"`r`n")
Check ($state.Stopped)
$state = New-State
Update-UartOpenLoopState $state ((New-FocRecord 1 0)+"`n")
Check (-not $state.SeenRunning -and -not $state.Stopped)
Update-UartOpenLoopState $state ($running+"`n"+(New-FocRecord 3 0)+"`n")
Check ($state.SeenRunning -and $state.Stopped)
$state = New-State
Update-UartOpenLoopState $state ($running.Replace('0,3,','0,999999999999999999,')+"`n")
Check (-not $state.SeenRunning)
$tokens = $null
$errors = $null
$capture = Join-Path (Split-Path -Parent $PSScriptRoot) 'tools/capture_uart1.ps1'
[void][System.Management.Automation.Language.Parser]::ParseFile($capture,[ref]$tokens,[ref]$errors)
Check ($errors.Count -eq 0)
Write-Host ('PASS: '+$checks+' assertions (UART capture fragmentation and open-loop stop detection)')
