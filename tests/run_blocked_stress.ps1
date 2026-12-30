param([string]$OutputFile = 'build/host-tests/blocked_sweep.csv')
$ErrorActionPreference = 'Stop'
Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    New-Item -ItemType Directory -Force -Path build/host-tests | Out-Null
    & gcc -std=c11 -O2 -Wall -Wextra -Werror -include tests/foc_hal_mock.h -Itests -ICore/Inc tests/stress_blocked.c Core/Src/foc_math.c Core/Src/foc_trace.c Core/Src/foc_trial.c Core/Src/torque_control.c Core/Src/foc_haptics.c Core/Src/open_loop_motor.c Core/Src/motor_ui.c Core/Src/st7789.c -lm -o build/host-tests/stress_blocked.exe
    if ($LASTEXITCODE) { throw 'Model compilation failed' }
    & ./build/host-tests/stress_blocked.exe | Set-Content -LiteralPath $OutputFile -Encoding ascii
    if ($LASTEXITCODE) { throw 'Model sweep failed' }
    $rows = Import-Csv -LiteralPath $OutputFile
    if ($rows.Count -ne 96) { throw 'Incomplete model sweep' }
    Write-Output "PASS 96 blocked-return cases. Results in $OutputFile"
}
finally { Pop-Location }
