param([Parameter(Mandatory=$true)][string]$Csv)
$ErrorActionPreference='Stop'
$source=(Resolve-Path -LiteralPath $Csv).Path
Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    New-Item -ItemType Directory -Force -Path build/host-tests | Out-Null
    & gcc -std=c11 -O2 -Wall -Wextra -Werror -include tests/foc_hal_mock.h -Itests -ICore/Inc tests/replay_knob.c Core/Src/foc_math.c Core/Src/foc_trace.c Core/Src/foc_trial.c Core/Src/torque_control.c Core/Src/foc_haptics.c Core/Src/open_loop_motor.c Core/Src/motor_ui.c Core/Src/st7789.c -lm -o build/host-tests/replay_knob.exe
    if ($LASTEXITCODE) { throw 'Replay compilation failed' }
    Import-Csv -LiteralPath $source | Where-Object mode -eq 'g' | ForEach-Object {
        "$($_.id) $($_.tick_ms) $($_.pos1_deg)"
    } | ./build/host-tests/replay_knob.exe
    if ($LASTEXITCODE) { throw 'Replay failed' }
}
finally { Pop-Location }
