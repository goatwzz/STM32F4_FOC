$ErrorActionPreference = 'Stop'
Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    New-Item -ItemType Directory -Force -Path build/host-tests | Out-Null
    & gcc -std=c11 -O2 -Wall -Wextra -Werror -include tests/foc_hal_mock.h -Itests -ICore/Inc tests/test_foc.c Core/Src/foc_math.c Core/Src/foc_trace.c Core/Src/foc_trial.c Core/Src/torque_control.c Core/Src/foc_haptics.c Core/Src/open_loop_motor.c Core/Src/motor_ui.c Core/Src/st7789.c -lm -o build/host-tests/test_foc.exe
    if ($LASTEXITCODE -ne 0) { throw 'Host test compilation failed' }
    & ./build/host-tests/test_foc.exe
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed' }
}
finally { Pop-Location }
