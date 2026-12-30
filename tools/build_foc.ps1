param(
    [ValidateSet('DAPLinkDebug','DAPLinkRelease')]
    [string]$Preset = 'DAPLinkDebug',
    [switch]$Clean
)
$ErrorActionPreference = 'Stop'
Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    if (-not (Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue)) {
        $bundleRoot = Join-Path $env:LOCALAPPDATA 'stm32cube/bundles/gnu-tools-for-stm32'
        $compiler = Get-ChildItem -LiteralPath $bundleRoot -Directory |
            Sort-Object LastWriteTime -Descending |
            ForEach-Object { Join-Path $_.FullName 'bin/arm-none-eabi-gcc.exe' } |
            Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
        if (-not $compiler) { throw 'STM32 ARM GCC not found. Add its bin directory to PATH.' }
        $env:PATH = (Split-Path -Parent $compiler) + ';' + $env:PATH
    }
    & cmake --preset $Preset
    if ($LASTEXITCODE -ne 0) { throw 'CMake configuration failed' }
    $buildArgs = @('--build','--preset',$Preset,'--parallel','4')
    if ($Clean) { $buildArgs += '--clean-first' }
    & cmake @buildArgs
    if ($LASTEXITCODE -ne 0) { throw 'Firmware build failed' }
    Get-FileHash -Algorithm SHA256 -LiteralPath "build/$Preset/FOC_V1.0.elf"
}
finally { Pop-Location }
