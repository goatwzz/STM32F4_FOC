$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '..')
try {
    $python = 'build/console-env/Scripts/python.exe'
    if (!(Test-Path $python)) { py -3.12 -m venv build/console-env }
    & $python -m pip install pyserial==3.5 PyQt5==5.15.11 pyinstaller==6.22.0
    if ($LASTEXITCODE) { throw 'Console dependencies unavailable' }
    $rigAsset = (Resolve-Path 'tools/assets/foc_rig_cutout.png').Path
    & $python -m PyInstaller --noconfirm --clean --onefile --windowed --noupx --add-data "${rigAsset};assets" --name FOC_Studio --distpath desktop --specpath build/console --workpath build/console/work tools/live_console.py
    if ($LASTEXITCODE) { throw 'FOC Studio packaging failed' }
} finally { Pop-Location }

