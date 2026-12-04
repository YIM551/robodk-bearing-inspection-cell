$ErrorActionPreference = 'Stop'
$env:PYTHONUTF8 = '1'
$env:PYTHONDONTWRITEBYTECODE = '1'
$runnerArgs = @($args)
$cellPython = $env:BEARING_CELL_PYTHON
if (-not $cellPython) {
    $cellEnv = Join-Path $env:LOCALAPPDATA 'BearingCell/venv'
    $cellPython = Join-Path $cellEnv 'Scripts/python.exe'
    if (-not (Test-Path -LiteralPath $cellPython)) {
        & py.exe -3.11 -m venv $cellEnv
        if ($LASTEXITCODE -ne 0) { throw 'Python 3.11 environment setup failed.' }
    }
    & $cellPython -c "import importlib.util as u, sys; sys.exit(not all(u.find_spec(m) for m in ('cv2','numpy','robodk','PIL')))"
    if ($LASTEXITCODE -ne 0) {
        & $cellPython -m pip install -r (Join-Path $PSScriptRoot '../bearing_cell_edu/requirements.txt')
        if ($LASTEXITCODE -ne 0) { throw 'Simulation dependencies could not be installed.' }
    }
}
& $cellPython (Join-Path $PSScriptRoot 'factory.py') @runnerArgs
exit $LASTEXITCODE
