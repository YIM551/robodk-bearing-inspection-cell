$ErrorActionPreference = 'Stop'
$runnerArgs = @($args)
$env:PYTHONUTF8 = '1'
$env:PYTHONIOENCODING = 'utf-8'
$env:PYTHONDONTWRITEBYTECODE = '1'

$cellPython = $env:BEARING_CELL_PYTHON
if (-not $cellPython) {
    $cellEnv = Join-Path $env:LOCALAPPDATA 'BearingCell\venv'
    $cellPython = Join-Path $cellEnv 'Scripts\python.exe'
    if (-not (Test-Path -LiteralPath $cellPython)) {
        $pyLauncher = Get-Command py.exe -ErrorAction SilentlyContinue
        if ($pyLauncher) {
            & $pyLauncher.Source -3.11 -m venv $cellEnv
        } else {
            & python.exe -m venv $cellEnv
        }
        if ($LASTEXITCODE -ne 0) { throw 'Python 3.11 could not prepare the cell environment.' }
    }
    & $cellPython -c "import importlib.util as u, sys; sys.exit(not all(u.find_spec(m) for m in ('cv2','numpy','robodk','tkinter','PIL')))"
    if ($LASTEXITCODE -ne 0) {
        $requirements = Join-Path $PSScriptRoot 'requirements.txt'
        & $cellPython -m pip install -r $requirements
        if ($LASTEXITCODE -ne 0) { throw 'Could not install the cell dependencies.' }
    }
} elseif (-not (Test-Path -LiteralPath $cellPython)) {
    throw "Python interpreter not found: $cellPython"
}

$port = 15021
for ($i = 0; $i -lt $runnerArgs.Count; $i++) {
    if ($runnerArgs[$i] -eq '--modbus-port' -and $i + 1 -lt $runnerArgs.Count) {
        $port = [int]$runnerArgs[$i+1]
    } elseif ($runnerArgs[$i] -match '^--modbus-port=(\d+)$') {
        $port = [int]$Matches[1]
    }
}
$panel = Join-Path $PSScriptRoot 'hmi.py'
if ($runnerArgs -contains '--monitor') {
    & $cellPython $panel --port $port
    exit $LASTEXITCODE
}
if ($runnerArgs -contains '--manual') {
    $guiPython = Join-Path (Split-Path -Parent $cellPython) 'pythonw.exe'
    if (-not (Test-Path -LiteralPath $guiPython)) { $guiPython = $cellPython }
    Start-Process -FilePath $guiPython -ArgumentList @('hmi.py', '--port', "$port") -WorkingDirectory $PSScriptRoot -WindowStyle Normal
}
& $cellPython (Join-Path $PSScriptRoot 'run.py') @runnerArgs
exit $LASTEXITCODE
