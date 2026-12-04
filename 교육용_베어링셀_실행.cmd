@echo off
setlocal
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0bearing_cell_edu\launch.ps1" %*
set "cell_result=%ERRORLEVEL%"
if not "%cell_result%"=="0" pause
exit /b %cell_result%
