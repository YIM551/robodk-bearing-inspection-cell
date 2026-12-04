@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0launch_factory.ps1" %*
if errorlevel 1 pause
