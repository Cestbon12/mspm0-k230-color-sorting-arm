@echo off
cd /d "%~dp0"
pwsh.exe -NoLogo -NoProfile -File "%~dp0bsl_probe.ps1" -Port COM8 -WaitSeconds 90
pause
