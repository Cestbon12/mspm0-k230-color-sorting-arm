@echo off
pwsh.exe -NoProfile -File "%~dp0stlink_probe.ps1" -Mode Adapter
pause
