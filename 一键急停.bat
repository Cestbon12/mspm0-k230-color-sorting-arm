@echo off
chcp 65001 >nul
title MSPM0G3507 机械臂一键急停
cd /d "%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\start_arm_clear.ps1" -Port COM8 -EstopOnly
echo.
pause
