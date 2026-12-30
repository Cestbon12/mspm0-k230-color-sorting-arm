@echo off
chcp 65001 >nul
title MSPM0G3507 机械臂一键自动清桌
cd /d "%~dp0"
echo ================================================
echo   MSPM0G3507 + K230 机械臂一键自动清桌 (v2.15)
echo   运行中按 Q / ESC / 空格 随时立即急停
echo ================================================
echo.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\start_arm_clear.ps1" -Port COM8
echo.
pause
