@echo off
chcp 65001 >nul
title Guide Robot - no target test
wsl.exe -d Ubuntu-24.04 --cd "%~dp0." -- bash run.sh ros --no-target
echo.
pause
