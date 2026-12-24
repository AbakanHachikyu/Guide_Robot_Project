@echo off
chcp 65001 >nul
title Guide Robot - Gazebo Transport
wsl.exe -d Ubuntu-24.04 --cd "%~dp0." -- bash run.sh native
echo.
pause
