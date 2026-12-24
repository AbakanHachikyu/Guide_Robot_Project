@echo off
chcp 65001 >nul
title Guide Robot - ROS 2 + Gazebo
wsl.exe -d Ubuntu-24.04 --cd "%~dp0." -- bash run.sh ros
echo.
pause
