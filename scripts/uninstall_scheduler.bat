@echo off
chcp 65001 >nul
echo 正在移除 Windows 工作排程器：UAV_ROS2_Daily_AutoDev ...
schtasks /Delete /TN "UAV_ROS2_Daily_AutoDev" /F
echo.
pause
