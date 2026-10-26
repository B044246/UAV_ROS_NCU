@echo off
chcp 65001 >nul
echo ==========================================================
echo 正在註冊 Windows 工作排程器：UAV_ROS2_Daily_AutoDev ...
echo ==========================================================

schtasks /Create /TN "UAV_ROS2_Daily_AutoDev" /TR "%~dp0run_daily.bat" /SC DAILY /ST 08:30 /F

if %ERRORLEVEL% EQU 0 (
    echo.
    echo [成功] 已成功註冊每日 08:30 自動排程任務！
    echo 若 08:30 處於關機狀態，開機登入後將自動補跑。
) else (
    echo.
    echo [提示] 若出現拒絕存取，請對此檔案點擊右鍵 - 選擇「以系統管理員身分執行」。
)

echo.
pause
