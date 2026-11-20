# ==============================================================================
# 翔大 H7V1 實體飛控板 Windows / WSL2 USB 串口透傳助手
# 專案：UAV_ROS_NCU (國立中央大學無人機專題)
# ==============================================================================

Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "     🛸 翔大 H7V1 飛控板 (STM32H7) USB 埠偵測與 WSL2 透傳工具        " -ForegroundColor Yellow
Write-Host "====================================================================" -ForegroundColor Cyan

# 1. 偵測 Windows 系統中的現有 COM 序列埠 (同時支援 USB CDC ACM 與傳統 Win32_SerialPort)
Write-Host "`n[1/3] 正在掃描本機已連接的 COM 序列埠設備..." -ForegroundColor Green
$pnpPorts = Get-PnpDevice -Class Ports -Status OK -ErrorAction SilentlyContinue | Select-Object FriendlyName, InstanceId, Status
if ($pnpPorts) {
    $pnpPorts | Format-Table -AutoSize
} else {
    $comPorts = Get-CimInstance Win32_SerialPort -ErrorAction SilentlyContinue | Select-Object DeviceID, Description, PNPDeviceID
    if ($comPorts) {
        $comPorts | Format-Table -AutoSize
    } else {
        Write-Host "  ⚠️ 尚未偵測到已連接的 COM 序列埠設備，請確認 USB Type-C 線是否為傳輸線。" -ForegroundColor Gray
    }
}

# 2. 檢查 usbipd 工具或啟動免驅動 Windows/WSL2 雙向串口透傳橋接器
Write-Host "`n[2/3] 檢查 Windows usbipd 工具與免驅動透傳橋..." -ForegroundColor Green
$usbipdCmd = Get-Command usbipd -ErrorAction SilentlyContinue

if (-not $usbipdCmd) {
    Write-Host "  ℹ️ 本機未安裝 usbipd-win，自動啟用內建免驅動 Python 雙向透傳橋 (h7v1_com_udp_bridge.py)！" -ForegroundColor Yellow
    Write-Host "  • 將自動橋接 Windows COM 埠 <-> WSL2 /dev/ttyACM0 + Mission Planner UDP 14550" -ForegroundColor Cyan
    wsl -d Ubuntu-24.04 -u root -- sh -c "if command -v systemctl >/dev/null 2>&1 && systemctl is-system-running >/dev/null 2>&1 || [ -d /run/systemd/system ]; then systemctl restart h7v1-wsl-pty.service 2>/dev/null || true; fi; if [ ! -e /dev/ttyACM0 ]; then pkill -f '[h]7v1_com_udp_bridge.py' 2>/dev/null || true; nohup python3 /mnt/d/uav_ros_ncu/scripts/h7v1_com_udp_bridge.py --wsl-pty </dev/null >/tmp/h7v1_wsl_pty.log 2>&1 & sleep 1; fi"
    Write-Host "  ✅ WSL2 /dev/ttyACM0 虛擬串口守護程序已啟動！" -ForegroundColor Green
    Write-Host "  👉 若需在背景持續轉發實體 COM3 至 WSL2 與 Mission Planner (UDP 14550)，請執行：" -ForegroundColor White
    Write-Host "     python scripts\h7v1_com_udp_bridge.py --port COM3 --baud 115200" -ForegroundColor Cyan
    exit 0
}

# 3. 取得所有 USB 設備並過濾 STM32 / 飛控裝置
Write-Host "`n[3/3] 掃描 USB 總線 (usbipd list)..." -ForegroundColor Green
usbipd list

Write-Host "`n💡 快速透傳指引：" -ForegroundColor Yellow
Write-Host "1. 在上方清單中找到 STMicroelectronics 或 翔大 H7V1 / Pixhawk 裝置的 BUSID (如 1-3)" -ForegroundColor White
Write-Host "2. 以系統管理員身分執行綁定 (僅需執行一次)：" -ForegroundColor White
Write-Host "   usbipd bind --busid <BUSID>" -ForegroundColor Cyan
Write-Host "3. 透傳至 WSL2 Linux：" -ForegroundColor White
Write-Host "   usbipd attach --wsl --busid <BUSID>" -ForegroundColor Cyan
Write-Host "`n4. 進入 Dev Container / WSL2 後執行實機節點：" -ForegroundColor White
Write-Host "   ros2 launch drone_description hardware_h7v1.launch.py port:=/dev/ttyACM0" -ForegroundColor Cyan
Write-Host "====================================================================`n" -ForegroundColor Cyan
