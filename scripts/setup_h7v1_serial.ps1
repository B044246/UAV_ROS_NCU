# ==============================================================================
# 翔大 H7V1 實體飛控板 Windows / WSL2 USB 串口透傳助手
# 專案：UAV_ROS_NCU (國立中央大學無人機專題)
# ==============================================================================

Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "     🛸 翔大 H7V1 飛控板 (STM32H7) USB 埠偵測與 WSL2 透傳工具        " -ForegroundColor Yellow
Write-Host "====================================================================" -ForegroundColor Cyan

# 1. 偵測 Windows 系統中的現有 COM 序列埠
Write-Host "`n[1/3] 正在掃描本機已連接的 COM 序列埠設備..." -ForegroundColor Green
$comPorts = Get-CimInstance Win32_SerialPort | Select-Object DeviceID, Description, PNPDeviceID
if ($comPorts) {
    $comPorts | Format-Table -AutoSize
} else {
    Write-Host "  ⚠️ 尚未偵測到標準 Win32 序列埠，檢查 USB 設備清單..." -ForegroundColor Gray
}

# 2. 檢查 usbipd 工具
Write-Host "`n[2/3] 檢查 Windows usbipd 工具..." -ForegroundColor Green
$usbipdCmd = Get-Command usbipd -ErrorAction SilentlyContinue

if (-not $usbipdCmd) {
    Write-Host "  ⚠️ 尚未安裝 usbipd-win 工具！" -ForegroundColor Yellow
    Write-Host "  若要將 Windows 的 USB 飛控板直接透傳進 WSL2/Docker，請執行：" -ForegroundColor White
    Write-Host "  winget install --interactive --exact dorssel.usbipd-win" -ForegroundColor Cyan
    Write-Host "`n  安裝完成後重啟終端即可使用。" -ForegroundColor Gray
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
