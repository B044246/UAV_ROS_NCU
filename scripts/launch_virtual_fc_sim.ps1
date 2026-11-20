# ==============================================================================
# 3D 虛擬飛控 (200Hz C++ ArduPilot) + Gazebo 物理模擬 + Mission Planner + Teleop HUD 一鍵啟動器
# 專案：UAV_ROS_NCU (國立中央大學無人機專題)
# ==============================================================================

param(
    [ValidateSet("alan_x150_4s", "180_micro")]
    [string]$Profile = "alan_x150_4s",
    [switch]$EnableGps,
    [switch]$Headless,
    [switch]$LaunchFpvView
)

$ErrorActionPreference = "Stop"
$env:PYTHONIOENCODING = "utf-8"
$env:PYTHONUTF8 = "1"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$MpDir = Join-Path $env:LOCALAPPDATA "MissionPlanner\Mission Planner"
$MpExe = Join-Path $MpDir "MissionPlanner.exe"

Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "   🛸 3D 虛擬飛控 + Gazebo 物理模擬 + Mission Planner 一鍵啟動器   " -ForegroundColor Yellow
Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "ℹ️ 機型設定檔：$Profile | GPS：$($EnableGps.IsPresent) | Headless：$($Headless.IsPresent)" -ForegroundColor Gray

# 1. 關閉可能佔用 UDP 14550 的 Windows H7V1 裸板橋接 (避免與 sim_mavlink_gcs_bridge 搶佔地面站連線)
$existingHub = Get-CimInstance Win32_Process -ErrorAction SilentlyContinue |
    Where-Object { $_.Name -match "python" -and $_.CommandLine -match "h7v1_com_udp_bridge\.py" }
if ($existingHub) {
    Write-Host "ℹ️ 關閉 Windows H7V1 實機 Bridge 行程，釋放 UDP 14550..." -ForegroundColor Gray
    $existingHub | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }
    Start-Sleep -Milliseconds 500
}

# 2. 清理 WSL2 中舊的 H7V1 實機數位孿生或模擬行程，避免節點與 Gazebo 衝突
wsl -d Ubuntu-24.04 -- bash -lc "pkill -f '([h]ardware_h7v1\.launch\.py|[s]im\.launch\.py|[a]rdupilot_mavlink_bridge\.py|[s]im_mavlink_gcs_bridge\.py|[g]azebo_h7v1_twin\.py|[f]light_controller_node|[m]ission_planner|[m]otor_bridge|[t]elemetry_dashboard|[t]eleop_keyboard|[p]arameter_bridge|[r]obot_state_publisher|[r]qt_image_view|[g]z sim)' || true; sleep 0.6; pkill -9 -f '([h]ardware_h7v1\.launch\.py|[s]im\.launch\.py|[a]rdupilot_mavlink_bridge\.py|[s]im_mavlink_gcs_bridge\.py|[g]azebo_h7v1_twin\.py|[f]light_controller_node|[m]ission_planner|[m]otor_bridge|[t]elemetry_dashboard|[t]eleop_keyboard|[p]arameter_bridge|[r]obot_state_publisher|[r]qt_image_view|[g]z sim)' || true"

# 3. 開啟兩個獨立 WSL2 終端視窗 (Gazebo + 200Hz 虛擬飛控 + MissionPlanner橋接 | Teleop & Telemetry HUD)
$simHeadless = if ($Headless) { "true" } else { "false" }
$simGps = if ($EnableGps) { "true" } else { "false" }
$simEnv = "SIM_PROFILE=$Profile SIM_HEADLESS=$simHeadless SIM_ENABLE_GPS=$simGps"

Start-Process -FilePath "wsl.exe" -ArgumentList "-d Ubuntu-24.04 -- bash -c `"$simEnv bash /mnt/d/uav_ros_ncu/scripts/run_virtual_fc_sim_wsl.sh`"" -WorkingDirectory $RepoRoot
Start-Sleep -Milliseconds 900
Start-Process -FilePath "wsl.exe" -ArgumentList "-d Ubuntu-24.04 -- bash -c `"SIM_PROFILE=$Profile bash /mnt/d/uav_ros_ncu/scripts/run_virtual_fc_teleop_wsl.sh`"" -WorkingDirectory $RepoRoot

if ($LaunchFpvView) {
    Start-Sleep -Milliseconds 700
    Start-Process -FilePath "wsl.exe" -ArgumentList "-d Ubuntu-24.04 -- bash -c `"source /opt/ros/jazzy/setup.bash && ros2 run rqt_image_view rqt_image_view /camera/image_raw`"" -WorkingDirectory $RepoRoot
}

Write-Host "✅ 已開啟 Gazebo 3D 虛擬飛控模擬與 Teleop HUD 終端視窗" -ForegroundColor Green

# 4. 啟動 Windows Mission Planner 地面站
$mpRunning = Get-Process -Name "MissionPlanner" -ErrorAction SilentlyContinue
if (-not $mpRunning -and (Test-Path $MpExe)) {
    Start-Sleep -Seconds 2
    Start-Process -FilePath $MpExe -WorkingDirectory $MpDir
    Write-Host "✅ 已啟動 ArduPilot Mission Planner 地面站！請於右上角選 UDP -> Connect -> 14550" -ForegroundColor Green
} elseif ($mpRunning) {
    Write-Host "ℹ️ Mission Planner 已在執行中 (若先前連著 COM 埠，請先 Disconnect 再改連 UDP 14550)。" -ForegroundColor Cyan
} else {
    Write-Host "⚠️ 找不到 MissionPlanner.exe：$MpExe" -ForegroundColor Yellow
}

Write-Host "🎮 操作提示：無人機會自動起飛懸停於 2.0m；可在 Teleop 視窗按 W/S/A/D(前後左右)、R/F(升降)、P(巡航)、H(返航)、L(降落)，或在 Mission Planner 地圖右鍵 Fly To Here。" -ForegroundColor Cyan
