# ==============================================================================
# 翔大 SDMODEL H7V1 + ROS 2 + Gazebo 3D 數位孿生 + Mission Planner 一鍵可視化啟動腳本
# 專案：UAV_ROS_NCU (國立中央大學無人機專題)
# ==============================================================================

param(
    [switch]$TiltTranslate,
    [switch]$PwmLiftSim,
    [switch]$RcOverride,
    [switch]$Rviz,
    [ValidateSet("none", "vio", "gps", "both")]
    [string]$SynthSensor = "none"
)

$ErrorActionPreference = "Stop"
$env:PYTHONIOENCODING = "utf-8"
$env:PYTHONUTF8 = "1"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$BridgeScript = Join-Path $RepoRoot "scripts\h7v1_com_udp_bridge.py"
$MpDir = Join-Path $env:LOCALAPPDATA "MissionPlanner\Mission Planner"
$MpExe = Join-Path $MpDir "MissionPlanner.exe"
$PythonExe = (Get-Command python -ErrorAction Stop).Source

Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "   🛸 H7V1 + ROS 2 + Gazebo 3D 數位孿生 + Mission Planner 啟動器    " -ForegroundColor Yellow
Write-Host "====================================================================" -ForegroundColor Cyan

# 1. 偵測 H7V1 COM 序列埠
$h7v1Port = Get-CimInstance Win32_SerialPort -ErrorAction SilentlyContinue |
    Where-Object { $_.PNPDeviceID -match "VID_1209&PID_5741" } |
    Select-Object -First 1 -ExpandProperty DeviceID
if (-not $h7v1Port) {
    $h7v1Port = "COM3"
    Write-Host "⚠️ 未自動匹配 VID_1209&PID_5741，預設使用 $h7v1Port" -ForegroundColor Yellow
} else {
    Write-Host "✅ 偵測到翔大 H7V1 飛控板位於 $h7v1Port" -ForegroundColor Green
}

# 2. 確保 WSL2 /dev/ttyACM0 PTY 守護程序運作中，並清理舊的衝突行程 (含虛擬飛控模擬)
wsl -d Ubuntu-24.04 -- bash -lc "pkill -f '([h]ardware_h7v1\.launch\.py|[s]im\.launch\.py|[a]rdupilot_mavlink_bridge\.py|[s]im_mavlink_gcs_bridge\.py|[g]azebo_h7v1_twin\.py|[f]light_controller_node|[m]ission_planner|[m]otor_bridge|[t]elemetry_dashboard|[t]eleop_keyboard|[p]arameter_bridge|[r]obot_state_publisher|[r]qt_image_view|[g]z sim)' || true; sleep 0.6; pkill -9 -f '([h]ardware_h7v1\.launch\.py|[s]im\.launch\.py|[a]rdupilot_mavlink_bridge\.py|[s]im_mavlink_gcs_bridge\.py|[g]azebo_h7v1_twin\.py|[f]light_controller_node|[m]ission_planner|[m]otor_bridge|[t]elemetry_dashboard|[t]eleop_keyboard|[p]arameter_bridge|[r]obot_state_publisher|[r]qt_image_view|[g]z sim)' || true; if [ ! -e /dev/ttyACM0 ]; then sudo -n systemctl restart h7v1-wsl-pty.service 2>/dev/null || true; fi"

# 3. 關閉舊的 Windows h7v1_com_udp_bridge.py (避免搶佔 COM 埠)
$existingHub = Get-CimInstance Win32_Process -ErrorAction SilentlyContinue |
    Where-Object { $_.Name -match "python" -and $_.CommandLine -match "h7v1_com_udp_bridge\.py" }
if ($existingHub) {
    Write-Host "ℹ️ 關閉舊的 Windows H7V1 Bridge 行程..." -ForegroundColor Gray
    $existingHub | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }
    Start-Sleep -Milliseconds 500
}

# 4. 開啟三個獨立可視化終端視窗 (COM Bridge + ROS 2/Gazebo 3D Twin + ROS 2 Telemetry HUD)
$envParts = @()
if ($TiltTranslate) { $envParts += "TWIN_TILT_TRANSLATE=true" }
if ($PwmLiftSim) { $envParts += "TWIN_PWM_LIFT_SIM=true" }
if ($RcOverride) { $envParts += "TWIN_RC_OVERRIDE=true TWIN_CONTROL_MODE=rc_override" }
if ($Rviz) { $envParts += "TWIN_RVIZ=true" }
if ($SynthSensor -in @("vio", "both")) { $envParts += "TWIN_SYNTH_VIO=true TWIN_SIM_RNG=true" }
if ($SynthSensor -in @("gps", "both")) { $envParts += "TWIN_SIM_GPS=true TWIN_SIM_RNG=true" }
$tiltEnv = if ($envParts.Count -gt 0) { ($envParts -join " ") + " " } else { "" }
$hudEnv = if ($RcOverride) { "TWIN_RC_OVERRIDE=true " } else { "" }
Start-Process -FilePath $PythonExe -ArgumentList "`"$BridgeScript`" --port $h7v1Port --baud 115200" -WorkingDirectory $RepoRoot
Start-Sleep -Milliseconds 700
Start-Process -FilePath "wsl.exe" -ArgumentList "-d Ubuntu-24.04 -- bash -c `"${tiltEnv}bash /mnt/d/uav_ros_ncu/scripts/run_h7v1_twin_wsl.sh`"" -WorkingDirectory $RepoRoot
Start-Sleep -Milliseconds 700
Start-Process -FilePath "wsl.exe" -ArgumentList "-d Ubuntu-24.04 -- bash -c `"${hudEnv}bash /mnt/d/uav_ros_ncu/scripts/run_telemetry_hud_wsl.sh`"" -WorkingDirectory $RepoRoot
Write-Host "✅ 已開啟 H7V1 Bridge、Gazebo 3D 數位孿生與 ROS 2 Telemetry HUD 視窗" -ForegroundColor Green

# 5. 啟動 Windows Mission Planner 地面站
$mpRunning = Get-Process -Name "MissionPlanner" -ErrorAction SilentlyContinue
if (-not $mpRunning -and (Test-Path $MpExe)) {
    Start-Sleep -Seconds 2
    Start-Process -FilePath $MpExe -WorkingDirectory $MpDir
    Write-Host "✅ 已啟動 ArduPilot Mission Planner 地面站！請於右上角選 UDP -> Connect -> 14550" -ForegroundColor Green
} elseif ($mpRunning) {
    Write-Host "ℹ️ Mission Planner 已在執行中。" -ForegroundColor Cyan
} else {
    Write-Host "⚠️ 找不到 MissionPlanner.exe：$MpExe" -ForegroundColor Yellow
}
