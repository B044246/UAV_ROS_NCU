# ==============================================================================
# 無人機專案：解除每日自動排程任務腳本
# ==============================================================================

$TaskName = "UAV_ROS2_Daily_AutoDev"

try {
    Unregister-ScheduledTask -TaskName $TaskName -Confirm:$false -ErrorAction Stop
    Write-Host "✅ 已成功移除排程任務: $TaskName" -ForegroundColor Green
} catch {
    Write-Host "ℹ️ 找不到排程任務 $TaskName 或已被移除。" -ForegroundColor Yellow
}
