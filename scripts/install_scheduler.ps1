$TaskName = "UAV_ROS2_Daily_AutoDev"
$ScriptDir = $PSScriptRoot
$WorkingDir = (Get-Item $ScriptDir).Parent.FullName
$ScriptPath = Join-Path $ScriptDir "daily_autodev.py"
$PythonExe = "python.exe"

Write-Host "Registering task: $TaskName"
Write-Host "Target script: $ScriptPath"
Write-Host "Working dir: $WorkingDir"

$Action = New-ScheduledTaskAction -Execute $PythonExe -Argument ('"{0}"' -f $ScriptPath) -WorkingDirectory $WorkingDir
$Trigger = New-ScheduledTaskTrigger -Daily -At "08:30AM"
$Settings = New-ScheduledTaskSettingsSet -StartWhenAvailable -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries -WakeToRun -ExecutionTimeLimit (New-TimeSpan -Minutes 30)

try {
    Register-ScheduledTask -TaskName $TaskName -Action $Action -Trigger $Trigger -Settings $Settings -Description "UAV ROS2 Daily AutoDev" -Force | Out-Null
    Write-Host "SUCCESS: Windows Task '$TaskName' registered successfully!" -ForegroundColor Green
    Write-Host "Schedule: Daily 08:30 AM (Missed runs will execute on boot)" -ForegroundColor Yellow
} catch {
    Write-Host "ERROR: $_" -ForegroundColor Red
    Exit 1
}
