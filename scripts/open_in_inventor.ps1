try {
    $inv = [System.Runtime.InteropServices.Marshal]::GetActiveObject("Inventor.Application")
} catch {
    $inv = New-Object -ComObject Inventor.Application
}

$inv.Visible = $true
$inv.SilentOperation = $false
$doc = $inv.Documents.Open("D:\uav_ros_ncu\cad_models\alan_x150_h7v1_assembly.iam")
$inv.ActiveView.Fit()
Write-Host "IAM Assembly successfully opened in Inventor foreground!" -ForegroundColor Green
