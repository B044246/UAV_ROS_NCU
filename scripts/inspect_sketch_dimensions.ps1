$ErrorActionPreference = "Stop"
Add-Type -Path "D:\Inventor 2026\Bin\Public Assemblies\v30.1\Autodesk.Inventor.Interop.dll"

$inv = New-Object -ComObject Inventor.Application
$inv.Visible = $false
$inv.SilentOperation = $true

$ProjectDir = "D:\uav_ros_ncu\cad_models"
$PartsDir   = Join-Path $ProjectDir "parts"

$parts = @(
    "baseplate_4mm.ipt",
    "front_stanchions.ipt",
    "rear_arch_sideplates.ipt",
    "top_plate.ipt",
    "standoff_horizontal.ipt",
    "motor_1404.ipt",
    "propeller_3inch_ccw.ipt",
    "h7v1_stack.ipt"
)

try {
    Write-Host "`n=== DETAILED INVENTOR SKETCH CONSTRAINTS & DIMENSIONS AUDIT ===" -ForegroundColor Cyan
    foreach ($p in $parts) {
        $doc = $inv.Documents.Open((Join-Path $PartsDir $p), $false)
        $cd = $doc.ComponentDefinition
        Write-Host "`n[$p]" -ForegroundColor Yellow
        for ($i = 1; $i -le $cd.Sketches.Count; $i++) {
            $sk = $cd.Sketches.Item($i)
            $gcCount = $sk.GeometricConstraints.Count
            $dcCount = $sk.DimensionConstraints.Count
            if ($gcCount -gt 0 -or $dcCount -gt 0) {
                Write-Host "  Sketch $($i) ('$($sk.Name)'): GeometricConstraints=$gcCount, DimensionConstraints=$dcCount" -ForegroundColor Green
                for ($j = 1; $j -le $dcCount; $j++) {
                    $dc = $sk.DimensionConstraints.Item($j)
                    $valMm = $dc.Parameter.ModelValue * 10.0
                    $pName = $dc.Parameter.Name
                    Write-Host ("    - Dim {0}: {1} = {2:F2} mm (Type={3})" -f $j, $pName, $valMm, $dc.Type) -ForegroundColor Gray
                }
            }
        }
        $doc.Close($true)
    }
} finally {
    $inv.Quit()
}
