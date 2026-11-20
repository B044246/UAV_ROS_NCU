$ErrorActionPreference = "Stop"
Add-Type -Path "D:\Inventor 2026\Bin\Public Assemblies\v30.1\Autodesk.Inventor.Interop.dll"

$inv = New-Object -ComObject Inventor.Application
$inv.Visible = $false
$inv.SilentOperation = $true

$ProjectDir = "D:\uav_ros_ncu\cad_models"
$PartsDir   = Join-Path $ProjectDir "parts"
$AsmPath    = Join-Path $ProjectDir "alan_x150_h7v1_assembly.iam"

$parts = @(
    "baseplate_4mm.ipt",
    "front_stanchions.ipt",
    "rear_arch_sideplates.ipt",
    "top_plate.ipt",
    "standoff_horizontal.ipt",
    "side_brace_bars.ipt",
    "motor_1404.ipt",
    "propeller_3inch_ccw.ipt",
    "propeller_3inch_cw.ipt",
    "h7v1_stack.ipt",
    "fpv_camera.ipt"
)

try {
    Write-Host "`n=== DETAILED INVENTOR SKETCH CONSTRAINTS, DIMENSIONS & FEATURE TREE AUDIT ===" -ForegroundColor Cyan
    foreach ($p in $parts) {
        $doc = $inv.Documents.Open((Join-Path $PartsDir $p), $false)
        $cd = $doc.ComponentDefinition
        $f = $cd.Features
        Write-Host ("`n[{0}] (Extrude={1}, Revolve={2}, CircPat={3}, RectPat={4}, Mirror={5}, Chamfer={6})" -f `
            $p, $f.ExtrudeFeatures.Count, $f.RevolveFeatures.Count, $f.CircularPatternFeatures.Count, `
            $f.RectangularPatternFeatures.Count, $f.MirrorFeatures.Count, $f.ChamferFeatures.Count) -ForegroundColor Yellow
        for ($i = 1; $i -le $cd.Sketches.Count; $i++) {
            $sk = $cd.Sketches.Item($i)
            $gcCount = $sk.GeometricConstraints.Count
            $dcCount = $sk.DimensionConstraints.Count
            $status = [Inventor.ConstraintStatusEnum]$sk.ConstraintStatus
            $color = if ([int]$sk.ConstraintStatus -eq 51713) { "Green" } else { "Red" }
            Write-Host ("  Sketch {0} ('{1}'): Status={2} ({3}), Geo={4}, Dim={5}" -f $i, $sk.Name, $status, [int]$sk.ConstraintStatus, $gcCount, $dcCount) -ForegroundColor $color
            for ($j = 1; $j -le $dcCount; $j++) {
                $dc = $sk.DimensionConstraints.Item($j)
                $pName = $dc.Parameter.Name
                $pUnits = $dc.Parameter.Units
                $valStr = if ($pUnits -match "deg|rad") {
                    "{0:F2} deg" -f ($dc.Parameter.ModelValue * 180.0 / [Math]::PI)
                } else {
                    "{0:F2} mm" -f ($dc.Parameter.ModelValue * 10.0)
                }
                Write-Host ("    - Dim {0}: {1} = {2} (Type={3})" -f $j, $pName, $valStr, $dc.Type) -ForegroundColor Gray
            }
        }
        $doc.Close($true)
    }

    $asmDoc = $inv.Documents.Open($AsmPath, $false)
    $ad = $asmDoc.ComponentDefinition
    $grounded = @($ad.Occurrences | Where-Object { $_.Grounded })
    Write-Host ("`n[ASSEMBLY] Occurrences={0} | Grounded={1} ({2}) | Constraints={3} | OccurrencePatterns={4}" -f `
        $ad.Occurrences.Count, $grounded.Count, ($grounded.Name -join ','), $ad.Constraints.Count, $ad.OccurrencePatterns.Count) -ForegroundColor Cyan
    foreach ($pat in $ad.OccurrencePatterns) {
        Write-Host ("  - Pattern '{0}': Elements={1}" -f $pat.Name, $pat.OccurrencePatternElements.Count) -ForegroundColor Gray
    }
    $asmDoc.Close($true)
} finally {
    $inv.Quit()
}
