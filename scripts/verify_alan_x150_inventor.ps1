# ==============================================================================
# Autodesk Inventor 2026 Native CAD Verification & Interference Analyzer
# ==============================================================================
$ErrorActionPreference = "Stop"

Add-Type -Path "D:\Inventor 2026\Bin\Public Assemblies\v30.1\Autodesk.Inventor.Interop.dll"

$ProjectDir = "D:\uav_ros_ncu\cad_models"
$PartsDir   = Join-Path $ProjectDir "parts"
$AsmPath    = Join-Path $ProjectDir "alan_x150_h7v1_assembly.iam"
$StepPath   = Join-Path $ProjectDir "alan_x150_h7v1_assembly.step"

Write-Host "============================================================================" -ForegroundColor Cyan
Write-Host "Verifying Native Inventor .ipt Parts, .iam Assembly & Analytical STEP" -ForegroundColor Cyan
Write-Host "============================================================================" -ForegroundColor Cyan

# 1. Verify STEP file has ZERO POLY_LOOP and contains analytical surfaces
Write-Host "`n[1/4] Checking STEP AP214 analytical geometry ($StepPath)..." -ForegroundColor Yellow
if (-not (Test-Path $StepPath)) { throw "Missing STEP file: $StepPath" }
$stepText = Get-Content -Path $StepPath -Raw
$polyLoopCount = ([regex]::Matches($stepText, "POLY_LOOP")).Count
$planeCount    = ([regex]::Matches($stepText, "=PLANE\(")).Count
$cylCount      = ([regex]::Matches($stepText, "=CYLINDRICAL_SURFACE\(")).Count
$coneCount     = ([regex]::Matches($stepText, "=CONICAL_SURFACE\(")).Count
$circleCount   = ([regex]::Matches($stepText, "=CIRCLE\(")).Count
$solidCount    = ([regex]::Matches($stepText, "=MANIFOLD_SOLID_BREP\(")).Count

Write-Host ("  STEP Size: {0:N0} bytes | Solids: {1} | PLANEs: {2} | CYLINDERs: {3} | CONEs: {4} | CIRCLEs: {5} | POLY_LOOPs: {6}" -f (Get-Item $StepPath).Length, $solidCount, $planeCount, $cylCount, $coneCount, $circleCount, $polyLoopCount)
if ($polyLoopCount -gt 0) {
    throw "FAIL: STEP file still contains $polyLoopCount POLY_LOOP triangle facets!"
}
if ($planeCount -eq 0 -or $cylCount -eq 0) {
    throw "FAIL: STEP file missing analytical PLANE or CYLINDRICAL_SURFACE entities!"
}
Write-Host "  [PASS] STEP is 100% analytical B-Rep (0 POLY_LOOPs)!" -ForegroundColor Green

# Check STL binary millimeter scale
$StlPath = Join-Path $ProjectDir "alan_x150_h7v1_assembly.stl"
if (-not (Test-Path $StlPath)) { throw "Missing STL file: $StlPath" }
$stlBytes = [System.IO.File]::ReadAllBytes($StlPath)
$triCount = [BitConverter]::ToUInt32($stlBytes, 80)
$minX = [double]::PositiveInfinity; $maxX = [double]::NegativeInfinity
for ($ti = 0; $ti -lt $triCount; $ti++) {
    $off = 84 + $ti * 50
    for ($vi = 0; $vi -lt 3; $vi++) {
        $vx = [BitConverter]::ToSingle($stlBytes, $off + 12 + $vi * 12)
        if ($vx -lt $minX) { $minX = $vx }
        if ($vx -gt $maxX) { $maxX = $vx }
    }
}
$stlSpanX = $maxX - $minX
Write-Host ("  STL Triangles: {0:N0} | Span X: {1:F2} mm" -f $triCount, $stlSpanX)
if ($stlSpanX -lt 170.0) {
    throw "FAIL: STL X-span ($stlSpanX) is < 170mm (wrong unit scale, likely exported in cm!)"
}
Write-Host "  [PASS] STL is 1:1 millimeter scale!" -ForegroundColor Green

# 2. Verify every .ipt in cad_models/parts/
$expectedParts = @(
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

$inv = New-Object -ComObject Inventor.Application
$inv.Visible = $false
$inv.SilentOperation = $true

try {
    Write-Host "`n[2/4] Inspecting all 11 native .ipt parts in Inventor 2026..." -ForegroundColor Yellow
    foreach ($pname in $expectedParts) {
        $pp = Join-Path $PartsDir $pname
        if (-not (Test-Path $pp)) { throw "Missing part: $pp" }
        $doc = $inv.Documents.Open($pp, $false)
        $cd = $doc.ComponentDefinition
        $bodies = $cd.SurfaceBodies.Count
        $sketches = $cd.Sketches.Count
        $feats = $cd.Features.Count
        $lenUnit = $doc.UnitsOfMeasure.LengthUnits

        $planeF = 0; $cylF = 0; $coneF = 0; $otherF = 0
        $totalFaces = 0
        foreach ($b in $cd.SurfaceBodies) {
            foreach ($f in $b.Faces) {
                $totalFaces++
                switch ([int]$f.SurfaceType) {
                    5890 { $planeF++ }
                    5891 { $cylF++ }
                    5893 { $coneF++ }
                    default { $otherF++ }
                }
            }
            $rb = $b.RangeBox
            $dx = ($rb.MaxPoint.X - $rb.MinPoint.X) * 10.0
            $dy = ($rb.MaxPoint.Y - $rb.MinPoint.Y) * 10.0
            $dz = ($rb.MaxPoint.Z - $rb.MinPoint.Z) * 10.0
        }

        Write-Host ("  [PASS] {0,-26} | Bodies={1} Sketches={2} Feats={3} | Faces={4,3} (Plane={5}, Cyl={6}, Cone={7}, Other={8}) | BBox=({9:F2} x {10:F2} x {11:F2} mm)" -f `
            $pname, $bodies, $sketches, $feats, $totalFaces, $planeF, $cylF, $coneF, $otherF, $dx, $dy, $dz)

        if ($bodies -ne 1) { throw "FAIL: $pname has $bodies bodies (expected 1)" }
        if ($sketches -lt 1 -or $feats -lt 1) { throw "FAIL: $pname missing parametric sketches/features!" }
        if ($otherF -gt 0) { throw "FAIL: $pname has $otherF non-analytical faces!" }
        if ($lenUnit -ne 11269) { throw "FAIL: $pname unit is not mm ($lenUnit)" }

        # Dimensional sanity assertions
        if ($pname -eq "baseplate_4mm.ipt" -and [Math]::Abs($dz - 4.0) -gt 0.05) { throw "baseplate thickness mismatch: $dz" }
        if ($pname -eq "standoff_horizontal.ipt" -and [Math]::Abs($dx - 40.0) -gt 0.05) { throw "standoff length mismatch: $dx" }
        if ($pname -eq "top_plate.ipt" -and ([Math]::Abs($dx - 48.0) -gt 0.05 -or [Math]::Abs($dy - 39.0) -gt 0.05)) {
            throw "top_plate dimension mismatch: $dx x $dy"
        }
        if ($pname -eq "h7v1_stack.ipt" -and ([Math]::Abs($dx - 36.0) -gt 0.05 -or [Math]::Abs($dy - 37.0) -gt 0.05)) {
            throw "h7v1_stack dimension mismatch: $dx x $dy"
        }
        if (($pname -eq "propeller_3inch_ccw.ipt" -or $pname -eq "propeller_3inch_cw.ipt") -and [Math]::Abs($rb.MaxPoint.X * 10.0 - 38.0) -gt 0.2) {
            throw "propeller radius mismatch (expected 38.0mm): $($rb.MaxPoint.X * 10.0)"
        }

        # Verify parametric DimensionConstraints & live rebuild on key editable parts
        if ($pname -in @("baseplate_4mm.ipt", "front_stanchions.ipt", "rear_arch_sideplates.ipt", "top_plate.ipt", "standoff_horizontal.ipt", "h7v1_stack.ipt", "propeller_3inch_ccw.ipt", "propeller_3inch_cw.ipt")) {
            $dimCount = 0
            for ($si = 1; $si -le $cd.Sketches.Count; $si++) {
                $dimCount += $cd.Sketches.Item($si).DimensionConstraints.Count
            }
            if ($dimCount -lt 1) { throw "FAIL: $pname has 0 DimensionConstraints in sketches!" }
        }
        if ($pname -eq "top_plate.ipt") {
            $dc = $cd.Sketches.Item(1).DimensionConstraints.Item(1)
            $origVal = $dc.Parameter.Value
            $dc.Parameter.Value = $origVal + 0.2 # +2.0 mm test edit
            $null = $doc.Update2($true)
            $newDx = ($cd.SurfaceBodies.Item(1).RangeBox.MaxPoint.X - $cd.SurfaceBodies.Item(1).RangeBox.MinPoint.X) * 10.0
            if ($cd.SurfaceBodies.Count -ne 1 -or [Math]::Abs($newDx - 50.0) -gt 0.1) {
                throw "FAIL: top_plate parametric rebuild failed ($newDx mm)"
            }
        }
        $doc.Close($true)
    }

    # 3. Verify Assembly & Run Interference Analysis
    Write-Host "`n[3/4] Checking Assembly Occurrences & Interference Analysis ($AsmPath)..." -ForegroundColor Yellow
    $asmDoc = $inv.Documents.Open($AsmPath, $false)
    $asmDef = $asmDoc.ComponentDefinition
    $occCount = $asmDef.Occurrences.Count
    Write-Host "  Total Occurrences: $occCount"
    if ($occCount -ne 21) { throw "Expected 21 occurrences, got $occCount" }

    $set1 = $inv.TransientObjects.CreateObjectCollection()
    foreach ($occ in $asmDef.Occurrences) { $set1.Add($occ) }
    $results = $asmDef.AnalyzeInterference($set1)
    Write-Host "  Interference count: $($results.Count)"
    if ($results.Count -gt 0) {
        foreach ($res in $results) {
            Write-Host ("  [INTERFERENCE] {0} <-> {1} | Vol = {2:F3} mm^3" -f $res.OccurrenceOne.Name, $res.OccurrenceTwo.Name, ($res.Volume * 1000.0)) -ForegroundColor Red
        }
        throw "FAIL: Found $($results.Count) geometric interferences!"
    } else {
        Write-Host "  [PASS] ZERO geometric interferences across all 21 assembly occurrences!" -ForegroundColor Green
    }

    # 4. Open Assembly in Foreground + Save side/iso preview images for visual check
    Write-Host "`n[4/4] Opening Assembly in Inventor 2026 Foreground & Capturing Views..." -ForegroundColor Yellow
    $asmDoc.Close($true)
    $inv.Visible = $true
    $inv.SilentOperation = $false
    $fgDoc = $inv.Documents.Open($AsmPath, $true)
    $view = $inv.ActiveView
    $tg = $inv.TransientGeometry

    # Z-up Isometric View (looking from front-right-above, +Z Up)
    $cam = $view.Camera
    $cam.Eye = $tg.CreatePoint(22.0, -22.0, 14.0)
    $cam.Target = $tg.CreatePoint(0.0, 0.0, 1.8)
    $cam.UpVector = $tg.CreateUnitVector(0.0, 0.0, 1.0)
    $cam.Perspective = $false
    $cam.Apply()
    $view.Fit()
    $isoImg = Join-Path $env:TEMP "alan_x150_preview_iso.png"
    $view.SaveAsBitmap($isoImg, 1280, 800)

    # True Side View (X-Z plane, looking from -Y toward +Y so +X Front is right, -X Rear is left, +Z Up is up!)
    $cam.Eye = $tg.CreatePoint(0.0, -35.0, 2.0)
    $cam.Target = $tg.CreatePoint(0.0, 0.0, 2.0)
    $cam.UpVector = $tg.CreateUnitVector(0.0, 0.0, 1.0)
    $cam.Perspective = $false
    $cam.Apply()
    $view.Fit()
    $sideImg = Join-Path $env:TEMP "alan_x150_preview_side.png"
    $view.SaveAsBitmap($sideImg, 1280, 800)

    # Restore upright Z-up Iso View for user
    $cam.Eye = $tg.CreatePoint(22.0, -22.0, 14.0)
    $cam.Target = $tg.CreatePoint(0.0, 0.0, 1.8)
    $cam.UpVector = $tg.CreateUnitVector(0.0, 0.0, 1.0)
    $cam.Perspective = $false
    $cam.Apply()
    $view.Fit()

    Write-Host "  [PASS] Assembly opened in Inventor 2026 foreground and preview snapshots captured!" -ForegroundColor Green
} catch {
    Write-Host "VERIFICATION FAILED: $($_.Exception.Message)" -ForegroundColor Red
    try { $inv.Quit() } catch {}
    exit 1
}
