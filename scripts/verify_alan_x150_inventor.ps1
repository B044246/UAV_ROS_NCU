# ==============================================================================
# Autodesk Inventor 2026 Native CAD Verification & Interference Analyzer
# ==============================================================================
param(
    [switch]$NoGui = $false
)

$ErrorActionPreference = "Stop"

$InventorInteropPath = "D:\Inventor 2026\Bin\Public Assemblies\v30.1\Autodesk.Inventor.Interop.dll"
Add-Type -Path $InventorInteropPath
if (-not ("InvVerifyHelper" -as [type])) {
    Add-Type -ReferencedAssemblies @($InventorInteropPath) -TypeDefinition @"
using System;
using Inventor;

public static class InvVerifyHelper {
    public static int GetTransDof(object occObj) {
        var occ = (ComponentOccurrence)occObj;
        int td = 0, rd = 0;
        Inventor.Point pt = null;
        ObjectsEnumerator tv = null, rv = null;
        occ.GetDegreesOfFreedom(out td, out tv, out rd, out rv, out pt);
        return td;
    }
    public static int GetRotDof(object occObj) {
        var occ = (ComponentOccurrence)occObj;
        int td = 0, rd = 0;
        Inventor.Point pt = null;
        ObjectsEnumerator tv = null, rv = null;
        occ.GetDegreesOfFreedom(out td, out tv, out rd, out rv, out pt);
        return rd;
    }
}
"@
}

$ProjectDir = "D:\uav_ros_ncu\cad_models"
$PartsDir   = Join-Path $ProjectDir "parts"
$AsmPath    = Join-Path $ProjectDir "alan_x150_h7v1_assembly.iam"
$StepPath   = Join-Path $ProjectDir "alan_x150_h7v1_assembly.step"

$kFullyConst = [int][Inventor.ConstraintStatusEnum]::kFullyConstrainedConstraintStatus
$kHealthy    = [int][Inventor.HealthStatusEnum]::kUpToDateHealth

Write-Host "============================================================================" -ForegroundColor Cyan
Write-Host "Verifying Native Inventor .ipt Parts, .iam Assembly & Analytical STEP" -ForegroundColor Cyan
Write-Host "============================================================================" -ForegroundColor Cyan

# 1. Verify STEP file has ZERO POLY_LOOP, ZERO BREP_WITH_VOIDS, and 11 analytical MANIFOLD_SOLID_BREPs
Write-Host "`n[1/5] Checking STEP AP214 analytical geometry ($StepPath)..." -ForegroundColor Yellow
if (-not (Test-Path $StepPath)) { throw "Missing STEP file: $StepPath" }
$stepText = Get-Content -Path $StepPath -Raw
$polyLoopCount = ([regex]::Matches($stepText, "POLY_LOOP")).Count
$brepVoidCount = ([regex]::Matches($stepText, "BREP_WITH_VOIDS")).Count
$planeCount    = ([regex]::Matches($stepText, "=PLANE\(")).Count
$cylCount      = ([regex]::Matches($stepText, "=CYLINDRICAL_SURFACE\(")).Count
$coneCount     = ([regex]::Matches($stepText, "=CONICAL_SURFACE\(")).Count
$circleCount   = ([regex]::Matches($stepText, "=CIRCLE\(")).Count
$solidCount    = ([regex]::Matches($stepText, "=MANIFOLD_SOLID_BREP\(")).Count

Write-Host ("  STEP Size: {0:N0} bytes | Solids: {1} (Voids: {2}) | PLANEs: {3} | CYLINDERs: {4} | CONEs: {5} | CIRCLEs: {6} | POLY_LOOPs: {7}" -f (Get-Item $StepPath).Length, $solidCount, $brepVoidCount, $planeCount, $cylCount, $coneCount, $circleCount, $polyLoopCount)
if ($polyLoopCount -gt 0) {
    throw "FAIL: STEP file still contains $polyLoopCount POLY_LOOP triangle facets!"
}
if ($brepVoidCount -gt 0) {
    throw "FAIL: STEP file contains $brepVoidCount BREP_WITH_VOIDS sealed internal cavities!"
}
if ($solidCount -ne 11) {
    throw "FAIL: Expected 11 MANIFOLD_SOLID_BREP solids (1 per unique .ipt), found $solidCount!"
}
if ($planeCount -eq 0 -or $cylCount -eq 0) {
    throw "FAIL: STEP file missing analytical PLANE or CYLINDRICAL_SURFACE entities!"
}
Write-Host "  [PASS] STEP is 100% analytical manifold B-Rep (11 solids, 0 voids, 0 POLY_LOOPs)!" -ForegroundColor Green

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
    Write-Host "`n[2/5] Inspecting all 11 native .ipt parts, Sketch ConstraintStatus & DRY Patterns..." -ForegroundColor Yellow
    $totalSketches = 0
    $totalDims = 0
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
        $shells = 0
        foreach ($b in $cd.SurfaceBodies) {
            $shells += $b.FaceShells.Count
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

        $partDims = 0
        $unconstrained = @()
        for ($si = 1; $si -le $sketches; $si++) {
            $sk = $cd.Sketches.Item($si)
            $totalSketches++
            $dcCount = $sk.DimensionConstraints.Count
            $partDims += $dcCount
            $totalDims += $dcCount
            if ([int]$sk.ConstraintStatus -ne $kFullyConst) {
                $unconstrained += "$($sk.Name)=$($sk.ConstraintStatus)"
            }
        }

        Write-Host ("  [PASS] {0,-26} | Bodies={1} Shells={2} Sk={3,2} (All 51713) Dims={4,2} Feats={5,2} | Faces={6,3} (P={7},C={8},K={9},O={10}) | BBox=({11:F2}x{12:F2}x{13:F2}mm)" -f `
            $pname, $bodies, $shells, $sketches, $partDims, $feats, $totalFaces, $planeF, $cylF, $coneF, $otherF, $dx, $dy, $dz)

        if ($bodies -ne 1) { throw "FAIL: $pname has $bodies bodies (expected 1)" }
        if ($shells -ne 1) { throw "FAIL: $pname has $shells FaceShells (expected 1; >1 indicates sealed internal voids or detached lumps!)" }
        if ($sketches -lt 1 -or $feats -lt 1) { throw "FAIL: $pname missing parametric sketches/features!" }
        if ($otherF -gt 0) { throw "FAIL: $pname has $otherF non-analytical faces!" }
        if ($lenUnit -ne 11269) { throw "FAIL: $pname unit is not mm ($lenUnit)" }
        if ($unconstrained.Count -gt 0) {
            throw "FAIL: $pname has non-fully-constrained sketches: $($unconstrained -join ', ')"
        }
        if ($partDims -lt 1) { throw "FAIL: $pname has 0 DimensionConstraints!" }

        # Professional DRY Feature & Pattern checks
        if ($pname -eq "baseplate_4mm.ipt") {
            if ($sketches -gt 10) { throw "FAIL: baseplate_4mm has $sketches sketches (expected <= 10 using single-arm + pattern logic)" }
            if ($cd.Features.CircularPatternFeatures.Count -lt 3) { throw "FAIL: baseplate_4mm missing CircularPatternFeatures (found $($cd.Features.CircularPatternFeatures.Count))" }
            if ($cd.Features.RectangularPatternFeatures.Count -lt 3) { throw "FAIL: baseplate_4mm missing RectangularPatternFeatures (found $($cd.Features.RectangularPatternFeatures.Count))" }
            if ($cd.Features.MirrorFeatures.Count -lt 1) { throw "FAIL: baseplate_4mm missing MirrorFeatures!" }
            if ([Math]::Abs($dz - 4.0) -gt 0.05) { throw "baseplate thickness mismatch: $dz" }
        }
        if ($pname -eq "rear_arch_sideplates.ipt") {
            if ([Math]::Abs($rb.MinPoint.Z*10.0 - 0.5) -gt 0.05 -or [Math]::Abs($rb.MaxPoint.Z*10.0 - 39.2) -gt 0.05) {
                throw "rear_arch Z bounds mismatch (expected [0.50, 39.20]): [$($rb.MinPoint.Z*10.0), $($rb.MaxPoint.Z*10.0)]"
            }
        }
        if ($pname -eq "standoff_horizontal.ipt" -and [Math]::Abs($dx - 40.0) -gt 0.05) { throw "standoff length mismatch: $dx" }
        if ($pname -eq "top_plate.ipt") {
            if ([Math]::Abs($dx - 48.0) -gt 0.05 -or [Math]::Abs($dy - 39.0) -gt 0.05) {
                throw "top_plate dimension mismatch: $dx x $dy"
            }
            if ($cd.Features.ChamferFeatures.Count -lt 1 -or $cd.Features.RectangularPatternFeatures.Count -lt 2) {
                throw "FAIL: top_plate missing Chamfer/RectangularPattern features!"
            }
            # Live parametric rebuild check (+2.0mm length -> 50.0mm)
            $dc = $cd.Sketches.Item(1).DimensionConstraints.Item(1)
            $origVal = $dc.Parameter.Value
            $dc.Parameter.Value = $origVal + 0.2
            $null = $doc.Update2($true)
            $newDx = ($cd.SurfaceBodies.Item(1).RangeBox.MaxPoint.X - $cd.SurfaceBodies.Item(1).RangeBox.MinPoint.X) * 10.0
            if ($cd.SurfaceBodies.Count -ne 1 -or [Math]::Abs($newDx - 50.0) -gt 0.1 -or [int]$cd.Sketches.Item(1).ConstraintStatus -ne $kFullyConst) {
                throw "FAIL: top_plate parametric rebuild failed ($newDx mm, Status=$($cd.Sketches.Item(1).ConstraintStatus))"
            }
        }
        if ($pname -eq "h7v1_stack.ipt") {
            if ([Math]::Abs($dx - 36.0) -gt 0.05 -or [Math]::Abs($dy - 37.0) -gt 0.05) {
                throw "h7v1_stack dimension mismatch: $dx x $dy"
            }
            if ($cd.Features.RectangularPatternFeatures.Count -lt 2 -or $cd.Features.MirrorFeatures.Count -lt 1) {
                throw "FAIL: h7v1_stack missing RectangularPattern/Mirror features!"
            }
        }
        if ($pname -eq "motor_1404.ipt") {
            if ($cd.Features.RevolveFeatures.Count -lt 1 -or $cd.Features.CircularPatternFeatures.Count -lt 1) {
                throw "FAIL: motor_1404 missing Revolve/CircularPattern features!"
            }
        }
        if ($pname -eq "side_brace_bars.ipt" -and $cylF -lt 8) {
            throw "FAIL: side_brace_bars missing cylindrical faces (Cyl=$cylF, expected >= 8 for M3+M2 bores & arcs!)"
        }
        if (($pname -eq "propeller_3inch_ccw.ipt" -or $pname -eq "propeller_3inch_cw.ipt") -and [Math]::Abs($rb.MaxPoint.X * 10.0 - 38.0) -gt 0.2) {
            throw "propeller radius mismatch (expected 38.0mm): $($rb.MaxPoint.X * 10.0)"
        }
        $doc.Close($true)
    }
    Write-Host ("  [PASS] All {0} sketches across 11 parts are 100% Fully Constrained (51713) with {1} precision dimensions!" -f $totalSketches, $totalDims) -ForegroundColor Green

    # 3. Verify Assembly Constraints, Patterns & Run Interference Analysis
    Write-Host "`n[3/5] Checking Assembly Constraints, Occurrence Patterns & Interference ($AsmPath)..." -ForegroundColor Yellow
    $asmDoc = $inv.Documents.Open($AsmPath, $false)
    $asmDef = $asmDoc.ComponentDefinition
    $occCount = $asmDef.Occurrences.Count
    $constCount = $asmDef.Constraints.Count
    $patCount = $asmDef.OccurrencePatterns.Count
    $groundedOccs = @($asmDef.Occurrences | Where-Object { $_.Grounded })

    Write-Host "  Occurrences: $occCount | Grounded: $($groundedOccs.Count) ($($groundedOccs[0].Name)) | Constraints: $constCount | Patterns: $patCount"
    if ($occCount -ne 21) { throw "Expected 21 occurrences, got $occCount" }
    if ($groundedOccs.Count -ne 1 -or $groundedOccs[0].Name -ne "baseplate_4mm:1") {
        throw "FAIL: Only baseplate_4mm:1 should be Grounded (found $($groundedOccs.Count))"
    }
    if ($constCount -lt 35) { throw "FAIL: Expected >= 35 assembly constraints, got $constCount" }
    if ($patCount -ne 3) { throw "FAIL: Expected 3 OccurrencePatterns (motors 4x, CCW props 2x, CW props 2x), got $patCount" }

    foreach ($c in $asmDef.Constraints) {
        if ([int]$c.HealthStatus -ne $kHealthy) {
            throw "FAIL: Assembly constraint '$($c.Name)' is unhealthy (HealthStatus=$($c.HealthStatus))"
        }
    }
    foreach ($occ in $asmDef.Occurrences) {
        $td = [InvVerifyHelper]::GetTransDof($occ)
        $rd = [InvVerifyHelper]::GetRotDof($occ)
        $isCwSeed = ($occ.Name -eq "propeller_3inch_cw:1")
        if ($td -ne 0 -or ((-not $isCwSeed) -and $rd -ne 0) -or ($isCwSeed -and $rd -gt 1)) {
            throw "FAIL: Occurrence '$($occ.Name)' has unexpected DOF (Trans=$td, Rot=$rd)"
        }
    }
    Write-Host "  [PASS] All $constCount assembly constraints healthy (kUpToDateHealth), TransDOF=0 on all 21, RotDOF=0 on 20/21, 3 patterns active!" -ForegroundColor Green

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

    # 4. End-to-End Assembly-Level Parametric Propagation Tests (Non-destructive)
    Write-Host "`n[4/5] Testing End-to-End Assembly Parametric Propagation (Wheelbase 150->170mm & TopPlate 48->52mm)..." -ForegroundColor Yellow
    $bpOcc = $asmDef.Occurrences | Where-Object { $_.Name -eq "baseplate_4mm:1" } | Select-Object -First 1
    $bpDoc = $bpOcc.Definition.Document
    $skArm = $bpOcc.Definition.Sketches.Item(2) # Sk_SingleArm
    $armLenDim = $skArm.DimensionConstraints.Item(2) # 75.0mm half-wheelbase
    $origR = $armLenDim.Parameter.Value
    $armLenDim.Parameter.Value = $origR + 1.0 # +10.0 mm R -> 170mm wheelbase (R=85mm)
    $null = $bpDoc.Update2($true)
    $null = $asmDoc.Update2($true)
    $bpShells = $bpOcc.Definition.SurfaceBodies.Item(1).FaceShells.Count
    $bpSpan = ($bpOcc.Definition.SurfaceBodies.Item(1).RangeBox.MaxPoint.X - $bpOcc.Definition.SurfaceBodies.Item(1).RangeBox.MinPoint.X) * 10.0
    $badConsts = @($asmDef.Constraints | Where-Object { [int]$_.HealthStatus -ne $kHealthy })
    $motAll = @($asmDef.Occurrences | Where-Object { $_.Name -like "motor_1404:*" })
    $propAll = @($asmDef.Occurrences | Where-Object { $_.Name -like "propeller_3inch_*" })
    $expectedXY = 85.0 / [Math]::Sqrt(2.0) # 60.104 mm
    foreach ($m in ($motAll + $propAll)) {
        $tr = $m.Transformation.Translation
        if ([Math]::Abs([Math]::Abs($tr.X*10.0) - $expectedXY) -gt 0.1 -or [Math]::Abs([Math]::Abs($tr.Y*10.0) - $expectedXY) -gt 0.1) {
            throw "FAIL: Parametric propagation failed for $($m.Name) at ($($tr.X*10.0), $($tr.Y*10.0)) (expected |X|=|Y|=$expectedXY)"
        }
    }
    $interf2 = $asmDef.AnalyzeInterference($set1)
    Write-Host ("  [PASS] Wheelbase 150->170mm (R=85mm) in .iam -> BaseShells={0} Span={1:F2}mm | 4x Motors & 4x Props tracked to +-{2:F2}mm | Unhealthy={3} Interf={4}" -f `
        $bpShells, $bpSpan, $expectedXY, $badConsts.Count, $interf2.Count) -ForegroundColor Green
    if ($bpOcc.Definition.SurfaceBodies.Count -ne 1 -or $bpShells -ne 1 -or $badConsts.Count -ne 0 -or $interf2.Count -ne 0) {
        throw "FAIL: Assembly wheelbase propagation failed!"
    }
    $armLenDim.Parameter.Value = $origR
    $null = $bpDoc.Update2($true)
    $null = $asmDoc.Update2($true)

    # Top Plate symmetric centering propagation test (48 -> 52 mm)
    $topOcc = $asmDef.Occurrences | Where-Object { $_.Name -eq "top_plate:1" } | Select-Object -First 1
    $topDoc = $topOcc.Definition.Document
    $topLenDim = $topOcc.Definition.Sketches.Item(1).DimensionConstraints.Item(1)
    $origTopLen = $topLenDim.Parameter.Value
    $topLenDim.Parameter.Value = $origTopLen + 0.4 # 48 -> 52 mm
    $null = $topDoc.Update2($true)
    $null = $asmDoc.Update2($true)
    $topRb = $topOcc.RangeBox
    $topCenterX = ($topRb.MinPoint.X + $topRb.MaxPoint.X) * 5.0
    $badTopConsts = @($asmDef.Constraints | Where-Object { [int]$_.HealthStatus -ne $kHealthy })
    Write-Host ("  [PASS] TopPlate 48->52mm in .iam -> CenterX={0:F2}mm (nominal 3.82mm sloped slab center) | Unhealthy={1}" -f $topCenterX, $badTopConsts.Count) -ForegroundColor Green
    if ([Math]::Abs($topCenterX - 3.818) -gt 0.15 -or $badTopConsts.Count -ne 0) {
        throw "FAIL: TopPlate did not remain centered at X~3.82mm (got $topCenterX)!"
    }
    $topLenDim.Parameter.Value = $origTopLen
    $null = $topDoc.Update2($true)
    $null = $asmDoc.Update2($true)

    # 5. Capture ISO, Side & Top preview snapshots (and optionally display in GUI)
    Write-Host "`n[5/5] Capturing Isometric, Side & Top Preview Snapshots..." -ForegroundColor Yellow
    $asmDoc.Close($true)
    if ($NoGui) {
        $fgDoc = $inv.Documents.Open($AsmPath, $true)
    } else {
        $inv.Visible = $true
        $inv.SilentOperation = $false
        $fgDoc = $inv.Documents.Open($AsmPath, $true)
    }
    $view = $inv.ActiveView
    $tg = $inv.TransientGeometry
    $cam = $view.Camera

    # ISO
    $cam.Eye = $tg.CreatePoint(22.0, -22.0, 14.0)
    $cam.Target = $tg.CreatePoint(0.0, 0.0, 1.8)
    $cam.UpVector = $tg.CreateUnitVector(0.0, 0.0, 1.0)
    $cam.Perspective = $false
    $cam.Apply(); $view.Fit()
    $isoImg = Join-Path $env:TEMP "alan_x150_preview_iso.png"
    $view.SaveAsBitmap($isoImg, 1280, 800)

    # Side (X-Z plane)
    $cam.Eye = $tg.CreatePoint(0.0, -35.0, 2.0)
    $cam.Target = $tg.CreatePoint(0.0, 0.0, 2.0)
    $cam.UpVector = $tg.CreateUnitVector(0.0, 0.0, 1.0)
    $cam.Perspective = $false
    $cam.Apply(); $view.Fit()
    $sideImg = Join-Path $env:TEMP "alan_x150_preview_side.png"
    $view.SaveAsBitmap($sideImg, 1280, 800)

    # Top (X-Y plane)
    $cam.Eye = $tg.CreatePoint(0.0, 0.0, 40.0)
    $cam.Target = $tg.CreatePoint(0.0, 0.0, 0.0)
    $cam.UpVector = $tg.CreateUnitVector(0.0, 1.0, 0.0)
    $cam.Perspective = $false
    $cam.Apply(); $view.Fit()
    $topImg = Join-Path $env:TEMP "alan_x150_preview_top.png"
    $view.SaveAsBitmap($topImg, 1280, 800)

    # Restore upright Z-up Iso View
    $cam.Eye = $tg.CreatePoint(22.0, -22.0, 14.0)
    $cam.Target = $tg.CreatePoint(0.0, 0.0, 1.8)
    $cam.UpVector = $tg.CreateUnitVector(0.0, 0.0, 1.0)
    $cam.Perspective = $false
    $cam.Apply(); $view.Fit()

    if ($NoGui) {
        $fgDoc.Close($true)
        $inv.Quit()
    }
    Write-Host "  [PASS] All verification tests passed and snapshots saved!" -ForegroundColor Green
} catch {
    Write-Host "VERIFICATION FAILED: $($_.Exception.Message)" -ForegroundColor Red
    try { $inv.Quit() } catch {}
    exit 1
}
