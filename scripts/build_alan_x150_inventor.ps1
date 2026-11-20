# ==============================================================================
# Autodesk Inventor 2026 Native Parametric CAD Builder (Professional Workflow)
# Target: SDMODEL ALAN X150 V5 (Widened for SDMODEL H7V1 Flight Controller)
# ==============================================================================
# Modeling Philosophy (Professional Mechanical CAD Best Practices):
#   1. 100% Fully Constrained Sketches (kFullyConstrainedConstraintStatus = 51713)
#      anchored to Origin WorkPoints & Construction WorkAxes.
#   2. Single-Instance + Pattern/Mirror Logic (DRY CAD):
#      - baseplate_4mm: Draw 1 arm + 1 motor pad + 1 petal lobe + 1 motor hole
#        set -> CircularPattern x4; 1 FC hole -> RectangularPattern 2x2;
#        1 cooling slot -> RectangularPattern 3x1; 1 side slots -> Mirror XZ.
#      - top_plate: Origin-centered rectangle + 3D ChamferFeature + 1 strap
#        slot (RectangularPattern 3x1) + 1 M3 hole (RectangularPattern 2x2).
#      - h7v1_stack: 1 column + bore (RectangularPattern 2x2) + centered PCBs
#        + 1 JST-SH socket (Mirror YZ).
#      - motor_1404: Revolved body + 1 M2 base hole (CircularPattern x4).
#      - propeller_3inch: Hub + 1 tilted blade (CircularPattern x3) + bore.
#   3. Real Mechanical Assembly Constraints & Occurrence Patterns (.iam):
#      - ONLY baseplate_4mm is Grounded; every other part is mated via B-Rep
#        FaceProxy / Cylinder Axis / Assembly Plane Constraints (0 DOF).
#      - 1x motor_1404 mated to Arm 1 -> CircularOccurrencePattern x4 (90 deg).
#      - 1x CCW prop mated to Motor 1 -> CircularOccurrencePattern x2 (180 deg).
#      - 1x CW prop mated to Motor 2 -> CircularOccurrencePattern x2 (180 deg).
#   4. Clean, non-overlapping dimension annotations staggered outside profiles.
# ==============================================================================

$ErrorActionPreference = "Stop"

$InventorInteropPath = "D:\Inventor 2026\Bin\Public Assemblies\v30.1\Autodesk.Inventor.Interop.dll"
Add-Type -Path $InventorInteropPath
if (-not ("InvAsmHelper" -as [type])) {
    Add-Type -ReferencedAssemblies @($InventorInteropPath) -TypeDefinition @"
using System;
using Inventor;

public static class InvAsmHelper {
    public static object MakeProxy(object occObj, object entityObj) {
        var occ = (ComponentOccurrence)occObj;
        object proxy = null;
        occ.CreateGeometryProxy(entityObj, out proxy);
        return proxy;
    }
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

Write-Host "============================================================================" -ForegroundColor Cyan
Write-Host "SDMODEL ALAN X150 V5 + H7V1 Professional Parametric Inventor CAD Builder" -ForegroundColor Cyan
Write-Host "============================================================================" -ForegroundColor Cyan

$ProjectDir = "D:\uav_ros_ncu\cad_models"
$PartsDir   = Join-Path $ProjectDir "parts"
$AsmPath    = Join-Path $ProjectDir "alan_x150_h7v1_assembly.iam"
$StepPath   = Join-Path $ProjectDir "alan_x150_h7v1_assembly.step"
$StlPath    = Join-Path $ProjectDir "alan_x150_h7v1_assembly.stl"
$ObjPath    = Join-Path $ProjectDir "alan_x150_h7v1_assembly.obj"
$GlbPath    = Join-Path $ProjectDir "alan_x150_h7v1_assembly.glb"

if (-not (Test-Path $PartsDir)) {
    New-Item -ItemType Directory -Path $PartsDir -Force | Out-Null
}

# Remove stale obsolete files if present
$staleFiles = @(
    (Join-Path $ProjectDir "alan_x150_h7v1_assembly.ipt"),
    (Join-Path $PartsDir "camera_cage_sideplates.ipt"),
    (Join-Path $PartsDir "standoffs.ipt")
)
foreach ($sf in $staleFiles) {
    if (Test-Path $sf) {
        Remove-Item -Path $sf -Force
        Write-Host "[CLEAN] Removed stale file: $sf" -ForegroundColor DarkYellow
    }
}

# Enum shortcuts
$kPartDoc         = [int][Inventor.DocumentTypeEnum]::kPartDocumentObject
$kAsmDoc          = [int][Inventor.DocumentTypeEnum]::kAssemblyDocumentObject
$kMM              = [int][Inventor.UnitsTypeEnum]::kMillimeterLengthUnits
$kJoinOp          = [int][Inventor.PartFeatureOperationEnum]::kJoinOperation
$kCutOp           = [int][Inventor.PartFeatureOperationEnum]::kCutOperation
$kPosDir          = [int][Inventor.PartFeatureExtentDirectionEnum]::kPositiveExtentDirection
$kNegDir          = [int][Inventor.PartFeatureExtentDirectionEnum]::kNegativeExtentDirection
$kSymDir          = [int][Inventor.PartFeatureExtentDirectionEnum]::kSymmetricExtentDirection
$kAssetAppear     = [int][Inventor.AssetTypeEnum]::kAssetTypeAppearance
$kHorizDim        = [int][Inventor.DimensionOrientationEnum]::kHorizontalDim
$kVertDim         = [int][Inventor.DimensionOrientationEnum]::kVerticalDim
$kAlignDim        = [int][Inventor.DimensionOrientationEnum]::kAlignedDim
$kFullyConst      = [int][Inventor.ConstraintStatusEnum]::kFullyConstrainedConstraintStatus
$kIdenticalComp   = [int][Inventor.PatternComputeTypeEnum]::kIdenticalCompute
$kAdjustComp      = [int][Inventor.PatternComputeTypeEnum]::kAdjustToModelCompute
$kDefaultSpacing  = [int][Inventor.PatternSpacingTypeEnum]::kDefault
$kInferredLine    = [int][Inventor.InferredTypeEnum]::kInferredLine
$kAngSolDirected  = [int][Inventor.AngleConstraintSolutionTypeEnum]::kDirectedSolution

# Inventor internal database unit is cm (1 mm = 0.1 cm)
function mm([double]$v) { return $v * 0.1 }
function deg2rad([double]$d) { return $d * [Math]::PI / 180.0 }

# ------------------------------------------------------------------------------
# Launch dedicated headless Inventor instance
# ------------------------------------------------------------------------------
Write-Host "[INIT] Starting Autodesk Inventor 2026 COM Automation..." -ForegroundColor Yellow
$inv = New-Object -ComObject Inventor.Application
$inv.Visible = $false
$inv.SilentOperation = $true
$tg  = $inv.TransientGeometry
$to  = $inv.TransientObjects

try {

function New-MmPart([string]$name, [int]$r, [int]$g, [int]$b, [double]$opacity = 1.0) {
    $doc = $inv.Documents.Add($kPartDoc, "", $true)
    $doc.UnitsOfMeasure.LengthUnits = $kMM
    try {
        $asset = $doc.Assets.Add($kAssetAppear, "Generic", "appearances", $name)
        $colorProp = $asset.Item("generic_diffuse")
        $colorProp.Value = $to.CreateColor($r, $g, $b)
        if ($opacity -lt 0.99) {
            $transProp = $asset.Item("generic_transparency")
            $transProp.Value = 1.0 - $opacity
        }
        $doc.ActiveAppearance = $asset
    } catch {}
    return $doc
}

function Save-AndClose($doc, [string]$path) {
    if (Test-Path $path) { Remove-Item -Path $path -Force }
    $null = $doc.Update2($true)
    $doc.SaveAs($path, $false)
    $doc.Close($true)
    Write-Host "  [SAVED] $path" -ForegroundColor Green
}

function Add-Extrude($compDef, $profile, [double]$distMm, [int]$op, [int]$dir) {
    $def = $compDef.Features.ExtrudeFeatures.CreateExtrudeDefinition($profile, $op)
    $def.SetDistanceExtent((mm $distMm), $dir)
    return $compDef.Features.ExtrudeFeatures.Add($def)
}

function Add-ExtrudeThroughAll($compDef, $profile, [int]$op, [int]$dir) {
    $def = $compDef.Features.ExtrudeFeatures.CreateExtrudeDefinition($profile, $op)
    $def.SetThroughAllExtent($dir)
    return $compDef.Features.ExtrudeFeatures.Add($def)
}

function Pt2D($sketch, [double]$mx, [double]$my, [double]$mz = 0.0) {
    return $sketch.ModelToSketchSpace($tg.CreatePoint((mm $mx), (mm $my), (mm $mz)))
}

# Start a sketch with projected Origin WorkPoint and construction WorkAxes
function Start-AnchoredSketch($cd, $plane, [string]$planeTag = "XY") {
    $sk = $cd.Sketches.Add($plane)
    $orig = $sk.AddByProjectingEntity($cd.WorkPoints.Item(1))
    switch ($planeTag) {
        "XY" {
            $axH = $sk.AddByProjectingEntity($cd.WorkAxes.Item(1))
            $axV = $sk.AddByProjectingEntity($cd.WorkAxes.Item(2))
        }
        "XZ" {
            $axH = $sk.AddByProjectingEntity($cd.WorkAxes.Item(1))
            $axV = $sk.AddByProjectingEntity($cd.WorkAxes.Item(3))
        }
        "YZ" {
            $axH = $sk.AddByProjectingEntity($cd.WorkAxes.Item(2))
            $axV = $sk.AddByProjectingEntity($cd.WorkAxes.Item(3))
        }
        default {
            $axH = $sk.AddByProjectingEntity($cd.WorkAxes.Item(1))
            $axV = $null
        }
    }
    if ($axH) { $axH.Construction = $true }
    if ($axV) { $axV.Construction = $true }
    return @{ Sk = $sk; Origin = $orig; AxH = $axH; AxV = $axV }
}

function Assert-FullyConstrained($sketch, [string]$label) {
    $sketch.Solve()
    $st = [int]$sketch.ConstraintStatus
    if ($st -ne $kFullyConst) {
        throw "Sketch [$label] is NOT fully constrained! ConstraintStatus=$st (expected 51713=FullyConstrained). Geo=$($sketch.GeometricConstraints.Count), Dim=$($sketch.DimensionConstraints.Count)"
    }
    Write-Host ("    [OK] {0,-34} | Status=FullyConstrained (51713) | Geo={1,2} Dim={2,2}" -f $label, $sketch.GeometricConstraints.Count, $sketch.DimensionConstraints.Count) -ForegroundColor DarkGray
}

function Add-RectPattern2D($cd, $featList, $xAxis, [bool]$xNat, [int]$xCount, [double]$xSpaceMm, $yAxis = $null, [bool]$yNat = $true, [int]$yCount = 1, [double]$ySpaceMm = 0.0, [int]$compute = $kIdenticalComp) {
    $col = $to.CreateObjectCollection()
    foreach ($f in $featList) { $col.Add($f) }
    $def = $cd.Features.RectangularPatternFeatures.CreateDefinition($col, $xAxis, $xNat, $xCount, (mm $xSpaceMm), $kDefaultSpacing)
    if ($null -ne $yAxis -and $yCount -gt 1) {
        $def.YDirectionEntity = $yAxis
        $def.NaturalYDirection = $yNat
        $def.YCount = $yCount
        $def.YSpacing = (mm $ySpaceMm)
    }
    $def.ComputeType = $compute
    return $cd.Features.RectangularPatternFeatures.AddByDefinition($def)
}

function Add-CircPattern($cd, $featList, $axis, [int]$count, [string]$angleStr = "360 deg", [bool]$fitWithin = $true, [int]$compute = $kIdenticalComp) {
    $col = $to.CreateObjectCollection()
    foreach ($f in $featList) { $col.Add($f) }
    $def = $cd.Features.CircularPatternFeatures.CreateDefinition($col, $axis, $true, $count, $angleStr, $fitWithin)
    $def.ComputeType = $compute
    return $cd.Features.CircularPatternFeatures.AddByDefinition($def)
}

function Add-MirrorFeat($cd, $featList, $mirrorPlane, [int]$compute = $kIdenticalComp) {
    $col = $to.CreateObjectCollection()
    foreach ($f in $featList) { $col.Add($f) }
    $def = $cd.Features.MirrorFeatures.CreateDefinition($col, $mirrorPlane, $compute)
    return $cd.Features.MirrorFeatures.AddByDefinition($def)
}

# Dimension & Constraint helpers
function Add-HorizDim($sk, $p1, $p2, [double]$tx, [double]$ty, [double]$tz = 0.0) {
    return $sk.DimensionConstraints.AddTwoPointDistance($p1, $p2, $kHorizDim, (Pt2D $sk $tx $ty $tz))
}
function Add-VertDim($sk, $p1, $p2, [double]$tx, [double]$ty, [double]$tz = 0.0) {
    return $sk.DimensionConstraints.AddTwoPointDistance($p1, $p2, $kVertDim, (Pt2D $sk $tx $ty $tz))
}
function Add-AlignDim($sk, $p1, $p2, [double]$tx, [double]$ty, [double]$tz = 0.0) {
    return $sk.DimensionConstraints.AddTwoPointDistance($p1, $p2, $kAlignDim, (Pt2D $sk $tx $ty $tz))
}
function Add-DiamDim($sk, $c, [double]$tx, [double]$ty, [double]$tz = 0.0) {
    return $sk.DimensionConstraints.AddDiameter($c, (Pt2D $sk $tx $ty $tz))
}
function Add-RadiusDim($sk, $a, [double]$tx, [double]$ty, [double]$tz = 0.0) {
    return $sk.DimensionConstraints.AddRadius($a, (Pt2D $sk $tx $ty $tz))
}

# ==============================================================================
# Shared ALAN X150 V5 + SDMODEL H7V1 Parametric Dimensions (mm)
# ==============================================================================
$Wheelbase      = 150.0
$MotorR         = $Wheelbase / 2.0            # 75.0 mm
$MotorXY        = $MotorR / [Math]::Sqrt(2.0) # 53.033009 mm
$BaseThick      = 4.0
$SideThick      = 1.5
$TopThick       = 2.0
$InnerBayWidth  = 40.0
$HalfBayInner   = $InnerBayWidth / 2.0        # 20.0 mm

# Side-view irregular quadrilateral nodes (+X = Front, -X = Rear, +Z = Up)
$FrontTopX      = 22.0;  $FrontTopZ = 26.0
$RearTopX       = -16.0; $RearTopZ  = 35.0
$RearLowerX     = -25.5; $RearLowerZ = 13.0

$TopSlopeAngle  = [Math]::Atan2(($FrontTopZ - $RearTopZ), ($FrontTopX - $RearTopX)) # -13.325 deg
$TopSpanCC      = [Math]::Sqrt([Math]::Pow($FrontTopX - $RearTopX, 2) + [Math]::Pow($FrontTopZ - $RearTopZ, 2)) # 39.0512 mm

# ==============================================================================
# PART 1: baseplate_4mm.ipt (Single Arm/Motor/Hole + Pattern & Mirror Logic)
# ==============================================================================
Write-Host "`n[1/11] Building baseplate_4mm.ipt (Single-Feature + Pattern/Mirror)..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Plate" 38 40 44
$cd  = $doc.ComponentDefinition
$xy  = $cd.WorkPlanes.Item(3)
$xz  = $cd.WorkPlanes.Item(2)
$yz  = $cd.WorkPlanes.Item(1)
$axX = $cd.WorkAxes.Item(1)
$axY = $cd.WorkAxes.Item(2)
$axZ = $cd.WorkAxes.Item(3)

# --- Feature 1: Central Widened Fuselage (Symmetric across X-axis, Fully Constrained) ---
$ctx1 = Start-AnchoredSketch $cd $xy "XY"
$sk1 = $ctx1.Sk; $o1 = $ctx1.Origin; $x1 = $ctx1.AxH
$uCoords = @(
    @( 33.0, 15.0), # 0 front nose
    @( 31.0, 19.0), # 1 front shoulder
    @( 31.0, 22.8), # 2 front boss front
    @( 22.5, 22.8), # 3 front boss rear
    @( 21.0, 22.0), # 4 front bay corner
    @(-20.0, 22.0), # 5 rear bay corner
    @(-21.5, 22.8), # 6 rear boss front
    @(-29.5, 22.8), # 7 rear boss rear
    @(-29.5, 19.0), # 8 rear shoulder
    @(-32.0, 15.0)  # 9 rear tail
)
$uPts = @(); $lPts = @()
foreach ($p in $uCoords) {
    $uPts += $sk1.SketchPoints.Add((Pt2D $sk1 $p[0]  $p[1]))
    $lPts += $sk1.SketchPoints.Add((Pt2D $sk1 $p[0] (-$p[1])))
}
$uLines = @(); $lLines = @()
for ($i = 0; $i -lt 9; $i++) { $uLines += $sk1.SketchLines.AddByTwoPoints($uPts[$i], $uPts[$i+1]) }
$null = $sk1.SketchLines.AddByTwoPoints($uPts[9], $lPts[9])
for ($i = 9; $i -gt 0; $i--) { $lLines += $sk1.SketchLines.AddByTwoPoints($lPts[$i], $lPts[$i-1]) }
$null = $sk1.SketchLines.AddByTwoPoints($lPts[0], $uPts[0])

for ($i = 0; $i -lt 10; $i++) {
    $null = $sk1.GeometricConstraints.AddSymmetry($uPts[$i], $lPts[$i], $x1)
}
$null = $sk1.GeometricConstraints.AddVertical($uLines[1])
$null = $sk1.GeometricConstraints.AddHorizontal($uLines[2])
$null = $sk1.GeometricConstraints.AddHorizontal($uLines[4])
$null = $sk1.GeometricConstraints.AddHorizontal($uLines[6])
$null = $sk1.GeometricConstraints.AddVertical($uLines[7])
$null = $sk1.GeometricConstraints.AddCollinear($uLines[2], $uLines[6])
$null = $sk1.GeometricConstraints.AddHorizontalAlign($uPts[1], $uPts[8])

# Staggered, non-overlapping mechanical dimensions
$null = Add-HorizDim $sk1 $uPts[3] $uPts[2]  26.75  28.5 # 8.5 front boss length
$null = Add-HorizDim $sk1 $uPts[7] $uPts[6] -25.5   28.5 # 8.0 rear boss length
$null = Add-HorizDim $sk1 $uPts[4] $uPts[3]  17.0   35.5 # 1.5 front step
$null = Add-HorizDim $sk1 $uPts[1] $uPts[0]  36.0   35.5 # 2.0 front bevel
$null = Add-HorizDim $sk1 $uPts[6] $uPts[5] -16.5   35.5 # 1.5 rear step
$null = Add-HorizDim $sk1 $uPts[9] $uPts[0]   0.5   43.0 # 65.0 overall length
$null = Add-HorizDim $sk1 $o1      $uPts[0]  16.5  -28.5 # 33.0 front nose X
$null = Add-HorizDim $sk1 $uPts[5] $uPts[4]   0.5  -36.0 # 41.0 central bay length

$null = Add-VertDim  $sk1 $lPts[0] $uPts[0]  39.0   8.0 # 30.0 front nose width
$null = Add-VertDim  $sk1 $lPts[1] $uPts[1]  47.0  -8.0 # 38.0 shoulder width
$null = Add-VertDim  $sk1 $lPts[2] $uPts[2]  55.0   8.0 # 45.6 boss span
$null = Add-VertDim  $sk1 $lPts[4] $uPts[4] -39.0   8.0 # 44.0 inner bay width
$null = Add-VertDim  $sk1 $lPts[9] $uPts[9] -47.0  -8.0 # 30.0 rear tail width

Assert-FullyConstrained $sk1 "baseplate:Sk_Fuselage"
$extFuse = Add-Extrude $cd ($sk1.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir

# --- Feature 2: ONE Single Tapered Arm (+45 deg FL, Symmetric about 45 deg CL) ---
$ctx2 = Start-AnchoredSketch $cd $xy "XY"
$sk2 = $ctx2.Sk; $o2 = $ctx2.Origin; $x2 = $ctx2.AxH
$ang45 = deg2rad 45.0
$ux = [Math]::Cos($ang45); $uy = [Math]::Sin($ang45)
$nx = -$uy; $ny = $ux

$motPt2 = $sk2.SketchPoints.Add((Pt2D $sk2 $MotorXY $MotorXY))
$armCL = $sk2.SketchLines.AddByTwoPoints($o2, $motPt2)
$armCL.Construction = $true

$r1 = 20.0; $w1 = 8.0
$r2 = 58.0; $w2 = 5.2
$r3 = 69.0; $w3 = 7.2
$aPts = @(
    $sk2.SketchPoints.Add((Pt2D $sk2 ($r1*$ux + $w1*$nx) ($r1*$uy + $w1*$ny))), # 0 root +
    $sk2.SketchPoints.Add((Pt2D $sk2 ($r2*$ux + $w2*$nx) ($r2*$uy + $w2*$ny))), # 1 waist +
    $sk2.SketchPoints.Add((Pt2D $sk2 ($r3*$ux + $w3*$nx) ($r3*$uy + $w3*$ny))), # 2 tip +
    $sk2.SketchPoints.Add((Pt2D $sk2 ($r3*$ux - $w3*$nx) ($r3*$uy - $w3*$ny))), # 3 tip -
    $sk2.SketchPoints.Add((Pt2D $sk2 ($r2*$ux - $w2*$nx) ($r2*$uy - $w2*$ny))), # 4 waist -
    $sk2.SketchPoints.Add((Pt2D $sk2 ($r1*$ux - $w1*$nx) ($r1*$uy - $w1*$ny)))  # 5 root -
)
$aLines = @()
for ($i = 0; $i -lt 6; $i++) {
    $aLines += $sk2.SketchLines.AddByTwoPoints($aPts[$i], $aPts[($i + 1) % 6])
}
# Construction station points on arm centerline + waist cross-line for exact axial dimensions
$waistCL = $sk2.SketchLines.AddByTwoPoints($aPts[1], $aPts[4]); $waistCL.Construction = $true
$st1 = $sk2.SketchPoints.Add((Pt2D $sk2 ($r1*$ux) ($r1*$uy)))
$st2 = $sk2.SketchPoints.Add((Pt2D $sk2 ($r2*$ux) ($r2*$uy)))
$st3 = $sk2.SketchPoints.Add((Pt2D $sk2 ($r3*$ux) ($r3*$uy)))
$null = $sk2.GeometricConstraints.AddMidpoint($st1, $aLines[5])
$null = $sk2.GeometricConstraints.AddMidpoint($st2, $waistCL)
$null = $sk2.GeometricConstraints.AddMidpoint($st3, $aLines[2])
$null = $sk2.GeometricConstraints.AddCoincident($st1, $armCL)
$null = $sk2.GeometricConstraints.AddCoincident($st2, $armCL)
$null = $sk2.GeometricConstraints.AddCoincident($st3, $armCL)
$null = $sk2.GeometricConstraints.AddSymmetry($aPts[0], $aPts[5], $armCL)
$null = $sk2.GeometricConstraints.AddSymmetry($aPts[1], $aPts[4], $armCL)
$null = $sk2.GeometricConstraints.AddSymmetry($aPts[2], $aPts[3], $armCL)

# Centerline angle & half-wheelbase (Dim 1 = 45 deg, Dim 2 = 75 mm R)
$null = $sk2.DimensionConstraints.AddTwoLineAngle($x2, $armCL, (Pt2D $sk2 36.0 14.0)) # 45.0 deg
$null = Add-AlignDim $sk2 $o2 $motPt2 ($MotorXY*0.5 + 22.0*$nx) ($MotorXY*0.5 + 22.0*$ny) # 75.0 mm R
# Station distances: root from origin (20.0), waist & tip referenced to Motor Center (17.0, 6.0) so wheelbase scaling carries arm + pad together!
$null = Add-AlignDim $sk2 $o2     $st1 ($r1*$ux*0.5 + 11.0*$nx) ($r1*$uy*0.5 + 11.0*$ny)          # 20.0 root R
$null = Add-AlignDim $sk2 $st2    $motPt2 (($r2 + $MotorR)*0.5*$ux + 12.0*$nx) (($r2 + $MotorR)*0.5*$uy + 12.0*$ny) # 17.0 waist-to-motor
$null = Add-AlignDim $sk2 $st3    $motPt2 (($r3 + $MotorR)*0.5*$ux + 24.0*$nx) (($r3 + $MotorR)*0.5*$uy + 24.0*$ny) # 6.0 tip-to-motor
$null = Add-AlignDim $sk2 $aPts[0] $aPts[5] ($r1*$ux - 14.0*$nx) ($r1*$uy - 14.0*$ny) # 16.0 root width
$null = Add-AlignDim $sk2 $aPts[1] $aPts[4] ($r2*$ux - 14.0*$nx) ($r2*$uy - 14.0*$ny) # 10.4 waist width
$null = Add-AlignDim $sk2 $aPts[2] $aPts[3] ($r3*$ux - 15.0*$nx) ($r3*$uy - 15.0*$ny) # 14.4 tip width

Assert-FullyConstrained $sk2 "baseplate:Sk_SingleArm"
$extArm = Add-Extrude $cd ($sk2.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir

# --- Feature 3: ONE Motor Guard Pad (Dia 20.0 mm Concentric to Motor Center) ---
$ctx3 = Start-AnchoredSketch $cd $xy "XY"
$sk3 = $ctx3.Sk
$projMot3 = $sk3.AddByProjectingEntity($motPt2)
$padCircle = $sk3.SketchCircles.AddByCenterRadius((Pt2D $sk3 $MotorXY $MotorXY), (mm 10.0))
$null = $sk3.GeometricConstraints.AddCoincident($projMot3, $padCircle.CenterSketchPoint)
$null = Add-DiamDim $sk3 $padCircle ($MotorXY + 12.0) ($MotorXY - 10.0)
Assert-FullyConstrained $sk3 "baseplate:Sk_MotorPad"
$extPad = Add-Extrude $cd ($sk3.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir

# Create WorkAxis at Motor 1 center from Motor Pad cylindrical face
$motPadCylFace = $null
foreach ($f in $extPad.SideFaces) {
    if ([int]$f.SurfaceType -eq 5891) { $motPadCylFace = $f; break }
}
$axMotor1 = $cd.WorkAxes.AddByRevolvedFace($motPadCylFace)
$axMotor1.Visible = $false

# --- Feature 4 & 5: ONE Petal Lobe + CircularPattern x4 around Motor 1 Axis ---
$ctx4 = Start-AnchoredSketch $cd $xy "XY"
$sk4 = $ctx4.Sk
$projMot4 = $sk4.AddByProjectingEntity($motPt2)
$projCL4  = $sk4.AddByProjectingEntity($armCL); $projCL4.Construction = $true
$lobeCircle = $sk4.SketchCircles.AddByCenterRadius((Pt2D $sk4 ($MotorXY + 9.2*$ux) ($MotorXY + 9.2*$uy)), (mm 3.0))
$null = $sk4.GeometricConstraints.AddCoincident($lobeCircle.CenterSketchPoint, $projCL4)
$null = Add-AlignDim $sk4 $projMot4 $lobeCircle.CenterSketchPoint ($MotorXY + 4.6*$ux + 5.0*$nx) ($MotorXY + 4.6*$uy + 5.0*$ny)
$null = Add-DiamDim $sk4 $lobeCircle ($MotorXY + 14.0*$ux) ($MotorXY + 14.0*$uy)
Assert-FullyConstrained $sk4 "baseplate:Sk_SinglePetalLobe"
$extLobe = Add-Extrude $cd ($sk4.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir
$cpLobes = Add-CircPattern $cd @($extLobe) $axMotor1 4 "360 deg" $true $kIdenticalComp

# --- Feature 6: ONE Motor Center Bore (Dia 5.0 mm) ---
$ctx5 = Start-AnchoredSketch $cd $xy "XY"
$sk5 = $ctx5.Sk
$projMot5 = $sk5.AddByProjectingEntity($motPt2)
$cShaft = $sk5.SketchCircles.AddByCenterRadius((Pt2D $sk5 $MotorXY $MotorXY), (mm 2.5))
$null = $sk5.GeometricConstraints.AddCoincident($projMot5, $cShaft.CenterSketchPoint)
$null = Add-DiamDim $sk5 $cShaft ($MotorXY + 7.0) ($MotorXY + 7.0)
Assert-FullyConstrained $sk5 "baseplate:Sk_MotorShaftBore"
$cutShaft = Add-ExtrudeThroughAll $cd ($sk5.Profiles.AddForSolid()) $kCutOp $kPosDir

# --- Feature 7 & 8: ONE Pair of M2 Mounting Holes (9x9 PCD + 12x12 PCD) + CircularPattern x4 ---
$ctx6 = Start-AnchoredSketch $cd $xy "XY"
$sk6 = $ctx6.Sk
$projMot6 = $sk6.AddByProjectingEntity($motPt2)
$projCL6  = $sk6.AddByProjectingEntity($armCL); $projCL6.Construction = $true

$pcd9  = $sk6.SketchCircles.AddByCenterRadius((Pt2D $sk6 $MotorXY $MotorXY), (mm 4.5)); $pcd9.Construction = $true
$pcd12 = $sk6.SketchCircles.AddByCenterRadius((Pt2D $sk6 $MotorXY $MotorXY), (mm 6.0)); $pcd12.Construction = $true
$null = $sk6.GeometricConstraints.AddCoincident($projMot6, $pcd9.CenterSketchPoint)
$null = $sk6.GeometricConstraints.AddCoincident($projMot6, $pcd12.CenterSketchPoint)
$null = Add-DiamDim $sk6 $pcd9  ($MotorXY - 13.5) ($MotorXY + 10.0)
$null = Add-DiamDim $sk6 $pcd12 ($MotorXY + 14.0) ($MotorXY - 10.0)

# 1x 9x9 PCD hole on arm centerline (+45 deg)
$cM2_9 = $sk6.SketchCircles.AddByCenterRadius((Pt2D $sk6 ($MotorXY + 4.5*$ux) ($MotorXY + 4.5*$uy)), (mm 1.1))
$null = $sk6.GeometricConstraints.AddCoincident($cM2_9.CenterSketchPoint, $pcd9)
$null = $sk6.GeometricConstraints.AddCoincident($cM2_9.CenterSketchPoint, $projCL6)
$null = Add-DiamDim $sk6 $cM2_9 ($MotorXY + 15.0) ($MotorXY + 11.0)

# 1x 12x12 PCD hole at +45 deg from arm centerline (90 deg total = along +Y)
$rayPt = $sk6.SketchPoints.Add((Pt2D $sk6 $MotorXY ($MotorXY + 6.0)))
$ray12 = $sk6.SketchLines.AddByTwoPoints($projMot6, $rayPt); $ray12.Construction = $true
$null = $sk6.GeometricConstraints.AddCoincident($rayPt, $pcd12)
$null = $sk6.DimensionConstraints.AddTwoLineAngle($projCL6, $ray12, (Pt2D $sk6 ($MotorXY + 3.0) ($MotorXY + 12.5)))
$cM2_12 = $sk6.SketchCircles.AddByCenterRadius((Pt2D $sk6 $MotorXY ($MotorXY + 6.0)), (mm 1.1))
$null = $sk6.GeometricConstraints.AddCoincident($cM2_12.CenterSketchPoint, $rayPt)
$null = $sk6.GeometricConstraints.AddEqualRadius($cM2_9, $cM2_12)

Assert-FullyConstrained $sk6 "baseplate:Sk_MotorM2Holes"
$cutM2 = Add-ExtrudeThroughAll $cd ($sk6.Profiles.AddForSolid()) $kCutOp $kPosDir
$cpM2  = Add-CircPattern $cd @($cutM2) $axMotor1 4 "360 deg" $true $kIdenticalComp

# --- Feature 9: CircularPattern x4 around Z-Axis -> Builds ALL 4 Arms, Pads, Lobes & Motor Holes! ---
$cp4Arms = Add-CircPattern $cd @($extArm, $extPad, $extLobe, $cpLobes, $cutShaft, $cutM2, $cpM2) $axZ 4 "360 deg" $true $kIdenticalComp

# --- Feature 10 & 11: FC 30.5x30.5 M3 Hole + RectangularPattern (2x2) ---
$ctx7 = Start-AnchoredSketch $cd $xy "XY"
$sk7 = $ctx7.Sk; $o7 = $ctx7.Origin
$fc305 = $sk7.SketchCircles.AddByCenterRadius((Pt2D $sk7 -15.25 -15.25), (mm 1.6))
$null = Add-HorizDim $sk7 $fc305.CenterSketchPoint $o7 -7.6 -19.5
$null = Add-VertDim  $sk7 $fc305.CenterSketchPoint $o7 -19.5 -7.6
$null = Add-DiamDim  $sk7 $fc305 -20.5 -20.5
Assert-FullyConstrained $sk7 "baseplate:Sk_FC305_Hole"
$cutFC305 = Add-ExtrudeThroughAll $cd ($sk7.Profiles.AddForSolid()) $kCutOp $kPosDir
$rpFC305  = Add-RectPattern2D $cd @($cutFC305) $axX $true 2 30.5 $axY $true 2 30.5

# --- Feature 12 & 13: FC 20x20 M2 Hole + RectangularPattern (2x2) ---
$ctx8 = Start-AnchoredSketch $cd $xy "XY"
$sk8 = $ctx8.Sk; $o8 = $ctx8.Origin
$fc20 = $sk8.SketchCircles.AddByCenterRadius((Pt2D $sk8 -10.0 -10.0), (mm 1.1))
$null = Add-HorizDim $sk8 $fc20.CenterSketchPoint $o8 -5.0 -13.5
$null = Add-VertDim  $sk8 $fc20.CenterSketchPoint $o8 -13.5 -5.0
$null = Add-DiamDim  $sk8 $fc20 -14.0 -14.0
Assert-FullyConstrained $sk8 "baseplate:Sk_FC20_Hole"
$cutFC20 = Add-ExtrudeThroughAll $cd ($sk8.Profiles.AddForSolid()) $kCutOp $kPosDir
$rpFC20  = Add-RectPattern2D $cd @($cutFC20) $axX $true 2 20.0 $axY $true 2 20.0

# --- Feature 14 & 15: Central Cooling Slot + RectangularPattern (3x1) ---
$ctx9 = Start-AnchoredSketch $cd $xy "XY"
$sk9 = $ctx9.Sk; $o9 = $ctx9.Origin
$coolSlot = $sk9.AddStraightSlotByCenterToCenter((Pt2D $sk9 -5.0 -5.2), (Pt2D $sk9 -5.0 5.2), (mm 2.6))
$null = $sk9.GeometricConstraints.AddVertical($coolSlot.Item(5))
$null = $sk9.GeometricConstraints.AddHorizontalAlign($o9, $coolSlot.Item(6))
$null = Add-HorizDim $sk9 $coolSlot.Item(6) $o9 -2.5 9.5
$null = Add-VertDim  $sk9 $coolSlot.Item(5).StartSketchPoint $coolSlot.Item(5).EndSketchPoint -10.5 0.0
$null = Add-RadiusDim $sk9 $coolSlot.Item(2) -10.0 8.5
Assert-FullyConstrained $sk9 "baseplate:Sk_CoolingSlot"
$cutCool = Add-ExtrudeThroughAll $cd ($sk9.Profiles.AddForSolid()) $kCutOp $kPosDir
$rpCool  = Add-RectPattern2D $cd @($cutCool) $axX $true 3 5.0

# --- Feature 16 & 17: +Y Battery Strap & Sideplate Tab Slots + Mirror across XZ ---
$ctx10 = Start-AnchoredSketch $cd $xy "XY"
$sk10 = $ctx10.Sk; $o10 = $ctx10.Origin

# Battery strap slot (Y=+17.5, C-to-C=17.4, W=2.6 -> overall 20.0x2.6)
$batSlot = $sk10.AddStraightSlotByCenterToCenter((Pt2D $sk10 -8.7 17.5), (Pt2D $sk10 8.7 17.5), (mm 2.6))
$null = $sk10.GeometricConstraints.AddHorizontal($batSlot.Item(5))
$null = $sk10.GeometricConstraints.AddVerticalAlign($o10, $batSlot.Item(6))
$null = Add-VertDim  $sk10 $o10 $batSlot.Item(6) -13.5 8.75
$null = Add-HorizDim $sk10 $batSlot.Item(5).StartSketchPoint $batSlot.Item(5).EndSketchPoint 0.0 13.0
$null = Add-RadiusDim $sk10 $batSlot.Item(2) 13.5 15.0

# Front sideplate tab slot (X=+26.5, Y=+20.75, C-to-C=6.3, W=1.7 -> overall 8.0x1.7)
$tabF = $sk10.AddStraightSlotByCenterToCenter((Pt2D $sk10 23.35 20.75), (Pt2D $sk10 29.65 20.75), (mm 1.7))
$null = $sk10.GeometricConstraints.AddHorizontal($tabF.Item(5))
$null = Add-HorizDim $sk10 $o10 $tabF.Item(6) 13.25 27.5
$null = Add-VertDim  $sk10 $o10 $tabF.Item(6) 36.0 10.4
$null = Add-HorizDim $sk10 $tabF.Item(5).StartSketchPoint $tabF.Item(5).EndSketchPoint 26.5 16.5
$null = Add-RadiusDim $sk10 $tabF.Item(2) 34.0 24.5

# Rear sideplate tab slot (X=-24.5, Y=+20.75, C-to-C=6.3, W=1.7 -> overall 8.0x1.7)
$tabR = $sk10.AddStraightSlotByCenterToCenter((Pt2D $sk10 -27.65 20.75), (Pt2D $sk10 -21.35 20.75), (mm 1.7))
$null = $sk10.GeometricConstraints.AddHorizontal($tabR.Item(5))
$null = $sk10.GeometricConstraints.AddHorizontalAlign($tabF.Item(6), $tabR.Item(6))
$null = $sk10.GeometricConstraints.AddEqualRadius($tabF.Item(2), $tabR.Item(2))
$null = Add-HorizDim $sk10 $tabR.Item(6) $o10 -12.25 27.5
$null = Add-HorizDim $sk10 $tabR.Item(5).StartSketchPoint $tabR.Item(5).EndSketchPoint -24.5 16.5

Assert-FullyConstrained $sk10 "baseplate:Sk_SideSlots"
$cutSideSlots = Add-ExtrudeThroughAll $cd ($sk10.Profiles.AddForSolid()) $kCutOp $kPosDir
$mirSlots = Add-MirrorFeat $cd @($cutSideSlots) $xz

$BaseplatePath = Join-Path $PartsDir "baseplate_4mm.ipt"
Save-AndClose $doc $BaseplatePath

# ==============================================================================
# PART 2: front_stanchions.ipt (1.5mm Front Low Support Stanchion)
# ==============================================================================
Write-Host "`n[2/11] Building front_stanchions.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Front" 42 44 48
$cd  = $doc.ComponentDefinition
$xz  = $cd.WorkPlanes.Item(2)

$ctxF1 = Start-AnchoredSketch $cd $xz "XZ"
$skF1 = $ctxF1.Sk; $oF1 = $ctxF1.Origin
$fp = @(
    $skF1.SketchPoints.Add((Pt2D $skF1 23.5 0  0.5)),  # 0 tab BL
    $skF1.SketchPoints.Add((Pt2D $skF1 29.5 0  0.5)),  # 1 tab BR
    $skF1.SketchPoints.Add((Pt2D $skF1 29.5 0  4.0)),  # 2 tab TR
    $skF1.SketchPoints.Add((Pt2D $skF1 31.0 0  4.0)),  # 3 shoulder R
    $skF1.SketchPoints.Add((Pt2D $skF1 29.2 0 14.0)),  # 4 waist R
    $skF1.SketchPoints.Add((Pt2D $skF1 26.2 0 26.0)),  # 5 ear R
    $skF1.SketchPoints.Add((Pt2D $skF1 17.8 0 26.0)),  # 6 ear L
    $skF1.SketchPoints.Add((Pt2D $skF1 20.2 0 14.5)),  # 7 waist L
    $skF1.SketchPoints.Add((Pt2D $skF1 21.8 0  4.0)),  # 8 shoulder L
    $skF1.SketchPoints.Add((Pt2D $skF1 23.5 0  4.0))   # 9 tab TL
)
$fl0 = $skF1.SketchLines.AddByTwoPoints($fp[0], $fp[1])
$fl1 = $skF1.SketchLines.AddByTwoPoints($fp[1], $fp[2])
$fl2 = $skF1.SketchLines.AddByTwoPoints($fp[2], $fp[3])
$fl3 = $skF1.SketchLines.AddByTwoPoints($fp[3], $fp[4])
$fl4 = $skF1.SketchLines.AddByTwoPoints($fp[4], $fp[5])
$faEar = $skF1.SketchArcs.AddByThreePoints($fp[5], (Pt2D $skF1 22.0 0 30.2), $fp[6])
$fl5 = $skF1.SketchLines.AddByTwoPoints($fp[6], $fp[7])
$fl6 = $skF1.SketchLines.AddByTwoPoints($fp[7], $fp[8])
$fl7 = $skF1.SketchLines.AddByTwoPoints($fp[8], $fp[9])
$fl8 = $skF1.SketchLines.AddByTwoPoints($fp[9], $fp[0])

$null = $skF1.GeometricConstraints.AddHorizontal($fl0)
$null = $skF1.GeometricConstraints.AddVertical($fl1)
$null = $skF1.GeometricConstraints.AddHorizontal($fl2)
$null = $skF1.GeometricConstraints.AddCollinear($fl2, $fl7)
$null = $skF1.GeometricConstraints.AddVertical($fl8)
$null = $skF1.GeometricConstraints.AddHorizontalAlign($fp[5], $faEar.CenterSketchPoint)
$null = $skF1.GeometricConstraints.AddHorizontalAlign($fp[6], $faEar.CenterSketchPoint)

# Clean staggered dimensions from Origin (all outside profile, >= 6.5mm separation)
$null = Add-HorizDim $skF1 $oF1 $fp[0]   11.75 0 -4.5 # 23.5 tab start X
$null = Add-HorizDim $skF1 $fp[0] $fp[1] 26.5  0 -4.5 # 6.0 tab width
$null = Add-HorizDim $skF1 $oF1 $fp[4]   14.6  0 -10.5 # 29.2 waist R X
$null = Add-VertDim  $skF1 $oF1 $fp[0]   35.0  0  0.25 # 0.5 tab base Z
$null = Add-VertDim  $skF1 $fp[1] $fp[2] 41.0  0  2.25 # 3.5 tab height
$null = Add-VertDim  $skF1 $oF1 $fp[4]   47.5  0  7.0  # 14.0 waist R Z
$null = Add-HorizDim $skF1 $fp[2] $fp[3] 35.0  0  8.0  # 1.5 shoulder R
$null = Add-HorizDim $skF1 $fp[8] $fp[9] 15.5  0  8.0  # 1.7 shoulder L
$null = Add-VertDim  $skF1 $oF1 $fp[7]   10.5  0  8.0  # 14.5 waist L Z
$null = Add-VertDim  $skF1 $oF1 $faEar.CenterSketchPoint  4.0 0 13.0 # 26.0 ear center Z
$null = Add-HorizDim $skF1 $oF1 $fp[7]   10.1  0 19.0 # 20.2 waist L X
$null = Add-HorizDim $skF1 $oF1 $faEar.CenterSketchPoint 11.0 0 32.0 # 22.0 ear center X
$null = Add-RadiusDim $skF1 $faEar 26.0 0 35.5                       # R 4.2 top ear

Assert-FullyConstrained $skF1 "front_stanchions:Sk_Profile"
$null = Add-Extrude $cd ($skF1.Profiles.AddForSolid()) $SideThick $kJoinOp $kPosDir

# Cutout sketch: Concentric M3 hole + native straight slot
$ctxF2 = Start-AnchoredSketch $cd $xz "XZ"
$skF2 = $ctxF2.Sk; $oF2 = $ctxF2.Origin
$projFrontEar = $skF2.AddByProjectingEntity($faEar); $projFrontEar.Construction = $true
$frontM3 = $skF2.SketchCircles.AddByCenterRadius((Pt2D $skF2 22.0 0 26.0), (mm 1.6))
$null = $skF2.GeometricConstraints.AddConcentric($frontM3, $projFrontEar)
$null = Add-DiamDim $skF2 $frontM3 28.0 0 31.5

$fSlot = $skF2.AddStraightSlotByCenterToCenter((Pt2D $skF2 25.0 0 9.0), (Pt2D $skF2 23.4 0 19.5), (mm 2.4))
$fSlotCL = $fSlot.Item(5)
$null = Add-HorizDim $skF2 $oF2 $fSlotCL.StartSketchPoint 12.5 0  9.0
$null = Add-VertDim  $skF2 $oF2 $fSlotCL.StartSketchPoint 34.5 0  4.5
$null = Add-HorizDim $skF2 $oF2 $fSlotCL.EndSketchPoint   11.7 0 23.0
$null = Add-VertDim  $skF2 $oF2 $fSlotCL.EndSketchPoint   41.5 0 14.0
$null = Add-RadiusDim $skF2 $fSlot.Item(2) 16.0 0 7.0

Assert-FullyConstrained $skF2 "front_stanchions:Sk_Cutouts"
$null = Add-ExtrudeThroughAll $cd ($skF2.Profiles.AddForSolid()) $kCutOp $kSymDir

$FrontStanchionPath = Join-Path $PartsDir "front_stanchions.ipt"
Save-AndClose $doc $FrontStanchionPath

# ==============================================================================
# PART 3: rear_arch_sideplates.ipt (Concentric Ear + G1 Tangent C-Arch + ArcSlot)
# ==============================================================================
Write-Host "`n[3/11] Building rear_arch_sideplates.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Rear" 42 44 48
$cd  = $doc.ComponentDefinition
$xz  = $cd.WorkPlanes.Item(2)

$ctxR1 = Start-AnchoredSketch $cd $xz "XZ"
$skR1 = $ctxR1.Sk; $oR1 = $ctxR1.Origin
$rp0  = $skR1.SketchPoints.Add((Pt2D $skR1 -27.5 0  0.5))
$rp1  = $skR1.SketchPoints.Add((Pt2D $skR1 -21.5 0  0.5))
$rp2  = $skR1.SketchPoints.Add((Pt2D $skR1 -21.5 0  4.0))
$rp3  = $skR1.SketchPoints.Add((Pt2D $skR1 -18.0 0  4.0))
$rp4  = $skR1.SketchPoints.Add((Pt2D $skR1 -19.5 0 26.0))
$rp5  = $skR1.SketchPoints.Add((Pt2D $skR1 -12.2 0 33.0))
$rp6  = $skR1.SketchPoints.Add((Pt2D $skR1 -11.8 0 35.0))
$a116 = deg2rad 116.0
$rp7  = $skR1.SketchPoints.Add((Pt2D $skR1 (-16.0 + 4.2*[Math]::Cos($a116)) 0 (35.0 + 4.2*[Math]::Sin($a116))))
$rp8  = $skR1.SketchPoints.Add((Pt2D $skR1 -29.354 0 20.350))
$rp9  = $skR1.SketchPoints.Add((Pt2D $skR1 -28.8   0  4.0))
$rp10 = $skR1.SketchPoints.Add((Pt2D $skR1 -27.5   0  4.0))

$rl0 = $skR1.SketchLines.AddByTwoPoints($rp0, $rp1)
$rl1 = $skR1.SketchLines.AddByTwoPoints($rp1, $rp2)
$rl2 = $skR1.SketchLines.AddByTwoPoints($rp2, $rp3)
$raIn = $skR1.SketchArcs.AddByThreePoints($rp3, (Pt2D $skR1 -20.0 0 15.0), $rp4)
$rl3 = $skR1.SketchLines.AddByTwoPoints($rp4, $rp5)
$rl4 = $skR1.SketchLines.AddByTwoPoints($rp5, $rp6)
$raEar   = $skR1.SketchArcs.AddByThreePoints($rp6, (Pt2D $skR1 -16.0 0 39.2), $rp7)
$raOutUp = $skR1.SketchArcs.AddByThreePoints($rp7, (Pt2D $skR1 -26.5 0 31.0), $rp8)
$raOutLo = $skR1.SketchArcs.AddByThreePoints($rp8, (Pt2D $skR1 -29.24 0 13.0), $rp9)
$rl5 = $skR1.SketchLines.AddByTwoPoints($rp9, $rp10)
$rl6 = $skR1.SketchLines.AddByTwoPoints($rp10, $rp0)

$null = $skR1.GeometricConstraints.AddHorizontal($rl0)
$null = $skR1.GeometricConstraints.AddVertical($rl1)
$null = $skR1.GeometricConstraints.AddHorizontal($rl2)
$null = $skR1.GeometricConstraints.AddCollinear($rl2, $rl5)
$null = $skR1.GeometricConstraints.AddVertical($rl6)
$null = $skR1.GeometricConstraints.AddHorizontalAlign($raEar.CenterSketchPoint, $rp6)
$null = $skR1.GeometricConstraints.AddTangent($raEar, $raOutUp)
$null = $skR1.GeometricConstraints.AddTangent($raOutUp, $raOutLo)
$null = $skR1.GeometricConstraints.AddHorizontalAlign($rp8, $raOutUp.CenterSketchPoint)

$dR_x1   = Add-HorizDim $skR1 $rp1 $oR1   -10.75 0  -4.5 # 21.5 tab inner X
$dR_w0   = Add-HorizDim $skR1 $rp0 $rp1   -24.5  0  -4.5 # 6.0 tab width
$dR_pkX  = Add-HorizDim $skR1 $rp8 $oR1   -14.7  0 -11.0 # 29.354 outer peak X
$dR_z0   = Add-VertDim  $skR1 $oR1 $rp0   -34.5  0   0.25 # 0.5 tab base Z
$dR_h0   = Add-VertDim  $skR1 $rp1 $rp2   -41.0  0   2.25 # 3.5 tab height
$dR_shO  = Add-HorizDim $skR1 $rp9 $rp10  -36.0  0   6.5  # 1.3 outer shoulder
$dR_shI  = Add-HorizDim $skR1 $rp2 $rp3   -12.5  0  10.5  # 3.5 inner shoulder
$dR_outR = Add-RadiusDim $skR1 $raOutUp -36.5  0  30.0  # R 20.5 upper C-arch
$dR_earR = Add-RadiusDim $skR1 $raEar   -23.0  0  44.5  # R 4.2 top ear
$dR_p5X  = Add-HorizDim $skR1 $rp5 $oR1   -6.1  0  44.0  # 12.2 neck top X
$dR_earX = Add-HorizDim $skR1 $raEar.CenterSketchPoint $oR1 -8.0 0 50.0 # 16.0 ear X
$dR_p4X  = Add-HorizDim $skR1 $rp4 $oR1   -9.75 0  56.0  # 19.5 neck bottom X
$null    = Add-RadiusDim $skR1 $raIn     -6.5  0  16.0  # inner C radius
$dR_p4Z  = Add-VertDim  $skR1 $oR1 $rp4    6.0  0  13.0  # 26.0 neck bottom Z
$dR_p5Z  = Add-VertDim  $skR1 $oR1 $rp5   13.0  0  16.5  # 33.0 neck top Z
$dR_earZ = Add-VertDim  $skR1 $oR1 $raEar.CenterSketchPoint 20.0 0 17.5 # 35.0 ear Z

# Lock exact nominal values against pre-dimension Tangent solver drift
$dR_x1.Parameter.Value   = mm 21.5
$dR_z0.Parameter.Value   = mm 0.5
$dR_w0.Parameter.Value   = mm 6.0
$dR_h0.Parameter.Value   = mm 3.5
$dR_shI.Parameter.Value  = mm 3.5
$dR_shO.Parameter.Value  = mm 1.3
$dR_earX.Parameter.Value = mm 16.0
$dR_earZ.Parameter.Value = mm 35.0
$dR_earR.Parameter.Value = mm 4.2
$dR_outR.Parameter.Value = mm 20.5
$dR_pkX.Parameter.Value  = mm 29.354
$dR_p4X.Parameter.Value  = mm 19.5
$dR_p4Z.Parameter.Value  = mm 26.0
$dR_p5X.Parameter.Value  = mm 12.2
$dR_p5Z.Parameter.Value  = mm 33.0

Assert-FullyConstrained $skR1 "rear_arch:Sk_Profile"
$null = Add-Extrude $cd ($skR1.Profiles.AddForSolid()) $SideThick $kJoinOp $kPosDir

# Cutout sketch: Concentric upper M3 + equal lower M3 + curved ArcSlot shock window
$ctxR2 = Start-AnchoredSketch $cd $xz "XZ"
$skR2 = $ctxR2.Sk; $oR2 = $ctxR2.Origin
$projRearEar = $skR2.AddByProjectingEntity($raEar); $projRearEar.Construction = $true

$rearUpM3 = $skR2.SketchCircles.AddByCenterRadius((Pt2D $skR2 -16.0 0 35.0), (mm 1.6))
$null = $skR2.GeometricConstraints.AddConcentric($rearUpM3, $projRearEar)
$null = Add-DiamDim $skR2 $rearUpM3 -9.5 0 41.0

$rearLoM3 = $skR2.SketchCircles.AddByCenterRadius((Pt2D $skR2 -25.5 0 13.0), (mm 1.6))
$null = $skR2.GeometricConstraints.AddEqualRadius($rearUpM3, $rearLoM3)
$null = Add-HorizDim $skR2 $rearLoM3.CenterSketchPoint $oR2 -12.75 0 -5.0
$null = Add-VertDim  $skR2 $oR2 $rearLoM3.CenterSketchPoint -34.5 0 6.5

# Curved ArcSlot window centered at (-11.0, 21.0), R=13.5, width=3.0 (safely clears both M3 bores & walls)
$aslot = $skR2.AddArcSlotByCenterPointArc((Pt2D $skR2 -11.0 0 21.0), (Pt2D $skR2 -24.2 0 18.0), (deg2rad 42.0), (mm 3.0))
$asCL = $aslot.Item(5); $asCap = $aslot.Item(1)
$null = Add-HorizDim $skR2 $asCL.CenterSketchPoint $oR2 -5.5 0 25.0
$null = Add-VertDim  $skR2 $oR2 $asCL.CenterSketchPoint  4.5 0 10.5
$null = Add-RadiusDim $skR2 $asCL  -16.5 0 24.5
$null = Add-RadiusDim $skR2 $asCap -34.5 0 16.0
$null = Add-VertDim  $skR2 $oR2 $asCL.StartSketchPoint -41.0 0  9.0
$null = Add-VertDim  $skR2 $oR2 $asCL.EndSketchPoint   -47.5 0 13.8

Assert-FullyConstrained $skR2 "rear_arch:Sk_Cutouts"
$null = Add-ExtrudeThroughAll $cd ($skR2.Profiles.AddForSolid()) $kCutOp $kSymDir

$RearArchPath = Join-Path $PartsDir "rear_arch_sideplates.ipt"
Save-AndClose $doc $RearArchPath

# ==============================================================================
# PART 4: top_plate.ipt (Origin-Centered Rectangle + 3D Chamfers + Patterns)
# ==============================================================================
Write-Host "`n[4/11] Building top_plate.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Top" 38 40 44
$cd  = $doc.ComponentDefinition
$xy  = $cd.WorkPlanes.Item(3)
$axX = $cd.WorkAxes.Item(1)
$axY = $cd.WorkAxes.Item(2)

# Sketch 1: Centered Rectangle 48.0 x 39.0 mm (Dim #1 MUST remain 48.0mm overall length!)
$ctxT1 = Start-AnchoredSketch $cd $xy "XY"
$skT1 = $ctxT1.Sk; $oT1 = $ctxT1.Origin
$topRect = $skT1.SketchLines.AddAsTwoPointCenteredRectangle($oT1, (Pt2D $skT1 24.0 19.5))
$null = Add-HorizDim $skT1 $topRect.Item(1).StartSketchPoint $topRect.Item(1).EndSketchPoint 0.0 24.5 # Item(1) = 48.0mm length
$null = Add-VertDim  $skT1 $topRect.Item(2).StartSketchPoint $topRect.Item(2).EndSketchPoint 29.0 0.0 # Item(2) = 39.0mm width
Assert-FullyConstrained $skT1 "top_plate:Sk_Body"
$extTop = Add-Extrude $cd ($skT1.Profiles.AddForSolid()) $TopThick $kJoinOp $kPosDir

# Native 3D ChamferFeature on all 4 vertical corner edges (3.0 mm)
$cornerEdges = $to.CreateEdgeCollection()
foreach ($e in $cd.SurfaceBodies.Item(1).Edges) {
    $sp = $e.StartVertex.Point; $ep = $e.StopVertex.Point
    if ([Math]::Abs($sp.X - $ep.X) -lt 1e-4 -and [Math]::Abs($sp.Y - $ep.Y) -lt 1e-4) {
        $cornerEdges.Add($e)
    }
}
$null = $cd.Features.ChamferFeatures.AddUsingDistance($cornerEdges, (mm 3.0), $false, $false, $false)

# Sketch 2 + RectangularPattern (3x1): 1 Battery Strap Slot -> 3x along Y (7.0 mm pitch)
$ctxT2 = Start-AnchoredSketch $cd $xy "XY"
$skT2 = $ctxT2.Sk; $oT2 = $ctxT2.Origin
$tSlot = $skT2.AddStraightSlotByCenterToCenter((Pt2D $skT2 -10.6 -7.0), (Pt2D $skT2 10.6 -7.0), (mm 2.8))
$null = $skT2.GeometricConstraints.AddHorizontal($tSlot.Item(5))
$null = $skT2.GeometricConstraints.AddVerticalAlign($oT2, $tSlot.Item(6))
$null = Add-VertDim  $skT2 $tSlot.Item(6) $oT2 -14.5 -3.5
$null = Add-HorizDim $skT2 $tSlot.Item(5).StartSketchPoint $tSlot.Item(5).EndSketchPoint 0.0 -11.5
$null = Add-RadiusDim $skT2 $tSlot.Item(2) 14.0 -11.5
Assert-FullyConstrained $skT2 "top_plate:Sk_StrapSlot"
$cutTopSlot = Add-ExtrudeThroughAll $cd ($skT2.Profiles.AddForSolid()) $kCutOp $kPosDir
$null = Add-RectPattern2D $cd @($cutTopSlot) $axY $true 3 7.0

# Sketch 3 + RectangularPattern (2x2): 1 M3 Mount Hole -> 2x2 (39.051 x 29.0 mm)
$ctxT3 = Start-AnchoredSketch $cd $xy "XY"
$skT3 = $ctxT3.Sk; $oT3 = $ctxT3.Origin
$halfSpan = $TopSpanCC / 2.0
$topHole1 = $skT3.SketchCircles.AddByCenterRadius((Pt2D $skT3 (-$halfSpan) -14.5), (mm 1.6))
$null = Add-HorizDim $skT3 $topHole1.CenterSketchPoint $oT3 (-$halfSpan/2.0) -18.5
$null = Add-VertDim  $skT3 $topHole1.CenterSketchPoint $oT3 (-$halfSpan - 5.5) -7.25
$null = Add-DiamDim  $skT3 $topHole1 (-$halfSpan - 5.5) -18.5
Assert-FullyConstrained $skT3 "top_plate:Sk_MountHole"
$cutTopHole = Add-ExtrudeThroughAll $cd ($skT3.Profiles.AddForSolid()) $kCutOp $kPosDir
$null = Add-RectPattern2D $cd @($cutTopHole) $axX $true 2 $TopSpanCC $axY $true 2 29.0

$TopPlatePath = Join-Path $PartsDir "top_plate.ipt"
Save-AndClose $doc $TopPlatePath

# ==============================================================================
# PART 5: standoff_horizontal.ipt (40.0mm Red Anodized Standoff via Revolve)
# ==============================================================================
Write-Host "`n[5/11] Building standoff_horizontal.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Anodized_Red_Alu" 205 28 32
$cd  = $doc.ComponentDefinition
$xy  = $cd.WorkPlanes.Item(3)

$ctxS = Start-AnchoredSketch $cd $xy "XY"
$skS = $ctxS.Sk; $oS = $ctxS.Origin; $axXS = $ctxS.AxH; $axYS = $ctxS.AxV
$halfLen = $InnerBayWidth / 2.0 # 20.0 mm

$sp = @(
    $skS.SketchPoints.Add((Pt2D $skS (-$halfLen)      1.25)), # 0 bore L
    $skS.SketchPoints.Add((Pt2D $skS ( $halfLen)      1.25)), # 1 bore R
    $skS.SketchPoints.Add((Pt2D $skS ( $halfLen)      2.50)), # 2 collar outer R
    $skS.SketchPoints.Add((Pt2D $skS ( $halfLen-3.0)  2.50)), # 3 collar inner R
    $skS.SketchPoints.Add((Pt2D $skS ( $halfLen-4.0)  2.10)), # 4 waist R
    $skS.SketchPoints.Add((Pt2D $skS (-$halfLen+4.0)  2.10)), # 5 waist L
    $skS.SketchPoints.Add((Pt2D $skS (-$halfLen+3.0)  2.50)), # 6 collar inner L
    $skS.SketchPoints.Add((Pt2D $skS (-$halfLen)      2.50))  # 7 collar outer L
)
$sl = @()
for ($i = 0; $i -lt 8; $i++) { $sl += $skS.SketchLines.AddByTwoPoints($sp[$i], $sp[($i + 1) % 8]) }

# Symmetry across Y-axis + orthogonal edges
$null = $skS.GeometricConstraints.AddSymmetry($sp[0], $sp[1], $axYS)
$null = $skS.GeometricConstraints.AddSymmetry($sp[7], $sp[2], $axYS)
$null = $skS.GeometricConstraints.AddSymmetry($sp[6], $sp[3], $axYS)
$null = $skS.GeometricConstraints.AddSymmetry($sp[5], $sp[4], $axYS)
$null = $skS.GeometricConstraints.AddVertical($sl[1])
$null = $skS.GeometricConstraints.AddHorizontal($sl[2])

$null = Add-HorizDim $skS $sp[0] $sp[1] -4.0              -5.5  # 40.0 overall length
$null = Add-HorizDim $skS $sp[3] $sp[2] ($halfLen - 1.5)  8.0  # 3.0 hex collar len
$null = Add-HorizDim $skS $sp[4] $sp[3] ($halfLen - 4.0)  5.0  # 1.0 chamfer step
$null = Add-VertDim  $skS $oS    $sp[1] ($halfLen + 4.0)  0.6  # 1.25 bore radius (Dia 2.5)
$null = Add-VertDim  $skS $oS    $sp[4] ($halfLen + 10.0) 1.05 # 2.10 waist radius (Dia 4.2)
$null = Add-VertDim  $skS $oS    $sp[2] ($halfLen + 16.0) 1.25 # 2.50 outer radius (Dia 5.0)

Assert-FullyConstrained $skS "standoff:Sk_Revolve"
$null = $cd.Features.RevolveFeatures.AddFull(($skS.Profiles.AddForSolid()), $cd.WorkAxes.Item(1), $kJoinOp)

$StandoffPath = Join-Path $PartsDir "standoff_horizontal.ipt"
Save-AndClose $doc $StandoffPath

# ==============================================================================
# PART 6: side_brace_bars.ipt (1.5mm Carbon Upper Side Brace Bar)
# ==============================================================================
Write-Host "`n[6/11] Building side_brace_bars.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Brace" 45 47 52
$cd  = $doc.ComponentDefinition
$xz  = $cd.WorkPlanes.Item(2)

$ctxB1 = Start-AnchoredSketch $cd $xz "XZ"
$skB1 = $ctxB1.Sk; $oB1 = $ctxB1.Origin; $xB1 = $ctxB1.AxH
$hb = $TopSpanCC / 2.0 # 19.5256 mm

# Exact geometry: Front R=3.8 centered (+hb,0), Rear R=3.8 centered (-hb,0), Ear R=3.2 centered (-hb+0.5, 5.5) with G1 tangency on both flanks
$angTan = deg2rad 168.57
$tCos = [Math]::Cos($angTan); $tSin = [Math]::Sin($angTan)
$bp0  = $skB1.SketchPoints.Add((Pt2D $skB1 (-$hb)              0 -3.8))
$bp1  = $skB1.SketchPoints.Add((Pt2D $skB1 ( $hb)              0 -3.8))
$bp2  = $skB1.SketchPoints.Add((Pt2D $skB1 ( $hb)              0  3.8))
$bp3  = $skB1.SketchPoints.Add((Pt2D $skB1 (-$hb + 6.0)        0  3.8))
$bp4  = $skB1.SketchPoints.Add((Pt2D $skB1 (-$hb + 2.985)      0  7.516))
$bp5b = $skB1.SketchPoints.Add((Pt2D $skB1 (-$hb + 0.5 + 3.2*$tCos) 0 (5.5 + 3.2*$tSin)))
$bp5  = $skB1.SketchPoints.Add((Pt2D $skB1 (-$hb + 3.8*$tCos)       0 (3.8*$tSin)))

$bl0    = $skB1.SketchLines.AddByTwoPoints($bp0, $bp1)
$baF    = $skB1.SketchArcs.AddByThreePoints($bp1, (Pt2D $skB1 ($hb + 3.8) 0 0.0), $bp2)
$bl1    = $skB1.SketchLines.AddByTwoPoints($bp2, $bp3)
$bl2    = $skB1.SketchLines.AddByTwoPoints($bp3, $bp4)
$baEar  = $skB1.SketchArcs.AddByThreePoints($bp4, (Pt2D $skB1 (-$hb + 0.5) 0 8.7), $bp5b)
$blRear = $skB1.SketchLines.AddByTwoPoints($bp5b, $bp5)
$baBot  = $skB1.SketchArcs.AddByThreePoints($bp5, (Pt2D $skB1 (-$hb - 2.687) 0 -2.687), $bp0)

$null = $skB1.GeometricConstraints.AddHorizontal($bl0)
$null = $skB1.GeometricConstraints.AddHorizontal($bl1)
$null = $skB1.GeometricConstraints.AddSymmetry($bp1, $bp2, $xB1)
$null = $skB1.GeometricConstraints.AddTangent($bl0, $baF)
$null = $skB1.GeometricConstraints.AddTangent($baBot, $bl0)
$null = $skB1.GeometricConstraints.AddCoincident($baBot.CenterSketchPoint, $xB1)
$null = $skB1.GeometricConstraints.AddTangent($baBot, $blRear)
$null = $skB1.GeometricConstraints.AddTangent($blRear, $baEar)
$null = $skB1.GeometricConstraints.AddTangent($bl2, $baEar)

# Clean mechanical dimensions anchored to Origin (staggered outside profile)
$dB_hb   = Add-HorizDim  $skB1 $oB1 $bp1 ($hb/2.0) 0 -6.5             # 19.5256 half pitch
$dB_span = Add-HorizDim  $skB1 $bp0 $bp1 -3.0 0 -11.5                  # 39.0512 standoff pitch
$dB_h    = Add-VertDim   $skB1 $bp1 $bp2 ($hb + 8.0) 0 0.0             # 7.6 bar height (R3.8)
$dB_x3   = Add-HorizDim  $skB1 $bp0 $bp3 (-$hb + 3.0) 0 11.5           # 6.0 ear root blend X
$dB_earX = Add-HorizDim  $skB1 $baEar.CenterSketchPoint $bp0 (-$hb - 4.5) 0 -6.5 # 0.5 ear X offset from rear M3
$dB_earZ = Add-VertDim   $skB1 $oB1 $baEar.CenterSketchPoint (-$hb - 8.5) 0 2.75 # 5.5 ear Z height
$dB_earR = Add-RadiusDim $skB1 $baEar (-$hb - 6.0) 0 11.0              # 3.2 ear outer radius

$dB_span.Parameter.Value = mm $TopSpanCC
$dB_hb.Parameter.Value   = mm $hb
$dB_h.Parameter.Value    = mm 7.6
$dB_x3.Parameter.Value   = mm 6.0
$dB_earX.Parameter.Value = mm 0.5
$dB_earZ.Parameter.Value = mm 5.5
$dB_earR.Parameter.Value = mm 3.2

Assert-FullyConstrained $skB1 "side_brace:Sk_Profile"
$null = Add-Extrude $cd ($skB1.Profiles.AddForSolid()) $SideThick $kJoinOp $kPosDir

# Cutout sketch: Front/Rear M3 holes (concentric) + Ear M2 hole (concentric) + Centered Straight Slot
$ctxB2 = Start-AnchoredSketch $cd $xz "XZ"
$skB2 = $ctxB2.Sk; $oB2 = $ctxB2.Origin; $xB2 = $ctxB2.AxH
$projBraceF = $skB2.AddByProjectingEntity($baF);   $projBraceF.Construction = $true
$projBraceR = $skB2.AddByProjectingEntity($baBot); $projBraceR.Construction = $true
$projBraceE = $skB2.AddByProjectingEntity($baEar); $projBraceE.Construction = $true

$cBF = $skB2.SketchCircles.AddByCenterRadius((Pt2D $skB2  $hb 0 0.0), (mm 1.6))
$cBR = $skB2.SketchCircles.AddByCenterRadius((Pt2D $skB2 (-$hb) 0 0.0), (mm 1.6))
$cBE = $skB2.SketchCircles.AddByCenterRadius((Pt2D $skB2 (-$hb + 0.5) 0 5.5), (mm 1.1))
$null = $skB2.GeometricConstraints.AddConcentric($cBF, $projBraceF)
$null = $skB2.GeometricConstraints.AddConcentric($cBR, $projBraceR)
$null = $skB2.GeometricConstraints.AddEqualRadius($cBF, $cBR)
$null = $skB2.GeometricConstraints.AddConcentric($cBE, $projBraceE)
$null = Add-DiamDim $skB2 $cBF ($hb + 6.5) 0 5.5
$null = Add-DiamDim $skB2 $cBE (-$hb - 6.5) 0 10.0

$bSlot = $skB2.AddStraightSlotByCenterToCenter((Pt2D $skB2 -10.5 0 0.0), (Pt2D $skB2 10.5 0 0.0), (mm 2.4))
$null = $skB2.GeometricConstraints.AddHorizontal($bSlot.Item(5))
$null = $skB2.GeometricConstraints.AddCoincident($oB2, $bSlot.Item(6))
$null = Add-HorizDim $skB2 $bSlot.Item(5).StartSketchPoint $bSlot.Item(5).EndSketchPoint -3.0 0 7.0
$null = Add-RadiusDim $skB2 $bSlot.Item(2) 13.5 0 -6.0

Assert-FullyConstrained $skB2 "side_brace:Sk_Cutouts"
$null = Add-ExtrudeThroughAll $cd ($skB2.Profiles.AddForSolid()) $kCutOp $kSymDir

$BraceBarPath = Join-Path $PartsDir "side_brace_bars.ipt"
Save-AndClose $doc $BraceBarPath

# ==============================================================================
# PART 7: motor_1404.ipt (Revolved 1404 Motor + 4x M2 Base Holes via CircPattern)
# ==============================================================================
Write-Host "`n[7/11] Building motor_1404.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Anodized_Blue_Motor" 36 108 196
$cd  = $doc.ComponentDefinition
$xz  = $cd.WorkPlanes.Item(2)
$xy  = $cd.WorkPlanes.Item(3)

$ctxM1 = Start-AnchoredSketch $cd $xz "XZ"
$skM1 = $ctxM1.Sk; $oM1 = $ctxM1.Origin; $zM1 = $ctxM1.AxV

$mp = @(
    $oM1,                                             # 0 base origin (0,0)
    $skM1.SketchPoints.Add((Pt2D $skM1 8.0  0  0.0)), # 1 stator base outer
    $skM1.SketchPoints.Add((Pt2D $skM1 8.0  0  2.5)), # 2 stator top
    $skM1.SketchPoints.Add((Pt2D $skM1 9.0  0  2.8)), # 3 bell bottom
    $skM1.SketchPoints.Add((Pt2D $skM1 9.0  0 11.0)), # 4 bell top
    $skM1.SketchPoints.Add((Pt2D $skM1 7.5  0 12.0)), # 5 bell shoulder
    $skM1.SketchPoints.Add((Pt2D $skM1 4.5  0 12.0)), # 6 prop seat base
    $skM1.SketchPoints.Add((Pt2D $skM1 4.5  0 12.5)), # 7 prop seat top
    $skM1.SketchPoints.Add((Pt2D $skM1 0.75 0 12.5)), # 8 shaft root
    $skM1.SketchPoints.Add((Pt2D $skM1 0.75 0 16.5)), # 9 shaft tip
    $skM1.SketchPoints.Add((Pt2D $skM1 0.0  0 16.5))  # 10 shaft center top
)
$ml = @()
for ($i = 0; $i -lt 11; $i++) { $ml += $skM1.SketchLines.AddByTwoPoints($mp[$i], $mp[($i + 1) % 11]) }

$null = $skM1.GeometricConstraints.AddHorizontal($ml[0])
$null = $skM1.GeometricConstraints.AddVertical($ml[1])
$null = $skM1.GeometricConstraints.AddVertical($ml[3])
$null = $skM1.GeometricConstraints.AddHorizontal($ml[5])
$null = $skM1.GeometricConstraints.AddVertical($ml[6])
$null = $skM1.GeometricConstraints.AddHorizontal($ml[7])
$null = $skM1.GeometricConstraints.AddVertical($ml[8])
$null = $skM1.GeometricConstraints.AddHorizontal($ml[9])
$null = $skM1.GeometricConstraints.AddCollinear($ml[10], $zM1)

$null = Add-HorizDim $skM1 $mp[0] $mp[1]   4.0 0 -4.0  # 8.0 stator R (Dia 16)
$null = Add-HorizDim $skM1 $mp[0] $mp[3]   4.5 0 -9.5  # 9.0 rotor R (Dia 18)
$null = Add-VertDim  $skM1 $mp[1] $mp[2]  12.5 0  1.25 # 2.5 stator height
$null = Add-VertDim  $skM1 $mp[0] $mp[3]  18.0 0  1.4  # 2.8 bell bottom Z
$null = Add-VertDim  $skM1 $mp[0] $mp[4]  23.5 0  5.5  # 11.0 bell top Z
$null = Add-VertDim  $skM1 $mp[0] $mp[5]  29.0 0  6.0  # 12.0 bell roof Z
$null = Add-HorizDim $skM1 $mp[0] $mp[8]   0.4 0 19.0  # 0.75 shaft R (Dia 1.5)
$null = Add-HorizDim $skM1 $mp[0] $mp[6]   2.5 0 24.0  # 4.5 prop seat R (Dia 9)
$null = Add-HorizDim $skM1 $mp[0] $mp[5]   4.0 0 29.0  # 7.5 bell shoulder R
$null = Add-VertDim  $skM1 $mp[0] $mp[7]  -4.5 0  6.25 # 12.5 prop seat Z
$null = Add-VertDim  $skM1 $mp[0] $mp[10] -10.5 0 8.25 # 16.5 total motor height

Assert-FullyConstrained $skM1 "motor_1404:Sk_Revolve"
$null = $cd.Features.RevolveFeatures.AddFull(($skM1.Profiles.AddForSolid()), $cd.WorkAxes.Item(3), $kJoinOp)

# Feature 2 & 3: 1x M2 Base Mounting Hole (9x9mm PCD) -> CircularPattern x4
$ctxM2 = Start-AnchoredSketch $cd $xy "XY"
$skM2 = $ctxM2.Sk; $oM2 = $ctxM2.Origin; $xM2 = $ctxM2.AxH
$pcdM2 = $skM2.SketchCircles.AddByCenterRadius((Pt2D $skM2 0 0), (mm 4.5)); $pcdM2.Construction = $true
$null = $skM2.GeometricConstraints.AddCoincident($oM2, $pcdM2.CenterSketchPoint)
$null = Add-DiamDim $skM2 $pcdM2 -7.5 7.5

$boltM2 = $skM2.SketchCircles.AddByCenterRadius((Pt2D $skM2 4.5 0), (mm 1.0))
$null = $skM2.GeometricConstraints.AddCoincident($boltM2.CenterSketchPoint, $pcdM2)
$null = $skM2.GeometricConstraints.AddCoincident($boltM2.CenterSketchPoint, $xM2)
$null = Add-DiamDim $skM2 $boltM2 8.5 3.5

Assert-FullyConstrained $skM2 "motor_1404:Sk_M2BaseHole"
$cutMotHole = Add-Extrude $cd ($skM2.Profiles.AddForSolid()) 2.0 $kCutOp $kPosDir
$null = Add-CircPattern $cd @($cutMotHole) $cd.WorkAxes.Item(3) 4 "360 deg" $true $kIdenticalComp

$MotorPath = Join-Path $PartsDir "motor_1404.ipt"
Save-AndClose $doc $MotorPath

# ==============================================================================
# PART 8 & 9: propeller_3inch_ccw.ipt & propeller_3inch_cw.ipt
# ==============================================================================
function Build-Propeller([string]$outPath, [bool]$isCcw) {
    $tag = if ($isCcw) { "CCW" } else { "CW" }
    Write-Host "`nBuilding propeller_3inch_$($tag.ToLower()).ipt..." -ForegroundColor Cyan
    $doc = New-MmPart "Prop_Smoke_$tag" 75 82 92 0.72
    $cd  = $doc.ComponentDefinition
    $xy  = $cd.WorkPlanes.Item(3)

    # 1. Central Hub (OD 9.5mm, H 5.0mm, Z in [-2.5, +2.5])
    $ctxP1 = Start-AnchoredSketch $cd $xy "XY"
    $skP1 = $ctxP1.Sk; $oP1 = $ctxP1.Origin
    $hubC = $skP1.SketchCircles.AddByCenterRadius((Pt2D $skP1 0 0), (mm 4.75))
    $null = $skP1.GeometricConstraints.AddCoincident($oP1, $hubC.CenterSketchPoint)
    $null = Add-DiamDim $skP1 $hubC 8.0 8.0
    Assert-FullyConstrained $skP1 "prop_${tag}:Sk_Hub"
    $null = Add-Extrude $cd ($skP1.Profiles.AddForSolid()) 5.0 $kJoinOp $kSymDir

    # 2. Tilted Blade WorkPlane (+15 deg CCW / -15 deg CW around X-axis)
    $pitchRad = deg2rad $(if ($isCcw) { 15.0 } else { -15.0 })
    $bladePlane = $cd.WorkPlanes.AddByLinePlaneAndAngle($cd.WorkAxes.Item(1), $xy, $pitchRad)
    $bladePlane.Visible = $false

    # 3. Single Blade Sketch (Symmetric about X-axis, tangent tip arc R=3.2 -> max X=38.0mm)
    $skP2 = $cd.Sketches.Add($bladePlane)
    $oP2 = $skP2.AddByProjectingEntity($cd.WorkPoints.Item(1))
    $xP2 = $skP2.AddByProjectingEntity($cd.WorkAxes.Item(1)); $xP2.Construction = $true

    $bp0 = $skP2.SketchPoints.Add($tg.CreatePoint2d((mm  2.0), (mm  3.2)))
    $bp1 = $skP2.SketchPoints.Add($tg.CreatePoint2d((mm 18.0), (mm  4.2)))
    $bp2 = $skP2.SketchPoints.Add($tg.CreatePoint2d((mm 34.8), (mm  3.2)))
    $bp3 = $skP2.SketchPoints.Add($tg.CreatePoint2d((mm 34.8), (mm -3.2)))
    $bp4 = $skP2.SketchPoints.Add($tg.CreatePoint2d((mm 18.0), (mm -4.2)))
    $bp5 = $skP2.SketchPoints.Add($tg.CreatePoint2d((mm  2.0), (mm -3.2)))

    $bl0 = $skP2.SketchLines.AddByTwoPoints($bp0, $bp1)
    $bl1 = $skP2.SketchLines.AddByTwoPoints($bp1, $bp2)
    $baTip = $skP2.SketchArcs.AddByThreePoints($bp2, $tg.CreatePoint2d((mm 38.0), 0.0), $bp3)
    $bl2 = $skP2.SketchLines.AddByTwoPoints($bp3, $bp4)
    $bl3 = $skP2.SketchLines.AddByTwoPoints($bp4, $bp5)
    $bl4 = $skP2.SketchLines.AddByTwoPoints($bp5, $bp0)

    $null = $skP2.GeometricConstraints.AddVertical($bl4)
    $null = $skP2.GeometricConstraints.AddSymmetry($bp0, $bp5, $xP2)
    $null = $skP2.GeometricConstraints.AddSymmetry($bp1, $bp4, $xP2)
    $null = $skP2.GeometricConstraints.AddSymmetry($bp2, $bp3, $xP2)
    $null = $skP2.GeometricConstraints.AddVerticalAlign($baTip.CenterSketchPoint, $bp2)

    $null = $skP2.DimensionConstraints.AddTwoPointDistance($oP2, $bp0, $kHorizDim, $tg.CreatePoint2d((mm 1.0), (mm 7.0)))     # 2.0 root X
    $null = $skP2.DimensionConstraints.AddTwoPointDistance($bp5, $bp0, $kVertDim,  $tg.CreatePoint2d((mm -4.5), 0.0))         # 6.4 root chord
    $null = $skP2.DimensionConstraints.AddTwoPointDistance($oP2, $bp1, $kHorizDim, $tg.CreatePoint2d((mm 9.0), (mm 12.5)))    # 18.0 mid X
    $null = $skP2.DimensionConstraints.AddTwoPointDistance($bp4, $bp1, $kVertDim,  $tg.CreatePoint2d((mm 43.0), 0.0))         # 8.4 mid chord (clean outside tip)
    $null = $skP2.DimensionConstraints.AddTwoPointDistance($oP2, $bp2, $kHorizDim, $tg.CreatePoint2d((mm 17.4), (mm -9.0)))   # 34.8 tip blend X
    $null = $skP2.DimensionConstraints.AddRadius($baTip, $tg.CreatePoint2d((mm 41.0), (mm 7.5)))                              # R 3.2 -> X_max=38.0mm

    Assert-FullyConstrained $skP2 "prop_${tag}:Sk_Blade"
    $bladeExt = Add-Extrude $cd ($skP2.Profiles.AddForSolid()) 1.4 $kJoinOp $kSymDir

    # 4. CircularPattern x3 around ZAxis
    $null = Add-CircPattern $cd @($bladeExt) $cd.WorkAxes.Item(3) 3 "360 deg" $true $kIdenticalComp

    # 5. Center 1.5mm shaft bore cut through hub
    $ctxP3 = Start-AnchoredSketch $cd $xy "XY"
    $skP3 = $ctxP3.Sk; $oP3 = $ctxP3.Origin
    $boreC = $skP3.SketchCircles.AddByCenterRadius((Pt2D $skP3 0 0), (mm 0.75))
    $null = $skP3.GeometricConstraints.AddCoincident($oP3, $boreC.CenterSketchPoint)
    $null = Add-DiamDim $skP3 $boreC 3.5 -3.5
    Assert-FullyConstrained $skP3 "prop_${tag}:Sk_Bore"
    $null = Add-ExtrudeThroughAll $cd ($skP3.Profiles.AddForSolid()) $kCutOp $kSymDir

    Save-AndClose $doc $outPath
}

Write-Host "`n[8/11] Building propeller_3inch_ccw.ipt..." -ForegroundColor Cyan
$PropCcwPath = Join-Path $PartsDir "propeller_3inch_ccw.ipt"
Build-Propeller $PropCcwPath $true

Write-Host "`n[9/11] Building propeller_3inch_cw.ipt..." -ForegroundColor Cyan
$PropCwPath = Join-Path $PartsDir "propeller_3inch_cw.ipt"
Build-Propeller $PropCwPath $false

# ==============================================================================
# PART 10: h7v1_stack.ipt (SDMODEL H7V1 FC + 4-in-1 ESC Stack, 36x36mm)
# ==============================================================================
Write-Host "`n[10/11] Building h7v1_stack.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "SDMODEL_H7V1_PCB" 18 135 68
$cd  = $doc.ComponentDefinition
$xy  = $cd.WorkPlanes.Item(3)
$yz  = $cd.WorkPlanes.Item(1)
$axX = $cd.WorkAxes.Item(1)
$axY = $cd.WorkAxes.Item(2)

# 1. ONE Standoff Column (Dia 4.0mm, H 12.5mm) -> RectangularPattern 2x2 (30.5x30.5mm)
$ctxH1 = Start-AnchoredSketch $cd $xy "XY"
$skH1 = $ctxH1.Sk; $oH1 = $ctxH1.Origin
$post1 = $skH1.SketchCircles.AddByCenterRadius((Pt2D $skH1 -15.25 -15.25), (mm 2.0))
$null = Add-HorizDim $skH1 $post1.CenterSketchPoint $oH1 -7.6 -20.5
$null = Add-VertDim  $skH1 $post1.CenterSketchPoint $oH1 -20.5 -7.6
$null = Add-DiamDim  $skH1 $post1 -21.5 -21.5
Assert-FullyConstrained $skH1 "h7v1_stack:Sk_SinglePost"
$extPost1 = Add-Extrude $cd ($skH1.Profiles.AddForSolid()) 12.5 $kJoinOp $kPosDir
$null = Add-RectPattern2D $cd @($extPost1) $axX $true 2 30.5 $axY $true 2 30.5

# 2. 4-in-1 35A ESC PCB (Centered 36x36x2.0mm at Z=3.0..5.0mm)
$wpEsc = $cd.WorkPlanes.AddByPlaneAndOffset($xy, (mm 3.0)); $wpEsc.Visible = $false
$ctxH3 = Start-AnchoredSketch $cd $wpEsc "XY"
$skH3 = $ctxH3.Sk; $oH3 = $ctxH3.Origin
$escRect = $skH3.SketchLines.AddAsTwoPointCenteredRectangle($oH3, $tg.CreatePoint2d((mm 18.0), (mm 18.0)))
$null = $skH3.DimensionConstraints.AddTwoPointDistance($escRect.Item(1).StartSketchPoint, $escRect.Item(1).EndSketchPoint, $kHorizDim, $tg.CreatePoint2d(0, (mm 22.0)))
$null = $skH3.DimensionConstraints.AddTwoPointDistance($escRect.Item(2).StartSketchPoint, $escRect.Item(2).EndSketchPoint, $kVertDim,  $tg.CreatePoint2d((mm 22.0), 0))
Assert-FullyConstrained $skH3 "h7v1_stack:Sk_ESC_PCB"
$null = Add-Extrude $cd ($skH3.Profiles.AddForSolid()) 2.0 $kJoinOp $kPosDir

# 3. H7V1 FC PCB (Centered 36x36x1.6mm at Z=9.0..10.6mm)
$wpFc = $cd.WorkPlanes.AddByPlaneAndOffset($xy, (mm 9.0)); $wpFc.Visible = $false
$ctxH4 = Start-AnchoredSketch $cd $wpFc "XY"
$skH4 = $ctxH4.Sk; $oH4 = $ctxH4.Origin
$fcRect = $skH4.SketchLines.AddAsTwoPointCenteredRectangle($oH4, $tg.CreatePoint2d((mm 18.0), (mm 18.0)))
$null = $skH4.DimensionConstraints.AddTwoPointDistance($fcRect.Item(1).StartSketchPoint, $fcRect.Item(1).EndSketchPoint, $kHorizDim, $tg.CreatePoint2d(0, (mm 22.0)))
$null = $skH4.DimensionConstraints.AddTwoPointDistance($fcRect.Item(2).StartSketchPoint, $fcRect.Item(2).EndSketchPoint, $kVertDim,  $tg.CreatePoint2d((mm 22.0), 0))
Assert-FullyConstrained $skH4 "h7v1_stack:Sk_FC_PCB"
$null = Add-Extrude $cd ($skH4.Profiles.AddForSolid()) 1.6 $kJoinOp $kPosDir

# 4. M3 Through-Bore (Dia 3.2mm) cut AFTER both PCBs -> clean through-holes with ZERO internal voids!
$ctxH2 = Start-AnchoredSketch $cd $xy "XY"
$skH2 = $ctxH2.Sk
$projPost1 = $skH2.AddByProjectingEntity($post1); $projPost1.Construction = $true
$bore1 = $skH2.SketchCircles.AddByCenterRadius((Pt2D $skH2 -15.25 -15.25), (mm 1.6))
$null = $skH2.GeometricConstraints.AddConcentric($bore1, $projPost1)
$null = Add-DiamDim $skH2 $bore1 -21.0 -21.0
Assert-FullyConstrained $skH2 "h7v1_stack:Sk_PostBore"
$cutBore1 = Add-ExtrudeThroughAll $cd ($skH2.Profiles.AddForSolid()) $kCutOp $kPosDir
$null = Add-RectPattern2D $cd @($cutBore1) $axX $true 2 30.5 $axY $true 2 30.5

# 5. STM32H743 MCU (14x14 centered) + Type-C USB (9x6 at +Y=13..19mm) at Z=10.6mm
$wpTopFc = $cd.WorkPlanes.AddByPlaneAndOffset($xy, (mm 10.6)); $wpTopFc.Visible = $false
$ctxH5 = Start-AnchoredSketch $cd $wpTopFc "XY"
$skH5 = $ctxH5.Sk; $oH5 = $ctxH5.Origin; $yH5 = $ctxH5.AxV

$mcuRect = $skH5.SketchLines.AddAsTwoPointCenteredRectangle($oH5, $tg.CreatePoint2d((mm 7.0), (mm 7.0)))
$null = $skH5.DimensionConstraints.AddTwoPointDistance($mcuRect.Item(1).StartSketchPoint, $mcuRect.Item(1).EndSketchPoint, $kHorizDim, $tg.CreatePoint2d(0, (mm 10.0)))
$null = $skH5.DimensionConstraints.AddTwoPointDistance($mcuRect.Item(2).StartSketchPoint, $mcuRect.Item(2).EndSketchPoint, $kVertDim,  $tg.CreatePoint2d((mm 11.5), 0))

$usbRect = $skH5.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -4.5), (mm 13.0)), $tg.CreatePoint2d((mm 4.5), (mm 19.0)))
$null = $skH5.GeometricConstraints.AddSymmetry($usbRect.Item(1).StartSketchPoint, $usbRect.Item(1).EndSketchPoint, $yH5)
$null = $skH5.DimensionConstraints.AddTwoPointDistance($usbRect.Item(1).StartSketchPoint, $usbRect.Item(1).EndSketchPoint, $kHorizDim, $tg.CreatePoint2d(0, (mm 23.0)))
$null = $skH5.DimensionConstraints.AddTwoPointDistance($usbRect.Item(2).StartSketchPoint, $usbRect.Item(2).EndSketchPoint, $kVertDim,  $tg.CreatePoint2d((mm 10.0), (mm 16.0)))
$null = $skH5.DimensionConstraints.AddTwoPointDistance($oH5, $usbRect.Item(3).StartSketchPoint, $kVertDim, $tg.CreatePoint2d((mm -12.0), (mm 9.5)))

Assert-FullyConstrained $skH5 "h7v1_stack:Sk_MCU_TypeC"
$null = Add-Extrude $cd ($skH5.Profiles.AddForSolid()) 2.8 $kJoinOp $kPosDir

# 6. Front JST-SH Connector (4x12mm at X=14..18) + Mirror across YZ -> Rear JST-SH
$ctxH6 = Start-AnchoredSketch $cd $wpTopFc "XY"
$skH6 = $ctxH6.Sk; $oH6 = $ctxH6.Origin; $xH6 = $ctxH6.AxH
$jstRect = $skH6.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm 14.0), (mm -6.0)), $tg.CreatePoint2d((mm 18.0), (mm 6.0)))
$null = $skH6.GeometricConstraints.AddSymmetry($jstRect.Item(2).StartSketchPoint, $jstRect.Item(2).EndSketchPoint, $xH6)
$null = $skH6.DimensionConstraints.AddTwoPointDistance($oH6, $jstRect.Item(2).EndSketchPoint, $kHorizDim, $tg.CreatePoint2d((mm 9.0), (mm 8.5)))
$null = $skH6.DimensionConstraints.AddTwoPointDistance($jstRect.Item(1).StartSketchPoint, $jstRect.Item(1).EndSketchPoint, $kHorizDim, $tg.CreatePoint2d((mm 16.0), (mm -9.0)))
$null = $skH6.DimensionConstraints.AddTwoPointDistance($jstRect.Item(2).StartSketchPoint, $jstRect.Item(2).EndSketchPoint, $kVertDim,  $tg.CreatePoint2d((mm 21.0), 0))
Assert-FullyConstrained $skH6 "h7v1_stack:Sk_JST_SH"
$extJst = Add-Extrude $cd ($skH6.Profiles.AddForSolid()) 2.8 $kJoinOp $kPosDir
$null = Add-MirrorFeat $cd @($extJst) $yz

$H7V1Path = Join-Path $PartsDir "h7v1_stack.ipt"
Save-AndClose $doc $H7V1Path

# ==============================================================================
# PART 11: fpv_camera.ipt (14x12x10mm Nano FPV Camera)
# ==============================================================================
Write-Host "`n[11/11] Building fpv_camera.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "FPV_Camera_Black" 30 32 36
$cd  = $doc.ComponentDefinition
$yz  = $cd.WorkPlanes.Item(1)

$ctxC1 = Start-AnchoredSketch $cd $yz "YZ"
$skC1 = $ctxC1.Sk; $oC1 = $ctxC1.Origin
$camRect = $skC1.SketchLines.AddAsTwoPointCenteredRectangle($oC1, (Pt2D $skC1 0 7.0 6.0))
$null = Add-HorizDim $skC1 $camRect.Item(1).StartSketchPoint $camRect.Item(1).EndSketchPoint 0.0 0.0 8.5
$null = Add-VertDim  $skC1 $camRect.Item(2).StartSketchPoint $camRect.Item(2).EndSketchPoint 0.0 10.0 0.0
Assert-FullyConstrained $skC1 "fpv_camera:Sk_Body"
$null = Add-Extrude $cd ($skC1.Profiles.AddForSolid()) 10.0 $kJoinOp $kSymDir

$wpLens = $cd.WorkPlanes.AddByPlaneAndOffset($yz, (mm 5.0)); $wpLens.Visible = $false
$ctxC2 = Start-AnchoredSketch $cd $wpLens "YZ"
$skC2 = $ctxC2.Sk; $oC2 = $ctxC2.Origin
$cLens = $skC2.SketchCircles.AddByCenterRadius((Pt2D $skC2 5.0 0 0), (mm 4.5))
$null = $skC2.GeometricConstraints.AddCoincident($oC2, $cLens.CenterSketchPoint)
$null = Add-DiamDim $skC2 $cLens 5.0 6.5 6.5
Assert-FullyConstrained $skC2 "fpv_camera:Sk_Lens"
$null = Add-Extrude $cd ($skC2.Profiles.AddForSolid()) 5.5 $kJoinOp $kPosDir

$CamPath = Join-Path $PartsDir "fpv_camera.ipt"
Save-AndClose $doc $CamPath

# ==============================================================================
# ASSEMBLY: alan_x150_h7v1_assembly.iam (Real Constraints & Occurrence Patterns)
# ==============================================================================
Write-Host "`n[ASM] Building Constrained & Patterned Inventor Assembly: $AsmPath" -ForegroundColor Cyan
$asmDoc = $inv.Documents.Add($kAsmDoc, "", $true)
$asmDoc.UnitsOfMeasure.LengthUnits = $kMM
$asmDef = $asmDoc.ComponentDefinition
$asmYZ  = $asmDef.WorkPlanes.Item(1) # Normal (+1,0,0)
$asmXZ  = $asmDef.WorkPlanes.Item(2) # Normal (0,+1,0)
$asmXY  = $asmDef.WorkPlanes.Item(3) # Normal (0,0,+1)
$asmAxZ = $asmDef.WorkAxes.Item(3)

function Add-SeedOcc([string]$iptPath, [double]$tx, [double]$ty, [double]$tz, [double]$rxDeg = 0, [double]$ryDeg = 0, [double]$rzDeg = 0, [bool]$grounded = $false) {
    $m = $tg.CreateMatrix()
    if ([Math]::Abs($rxDeg) -gt 1e-6) { $mr = $tg.CreateMatrix(); $mr.SetToRotation((deg2rad $rxDeg), $tg.CreateVector(1,0,0), $tg.CreatePoint(0,0,0)); $m.PreMultiplyBy($mr) }
    if ([Math]::Abs($ryDeg) -gt 1e-6) { $mr = $tg.CreateMatrix(); $mr.SetToRotation((deg2rad $ryDeg), $tg.CreateVector(0,1,0), $tg.CreatePoint(0,0,0)); $m.PreMultiplyBy($mr) }
    if ([Math]::Abs($rzDeg) -gt 1e-6) { $mr = $tg.CreateMatrix(); $mr.SetToRotation((deg2rad $rzDeg), $tg.CreateVector(0,0,1), $tg.CreatePoint(0,0,0)); $m.PreMultiplyBy($mr) }
    $mt = $tg.CreateMatrix(); $mt.SetTranslation($tg.CreateVector((mm $tx), (mm $ty), (mm $tz))); $m.PreMultiplyBy($mt)
    $occ = $asmDef.Occurrences.Add($iptPath, $m)
    $occ.Grounded = $grounded
    return $occ
}

# Helper to compute true outward normal of a planar FaceProxy (respecting IsParamReversed)
function Get-FaceOutwardNormal($face) {
    $n = $face.Geometry.Normal
    $s = if ($face.IsParamReversed) { -1.0 } else { 1.0 }
    $nx = ([double]$n.X) * $s
    $ny = ([double]$n.Y) * $s
    $nz = ([double]$n.Z) * $s
    return @($nx, $ny, $nz)
}

function Find-PlanarFace($occ, [double]$nx, [double]$ny, [double]$nz, [double]$pxMm, [double]$pyMm, [double]$pzMm, [double]$tolMm = 0.5) {
    $best = $null; $bestD = 1e9
    foreach ($f in $occ.SurfaceBodies.Item(1).Faces) {
        if ([int]$f.SurfaceType -ne 5890) { continue }
        $on = Get-FaceOutwardNormal $f
        $dot = $on[0]*$nx + $on[1]*$ny + $on[2]*$nz
        if ($dot -lt 0.92) { continue }
        $pt = $f.PointOnFace
        $d = [Math]::Abs(($pt.X*10.0 - $pxMm)*$nx + ($pt.Y*10.0 - $pyMm)*$ny + ($pt.Z*10.0 - $pzMm)*$nz)
        # Also bias toward total proximity for faces at exact sub-positions
        $dist3 = [Math]::Sqrt([Math]::Pow($pt.X*10.0 - $pxMm, 2) + [Math]::Pow($pt.Y*10.0 - $pyMm, 2) + [Math]::Pow($pt.Z*10.0 - $pzMm, 2))
        if ($d -le $tolMm -and $dist3 -lt $bestD) { $best = $f; $bestD = $dist3 }
    }
    if ($null -eq $best) { throw "Planar face not found on $($occ.Name) near ($pxMm,$pyMm,$pzMm) normal ($nx,$ny,$nz)" }
    return $best
}

function Find-CylFace($occ, [double]$radiusMm, [double]$pxMm, [double]$pyMm, [double]$pzMm, [double]$maxDistMm = 3.0) {
    $best = $null; $bestD = 1e9
    foreach ($f in $occ.SurfaceBodies.Item(1).Faces) {
        if ([int]$f.SurfaceType -ne 5891) { continue }
        $r = $f.Geometry.Radius * 10.0
        if ([Math]::Abs($r - $radiusMm) -gt 0.15) { continue }
        $bp = $f.Geometry.BasePoint
        $av = $f.Geometry.AxisVector
        # Shortest perpendicular distance from target point to cylinder axis
        $vx = $pxMm - $bp.X*10.0; $vy = $pyMm - $bp.Y*10.0; $vz = $pzMm - $bp.Z*10.0
        $proj = $vx*$av.X + $vy*$av.Y + $vz*$av.Z
        $dx = $vx - $proj*$av.X; $dy = $vy - $proj*$av.Y; $dz = $vz - $proj*$av.Z
        $perp = [Math]::Sqrt($dx*$dx + $dy*$dy + $dz*$dz)
        $ptDist = [Math]::Sqrt([Math]::Pow($f.PointOnFace.X*10.0 - $pxMm, 2) + [Math]::Pow($f.PointOnFace.Y*10.0 - $pyMm, 2) + [Math]::Pow($f.PointOnFace.Z*10.0 - $pzMm, 2))
        if ($perp -le $maxDistMm -and ($perp*100.0 + $ptDist) -lt $bestD) {
            $best = $f; $bestD = $perp*100.0 + $ptDist
        }
    }
    if ($null -eq $best) { throw "Cylindrical face R=$radiusMm not found on $($occ.Name) near ($pxMm,$pyMm,$pzMm)" }
    return $best
}

function Align-FaceToAsmPlane($face, $asmPlane, [double]$signedCoordMm) {
    $on = Get-FaceOutwardNormal $face
    $pn = $asmPlane.Plane.Normal
    $dot = $on[0]*$pn.X + $on[1]*$pn.Y + $on[2]*$pn.Z
    if ($dot -gt 0) {
        return $asmDef.Constraints.AddFlushConstraint($face, $asmPlane, (mm (-$signedCoordMm)))
    } else {
        return $asmDef.Constraints.AddMateConstraint($face, $asmPlane, (mm $signedCoordMm))
    }
}

# 1. Baseplate (Grounded Datum Reference)
$occBase = Add-SeedOcc $BaseplatePath 0 0 0 0 0 0 $true
$baseTopFace = Find-PlanarFace $occBase 0 0 1 0 0 $BaseThick
$baseFcHole1 = Find-CylFace $occBase 1.6 -15.25 -15.25 ($BaseThick * 0.5)
$baseFcHole2 = Find-CylFace $occBase 1.6  15.25  15.25 ($BaseThick * 0.5)
$baseArm1Bore = Find-CylFace $occBase 2.5 $MotorXY $MotorXY ($BaseThick * 0.5)
$u45 = 1.0 / [Math]::Sqrt(2.0)
$m2MotX = $MotorXY + 4.5 * $u45; $m2MotY = $MotorXY + 4.5 * $u45
$baseArm1M2   = Find-CylFace $occBase 1.1 $m2MotX $m2MotY ($BaseThick * 0.5)
Write-Host "  + Placed Grounded Datum: baseplate_4mm:1" -ForegroundColor Gray

# 2. Front Stanchions (L & R, collect faces BEFORE adding constraints)
$occFrontL = Add-SeedOcc $FrontStanchionPath 0 ($HalfBayInner) 0
$fL_bot  = Find-PlanarFace $occFrontL 0 0 -1 22.0 $HalfBayInner $BaseThick 0.5
$fL_inY  = Find-PlanarFace $occFrontL 0 -1 0 25.0 $HalfBayInner 15.0
$fL_outY = Find-PlanarFace $occFrontL 0  1 0 25.0 ($HalfBayInner + $SideThick) 15.0
$fL_tabX = Find-PlanarFace $occFrontL 1  0 0 29.5 ($HalfBayInner + 0.75) 2.25
$fHoleL  = Find-CylFace    $occFrontL 1.6 $FrontTopX ($HalfBayInner + 0.75) $FrontTopZ
$null = $asmDef.Constraints.AddMateConstraint($fL_bot, $baseTopFace, 0.0)
$null = Align-FaceToAsmPlane $fL_inY $asmXZ $HalfBayInner
$null = Align-FaceToAsmPlane $fL_tabX $asmYZ 29.5

$occFrontR = Add-SeedOcc $FrontStanchionPath 0 (-$HalfBayInner - $SideThick) 0
$fR_bot  = Find-PlanarFace $occFrontR 0 0 -1 22.0 (-$HalfBayInner - $SideThick) $BaseThick 0.5
$fR_inY  = Find-PlanarFace $occFrontR 0  1 0 25.0 (-$HalfBayInner) 15.0
$fR_outY = Find-PlanarFace $occFrontR 0 -1 0 25.0 (-$HalfBayInner - $SideThick) 15.0
$fR_tabX = Find-PlanarFace $occFrontR 1  0 0 29.5 (-$HalfBayInner - 0.75) 2.25
$null = $asmDef.Constraints.AddMateConstraint($fR_bot, $baseTopFace, 0.0)
$null = Align-FaceToAsmPlane $fR_inY $asmXZ (-$HalfBayInner)
$null = Align-FaceToAsmPlane $fR_tabX $asmYZ 29.5
Write-Host "  + Mated: front_stanchions (L & R)" -ForegroundColor Gray

# 3. Rear Arch Sideplates (L & R, collect faces BEFORE adding constraints)
$occRearL = Add-SeedOcc $RearArchPath 0 ($HalfBayInner) 0
$rL_bot   = Find-PlanarFace $occRearL 0 0 -1 -19.5 $HalfBayInner $BaseThick 0.5
$rL_inY   = Find-PlanarFace $occRearL 0 -1 0 -22.0 $HalfBayInner 15.0
$rL_tabX  = Find-PlanarFace $occRearL -1 0 0 -27.5 ($HalfBayInner + 0.75) 2.25
$rUpHoleL = Find-CylFace    $occRearL 1.6 $RearTopX   ($HalfBayInner + 0.75) $RearTopZ
$rLoHoleL = Find-CylFace    $occRearL 1.6 $RearLowerX ($HalfBayInner + 0.75) $RearLowerZ
$null = $asmDef.Constraints.AddMateConstraint($rL_bot, $baseTopFace, 0.0)
$null = Align-FaceToAsmPlane $rL_inY $asmXZ $HalfBayInner
$null = Align-FaceToAsmPlane $rL_tabX $asmYZ -27.5

$occRearR = Add-SeedOcc $RearArchPath 0 (-$HalfBayInner - $SideThick) 0
$rR_bot  = Find-PlanarFace $occRearR 0 0 -1 -19.5 (-$HalfBayInner - $SideThick) $BaseThick 0.5
$rR_inY  = Find-PlanarFace $occRearR 0  1 0 -22.0 (-$HalfBayInner) 15.0
$rR_tabX = Find-PlanarFace $occRearR -1 0 0 -27.5 (-$HalfBayInner - 0.75) 2.25
$null = $asmDef.Constraints.AddMateConstraint($rR_bot, $baseTopFace, 0.0)
$null = Align-FaceToAsmPlane $rR_inY $asmXZ (-$HalfBayInner)
$null = Align-FaceToAsmPlane $rR_tabX $asmYZ -27.5
Write-Host "  + Mated: rear_arch_sideplates (L & R)" -ForegroundColor Gray

# 4. 3x Horizontal Red Standoffs (Mated directly into Sideplate M3 Bores + Inner Bay Faces + Spin Lock)
$occSfF = Add-SeedOcc $StandoffPath $FrontTopX 0 $FrontTopZ 0 0 90
$sfFCyl = Find-CylFace    $occSfF 2.5 $FrontTopX 18.5 $FrontTopZ
$sfFEnd = Find-PlanarFace $occSfF 0 1 0 $FrontTopX $HalfBayInner $FrontTopZ 2.5
$sfF_XY = [InvAsmHelper]::MakeProxy($occSfF, $occSfF.Definition.WorkPlanes.Item(3))
$null = $asmDef.Constraints.AddMateConstraint($sfFCyl, $fHoleL, 0.0, $kInferredLine, $kInferredLine)
$null = $asmDef.Constraints.AddMateConstraint($sfFEnd, $fL_inY, 0.0)
$null = $asmDef.Constraints.AddAngleConstraint($sfF_XY, $asmXY, 0.0, $kAngSolDirected)

$occSfRU = Add-SeedOcc $StandoffPath $RearTopX 0 $RearTopZ 0 0 90
$sfRUCyl = Find-CylFace    $occSfRU 2.5 $RearTopX 18.5 $RearTopZ
$sfRUEnd = Find-PlanarFace $occSfRU 0 1 0 $RearTopX $HalfBayInner $RearTopZ 2.5
$sfRU_XY = [InvAsmHelper]::MakeProxy($occSfRU, $occSfRU.Definition.WorkPlanes.Item(3))
$null = $asmDef.Constraints.AddMateConstraint($sfRUCyl, $rUpHoleL, 0.0, $kInferredLine, $kInferredLine)
$null = $asmDef.Constraints.AddMateConstraint($sfRUEnd, $rL_inY, 0.0)
$null = $asmDef.Constraints.AddAngleConstraint($sfRU_XY, $asmXY, 0.0, $kAngSolDirected)

$occSfRL = Add-SeedOcc $StandoffPath $RearLowerX 0 $RearLowerZ 0 0 90
$sfRLCyl = Find-CylFace    $occSfRL 2.5 $RearLowerX 18.5 $RearLowerZ
$sfRLEnd = Find-PlanarFace $occSfRL 0 1 0 $RearLowerX $HalfBayInner $RearLowerZ 2.5
$sfRL_XY = [InvAsmHelper]::MakeProxy($occSfRL, $occSfRL.Definition.WorkPlanes.Item(3))
$null = $asmDef.Constraints.AddMateConstraint($sfRLCyl, $rLoHoleL, 0.0, $kInferredLine, $kInferredLine)
$null = $asmDef.Constraints.AddMateConstraint($sfRLEnd, $rL_inY, 0.0)
$null = $asmDef.Constraints.AddAngleConstraint($sfRL_XY, $asmXY, 0.0, $kAngSolDirected)
Write-Host "  + Mated: 3x standoff_horizontal to sideplate M3 bores (0 DOF)" -ForegroundColor Gray

# 5. Sloped Top Plate (Constrained to Standoff Axes + Tangent 0.05mm Clearance + XZ Symmetry + Front M3 Hole Mate)
$slopeDeg = -($TopSlopeAngle * 180.0 / [Math]::PI) # +13.325 deg
$midX = ($FrontTopX + $RearTopX) / 2.0
$midZ = ($FrontTopZ + $RearTopZ) / 2.0
$normX = [Math]::Sin((deg2rad $slopeDeg))
$normZ = [Math]::Cos((deg2rad $slopeDeg))
$topPlaceX = $midX + 2.55 * $normX
$topPlaceZ = $midZ + 2.55 * $normZ

$occTop = Add-SeedOcc $TopPlatePath $topPlaceX 0 $topPlaceZ 0 $slopeDeg 0
$top_XZ = [InvAsmHelper]::MakeProxy($occTop, $occTop.Definition.WorkPlanes.Item(2))
$top_YZ = [InvAsmHelper]::MakeProxy($occTop, $occTop.Definition.WorkPlanes.Item(1))
$sfF_Ax = [InvAsmHelper]::MakeProxy($occSfF, $occSfF.Definition.WorkAxes.Item(1))
$topBot = Find-PlanarFace $occTop (-$normX) 0 (-$normZ) $topPlaceX 0 $topPlaceZ 5.0

$null = $asmDef.Constraints.AddFlushConstraint($top_XZ, $asmXZ, 0.0)
$null = $asmDef.Constraints.AddTangentConstraint($topBot, $sfFCyl,  $false, (mm 0.05))
$null = $asmDef.Constraints.AddTangentConstraint($topBot, $sfRUCyl, $false, (mm 0.05))
$null = $asmDef.Constraints.AddMateConstraint($top_YZ, $sfF_Ax, (mm ($TopSpanCC / 2.0)))
$null = $asmDoc.Update2($true)
$topTr = $occTop.Transformation.Translation
if ([Math]::Abs($topTr.X*10.0 - $topPlaceX) -gt 0.2 -or [Math]::Abs($topTr.Z*10.0 - $topPlaceZ) -gt 0.2) {
    throw "Top plate solved to wrong position: ($($topTr.X*10.0), $($topTr.Y*10.0), $($topTr.Z*10.0))"
}
Write-Host "  + Mated: top_plate (-13.3 deg slope tangent on front & rear standoffs + centered YZ mate)" -ForegroundColor Gray

# 6. 2x Side Brace Bars (Mated directly onto Outer Sideplate Faces + Standoff Axes)
$occBraceL = Add-SeedOcc $BraceBarPath $midX ($HalfBayInner + $SideThick) $midZ 0 $slopeDeg 0
$bL_inY  = Find-PlanarFace $occBraceL 0 -1 0 $midX ($HalfBayInner + $SideThick) $midZ
$bL_holeF = Find-CylFace $occBraceL 1.6 $FrontTopX ($HalfBayInner + 1.5*$SideThick) $FrontTopZ
$bL_holeR = Find-CylFace $occBraceL 1.6 $RearTopX  ($HalfBayInner + 1.5*$SideThick) $RearTopZ
$null = $asmDef.Constraints.AddMateConstraint($bL_inY, $fL_outY, 0.0)
$null = $asmDef.Constraints.AddMateConstraint($bL_holeF, $sfFCyl,  0.0, $kInferredLine, $kInferredLine)
$null = $asmDef.Constraints.AddMateConstraint($bL_holeR, $sfRUCyl, 0.0, $kInferredLine, $kInferredLine)

$occBraceR = Add-SeedOcc $BraceBarPath $midX (-$HalfBayInner - 2.0*$SideThick) $midZ 0 $slopeDeg 0
$bR_inY   = Find-PlanarFace $occBraceR 0 1 0 $midX (-$HalfBayInner - $SideThick) $midZ
$bR_holeF = Find-CylFace $occBraceR 1.6 $FrontTopX (-$HalfBayInner - 1.5*$SideThick) $FrontTopZ
$bR_holeR = Find-CylFace $occBraceR 1.6 $RearTopX  (-$HalfBayInner - 1.5*$SideThick) $RearTopZ
$null = $asmDef.Constraints.AddMateConstraint($bR_inY, $fR_outY, 0.0)
$null = $asmDef.Constraints.AddMateConstraint($bR_holeF, $sfFCyl,  0.0, $kInferredLine, $kInferredLine)
$null = $asmDef.Constraints.AddMateConstraint($bR_holeR, $sfRUCyl, 0.0, $kInferredLine, $kInferredLine)
Write-Host "  + Mated: side_brace_bars (L & R to outer plates & standoffs)" -ForegroundColor Gray

# 7. SDMODEL H7V1 Stack (Mated to Baseplate Top + 30.5x30.5 M3 Mounting Bores)
$occStack = Add-SeedOcc $H7V1Path 0 0 $BaseThick
$stBot   = Find-PlanarFace $occStack 0 0 -1 -15.25 -15.25 $BaseThick 0.5
$stHole1 = Find-CylFace $occStack 1.6 -15.25 -15.25 ($BaseThick + 1.5)
$stHole2 = Find-CylFace $occStack 1.6  15.25  15.25 ($BaseThick + 1.5)
$null = $asmDef.Constraints.AddMateConstraint($stBot, $baseTopFace, 0.0)
$null = $asmDef.Constraints.AddMateConstraint($stHole1, $baseFcHole1, 0.0, $kInferredLine, $kInferredLine)
$null = $asmDef.Constraints.AddMateConstraint($stHole2, $baseFcHole2, 0.0, $kInferredLine, $kInferredLine)
Write-Host "  + Mated: h7v1_stack (to baseplate 30.5x30.5 M3 pattern)" -ForegroundColor Gray

# 8. FPV Camera (15 deg upward tilt inside front cage, constrained to XZ symmetry, base angle, & cage coords)
$occCam = Add-SeedOcc $CamPath 25.0 0 15.8 0 -15 0
$cam_XZ   = [InvAsmHelper]::MakeProxy($occCam, $occCam.Definition.WorkPlanes.Item(2))
$camBot   = Find-PlanarFace $occCam ([Math]::Sin((deg2rad 15.0))) 0 (-[Math]::Cos((deg2rad 15.0))) 26.5 0 10.0 5.0
$camBack  = Find-PlanarFace $occCam (-[Math]::Cos((deg2rad 15.0))) 0 (-[Math]::Sin((deg2rad 15.0))) 20.2 0 17.1 5.0
$c15 = [Math]::Cos((deg2rad 15.0)); $s15 = [Math]::Sin((deg2rad 15.0))
$null = $asmDef.Constraints.AddFlushConstraint($cam_XZ, $asmXZ, 0.0)
$null = $asmDef.Constraints.AddAngleConstraint($camBot, $baseTopFace, (deg2rad 195.0), [int][Inventor.AngleConstraintSolutionTypeEnum]::kReferenceVectorSolution, $asmDef.WorkAxes.Item(2))
$null = $asmDef.Constraints.AddMateConstraint($camBot,  $asmDef.WorkPoints.Item(1), (mm ($c15*15.8 - $s15*25.0 - 6.0)))
$null = $asmDef.Constraints.AddMateConstraint($camBack, $asmDef.WorkPoints.Item(1), (mm ($c15*25.0 + $s15*15.8 - 5.0)))
$null = $asmDoc.Update2($true)
$camTrans = $occCam.Transformation.Translation
if ([Math]::Abs($camTrans.X*10.0 - 25.0) -gt 0.2 -or [Math]::Abs($camTrans.Y*10.0) -gt 0.1 -or [Math]::Abs($camTrans.Z*10.0 - 15.8) -gt 0.2) {
    throw "FPV camera solved to wrong position: ($($camTrans.X*10.0), $($camTrans.Y*10.0), $($camTrans.Z*10.0))"
}
Write-Host "  + Mated: fpv_camera (+15 deg tilt inside front cage)" -ForegroundColor Gray

# 9. ONE 1404 Motor mated to Arm 1 -> CircularOccurrencePattern x4 (90 deg around Z-Axis)!
$occMot1 = Add-SeedOcc $MotorPath $MotorXY $MotorXY $BaseThick 0 0 45
$mot1Bot  = Find-PlanarFace $occMot1 0 0 -1 $MotorXY $MotorXY $BaseThick 0.5
$mot1Cyl  = Find-CylFace $occMot1 8.0 $MotorXY $MotorXY ($BaseThick + 1.2)
$mot1M2   = Find-CylFace $occMot1 1.0 $m2MotX $m2MotY ($BaseThick + 1.0)
$null = $asmDef.Constraints.AddMateConstraint($mot1Bot, $baseTopFace, 0.0)
$null = $asmDef.Constraints.AddMateConstraint($mot1Cyl, $baseArm1Bore, 0.0, $kInferredLine, $kInferredLine)
$null = $asmDef.Constraints.AddMateConstraint($mot1M2,  $baseArm1M2,   0.0, $kInferredLine, $kInferredLine)

$colMot = $to.CreateObjectCollection(); $colMot.Add($occMot1)
$patMotors = $asmDef.OccurrencePatterns.AddCircularPattern($colMot, $asmAxZ, $true, "90 deg", 4)
Write-Host "  + Mated 1x motor_1404 + CircularOccurrencePattern (x4 @ 90 deg)" -ForegroundColor Gray

# 10. ONE CCW Prop mated to Motor 1 (with phase angle lock) -> CircularOccurrencePattern x2 (180 deg)
$propZ = $BaseThick + 15.05
$occPropCcw = Add-SeedOcc $PropCcwPath $MotorXY $MotorXY $propZ 0 0 15
$ccwBot       = Find-PlanarFace $occPropCcw 0 0 -1 $MotorXY $MotorXY ($propZ - 2.5) 0.5
$ccwBore      = Find-CylFace    $occPropCcw 0.75 $MotorXY $MotorXY $propZ 1.0
$ccw_XZ       = [InvAsmHelper]::MakeProxy($occPropCcw, $occPropCcw.Definition.WorkPlanes.Item(2))
$mot1SeatFace = Find-PlanarFace $occMot1 0 0 1 $MotorXY $MotorXY ($BaseThick + 12.5) 0.5
$mot1ShaftCyl = Find-CylFace    $occMot1 0.75 $MotorXY $MotorXY ($BaseThick + 14.5) 1.0
$null = $asmDef.Constraints.AddMateConstraint($ccwBot,  $mot1SeatFace, (mm 0.05))
$null = $asmDef.Constraints.AddMateConstraint($ccwBore, $mot1ShaftCyl, 0.0, $kInferredLine, $kInferredLine)
$null = $asmDef.Constraints.AddAngleConstraint($asmXZ, $ccw_XZ, (deg2rad 15.0), [int][Inventor.AngleConstraintSolutionTypeEnum]::kReferenceVectorSolution, $asmAxZ)

$colCcw = $to.CreateObjectCollection(); $colCcw.Add($occPropCcw)
$patCcw = $asmDef.OccurrencePatterns.AddCircularPattern($colCcw, $asmAxZ, $true, "180 deg", 2)
Write-Host "  + Mated 1x propeller_3inch_ccw + CircularOccurrencePattern (x2 @ 180 deg)" -ForegroundColor Gray

# 11. ONE CW Prop mated to Motor 2 (Pattern Element 2 at -X, +Y; spin axis free around motor shaft) -> CircularOccurrencePattern x2 (180 deg)
$occMot2 = $patMotors.OccurrencePatternElements.Item(2).Occurrences.Item(1)
$occPropCw = Add-SeedOcc $PropCwPath (-$MotorXY) $MotorXY $propZ 0 0 45
$cwBot        = Find-PlanarFace $occPropCw 0 0 -1 (-$MotorXY) $MotorXY ($propZ - 2.5) 0.5
$cwBore       = Find-CylFace    $occPropCw 0.75 (-$MotorXY) $MotorXY $propZ 1.0
$mot2SeatFace = Find-PlanarFace $occMot2 0 0 1 (-$MotorXY) $MotorXY ($BaseThick + 12.5) 0.5
$mot2ShaftCyl = Find-CylFace    $occMot2 0.75 (-$MotorXY) $MotorXY ($BaseThick + 14.5) 1.0
$null = $asmDef.Constraints.AddMateConstraint($cwBot,  $mot2SeatFace, (mm 0.05))
$null = $asmDef.Constraints.AddMateConstraint($cwBore, $mot2ShaftCyl, 0.0, $kInferredLine, $kInferredLine)

$colCw = $to.CreateObjectCollection(); $colCw.Add($occPropCw)
$patCw = $asmDef.OccurrencePatterns.AddCircularPattern($colCw, $asmAxZ, $true, "180 deg", 2)
Write-Host "  + Mated 1x propeller_3inch_cw  + CircularOccurrencePattern (x2 @ 180 deg)" -ForegroundColor Gray

$null = $asmDoc.Update2($true)
$sick = @()
foreach ($c in $asmDef.Constraints) {
    if ($c.HealthStatus -ne [Inventor.HealthStatusEnum]::kUpToDateHealth) {
        $sick += "$($c.Name) ($($c.HealthStatus))"
    }
}
if ($sick.Count -gt 0) {
    throw "Unhealthy assembly constraints detected: $($sick -join ', ')"
}
$dofIssues = @()
foreach ($occ in $asmDef.Occurrences) {
    $td = [InvAsmHelper]::GetTransDof($occ)
    $rd = [InvAsmHelper]::GetRotDof($occ)
    $isCwSeed = ($occ.Name -eq "propeller_3inch_cw:1")
    if ($td -ne 0 -or ((-not $isCwSeed) -and $rd -ne 0) -or ($isCwSeed -and $rd -gt 1)) {
        $dofIssues += "$($occ.Name)(T=$td,R=$rd)"
    }
}
if ($dofIssues.Count -gt 0) {
    throw "Assembly occurrences with unexpected DOF: $($dofIssues -join ', ')"
}
Write-Host ("  [ASM STATS] Occurrences={0} | Constraints={1} (100% Healthy, TransDOF=0 on all 21, RotDOF=0 on 20/21) | OccurrencePatterns={2}" -f $asmDef.Occurrences.Count, $asmDef.Constraints.Count, $asmDef.OccurrencePatterns.Count) -ForegroundColor Green

if (Test-Path $AsmPath) { Remove-Item -Path $AsmPath -Force }
$asmDoc.SaveAs($AsmPath, $false)
Write-Host "  [SAVED] $AsmPath" -ForegroundColor Green

# ==============================================================================
# NATIVE EXPORTS FROM INVENTOR (.step analytical, .stl, .obj, .glb)
# ==============================================================================
Write-Host "`n[EXPORT] Exporting analytical STEP AP214 & preview files from Inventor..." -ForegroundColor Cyan

# STEP AP214
$stepAddIn = $inv.ApplicationAddIns.ItemById("{90AF7F40-0C01-11D5-8E83-0010B541CD80}")
$ctx  = $to.CreateTranslationContext()
$ctx.Type = [Inventor.IOMechanismEnum]::kFileBrowseIOMechanism
$opts = $to.CreateNameValueMap()
$data = $to.CreateDataMedium()
$data.FileName = $StepPath
if ($stepAddIn.HasSaveCopyAsOptions($asmDoc, $ctx, $opts)) {
    $opts.Value("ApplicationProtocolType") = 3
}
$stepAddIn.SaveCopyAs($asmDoc, $ctx, $opts, $data)
Write-Host "  [EXPORTED] $StepPath" -ForegroundColor Green

# STL
try {
    $stlAddIn = $inv.ApplicationAddIns.ItemById("{533E9A98-FC3B-11D4-8E7E-0010B541CD80}")
    $optsStl = $to.CreateNameValueMap()
    $dataStl = $to.CreateDataMedium()
    $dataStl.FileName = $StlPath
    if ($stlAddIn.HasSaveCopyAsOptions($asmDoc, $ctx, $optsStl)) {
        $optsStl.Value("ExportUnits") = 5
        $optsStl.Value("OutputFileType") = 0
    }
    $stlAddIn.SaveCopyAs($asmDoc, $ctx, $optsStl, $dataStl)
    Write-Host "  [EXPORTED] $StlPath" -ForegroundColor Green
} catch {
    Write-Host "  [WARN] STL export skipped: $($_.Exception.Message)" -ForegroundColor Yellow
}

# OBJ
try {
    $objAddIn = $inv.ApplicationAddIns.ItemById("{F539FB09-FC01-4260-A429-1818B14D6BAC}")
    $optsObj = $to.CreateNameValueMap()
    $dataObj = $to.CreateDataMedium()
    $dataObj.FileName = $ObjPath
    if ($objAddIn.HasSaveCopyAsOptions($asmDoc, $ctx, $optsObj)) {
        $optsObj.Value("ExportUnits") = 5
    }
    $objAddIn.SaveCopyAs($asmDoc, $ctx, $optsObj, $dataObj)
    Write-Host "  [EXPORTED] $ObjPath" -ForegroundColor Green
} catch {
    Write-Host "  [WARN] OBJ export skipped: $($_.Exception.Message)" -ForegroundColor Yellow
}

# GLB (glTF)
try {
    $glbAddIn = $inv.ApplicationAddIns.ItemById("{856E3C5D-A1F4-4B86-A6C0-8B849C0C8BE0}")
    $optsGlb = $to.CreateNameValueMap()
    $dataGlb = $to.CreateDataMedium()
    $dataGlb.FileName = $GlbPath
    $glbAddIn.SaveCopyAs($asmDoc, $ctx, $optsGlb, $dataGlb)
    Write-Host "  [EXPORTED] $GlbPath" -ForegroundColor Green
} catch {
    Write-Host "  [WARN] GLB export skipped: $($_.Exception.Message)" -ForegroundColor Yellow
}

$asmDoc.Close($true)
} finally {
    try { $inv.Quit() } catch {}
    try { [System.Runtime.InteropServices.Marshal]::ReleaseComObject($inv) | Out-Null } catch {}
}

Write-Host "`n============================================================================" -ForegroundColor Cyan
Write-Host "Build completed cleanly!" -ForegroundColor Green
Write-Host "============================================================================" -ForegroundColor Cyan
