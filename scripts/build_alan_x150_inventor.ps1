# ==============================================================================
# Autodesk Inventor 2026 Native Parametric CAD Builder
# Target: SDMODEL ALAN X150 V5 (Widened for SDMODEL H7V1 Flight Controller)
# ==============================================================================
# Builds 100% native parametric .ipt parts (Sketches, Extrusions, Revolves,
# CircularPatterns, Fillets) and .iam assembly + native analytical STEP export.
# Zero trimesh / zero faceted triangle meshes!
# ==============================================================================

$ErrorActionPreference = "Stop"

Add-Type -Path "D:\Inventor 2026\Bin\Public Assemblies\v30.1\Autodesk.Inventor.Interop.dll"

Write-Host "============================================================================" -ForegroundColor Cyan
Write-Host "SDMODEL ALAN X150 V5 + H7V1 Native Inventor Parametric CAD Builder" -ForegroundColor Cyan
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

# Remove stale triangle-mesh / obsolete files if present
$staleFiles = @(
    (Join-Path $ProjectDir "alan_x150_h7v1_assembly.ipt"),
    (Join-Path $PartsDir "camera_cage_sideplates.ipt"),
    (Join-Path $PartsDir "standoffs.ipt")
)
foreach ($sf in $staleFiles) {
    if (Test-Path $sf) {
        Remove-Item -Path $sf -Force
        Write-Host "[CLEAN] Removed stale faceted/old file: $sf" -ForegroundColor DarkYellow
    }
}

# Enum shortcuts
$kPartDoc       = [int][Inventor.DocumentTypeEnum]::kPartDocumentObject
$kAsmDoc        = [int][Inventor.DocumentTypeEnum]::kAssemblyDocumentObject
$kMM            = [int][Inventor.UnitsTypeEnum]::kMillimeterLengthUnits
$kJoinOp        = [int][Inventor.PartFeatureOperationEnum]::kJoinOperation
$kCutOp         = [int][Inventor.PartFeatureOperationEnum]::kCutOperation
$kPosDir        = [int][Inventor.PartFeatureExtentDirectionEnum]::kPositiveExtentDirection
$kNegDir        = [int][Inventor.PartFeatureExtentDirectionEnum]::kNegativeExtentDirection
$kSymDir        = [int][Inventor.PartFeatureExtentDirectionEnum]::kSymmetricExtentDirection
$kAssetAppear   = [int][Inventor.AssetTypeEnum]::kAssetTypeAppearance

# Unit conversion: Inventor internal database unit is cm (1 mm = 0.1 cm)
function mm([double]$v) { return $v * 0.1 }
function deg2rad([double]$d) { return $d * [Math]::PI / 180.0 }

# ------------------------------------------------------------------------------
# Launch dedicated headless Inventor instance for clean deterministic build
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
    } catch {
        # Fallback silently if localized asset key differs
    }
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

function Add-DiamDim($sketch, $circle, [double]$txMm, [double]$tyMm, [double]$tzMm = 0.0) {
    $pt = Pt2D $sketch $txMm $tyMm $tzMm
    return $sketch.DimensionConstraints.AddDiameter($circle, $pt)
}

function Add-DistDim($sketch, $ptA, $ptB, [double]$txMm, [double]$tyMm, [double]$tzMm = 0.0) {
    $pt = Pt2D $sketch $txMm $tyMm $tzMm
    return $sketch.DimensionConstraints.AddTwoPointDistance($ptA, $ptB, [Inventor.DimensionOrientationEnum]::kAlignedDim, $pt)
}

function Pt2D($sketch, [double]$mx, [double]$my, [double]$mz) {
    return $sketch.ModelToSketchSpace($tg.CreatePoint((mm $mx), (mm $my), (mm $mz)))
}

function Add-ClosedLoop($sketch, $segments) {
    # Each segment: @{ type='line'; x=...; y=...; z=... } or @{ type='arc'; mx=...; my=...; mz=...; x=...; y=...; z=... }
    # Segment 0 is the start point @{ x=...; y=...; z=... }
    $p0 = Pt2D $sketch $segments[0].x $segments[0].y $segments[0].z
    $firstSketchPt = $null
    $prevEnd = $p0
    for ($i = 1; $i -lt $segments.Count; $i++) {
        $seg = $segments[$i]
        $isLast = ($i -eq ($segments.Count - 1))
        $target2d = Pt2D $sketch $seg.x $seg.y $seg.z
        $endArg = if ($isLast) { $firstSketchPt } else { $target2d }
        if ($seg.type -eq 'arc') {
            $midPt = Pt2D $sketch $seg.mx $seg.my $seg.mz
            $ent = $sketch.SketchArcs.AddByThreePoints($prevEnd, $midPt, $endArg)
        } else {
            $ent = $sketch.SketchLines.AddByTwoPoints($prevEnd, $endArg)
        }
        if ($null -eq $firstSketchPt) {
            if ($ent.StartSketchPoint.Geometry.DistanceTo($p0) -lt $ent.EndSketchPoint.Geometry.DistanceTo($p0)) {
                $firstSketchPt = $ent.StartSketchPoint
            } else {
                $firstSketchPt = $ent.EndSketchPoint
            }
        }
        if (-not $isLast) {
            if ($ent.EndSketchPoint.Geometry.DistanceTo($target2d) -lt $ent.StartSketchPoint.Geometry.DistanceTo($target2d)) {
                $prevEnd = $ent.EndSketchPoint
            } else {
                $prevEnd = $ent.StartSketchPoint
            }
        }
    }
}

function Add-StadiumSlotXY($sketch, [double]$cx, [double]$cy, [double]$len, [double]$wid, [double]$angleDeg = 0.0) {
    $r = $wid / 2.0
    $half = ($len - $wid) / 2.0
    if ($half -le 0.05) {
        $null = $sketch.SketchCircles.AddByCenterRadius((Pt2D $sketch $cx $cy 0), (mm $r))
        return
    }
    $th = deg2rad $angleDeg
    $ct = [Math]::Cos($th); $st = [Math]::Sin($th)
    function rotXY([double]$lx, [double]$ly) {
        return @(($cx + $lx * $ct - $ly * $st), ($cy + $lx * $st + $ly * $ct))
    }
    $a1 = rotXY (-$half) ($r)
    $a2 = rotXY ($half) ($r)
    $mR = rotXY ($half + $r) 0.0
    $b2 = rotXY ($half) (-$r)
    $b1 = rotXY (-$half) (-$r)
    $mL = rotXY (-$half - $r) 0.0

    $segs = @(
        @{ x=$a1[0]; y=$a1[1]; z=0 },
        @{ type='line'; x=$a2[0]; y=$a2[1]; z=0 },
        @{ type='arc'; mx=$mR[0]; my=$mR[1]; mz=0; x=$b2[0]; y=$b2[1]; z=0 },
        @{ type='line'; x=$b1[0]; y=$b1[1]; z=0 },
        @{ type='arc'; mx=$mL[0]; my=$mL[1]; mz=0; x=$a1[0]; y=$a1[1]; z=0 }
    )
    Add-ClosedLoop $sketch $segs
}

function Add-StadiumSlotXZ($sketch, [double]$x1, [double]$z1, [double]$x2, [double]$z2, [double]$wid) {
    $dx = $x2 - $x1; $dz = $z2 - $z1
    $dist = [Math]::Sqrt($dx*$dx + $dz*$dz)
    $ux = $dx / $dist; $uz = $dz / $dist
    $nx = -$uz; $nz = $ux
    $r = $wid / 2.0

    $segs = @(
        @{ x=($x1 + $nx*$r); y=0; z=($z1 + $nz*$r) },
        @{ type='line'; x=($x2 + $nx*$r); y=0; z=($z2 + $nz*$r) },
        @{ type='arc'; mx=($x2 + $ux*$r); my=0; mz=($z2 + $uz*$r); x=($x2 - $nx*$r); y=0; z=($z2 - $nz*$r) },
        @{ type='line'; x=($x1 - $nx*$r); y=0; z=($z1 - $nz*$r) },
        @{ type='arc'; mx=($x1 - $ux*$r); my=0; mz=($z1 - $uz*$r); x=($x1 + $nx*$r); y=0; z=($z1 + $nz*$r) }
    )
    Add-ClosedLoop $sketch $segs
}

# Shared X150 V5 + H7V1 Parametric Dimensions (mm)
$Wheelbase      = 150.0
$MotorR         = $Wheelbase / 2.0        # 75.0 mm
$MotorXY        = $MotorR / [Math]::Sqrt(2.0) # 53.033009 mm
$BaseThick      = 4.0
$SideThick      = 1.5
$TopThick       = 2.0
$InnerBayWidth  = 40.0   # Widened from 19mm -> 40mm clear for 36x36 H7V1 + JST-SH/Type-C
$HalfBayInner   = $InnerBayWidth / 2.0    # 20.0 mm
$FuselageWidth  = 44.0   # Central baseplate width

# Side-view irregular quadrilateral nodes (X-Z plane, +X = Front, -X = Rear, +Z = Up)
# Front-low (Z=26 -> 22mm above 4mm baseplate), Rear-high (Z=35 -> 31mm above baseplate)
$FrontTopX      = 22.0;  $FrontTopZ = 26.0
$FrontBotX      = 26.5;  $FrontBotZ = 4.0
$RearTopX       = -16.0; $RearTopZ  = 35.0
$RearLowerX     = -25.5; $RearLowerZ = 13.0
$RearBotX       = -24.5; $RearBotZ  = 4.0

$TopSlopeAngle  = [Math]::Atan2(($FrontTopZ - $RearTopZ), ($FrontTopX - $RearTopX)) # -13.325 deg
$TopSpanCC      = [Math]::Sqrt([Math]::Pow($FrontTopX - $RearTopX, 2) + [Math]::Pow($FrontTopZ - $RearTopZ, 2)) # 39.051 mm

# ==============================================================================
# PART 1: baseplate_4mm.ipt (4.0mm Unibody Carbon Baseplate)
# ==============================================================================
Write-Host "`n[1/11] Building baseplate_4mm.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Plate" 38 40 44
$cd = $doc.ComponentDefinition
$xy = $cd.WorkPlanes.Item(3)

# Feature 1: Widened central fuselage (44mm wide, with front/rear reinforced sideplate bosses)
$skBase = $cd.Sketches.Add($xy)
$fusePts = @(
    @{ x=31.0;  y=19.0;  z=0 },
    @{ type='line'; x=31.0;  y=22.8;  z=0 },
    @{ type='line'; x=22.5;  y=22.8;  z=0 },
    @{ type='line'; x=21.0;  y=22.0;  z=0 },
    @{ type='line'; x=-20.0; y=22.0;  z=0 },
    @{ type='line'; x=-21.5; y=22.8;  z=0 },
    @{ type='line'; x=-29.5; y=22.8;  z=0 },
    @{ type='line'; x=-29.5; y=19.0;  z=0 },
    @{ type='line'; x=-32.0; y=15.0;  z=0 },
    @{ type='line'; x=-32.0; y=-15.0; z=0 },
    @{ type='line'; x=-29.5; y=-19.0; z=0 },
    @{ type='line'; x=-29.5; y=-22.8; z=0 },
    @{ type='line'; x=-21.5; y=-22.8; z=0 },
    @{ type='line'; x=-20.0; y=-22.0; z=0 },
    @{ type='line'; x=21.0;  y=-22.0; z=0 },
    @{ type='line'; x=22.5;  y=-22.8; z=0 },
    @{ type='line'; x=31.0;  y=-22.8; z=0 },
    @{ type='line'; x=31.0;  y=-19.0; z=0 },
    @{ type='line'; x=33.0;  y=-15.0; z=0 },
    @{ type='line'; x=33.0;  y=15.0;  z=0 },
    @{ type='line'; x=31.0;  y=19.0;  z=0 }
)
Add-ClosedLoop $skBase $fusePts
# Parametric dimension on central fuselage bay width (44.0 mm)
$null = Add-DistDim $skBase $skBase.SketchLines.Item(4).StartSketchPoint $skBase.SketchLines.Item(14).StartSketchPoint 0.0 0.0 0.0
$null = Add-Extrude $cd ($skBase.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir

# Feature 2: 4 Tapered Arms + Petal Motor Guard Pads (one sketch per arm for clean union)
$armAngles = @(45.0, 135.0, -135.0, -45.0)
foreach ($angDeg in $armAngles) {
    $ang = deg2rad $angDeg
    $ux = [Math]::Cos($ang); $uy = [Math]::Sin($ang)
    $nx = -$uy; $ny = $ux
    $mx = $MotorR * $ux; $my = $MotorR * $uy

    # Tapered arm polygon from R=20mm (half-width 8.0mm) -> R=58mm (half-width 5.2mm) -> R=68mm (half-width 7.5mm)
    $skArm = $cd.Sketches.Add($xy)
    $r1 = 20.0; $w1 = 8.0
    $r2 = 58.0; $w2 = 5.2
    $r3 = 69.0; $w3 = 7.2
    $armSegs = @(
        @{ x=($r1*$ux + $w1*$nx); y=($r1*$uy + $w1*$ny); z=0 },
        @{ type='line'; x=($r2*$ux + $w2*$nx); y=($r2*$uy + $w2*$ny); z=0 },
        @{ type='line'; x=($r3*$ux + $w3*$nx); y=($r3*$uy + $w3*$ny); z=0 },
        @{ type='line'; x=($r3*$ux - $w3*$nx); y=($r3*$uy - $w3*$ny); z=0 },
        @{ type='line'; x=($r2*$ux - $w2*$nx); y=($r2*$uy - $w2*$ny); z=0 },
        @{ type='line'; x=($r1*$ux - $w1*$nx); y=($r1*$uy - $w1*$ny); z=0 },
        @{ type='line'; x=($r1*$ux + $w1*$nx); y=($r1*$uy + $w1*$ny); z=0 }
    )
    Add-ClosedLoop $skArm $armSegs
    $null = Add-Extrude $cd ($skArm.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir

    # Petal Motor Guard Pad: main R=10.0mm circle + 4 protective lobes
    $skPad = $cd.Sketches.Add($xy)
    $null = $skPad.SketchCircles.AddByCenterRadius((Pt2D $skPad $mx $my 0), (mm 10.0))
    $null = Add-Extrude $cd ($skPad.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir

    foreach ($la in @(0.0, 90.0, 180.0, 270.0)) {
        $lRad = $ang + (deg2rad $la)
        $lx = $mx + 9.2 * [Math]::Cos($lRad)
        $ly = $my + 9.2 * [Math]::Sin($lRad)
        $skLobe = $cd.Sketches.Add($xy)
        $null = $skLobe.SketchCircles.AddByCenterRadius((Pt2D $skLobe $lx $ly 0), (mm 3.0))
        $null = Add-Extrude $cd ($skLobe.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir
    }
}

# Feature 3: Cutouts (FC 30.5x30.5 & 20x20, cooling/strap slots, sideplate tab slots, motor holes)
$skCut = $cd.Sketches.Add($xy)

# FC 30.5x30.5 M3 holes (phi 3.2mm)
$fcHoleFirst = $null
foreach ($fx in @(-15.25, 15.25)) {
    foreach ($fy in @(-15.25, 15.25)) {
        $hc = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $fx $fy 0), (mm 1.6))
        if ($null -eq $fcHoleFirst) { $fcHoleFirst = $hc }
    }
}
$null = Add-DiamDim $skCut $fcHoleFirst -18.0 -18.0 0.0
# FC 20x20 M2 holes (phi 2.2mm)
foreach ($fx in @(-10.0, 10.0)) {
    foreach ($fy in @(-10.0, 10.0)) {
        $null = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $fx $fy 0), (mm 1.1))
    }
}
# 3 Central cooling/weight-reduction slots (between 20x20 holes)
foreach ($sx in @(-5.0, 0.0, 5.0)) {
    Add-StadiumSlotXY $skCut $sx 0.0 13.0 2.6 90.0
}
# 2 Longitudinal battery strap slots
foreach ($sy in @(-17.5, 17.5)) {
    Add-StadiumSlotXY $skCut 0.0 $sy 20.0 2.6 0.0
}
# Front & Rear sideplate mounting tab slots (1.7mm wide x 8.0mm stadium slot -> 6.3mm straight > 6.0mm tab)
foreach ($sy in @(-20.75, 20.75)) {
    Add-StadiumSlotXY $skCut 26.5 $sy 8.0 1.7 0.0
    Add-StadiumSlotXY $skCut -24.5 $sy 8.0 1.7 0.0
}
# Motor holes at each of the 4 motor centers
foreach ($angDeg in $armAngles) {
    $ang = deg2rad $angDeg
    $mx = $MotorR * [Math]::Cos($ang); $my = $MotorR * [Math]::Sin($ang)
    # Center 5.0mm shaft bore
    $null = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $mx $my 0), (mm 2.5))
    # 9x9mm PCD M2 holes (phi 2.2mm)
    foreach ($ha in @(0.0, 90.0, 180.0, 270.0)) {
        $hr = $ang + (deg2rad $ha)
        $hx = $mx + 4.5 * [Math]::Cos($hr); $hy = $my + 4.5 * [Math]::Sin($hr)
        $null = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $hx $hy 0), (mm 1.1))
    }
    # 12x12mm PCD M2 holes (phi 2.2mm)
    foreach ($ha in @(45.0, 135.0, 225.0, 315.0)) {
        $hr = $ang + (deg2rad $ha)
        $hx = $mx + 6.0 * [Math]::Cos($hr); $hy = $my + 6.0 * [Math]::Sin($hr)
        $null = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $hx $hy 0), (mm 1.1))
    }
}

$null = Add-ExtrudeThroughAll $cd ($skCut.Profiles.AddForSolid()) $kCutOp $kPosDir
$BaseplatePath = Join-Path $PartsDir "baseplate_4mm.ipt"
Save-AndClose $doc $BaseplatePath

# ==============================================================================
# PART 2: front_stanchions.ipt (Front Low Support Stanchion, 1.5mm Carbon)
# ==============================================================================
Write-Host "`n[2/11] Building front_stanchions.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Front" 42 44 48
$cd = $doc.ComponentDefinition
$xz = $cd.WorkPlanes.Item(2) # XZ plane

$skFront = $cd.Sketches.Add($xz)
# Outer contour in X-Z plane (extruded along +Y by 1.5mm)
# Tilted forward-down from top (22.0, 26.0) to bottom (26.5, 4.0) -> front-upper interior angle = 114.9 deg > 90 deg
$frontLoop = @(
    @{ x=23.5; y=0; z=0.5 },
    @{ type='line'; x=29.5; y=0; z=0.5 },
    @{ type='line'; x=29.5; y=0; z=4.0 },
    @{ type='line'; x=31.0; y=0; z=4.0 },
    @{ type='line'; x=29.2; y=0; z=14.0 },
    @{ type='line'; x=26.2; y=0; z=26.0 },
    @{ type='arc';  mx=22.0; my=0; mz=30.2; x=17.8; y=0; z=26.0 },
    @{ type='line'; x=20.2; y=0; z=14.5 },
    @{ type='line'; x=21.8; y=0; z=4.0 },
    @{ type='line'; x=23.5; y=0; z=4.0 },
    @{ type='line'; x=23.5; y=0; z=0.5 }
)
Add-ClosedLoop $skFront $frontLoop
# Parametric dimension: front stanchion base tab width (6.0 mm)
$null = Add-DistDim $skFront $skFront.SketchLines.Item(1).StartSketchPoint $skFront.SketchLines.Item(1).EndSketchPoint 26.5 0.0 -2.5
$null = Add-Extrude $cd ($skFront.Profiles.AddForSolid()) $SideThick $kJoinOp $kPosDir

$skFrontCut = $cd.Sketches.Add($xz)
# Top M3 standoff hole at (22.0, 26.0)
$frontM3 = $skFrontCut.SketchCircles.AddByCenterRadius((Pt2D $skFrontCut 22.0 0 26.0), (mm 1.6))
$null = Add-DiamDim $skFrontCut $frontM3 25.0 0.0 29.0
# Central weight-reduction slot
Add-StadiumSlotXZ $skFrontCut 25.0 9.0 23.4 19.5 2.4
$null = Add-ExtrudeThroughAll $cd ($skFrontCut.Profiles.AddForSolid()) $kCutOp $kSymDir

$FrontStanchionPath = Join-Path $PartsDir "front_stanchions.ipt"
Save-AndClose $doc $FrontStanchionPath

# ==============================================================================
# PART 3: rear_arch_sideplates.ipt (Rear High Curved Shock-Absorbing Arch Plate)
# ==============================================================================
Write-Host "`n[3/11] Building rear_arch_sideplates.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Rear" 42 44 48
$cd = $doc.ComponentDefinition
$xz = $cd.WorkPlanes.Item(2)

$skRear = $cd.Sketches.Add($xz)
# Rear-high upper ear at (-16.0, 35.0), rear lower standoff at (-25.5, 13.0),
# big curved shock-absorbing rear arch peaking at X = -29.5 (39.35mm > 38mm prop clearance!)
$rearLoop = @(
    @{ x=-27.5; y=0; z=0.5 },
    @{ type='line'; x=-21.5; y=0; z=0.5 },
    @{ type='line'; x=-21.5; y=0; z=4.0 },
    @{ type='line'; x=-18.0; y=0; z=4.0 },
    @{ type='arc';  mx=-20.0; my=0; mz=15.0; x=-19.5; y=0; z=26.0 },
    @{ type='line'; x=-12.2; y=0; z=33.0 },
    @{ type='line'; x=-11.8; y=0; z=35.0 },
    @{ type='arc';  mx=-16.0; my=0; mz=39.2; x=-20.2; y=0; z=37.5 },
    @{ type='arc';  mx=-26.5; my=0; mz=31.0; x=-29.5; y=0; z=21.0 },
    @{ type='arc';  mx=-29.6; my=0; mz=12.0; x=-28.8; y=0; z=4.0 },
    @{ type='line'; x=-27.5; y=0; z=4.0 },
    @{ type='line'; x=-27.5; y=0; z=0.5 }
)
Add-ClosedLoop $skRear $rearLoop
# Parametric dimension: rear arch base tab width (6.0 mm)
$null = Add-DistDim $skRear $skRear.SketchLines.Item(1).StartSketchPoint $skRear.SketchLines.Item(1).EndSketchPoint -24.5 0.0 -2.5
$null = Add-Extrude $cd ($skRear.Profiles.AddForSolid()) $SideThick $kJoinOp $kPosDir

$skRearCut = $cd.Sketches.Add($xz)
# Rear-Upper M3 standoff hole at (-16.0, 35.0)
$rearUpM3 = $skRearCut.SketchCircles.AddByCenterRadius((Pt2D $skRearCut -16.0 0 35.0), (mm 1.6))
$null = Add-DiamDim $skRearCut $rearUpM3 -13.0 0.0 38.0
# Rear-Lower M3 standoff hole at (-25.5, 13.0)
$rearLoM3 = $skRearCut.SketchCircles.AddByCenterRadius((Pt2D $skRearCut -25.5 0 13.0), (mm 1.6))
$null = Add-DiamDim $skRearCut $rearLoM3 -30.0 0.0 13.0
$null = Add-DistDim $skRearCut $rearUpM3.CenterSketchPoint $rearLoM3.CenterSketchPoint -28.0 0.0 24.0
# Curved D-shaped weight-reduction cutout window inside the rear arch
$winLoop = @(
    @{ x=-22.2; y=0; z=18.0 },
    @{ type='arc'; mx=-25.8; my=0; mz=22.5; x=-23.5; y=0; z=29.5 },
    @{ type='arc'; mx=-21.8; my=0; mz=30.2; x=-21.0; y=0; z=28.0 },
    @{ type='line'; x=-21.4; y=0; z=19.2 },
    @{ type='arc'; mx=-21.8; my=0; mz=17.6; x=-22.2; y=0; z=18.0 }
)
Add-ClosedLoop $skRearCut $winLoop
$null = Add-ExtrudeThroughAll $cd ($skRearCut.Profiles.AddForSolid()) $kCutOp $kSymDir

$RearArchPath = Join-Path $PartsDir "rear_arch_sideplates.ipt"
Save-AndClose $doc $RearArchPath

# ==============================================================================
# PART 4: top_plate.ipt (2.0mm Sloped Top Plate with 3 Battery Strap Slots)
# ==============================================================================
Write-Host "`n[4/11] Building top_plate.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Top" 38 40 44
$cd = $doc.ComponentDefinition
$xy = $cd.WorkPlanes.Item(3)

# Drawn flat in local XY (48mm x 39mm, chamfered corners), tilted in .iam
$skTop = $cd.Sketches.Add($xy)
$topLoop = @(
    @{ x=-21.0; y=19.5;  z=0 },
    @{ type='line'; x=21.0;  y=19.5;  z=0 },
    @{ type='line'; x=24.0;  y=16.5;  z=0 },
    @{ type='line'; x=24.0;  y=-16.5; z=0 },
    @{ type='line'; x=21.0;  y=-19.5; z=0 },
    @{ type='line'; x=-21.0; y=-19.5; z=0 },
    @{ type='line'; x=-24.0; y=-16.5; z=0 },
    @{ type='line'; x=-24.0; y=16.5;  z=0 },
    @{ type='line'; x=-21.0; y=19.5;  z=0 }
)
Add-ClosedLoop $skTop $topLoop
$null = Add-DistDim $skTop $skTop.SketchLines.Item(1).StartSketchPoint $skTop.SketchLines.Item(1).EndSketchPoint 0.0 23.0 0.0
$null = Add-Extrude $cd ($skTop.Profiles.AddForSolid()) $TopThick $kJoinOp $kPosDir

$skTopCut = $cd.Sketches.Add($xy)
# 3 Longitudinal battery strap slots
foreach ($sy in @(-7.0, 0.0, 7.0)) {
    Add-StadiumSlotXY $skTopCut 0.0 $sy 24.0 2.8 0.0
}
# Front & Rear M3 mounting holes aligned to standoff spacing (X = +-19.526 mm)
$halfSpan = $TopSpanCC / 2.0
$topHoleSample = $null
foreach ($sx in @(-$halfSpan, $halfSpan)) {
    foreach ($sy in @(-14.5, 14.5)) {
        $hc = $skTopCut.SketchCircles.AddByCenterRadius((Pt2D $skTopCut $sx $sy 0), (mm 1.6))
        if ($null -eq $topHoleSample) { $topHoleSample = $hc }
    }
}
$null = Add-DiamDim $skTopCut $topHoleSample (-$halfSpan - 3.0) -17.0 0.0
$null = Add-ExtrudeThroughAll $cd ($skTopCut.Profiles.AddForSolid()) $kCutOp $kPosDir

$TopPlatePath = Join-Path $PartsDir "top_plate.ipt"
Save-AndClose $doc $TopPlatePath

# ==============================================================================
# PART 5: standoff_horizontal.ipt (40.0mm Red Anodized Standoff via Revolve)
# ==============================================================================
Write-Host "`n[5/11] Building standoff_horizontal.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Anodized_Red_Alu" 205 28 32
$cd = $doc.ComponentDefinition
$xy = $cd.WorkPlanes.Item(3)

$skStd = $cd.Sketches.Add($xy)
$halfLen = $InnerBayWidth / 2.0 # 20.0 mm
$stdPts = @(
    @{ x=-$halfLen;      y=1.25; z=0 },
    @{ type='line'; x=$halfLen;       y=1.25; z=0 },
    @{ type='line'; x=$halfLen;       y=2.50; z=0 },
    @{ type='line'; x=($halfLen-3.0); y=2.50; z=0 },
    @{ type='line'; x=($halfLen-4.0); y=2.10; z=0 },
    @{ type='line'; x=(-$halfLen+4.0);y=2.10; z=0 },
    @{ type='line'; x=(-$halfLen+3.0);y=2.50; z=0 },
    @{ type='line'; x=-$halfLen;      y=2.50; z=0 },
    @{ type='line'; x=-$halfLen;      y=1.25; z=0 }
)
Add-ClosedLoop $skStd $stdPts
$null = Add-DistDim $skStd $skStd.SketchLines.Item(1).StartSketchPoint $skStd.SketchLines.Item(1).EndSketchPoint 0.0 4.5 0.0
$null = $cd.Features.RevolveFeatures.AddFull(($skStd.Profiles.AddForSolid()), $cd.WorkAxes.Item(1), $kJoinOp)

$StandoffPath = Join-Path $PartsDir "standoff_horizontal.ipt"
Save-AndClose $doc $StandoffPath

# ==============================================================================
# PART 6: side_brace_bars.ipt (1.5mm Carbon Upper Side Brace Bar)
# ==============================================================================
Write-Host "`n[6/11] Building side_brace_bars.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Carbon_Fiber_Brace" 45 47 52
$cd = $doc.ComponentDefinition
$xz = $cd.WorkPlanes.Item(2)

$skBrace = $cd.Sketches.Add($xz)
$hb = $TopSpanCC / 2.0 # 19.526 mm
$bracePts = @(
    @{ x=-$hb; y=0; z=-3.8 },
    @{ type='line'; x=$hb;  y=0; z=-3.8 },
    @{ type='arc';  mx=($hb+3.8); my=0; mz=0.0; x=$hb; y=0; z=3.8 },
    @{ type='line'; x=-($hb-6.0); y=0; z=3.8 },
    @{ type='line'; x=-($hb-1.0); y=0; z=7.5 },
    @{ type='arc';  mx=-$hb; my=0; mz=8.8; x=-($hb+3.8); y=0; z=4.5 },
    @{ type='arc';  mx=-($hb+4.2); my=0; mz=0.0; x=-$hb; y=0; z=-3.8 }
)
Add-ClosedLoop $skBrace $bracePts
$null = Add-Extrude $cd ($skBrace.Profiles.AddForSolid()) $SideThick $kJoinOp $kPosDir

$skBraceCut = $cd.Sketches.Add($xz)
$null = $skBraceCut.SketchCircles.AddByCenterRadius((Pt2D $skBraceCut $hb 0 0.0), (mm 1.6))
$null = $skBraceCut.SketchCircles.AddByCenterRadius((Pt2D $skBraceCut (-$hb) 0 0.0), (mm 1.6))
$null = $skBraceCut.SketchCircles.AddByCenterRadius((Pt2D $skBraceCut (-($hb-0.5)) 0 5.5), (mm 1.1))
Add-StadiumSlotXZ $skBraceCut -10.5 0.0 10.5 0.0 2.4
$null = Add-ExtrudeThroughAll $cd ($skBraceCut.Profiles.AddForSolid()) $kCutOp $kSymDir

$BraceBarPath = Join-Path $PartsDir "side_brace_bars.ipt"
Save-AndClose $doc $BraceBarPath

# ==============================================================================
# PART 7: motor_1404.ipt (1404 Brushless Motor via RevolveFeature)
# ==============================================================================
Write-Host "`n[7/11] Building motor_1404.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "Anodized_Blue_Motor" 36 108 196
$cd = $doc.ComponentDefinition
$xz = $cd.WorkPlanes.Item(2)

# Revolved around ZAxis (WorkAxes.Item(3))
$skMotor = $cd.Sketches.Add($xz)
$motPts = @(
    @{ x=0.0; y=0; z=0.0 },
    @{ type='line'; x=8.0;  y=0; z=0.0 },
    @{ type='line'; x=8.0;  y=0; z=2.5 },
    @{ type='line'; x=9.0;  y=0; z=2.8 },
    @{ type='line'; x=9.0;  y=0; z=11.0 },
    @{ type='line'; x=7.5;  y=0; z=12.0 },
    @{ type='line'; x=4.5;  y=0; z=12.0 },
    @{ type='line'; x=4.5;  y=0; z=12.5 },
    @{ type='line'; x=0.75; y=0; z=12.5 },
    @{ type='line'; x=0.75; y=0; z=16.5 },
    @{ type='line'; x=0.0;  y=0; z=16.5 },
    @{ type='line'; x=0.0;  y=0; z=0.0 }
)
Add-ClosedLoop $skMotor $motPts
$null = $cd.Features.RevolveFeatures.AddFull(($skMotor.Profiles.AddForSolid()), $cd.WorkAxes.Item(3), $kJoinOp)

$MotorPath = Join-Path $PartsDir "motor_1404.ipt"
Save-AndClose $doc $MotorPath

# ==============================================================================
# PART 8 & 9: propeller_3inch_ccw.ipt & propeller_3inch_cw.ipt
# Single watertight solid (Hub + Pitch WorkPlane Blade + CircularPattern x3)
# ==============================================================================
function Build-Propeller([string]$outPath, [bool]$isCcw) {
    $tag = if ($isCcw) { "CCW" } else { "CW" }
    Write-Host "`nBuilding propeller_3inch_$($tag.ToLower()).ipt..." -ForegroundColor Cyan
    $doc = New-MmPart "Prop_Smoke_$tag" 75 82 92 0.72
    $cd = $doc.ComponentDefinition
    $xy = $cd.WorkPlanes.Item(3)

    # 1. Central Hub (OD 9.5mm, H 5.0mm, Z in [-2.5, +2.5])
    $skHub = $cd.Sketches.Add($xy)
    $hubCircle = $skHub.SketchCircles.AddByCenterRadius((Pt2D $skHub 0 0 0), (mm 4.75))
    $null = Add-DiamDim $skHub $hubCircle 6.0 6.0 0.0
    $null = Add-Extrude $cd ($skHub.Profiles.AddForSolid()) 5.0 $kJoinOp $kSymDir

    # 2. Tilted WorkPlane around X-axis (+15 deg CCW / -15 deg CW)
    $pitchRad = deg2rad $(if ($isCcw) { 15.0 } else { -15.0 })
    $bladePlane = $cd.WorkPlanes.AddByLinePlaneAndAngle($cd.WorkAxes.Item(1), $xy, $pitchRad)
    $bladePlane.Visible = $false

    # 3. Single Blade Sketch (X from 2.0mm inside hub to R=38.0mm tip!)
    $skBlade = $cd.Sketches.Add($bladePlane)
    $p0 = $tg.CreatePoint2d((mm 2.0), (mm 3.2))
    $l1 = $skBlade.SketchLines.AddByTwoPoints($p0, $tg.CreatePoint2d((mm 18.0), (mm 4.2)))
    $l2 = $skBlade.SketchLines.AddByTwoPoints($l1.EndSketchPoint, $tg.CreatePoint2d((mm 34.5), (mm 3.2)))
    $tipTarget = $tg.CreatePoint2d((mm 34.5), (mm -3.2))
    $a1 = $skBlade.SketchArcs.AddByThreePoints($l2.EndSketchPoint, $tg.CreatePoint2d((mm 38.0), 0.0), $tipTarget)
    $a1End = if ($a1.EndSketchPoint.Geometry.DistanceTo($tipTarget) -lt $a1.StartSketchPoint.Geometry.DistanceTo($tipTarget)) { $a1.EndSketchPoint } else { $a1.StartSketchPoint }
    $l3 = $skBlade.SketchLines.AddByTwoPoints($a1End, $tg.CreatePoint2d((mm 18.0), (mm -4.2)))
    $l4 = $skBlade.SketchLines.AddByTwoPoints($l3.EndSketchPoint, $tg.CreatePoint2d((mm 2.0), (mm -3.2)))
    $null = $skBlade.SketchLines.AddByTwoPoints($l4.EndSketchPoint, $l1.StartSketchPoint)

    $bladeExt = Add-Extrude $cd ($skBlade.Profiles.AddForSolid()) 1.4 $kJoinOp $kSymDir

    # 4. CircularPattern x3 around ZAxis
    $col = $to.CreateObjectCollection()
    $col.Add($bladeExt)
    $cpDef = $cd.Features.CircularPatternFeatures.CreateDefinition($col, $cd.WorkAxes.Item(3), $true, 3, "360 deg", $true)
    $null = $cd.Features.CircularPatternFeatures.AddByDefinition($cpDef)

    # 5. Center 1.5mm shaft bore cut through hub
    $skBore = $cd.Sketches.Add($xy)
    $boreCircle = $skBore.SketchCircles.AddByCenterRadius((Pt2D $skBore 0 0 0), (mm 0.75))
    $null = Add-DiamDim $skBore $boreCircle 2.0 -2.0 0.0
    $null = Add-ExtrudeThroughAll $cd ($skBore.Profiles.AddForSolid()) $kCutOp $kSymDir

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
$cd = $doc.ComponentDefinition
$xy = $cd.WorkPlanes.Item(3)

# 1. 4x 30.5x30.5 M3 Standoff Columns (bridging Z=0 to Z=12mm so entire stack is connected!)
$skPosts = $cd.Sketches.Add($xy)
foreach ($fx in @(-15.25, 15.25)) {
    foreach ($fy in @(-15.25, 15.25)) {
        $null = $skPosts.SketchCircles.AddByCenterRadius((Pt2D $skPosts $fx $fy 0), (mm 2.0))
    }
}
$null = Add-Extrude $cd ($skPosts.Profiles.AddForSolid()) 12.5 $kJoinOp $kPosDir

# 2. 4-in-1 35A ESC PCB (36x36x2.0mm at Z=3.0..5.0mm)
$wpEsc = $cd.WorkPlanes.AddByPlaneAndOffset($xy, (mm 3.0))
$wpEsc.Visible = $false
$skEsc = $cd.Sketches.Add($wpEsc)
$escRect = $skEsc.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -18.0), (mm -18.0)), $tg.CreatePoint2d((mm 18.0), (mm 18.0)))
$null = $skEsc.DimensionConstraints.AddTwoPointDistance($escRect.Item(1).StartSketchPoint, $escRect.Item(1).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kAlignedDim, $tg.CreatePoint2d(0, (mm 22.0)))
$null = $skEsc.DimensionConstraints.AddTwoPointDistance($escRect.Item(2).StartSketchPoint, $escRect.Item(2).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kAlignedDim, $tg.CreatePoint2d((mm 22.0), 0))
$null = Add-Extrude $cd ($skEsc.Profiles.AddForSolid()) 2.0 $kJoinOp $kPosDir

# 3. H7V1 FC PCB (36x36x1.6mm at Z=9.0..10.6mm)
$wpFc = $cd.WorkPlanes.AddByPlaneAndOffset($xy, (mm 9.0))
$wpFc.Visible = $false
$skFc = $cd.Sketches.Add($wpFc)
$null = $skFc.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -18.0), (mm -18.0)), $tg.CreatePoint2d((mm 18.0), (mm 18.0)))
$null = Add-Extrude $cd ($skFc.Profiles.AddForSolid()) 1.6 $kJoinOp $kPosDir

# 4. STM32H743 MCU + Side Type-C USB + Front/Rear JST-SH Connectors on FC top (Z=10.6mm)
$wpTopFc = $cd.WorkPlanes.AddByPlaneAndOffset($xy, (mm 10.6))
$wpTopFc.Visible = $false
$skChips = $cd.Sketches.Add($wpTopFc)
# STM32H743 (14x14)
$null = $skChips.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -7.0), (mm -7.0)), $tg.CreatePoint2d((mm 7.0), (mm 7.0)))
# Side Type-C USB (+Y side, protruding to Y=+19.0mm, safely inside +-20.0mm wall!)
$null = $skChips.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -4.5), (mm 13.0)), $tg.CreatePoint2d((mm 4.5), (mm 19.0)))
# Front & Rear JST-SH sockets
$null = $skChips.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm 14.0), (mm -6.0)), $tg.CreatePoint2d((mm 18.0), (mm 6.0)))
$null = $skChips.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -18.0), (mm -6.0)), $tg.CreatePoint2d((mm -14.0), (mm 6.0)))
$null = Add-Extrude $cd ($skChips.Profiles.AddForSolid()) 2.8 $kJoinOp $kPosDir

$H7V1Path = Join-Path $PartsDir "h7v1_stack.ipt"
Save-AndClose $doc $H7V1Path

# ==============================================================================
# PART 11: fpv_camera.ipt (14x14mm Nano FPV Camera)
# ==============================================================================
Write-Host "`n[11/11] Building fpv_camera.ipt..." -ForegroundColor Cyan
$doc = New-MmPart "FPV_Camera_Black" 30 32 36
$cd = $doc.ComponentDefinition
$yz = $cd.WorkPlanes.Item(1) # YZ plane

$skCam = $cd.Sketches.Add($yz)
$null = $skCam.SketchLines.AddAsTwoPointRectangle((Pt2D $skCam 0 -7.0 -6.0), (Pt2D $skCam 0 7.0 6.0))
$null = Add-Extrude $cd ($skCam.Profiles.AddForSolid()) 10.0 $kJoinOp $kSymDir

$wpLens = $cd.WorkPlanes.AddByPlaneAndOffset($yz, (mm 5.0))
$wpLens.Visible = $false
$skLens = $cd.Sketches.Add($wpLens)
$null = $skLens.SketchCircles.AddByCenterRadius((Pt2D $skLens 5.0 0 0), (mm 4.5))
$null = Add-Extrude $cd ($skLens.Profiles.AddForSolid()) 5.5 $kJoinOp $kPosDir

$CamPath = Join-Path $PartsDir "fpv_camera.ipt"
Save-AndClose $doc $CamPath

# ==============================================================================
# ASSEMBLY: alan_x150_h7v1_assembly.iam
# ==============================================================================
Write-Host "`n[ASM] Building Native Inventor Assembly: $AsmPath" -ForegroundColor Cyan
$asmDoc = $inv.Documents.Add($kAsmDoc, "", $true)
$asmDoc.UnitsOfMeasure.LengthUnits = $kMM
$asmDef = $asmDoc.ComponentDefinition

function Place-Part([string]$iptPath, [double]$tx, [double]$ty, [double]$tz, [double]$rxDeg = 0, [double]$ryDeg = 0, [double]$rzDeg = 0, [string]$label = "") {
    $m = $tg.CreateMatrix()
    if ([Math]::Abs($rxDeg) -gt 1e-6) {
        $mr = $tg.CreateMatrix()
        $mr.SetToRotation((deg2rad $rxDeg), $tg.CreateVector(1,0,0), $tg.CreatePoint(0,0,0))
        $m.PreMultiplyBy($mr)
    }
    if ([Math]::Abs($ryDeg) -gt 1e-6) {
        $mr = $tg.CreateMatrix()
        $mr.SetToRotation((deg2rad $ryDeg), $tg.CreateVector(0,1,0), $tg.CreatePoint(0,0,0))
        $m.PreMultiplyBy($mr)
    }
    if ([Math]::Abs($rzDeg) -gt 1e-6) {
        $mr = $tg.CreateMatrix()
        $mr.SetToRotation((deg2rad $rzDeg), $tg.CreateVector(0,0,1), $tg.CreatePoint(0,0,0))
        $m.PreMultiplyBy($mr)
    }
    $mt = $tg.CreateMatrix()
    $mt.SetTranslation($tg.CreateVector((mm $tx), (mm $ty), (mm $tz)))
    $m.PreMultiplyBy($mt)

    $occ = $asmDef.Occurrences.Add($iptPath, $m)
    $occ.Grounded = $true
    if ($label) { Write-Host "  + Placed $label" -ForegroundColor Gray }
    return $occ
}

# 1. Baseplate
$null = Place-Part $BaseplatePath 0 0 0 0 0 0 "baseplate_4mm"

# 2. Front Stanchions (Left at Y=+20.0..+21.5, Right at Y=-21.5..-20.0)
$null = Place-Part $FrontStanchionPath 0 ($HalfBayInner) 0 0 0 0 "front_stanchion_L"
$null = Place-Part $FrontStanchionPath 0 (-$HalfBayInner - $SideThick) 0 0 0 0 "front_stanchion_R"

# 3. Rear Arch Sideplates (Left at Y=+20.0..+21.5, Right at Y=-21.5..-20.0)
$null = Place-Part $RearArchPath 0 ($HalfBayInner) 0 0 0 0 "rear_arch_sideplate_L"
$null = Place-Part $RearArchPath 0 (-$HalfBayInner - $SideThick) 0 0 0 0 "rear_arch_sideplate_R"

# 4. Sloped Top Plate (resting tangent on top of the R=2.5mm front-upper & rear-upper standoffs)
# Slope angle = -13.325 deg around Y in XZ plane -> Ry(+13.325 deg) pitches +X downward!
$slopeDeg = -($TopSlopeAngle * 180.0 / [Math]::PI) # +13.325 deg
$midX = ($FrontTopX + $RearTopX) / 2.0 # +3.0 mm
$midZ = ($FrontTopZ + $RearTopZ) / 2.0 # +30.5 mm
$normX = [Math]::Sin((deg2rad $slopeDeg))
$normZ = [Math]::Cos((deg2rad $slopeDeg))
$topPlaceX = $midX + 2.55 * $normX
$topPlaceZ = $midZ + 2.55 * $normZ
$null = Place-Part $TopPlatePath $topPlaceX 0 $topPlaceZ 0 $slopeDeg 0 "top_plate (sloped -13.3 deg)"

# 5. 3x Horizontal Red Standoffs (local X rotated 90 deg around Z -> spans Y in [-20, +20])
$null = Place-Part $StandoffPath $FrontTopX 0 $FrontTopZ 0 0 90 "standoff_front_upper"
$null = Place-Part $StandoffPath $RearTopX 0 $RearTopZ 0 0 90 "standoff_rear_upper"
$null = Place-Part $StandoffPath $RearLowerX 0 $RearLowerZ 0 0 90 "standoff_rear_lower"

# 6. 2x Side Brace Bars (outside sideplates at Y = +21.5 and Y = -23.0, sloped identically)
$null = Place-Part $BraceBarPath $midX ($HalfBayInner + $SideThick) $midZ 0 $slopeDeg 0 "side_brace_bar_L"
$null = Place-Part $BraceBarPath $midX (-$HalfBayInner - 2.0*$SideThick) $midZ 0 $slopeDeg 0 "side_brace_bar_R"

# 7. SDMODEL H7V1 FC + ESC Stack
$null = Place-Part $H7V1Path 0 0 $BaseThick 0 0 0 "h7v1_stack"

# 8. FPV Camera (tilted 15 deg upward -> Ry(-15 deg), cleanly between front stanchions)
$null = Place-Part $CamPath 25.0 0 15.8 0 -15 0 "fpv_camera"

# 9. 4x 1404 Motors & 4x 3-inch Propellers
$motorZ = $BaseThick
$propZ  = $BaseThick + 15.05
$null = Place-Part $MotorPath   $MotorXY  $MotorXY $motorZ 0 0 0 "motor_0_fl"
$null = Place-Part $MotorPath (-$MotorXY) $MotorXY $motorZ 0 0 0 "motor_1_rl"
$null = Place-Part $MotorPath (-$MotorXY)(-$MotorXY) $motorZ 0 0 0 "motor_2_rr"
$null = Place-Part $MotorPath   $MotorXY (-$MotorXY) $motorZ 0 0 0 "motor_3_fr"

$null = Place-Part $PropCcwPath   $MotorXY  $MotorXY $propZ 0 0 15 "prop_0_fl_ccw"
$null = Place-Part $PropCwPath  (-$MotorXY) $MotorXY $propZ 0 0 45 "prop_1_rl_cw"
$null = Place-Part $PropCcwPath (-$MotorXY)(-$MotorXY) $propZ 0 0 75 "prop_2_rr_ccw"
$null = Place-Part $PropCwPath    $MotorXY (-$MotorXY) $propZ 0 0 105 "prop_3_fr_cw"

$null = $asmDoc.Update2($true)
if (Test-Path $AsmPath) { Remove-Item -Path $AsmPath -Force }
$asmDoc.SaveAs($AsmPath, $false)
Write-Host "  [SAVED] $AsmPath" -ForegroundColor Green

# ==============================================================================
# NATIVE EXPORTS FROM INVENTOR (.step analytical, .stl, .obj)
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
    $opts.Value("ApplicationProtocolType") = 3 # AP214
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
        $optsStl.Value("ExportUnits") = 5 # 5 = Millimeter in Inventor STL Add-In (4 = Centimeter)
        $optsStl.Value("OutputFileType") = 0 # Binary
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
        $optsObj.Value("ExportUnits") = 5 # 5 = Millimeter in Inventor OBJ Add-In (4 = Centimeter)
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
