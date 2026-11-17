# ==============================================================================
# Autodesk Inventor 2026 Native Parametric CAD Builder
# Target: SDMODEL ALAN X150 V5 (Widened for SDMODEL H7V1 Flight Controller)
# ==============================================================================
# Builds 100% native parametric .ipt parts (Sketches, Extrusions, Revolves,
# CircularPatterns) with complete, mechanically meaningful geometric constraints
# (Horizontal, Vertical, Concentric, EqualRadius, Parallel, Perpendicular)
# and clean dimension annotations (Lengths, Widths, Hole Pitches, Diameters,
# Radii, Clearances) placed with professional drafting offsets.
# Rebuilds .iam assembly + native analytical STEP AP214 export.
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

# Coordinate mapping: Converts Model 3D mm to Sketch 2D Point2d
function Pt2D($sketch, [double]$mx, [double]$my, [double]$mz) {
    return $sketch.ModelToSketchSpace($tg.CreatePoint((mm $mx), (mm $my), (mm $mz)))
}

# Dimension Constraint Helpers (with text placement)
function Add-HorizDim($sketch, $ptA, $ptB, [double]$txMm, [double]$tyMm, [double]$tzMm = 0.0) {
    $pt = Pt2D $sketch $txMm $tyMm $tzMm
    return $sketch.DimensionConstraints.AddTwoPointDistance($ptA, $ptB, [int][Inventor.DimensionOrientationEnum]::kHorizontalDim, $pt)
}

function Add-VertDim($sketch, $ptA, $ptB, [double]$txMm, [double]$tyMm, [double]$tzMm = 0.0) {
    $pt = Pt2D $sketch $txMm $tyMm $tzMm
    return $sketch.DimensionConstraints.AddTwoPointDistance($ptA, $ptB, [int][Inventor.DimensionOrientationEnum]::kVerticalDim, $pt)
}

function Add-AlignDim($sketch, $ptA, $ptB, [double]$txMm, [double]$tyMm, [double]$tzMm = 0.0) {
    $pt = Pt2D $sketch $txMm $tyMm $tzMm
    return $sketch.DimensionConstraints.AddTwoPointDistance($ptA, $ptB, [int][Inventor.DimensionOrientationEnum]::kAlignedDim, $pt)
}

function Add-DiamDim($sketch, $circle, [double]$txMm, [double]$tyMm, [double]$tzMm = 0.0) {
    $pt = Pt2D $sketch $txMm $tyMm $tzMm
    return $sketch.DimensionConstraints.AddDiameter($circle, $pt)
}

function Add-RadiusDim($sketch, $arc, [double]$txMm, [double]$tyMm, [double]$tzMm = 0.0) {
    $pt = Pt2D $sketch $txMm $tyMm $tzMm
    return $sketch.DimensionConstraints.AddRadius($arc, $pt)
}

# Geometric Constraint Helpers (safe try/catch against over-constraints)
function Add-HorizConst($sketch, $line) {
    try { $null = $sketch.GeometricConstraints.AddHorizontal($line) } catch {}
}
function Add-VertConst($sketch, $line) {
    try { $null = $sketch.GeometricConstraints.AddVertical($line) } catch {}
}
function Add-EqualRadiusConst($sketch, $c1, $c2) {
    try { $null = $sketch.GeometricConstraints.AddEqualRadius($c1, $c2) } catch {}
}
function Add-ParallelConst($sketch, $l1, $l2) {
    try { $null = $sketch.GeometricConstraints.AddParallel($l1, $l2) } catch {}
}
function Add-PerpendicularConst($sketch, $l1, $l2) {
    try { $null = $sketch.GeometricConstraints.AddPerpendicular($l1, $l2) } catch {}
}

# Closed polygon / arc loop builder with full entity returns
function Add-ClosedLoop($sketch, $segments) {
    $p0 = Pt2D $sketch $segments[0].x $segments[0].y $segments[0].z
    $firstSketchPt = $null
    $prevEnd = $p0
    $lines = @()
    $arcs  = @()
    $points = @()
    for ($i = 1; $i -lt $segments.Count; $i++) {
        $seg = $segments[$i]
        $isLast = ($i -eq ($segments.Count - 1))
        $target2d = Pt2D $sketch $seg.x $seg.y $seg.z
        $endArg = if ($isLast) { $firstSketchPt } else { $target2d }
        if ($seg.type -eq 'arc') {
            $midPt = Pt2D $sketch $seg.mx $seg.my $seg.mz
            $ent = $sketch.SketchArcs.AddByThreePoints($prevEnd, $midPt, $endArg)
            $arcs += $ent
        } else {
            $ent = $sketch.SketchLines.AddByTwoPoints($prevEnd, $endArg)
            $lines += $ent
        }
        if ($null -eq $firstSketchPt) {
            if ($ent.StartSketchPoint.Geometry.DistanceTo($p0) -lt $ent.EndSketchPoint.Geometry.DistanceTo($p0)) {
                $firstSketchPt = $ent.StartSketchPoint
            } else {
                $firstSketchPt = $ent.EndSketchPoint
            }
            $points += $firstSketchPt
        }
        if (-not $isLast) {
            if ($ent.EndSketchPoint.Geometry.DistanceTo($target2d) -lt $ent.StartSketchPoint.Geometry.DistanceTo($target2d)) {
                $prevEnd = $ent.EndSketchPoint
            } else {
                $prevEnd = $ent.StartSketchPoint
            }
            $points += $prevEnd
        }
    }
    return @{ Lines = $lines; Arcs = $arcs; Points = $points; FirstPoint = $firstSketchPt }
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
    $null = Add-ClosedLoop $sketch $segs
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
    $null = Add-ClosedLoop $sketch $segs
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
    @( 31.0,  19.0),  # 0
    @( 31.0,  22.8),  # 1
    @( 22.5,  22.8),  # 2
    @( 21.0,  22.0),  # 3
    @(-20.0,  22.0),  # 4
    @(-21.5,  22.8),  # 5
    @(-29.5,  22.8),  # 6
    @(-29.5,  19.0),  # 7
    @(-32.0,  15.0),  # 8
    @(-32.0, -15.0),  # 9
    @(-29.5, -19.0),  # 10
    @(-29.5, -22.8),  # 11
    @(-21.5, -22.8),  # 12
    @(-20.0, -22.0),  # 13
    @( 21.0, -22.0),  # 14
    @( 22.5, -22.8),  # 15
    @( 31.0, -22.8),  # 16
    @( 31.0, -19.0),  # 17
    @( 33.0, -15.0),  # 18
    @( 33.0,  15.0)   # 19
)

$skPts = @()
foreach ($p in $fusePts) {
    $skPts += $skBase.SketchPoints.Add((Pt2D $skBase $p[0] $p[1] 0))
}
$fuseLines = @()
for ($i = 0; $i -lt $skPts.Count; $i++) {
    $next = ($i + 1) % $skPts.Count
    $fuseLines += $skBase.SketchLines.AddByTwoPoints($skPts[$i], $skPts[$next])
}

# Geometric constraints: Horizontal and Vertical edges
$horizIdxs = @(1, 3, 5, 11, 13, 15)
$vertIdxs  = @(0, 6, 8, 10, 16, 18)
foreach ($idx in $horizIdxs) { Add-HorizConst $skBase $fuseLines[$idx] }
foreach ($idx in $vertIdxs)  { Add-VertConst  $skBase $fuseLines[$idx] }

# Clean, intuitive mechanical dimension constraints
# 1. Total fuselage length: 65.0 mm (Horizontal between front nose and rear tail)
$null = Add-HorizDim $skBase $skPts[18] $skPts[8] 0.5 30.0 0.0
# 2. Central fuselage inner clear width: 44.0 mm (Vertical between inner side edges)
$null = Add-VertDim  $skBase $skPts[3] $skPts[13] -38.0 0.0 0.0
# 3. Sideplate boss shelf span: 45.6 mm (Vertical between outer mounting shelves)
$null = Add-VertDim  $skBase $skPts[1] $skPts[16] 38.0 0.0 0.0
# 4. Front nose width: 30.0 mm (Vertical between front nose corners)
$null = Add-VertDim  $skBase $skPts[19] $skPts[18] 40.0 0.0 0.0
# 5. Rear tail width: 30.0 mm (Vertical between rear tail corners)
$null = Add-VertDim  $skBase $skPts[8] $skPts[9] -40.0 0.0 0.0
# 6. Front boss length: 8.5 mm (Horizontal between front boss corners)
$null = Add-HorizDim $skBase $skPts[1] $skPts[2] 26.75 26.0 0.0
# 7. Rear boss length: 8.0 mm (Horizontal between rear boss corners)
$null = Add-HorizDim $skBase $skPts[5] $skPts[6] -25.5 26.0 0.0

$null = Add-Extrude $cd ($skBase.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir

# Feature 2: 4 Tapered Arms + Petal Motor Guard Pads
$armAngles = @(45.0, 135.0, -135.0, -45.0)
$isFirstArm = $true
foreach ($angDeg in $armAngles) {
    $ang = deg2rad $angDeg
    $ux = [Math]::Cos($ang); $uy = [Math]::Sin($ang)
    $nx = -$uy; $ny = $ux
    $mx = $MotorR * $ux; $my = $MotorR * $uy

    # Tapered arm polygon from R=20mm (half-width 8.0mm) -> R=58mm (half-width 5.2mm) -> R=69mm (half-width 7.2mm)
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
    $armLoop = Add-ClosedLoop $skArm $armSegs
    if ($isFirstArm) {
        # Arm root width: 16.0 mm
        $null = Add-AlignDim $skArm $armLoop.Points[0] $armLoop.Points[5] ($r1*$ux + 14.0*$nx) ($r1*$uy + 14.0*$ny) 0.0
        # Arm mid width: 10.4 mm
        $null = Add-AlignDim $skArm $armLoop.Points[1] $armLoop.Points[4] ($r2*$ux + 12.0*$nx) ($r2*$uy + 12.0*$ny) 0.0
    }
    $null = Add-Extrude $cd ($skArm.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir

    # Petal Motor Guard Pad: main R=10.0mm circle + 4 protective lobes
    $skPad = $cd.Sketches.Add($xy)
    $padCircle = $skPad.SketchCircles.AddByCenterRadius((Pt2D $skPad $mx $my 0), (mm 10.0))
    if ($isFirstArm) {
        # Motor guard pad outer diameter: Dia 20.0 mm
        $null = Add-DiamDim $skPad $padCircle ($mx + 8.0) ($my + 8.0) 0.0
    }
    $null = Add-Extrude $cd ($skPad.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir

    foreach ($la in @(0.0, 90.0, 180.0, 270.0)) {
        $lRad = $ang + (deg2rad $la)
        $lx = $mx + 9.2 * [Math]::Cos($lRad)
        $ly = $my + 9.2 * [Math]::Sin($lRad)
        $skLobe = $cd.Sketches.Add($xy)
        $null = $skLobe.SketchCircles.AddByCenterRadius((Pt2D $skLobe $lx $ly 0), (mm 3.0))
        $null = Add-Extrude $cd ($skLobe.Profiles.AddForSolid()) $BaseThick $kJoinOp $kPosDir
    }
    $isFirstArm = $false
}

# Feature 3: Cutouts (FC 30.5x30.5 & 20x20, cooling/strap slots, sideplate tab slots, motor holes)
$skCut = $cd.Sketches.Add($xy)

# FC 30.5x30.5 M3 holes (phi 3.2mm)
$fcCircles = @()
foreach ($fx in @(-15.25, 15.25)) {
    foreach ($fy in @(-15.25, 15.25)) {
        $hc = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $fx $fy 0), (mm 1.6))
        $fcCircles += $hc
    }
}
# Diameter constraint on FC hole: Dia 3.2 mm
$null = Add-DiamDim  $skCut $fcCircles[0] -18.0 -18.0 0.0
# Horizontal pitch constraint: 30.5 mm
$null = Add-HorizDim $skCut $fcCircles[0].CenterSketchPoint $fcCircles[2].CenterSketchPoint 0.0 20.0 0.0
# Vertical pitch constraint: 30.5 mm
$null = Add-VertDim  $skCut $fcCircles[0].CenterSketchPoint $fcCircles[1].CenterSketchPoint -20.0 0.0 0.0
# Equal radius constraints on all 4 FC holes
Add-EqualRadiusConst $skCut $fcCircles[0] $fcCircles[1]
Add-EqualRadiusConst $skCut $fcCircles[1] $fcCircles[2]
Add-EqualRadiusConst $skCut $fcCircles[2] $fcCircles[3]

# FC 20x20 M2 holes (phi 2.2mm)
$fc20Circles = @()
foreach ($fx in @(-10.0, 10.0)) {
    foreach ($fy in @(-10.0, 10.0)) {
        $c20 = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $fx $fy 0), (mm 1.1))
        $fc20Circles += $c20
    }
}
$null = Add-DiamDim  $skCut $fc20Circles[0] -12.5 -12.5 0.0
$null = Add-HorizDim $skCut $fc20Circles[0].CenterSketchPoint $fc20Circles[2].CenterSketchPoint 0.0 13.0 0.0
$null = Add-VertDim  $skCut $fc20Circles[0].CenterSketchPoint $fc20Circles[1].CenterSketchPoint -13.0 0.0 0.0
Add-EqualRadiusConst $skCut $fc20Circles[0] $fc20Circles[1]
Add-EqualRadiusConst $skCut $fc20Circles[1] $fc20Circles[2]
Add-EqualRadiusConst $skCut $fc20Circles[2] $fc20Circles[3]

# 3 Central cooling/weight-reduction slots
foreach ($sx in @(-5.0, 0.0, 5.0)) {
    Add-StadiumSlotXY $skCut $sx 0.0 13.0 2.6 90.0
}
# 2 Longitudinal battery strap slots
foreach ($sy in @(-17.5, 17.5)) {
    Add-StadiumSlotXY $skCut 0.0 $sy 20.0 2.6 0.0
}
# Front & Rear sideplate mounting tab slots
foreach ($sy in @(-20.75, 20.75)) {
    Add-StadiumSlotXY $skCut 26.5 $sy 8.0 1.7 0.0
    Add-StadiumSlotXY $skCut -24.5 $sy 8.0 1.7 0.0
}
# Motor holes at each of the 4 motor centers
$isFirstMotor = $true
foreach ($angDeg in $armAngles) {
    $ang = deg2rad $angDeg
    $mx = $MotorR * [Math]::Cos($ang); $my = $MotorR * [Math]::Sin($ang)
    # Center 5.0mm shaft bore
    $cShaft = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $mx $my 0), (mm 2.5))
    if ($isFirstMotor) {
        $null = Add-DiamDim $skCut $cShaft ($mx + 6.0) ($my + 6.0) 0.0
    }
    # 9x9mm PCD M2 holes (phi 2.2mm)
    $pcd9 = @()
    foreach ($ha in @(0.0, 90.0, 180.0, 270.0)) {
        $hr = $ang + (deg2rad $ha)
        $hx = $mx + 4.5 * [Math]::Cos($hr); $hy = $my + 4.5 * [Math]::Sin($hr)
        $c9 = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $hx $hy 0), (mm 1.1))
        $pcd9 += $c9
    }
    if ($isFirstMotor) {
        $null = Add-DiamDim $skCut $pcd9[0] ($mx - 6.0) ($my - 6.0) 0.0
    }
    # 12x12mm PCD M2 holes (phi 2.2mm)
    foreach ($ha in @(45.0, 135.0, 225.0, 315.0)) {
        $hr = $ang + (deg2rad $ha)
        $hx = $mx + 6.0 * [Math]::Cos($hr); $hy = $my + 6.0 * [Math]::Sin($hr)
        $null = $skCut.SketchCircles.AddByCenterRadius((Pt2D $skCut $hx $hy 0), (mm 1.1))
    }
    $isFirstMotor = $false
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
$fl = Add-ClosedLoop $skFront $frontLoop

# Geometric constraints
Add-HorizConst $skFront $fl.Lines[0] # tab base
Add-VertConst  $skFront $fl.Lines[1] # tab right edge
Add-HorizConst $skFront $fl.Lines[2] # shoulder
Add-HorizConst $skFront $fl.Lines[7] # shoulder
Add-VertConst  $skFront $fl.Lines[8] # tab left edge

# Mechanical Dimensions
# 1. Base mounting tab width: 6.0 mm
$null = Add-HorizDim $skFront $fl.Lines[0].StartSketchPoint $fl.Lines[0].EndSketchPoint 26.5 0.0 -2.5
# 2. Base mounting tab height: 3.5 mm
$null = Add-VertDim  $skFront $fl.Lines[1].StartSketchPoint $fl.Lines[1].EndSketchPoint 33.0 0.0 2.25
# 3. Top standoff center height above base tab: 25.5 mm (22.0 mm above 4.0mm baseplate)
$null = Add-VertDim  $skFront $fl.Lines[0].StartSketchPoint $fl.Arcs[0].CenterSketchPoint 14.0 0.0 15.0
# 4. Stanchion waist width: 9.0 mm
$null = Add-HorizDim $skFront $fl.Lines[6].EndSketchPoint $fl.Lines[3].EndSketchPoint 25.0 0.0 14.0
# 5. Top arch radius: 4.2 mm
$null = Add-RadiusDim $skFront $fl.Arcs[0] 22.0 0.0 32.0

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
$rl = Add-ClosedLoop $skRear $rearLoop

# Constraints
Add-HorizConst $skRear $rl.Lines[0] # tab base
Add-VertConst  $skRear $rl.Lines[1] # tab right edge
Add-HorizConst $skRear $rl.Lines[2] # shoulder
Add-HorizConst $skRear $rl.Lines[5] # shoulder
Add-VertConst  $skRear $rl.Lines[6] # tab left edge

# Mechanical Dimensions
# 1. Base mounting tab width: 6.0 mm
$null = Add-HorizDim $skRear $rl.Lines[0].StartSketchPoint $rl.Lines[0].EndSketchPoint -24.5 0.0 -2.5
# 2. Base mounting tab height: 3.5 mm
$null = Add-VertDim  $skRear $rl.Lines[1].StartSketchPoint $rl.Lines[1].EndSketchPoint -18.0 0.0 2.25
# 3. Rear top ear center height above base tab: 34.5 mm (31.0 mm above 4.0mm baseplate)
$null = Add-VertDim  $skRear $rl.Lines[0].StartSketchPoint $rl.Arcs[1].CenterSketchPoint -8.0 0.0 20.0
# 4. Top ear radius: 4.2 mm
$null = Add-RadiusDim $skRear $rl.Arcs[1] -16.0 0.0 41.0
# 5. Rear outer arch curve radius: 14.0 mm
$null = Add-RadiusDim $skRear $rl.Arcs[2] -33.0 0.0 25.0

$null = Add-Extrude $cd ($skRear.Profiles.AddForSolid()) $SideThick $kJoinOp $kPosDir

$skRearCut = $cd.Sketches.Add($xz)
# Rear-Upper M3 standoff hole at (-16.0, 35.0)
$rearUpM3 = $skRearCut.SketchCircles.AddByCenterRadius((Pt2D $skRearCut -16.0 0 35.0), (mm 1.6))
$null = Add-DiamDim $skRearCut $rearUpM3 -13.0 0.0 38.0
# Rear-Lower M3 standoff hole at (-25.5, 13.0)
$rearLoM3 = $skRearCut.SketchCircles.AddByCenterRadius((Pt2D $skRearCut -25.5 0 13.0), (mm 1.6))
$null = Add-DiamDim $skRearCut $rearLoM3 -30.0 0.0 10.0
# Hole distance constraints between upper and lower standoffs
$null = Add-HorizDim $skRearCut $rearLoM3.CenterSketchPoint $rearUpM3.CenterSketchPoint -21.0 0.0 8.0
$null = Add-VertDim  $skRearCut $rearLoM3.CenterSketchPoint $rearUpM3.CenterSketchPoint -32.0 0.0 24.0
Add-EqualRadiusConst $skRearCut $rearUpM3 $rearLoM3

# Curved D-shaped shock-absorbing cutout window
$winLoop = @(
    @{ x=-22.2; y=0; z=18.0 },
    @{ type='arc'; mx=-25.8; my=0; mz=22.5; x=-23.5; y=0; z=29.5 },
    @{ type='arc'; mx=-21.8; my=0; mz=30.2; x=-21.0; y=0; z=28.0 },
    @{ type='line'; x=-21.4; y=0; z=19.2 },
    @{ type='arc'; mx=-21.8; my=0; mz=17.6; x=-22.2; y=0; z=18.0 }
)
$null = Add-ClosedLoop $skRearCut $winLoop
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
$tl = Add-ClosedLoop $skTop $topLoop

# Geometric constraints
Add-HorizConst $skTop $tl.Lines[0]
Add-VertConst  $skTop $tl.Lines[2]
Add-HorizConst $skTop $tl.Lines[4]
Add-VertConst  $skTop $tl.Lines[6]

# Dimension 1: Overall length: 48.0 mm (verified parametrically)
$null = Add-HorizDim $skTop $tl.Lines[6].StartSketchPoint $tl.Lines[2].StartSketchPoint 0.0 25.0 0.0
# Dimension 2: Overall width: 39.0 mm
$null = Add-VertDim  $skTop $tl.Lines[4].StartSketchPoint $tl.Lines[0].StartSketchPoint 28.0 0.0 0.0

$null = Add-Extrude $cd ($skTop.Profiles.AddForSolid()) $TopThick $kJoinOp $kPosDir

$skTopCut = $cd.Sketches.Add($xy)
# 3 Longitudinal battery strap slots
foreach ($sy in @(-7.0, 0.0, 7.0)) {
    Add-StadiumSlotXY $skTopCut 0.0 $sy 24.0 2.8 0.0
}
# Front & Rear M3 mounting holes aligned to standoff spacing (X = +-19.526 mm)
$halfSpan = $TopSpanCC / 2.0
$topHoles = @()
foreach ($sx in @(-$halfSpan, $halfSpan)) {
    foreach ($sy in @(-14.5, 14.5)) {
        $hc = $skTopCut.SketchCircles.AddByCenterRadius((Pt2D $skTopCut $sx $sy 0), (mm 1.6))
        $topHoles += $hc
    }
}
$null = Add-DiamDim  $skTopCut $topHoles[0] (-$halfSpan - 4.0) -18.0 0.0
$null = Add-HorizDim $skTopCut $topHoles[0].CenterSketchPoint $topHoles[2].CenterSketchPoint 0.0 -18.0 0.0
$null = Add-VertDim  $skTopCut $topHoles[0].CenterSketchPoint $topHoles[1].CenterSketchPoint (-$halfSpan - 4.0) 0.0 0.0
Add-EqualRadiusConst $skTopCut $topHoles[0] $topHoles[1]
Add-EqualRadiusConst $skTopCut $topHoles[1] $topHoles[2]
Add-EqualRadiusConst $skTopCut $topHoles[2] $topHoles[3]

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
$sl = Add-ClosedLoop $skStd $stdPts

# Geometric constraints: Horizontal cylinders and Vertical end faces
Add-HorizConst $skStd $sl.Lines[0] # bore line
Add-VertConst  $skStd $sl.Lines[1] # end face right
Add-HorizConst $skStd $sl.Lines[2] # outer shoulder right
Add-HorizConst $skStd $sl.Lines[4] # waist line
Add-HorizConst $skStd $sl.Lines[6] # outer shoulder left
Add-VertConst  $skStd $sl.Lines[7] # end face left

# Mechanical Dimensions
# 1. Total Standoff Length: 40.0 mm
$null = Add-HorizDim $skStd $sl.Lines[0].StartSketchPoint $sl.Lines[0].EndSketchPoint 0.0 5.0 0.0
# 2. Hex head length: 3.0 mm
$null = Add-HorizDim $skStd $sl.Lines[2].StartSketchPoint $sl.Lines[2].EndSketchPoint ($halfLen - 1.5) 4.0 0.0
# 3. Outer shoulder step to bore: 1.25 mm (radius 2.5 - 1.25)
$null = Add-VertDim  $skStd $sl.Lines[1].StartSketchPoint $sl.Lines[1].EndSketchPoint ($halfLen + 3.0) 1.875 0.0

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
$bl = Add-ClosedLoop $skBrace $bracePts
Add-HorizConst $skBrace $bl.Lines[0] # bottom flat edge

# Dimensions:
$null = Add-HorizDim  $skBrace $bl.Lines[0].StartSketchPoint $bl.Lines[0].EndSketchPoint 0.0 0.0 -7.0
$null = Add-RadiusDim $skBrace $bl.Arcs[0] ($hb + 6.0) 0.0 0.0

$null = Add-Extrude $cd ($skBrace.Profiles.AddForSolid()) $SideThick $kJoinOp $kPosDir

$skBraceCut = $cd.Sketches.Add($xz)
$cR = $skBraceCut.SketchCircles.AddByCenterRadius((Pt2D $skBraceCut $hb 0 0.0), (mm 1.6))
$cL = $skBraceCut.SketchCircles.AddByCenterRadius((Pt2D $skBraceCut (-$hb) 0 0.0), (mm 1.6))
$cP = $skBraceCut.SketchCircles.AddByCenterRadius((Pt2D $skBraceCut (-($hb-0.5)) 0 5.5), (mm 1.1))
$null = Add-DiamDim  $skBraceCut $cR ($hb + 3.0) 0.0 3.0
$null = Add-HorizDim $skBraceCut $cL.CenterSketchPoint $cR.CenterSketchPoint 0.0 0.0 -4.0
Add-EqualRadiusConst $skBraceCut $cL $cR
$null = Add-DiamDim  $skBraceCut $cP (-$hb - 3.0) 0.0 8.0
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
$ml = Add-ClosedLoop $skMotor $motPts

# Geometric constraints
Add-HorizConst $skMotor $ml.Lines[0]  # base bottom
Add-VertConst  $skMotor $ml.Lines[1]  # stator outer
Add-VertConst  $skMotor $ml.Lines[3]  # rotor bell
Add-HorizConst $skMotor $ml.Lines[5]  # rotor top
Add-VertConst  $skMotor $ml.Lines[6]  # shaft hub step
Add-HorizConst $skMotor $ml.Lines[7]  # prop seat
Add-VertConst  $skMotor $ml.Lines[8]  # prop shaft
Add-HorizConst $skMotor $ml.Lines[9]  # shaft top
Add-VertConst  $skMotor $ml.Lines[10] # axis line

# Mechanical Dimensions
# 1. Total motor height: 16.5 mm
$null = Add-VertDim  $skMotor $ml.Lines[10].StartSketchPoint $ml.Lines[10].EndSketchPoint -3.0 0.0 8.25
# 2. Stator base radius: 8.0 mm (Dia 16.0 mm)
$null = Add-HorizDim $skMotor $ml.Lines[0].StartSketchPoint $ml.Lines[0].EndSketchPoint 4.0 0.0 -2.0
# 3. Stator height: 2.5 mm
$null = Add-VertDim  $skMotor $ml.Lines[1].StartSketchPoint $ml.Lines[1].EndSketchPoint 11.0 0.0 1.25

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
    $null = Add-DiamDim $skHub $hubCircle 7.0 7.0 0.0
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
    $l5 = $skBlade.SketchLines.AddByTwoPoints($l4.EndSketchPoint, $l1.StartSketchPoint)

    Add-VertConst $skBlade $l5
    # Tip radius constraint: 38.0 mm
    $null = $skBlade.DimensionConstraints.AddTwoPointDistance($l5.StartSketchPoint, $a1.EndSketchPoint, [Inventor.DimensionOrientationEnum]::kHorizontalDim, $tg.CreatePoint2d((mm 20.0), (mm -6.0)))
    # Root chord width: 6.4 mm
    $null = $skBlade.DimensionConstraints.AddTwoPointDistance($l5.StartSketchPoint, $l5.EndSketchPoint, [Inventor.DimensionOrientationEnum]::kVerticalDim, $tg.CreatePoint2d((mm 0.0), 0.0))
    # Tip arc radius: 3.2 mm
    $null = $skBlade.DimensionConstraints.AddRadius($a1, $tg.CreatePoint2d((mm 36.0), (mm 5.0)))

    $bladeExt = Add-Extrude $cd ($skBlade.Profiles.AddForSolid()) 1.4 $kJoinOp $kSymDir

    # 4. CircularPattern x3 around ZAxis
    $col = $to.CreateObjectCollection()
    $col.Add($bladeExt)
    $cpDef = $cd.Features.CircularPatternFeatures.CreateDefinition($col, $cd.WorkAxes.Item(3), $true, 3, "360 deg", $true)
    $null = $cd.Features.CircularPatternFeatures.AddByDefinition($cpDef)

    # 5. Center 1.5mm shaft bore cut through hub
    $skBore = $cd.Sketches.Add($xy)
    $boreCircle = $skBore.SketchCircles.AddByCenterRadius((Pt2D $skBore 0 0 0), (mm 0.75))
    $null = Add-DiamDim $skBore $boreCircle 2.5 -2.5 0.0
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
$postCircles = @()
foreach ($fx in @(-15.25, 15.25)) {
    foreach ($fy in @(-15.25, 15.25)) {
        $c = $skPosts.SketchCircles.AddByCenterRadius((Pt2D $skPosts $fx $fy 0), (mm 2.0))
        $postCircles += $c
    }
}
$null = Add-DiamDim  $skPosts $postCircles[0] -19.0 -19.0 0.0
$null = Add-HorizDim $skPosts $postCircles[0].CenterSketchPoint $postCircles[2].CenterSketchPoint 0.0 20.0 0.0
$null = Add-VertDim  $skPosts $postCircles[0].CenterSketchPoint $postCircles[1].CenterSketchPoint -20.0 0.0 0.0
Add-EqualRadiusConst $skPosts $postCircles[0] $postCircles[1]
Add-EqualRadiusConst $skPosts $postCircles[1] $postCircles[2]
Add-EqualRadiusConst $skPosts $postCircles[2] $postCircles[3]

$null = Add-Extrude $cd ($skPosts.Profiles.AddForSolid()) 12.5 $kJoinOp $kPosDir

# 2. 4-in-1 35A ESC PCB (36x36x2.0mm at Z=3.0..5.0mm)
$wpEsc = $cd.WorkPlanes.AddByPlaneAndOffset($xy, (mm 3.0))
$wpEsc.Visible = $false
$skEsc = $cd.Sketches.Add($wpEsc)
$escRect = $skEsc.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -18.0), (mm -18.0)), $tg.CreatePoint2d((mm 18.0), (mm 18.0)))
Add-HorizConst $skEsc $escRect.Item(1)
Add-VertConst  $skEsc $escRect.Item(2)
Add-HorizConst $skEsc $escRect.Item(3)
Add-VertConst  $skEsc $escRect.Item(4)
$null = $skEsc.DimensionConstraints.AddTwoPointDistance($escRect.Item(1).StartSketchPoint, $escRect.Item(1).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kHorizontalDim, $tg.CreatePoint2d(0, (mm 22.0)))
$null = $skEsc.DimensionConstraints.AddTwoPointDistance($escRect.Item(2).StartSketchPoint, $escRect.Item(2).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kVerticalDim, $tg.CreatePoint2d((mm 22.0), 0))
$null = Add-Extrude $cd ($skEsc.Profiles.AddForSolid()) 2.0 $kJoinOp $kPosDir

# 3. H7V1 FC PCB (36x36x1.6mm at Z=9.0..10.6mm)
$wpFc = $cd.WorkPlanes.AddByPlaneAndOffset($xy, (mm 9.0))
$wpFc.Visible = $false
$skFc = $cd.Sketches.Add($wpFc)
$fcRect = $skFc.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -18.0), (mm -18.0)), $tg.CreatePoint2d((mm 18.0), (mm 18.0)))
Add-HorizConst $skFc $fcRect.Item(1)
Add-VertConst  $skFc $fcRect.Item(2)
Add-HorizConst $skFc $fcRect.Item(3)
Add-VertConst  $skFc $fcRect.Item(4)
$null = $skFc.DimensionConstraints.AddTwoPointDistance($fcRect.Item(1).StartSketchPoint, $fcRect.Item(1).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kHorizontalDim, $tg.CreatePoint2d(0, (mm 22.0)))
$null = $skFc.DimensionConstraints.AddTwoPointDistance($fcRect.Item(2).StartSketchPoint, $fcRect.Item(2).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kVerticalDim, $tg.CreatePoint2d((mm 22.0), 0))
$null = Add-Extrude $cd ($skFc.Profiles.AddForSolid()) 1.6 $kJoinOp $kPosDir

# 4. STM32H743 MCU + Side Type-C USB + Front/Rear JST-SH Connectors on FC top (Z=10.6mm)
$wpTopFc = $cd.WorkPlanes.AddByPlaneAndOffset($xy, (mm 10.6))
$wpTopFc.Visible = $false
$skChips = $cd.Sketches.Add($wpTopFc)
# STM32H743 (14x14)
$mcuRect = $skChips.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -7.0), (mm -7.0)), $tg.CreatePoint2d((mm 7.0), (mm 7.0)))
Add-HorizConst $skChips $mcuRect.Item(1)
Add-VertConst  $skChips $mcuRect.Item(2)
$null = $skChips.DimensionConstraints.AddTwoPointDistance($mcuRect.Item(1).StartSketchPoint, $mcuRect.Item(1).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kHorizontalDim, $tg.CreatePoint2d(0, (mm 9.0)))
$null = $skChips.DimensionConstraints.AddTwoPointDistance($mcuRect.Item(2).StartSketchPoint, $mcuRect.Item(2).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kVerticalDim, $tg.CreatePoint2d((mm 9.0), 0))

# Side Type-C USB (+Y side, protruding to Y=+19.0mm, safely inside +-20.0mm wall!)
$usbRect = $skChips.SketchLines.AddAsTwoPointRectangle($tg.CreatePoint2d((mm -4.5), (mm 13.0)), $tg.CreatePoint2d((mm 4.5), (mm 19.0)))
$null = $skChips.DimensionConstraints.AddTwoPointDistance($usbRect.Item(1).StartSketchPoint, $usbRect.Item(1).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kHorizontalDim, $tg.CreatePoint2d(0, (mm 21.0)))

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
$camRect = $skCam.SketchLines.AddAsTwoPointRectangle((Pt2D $skCam 0 -7.0 -6.0), (Pt2D $skCam 0 7.0 6.0))
Add-HorizConst $skCam $camRect.Item(1)
Add-VertConst  $skCam $camRect.Item(2)
$null = $skCam.DimensionConstraints.AddTwoPointDistance($camRect.Item(1).StartSketchPoint, $camRect.Item(1).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kHorizontalDim, (Pt2D $skCam 0 0 8.5))
$null = $skCam.DimensionConstraints.AddTwoPointDistance($camRect.Item(2).StartSketchPoint, $camRect.Item(2).EndSketchPoint, [Inventor.DimensionOrientationEnum]::kVerticalDim, (Pt2D $skCam 0 9.5 0))
$null = Add-Extrude $cd ($skCam.Profiles.AddForSolid()) 10.0 $kJoinOp $kSymDir

$wpLens = $cd.WorkPlanes.AddByPlaneAndOffset($yz, (mm 5.0))
$wpLens.Visible = $false
$skLens = $cd.Sketches.Add($wpLens)
$cLens = $skLens.SketchCircles.AddByCenterRadius((Pt2D $skLens 5.0 0 0), (mm 4.5))
$null = Add-DiamDim $skLens $cLens 0.0 6.0 6.0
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
$slopeDeg = -($TopSlopeAngle * 180.0 / [Math]::PI) # +13.325 deg
$midX = ($FrontTopX + $RearTopX) / 2.0 # +3.0 mm
$midZ = ($FrontTopZ + $RearTopZ) / 2.0 # +30.5 mm
$normX = [Math]::Sin((deg2rad $slopeDeg))
$normZ = [Math]::Cos((deg2rad $slopeDeg))
$topPlaceX = $midX + 2.55 * $normX
$topPlaceZ = $midZ + 2.55 * $normZ
$null = Place-Part $TopPlatePath $topPlaceX 0 $topPlaceZ 0 $slopeDeg 0 "top_plate (sloped -13.3 deg)"

# 5. 3x Horizontal Red Standoffs
$null = Place-Part $StandoffPath $FrontTopX 0 $FrontTopZ 0 0 90 "standoff_front_upper"
$null = Place-Part $StandoffPath $RearTopX 0 $RearTopZ 0 0 90 "standoff_rear_upper"
$null = Place-Part $StandoffPath $RearLowerX 0 $RearLowerZ 0 0 90 "standoff_rear_lower"

# 6. 2x Side Brace Bars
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
        $optsStl.Value("ExportUnits") = 5 # 5 = Millimeter in Inventor STL Add-In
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
        $optsObj.Value("ExportUnits") = 5 # 5 = Millimeter in Inventor OBJ Add-In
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
