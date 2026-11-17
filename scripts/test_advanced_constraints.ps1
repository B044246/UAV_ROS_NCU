$ErrorActionPreference = "Stop"
Add-Type -Path "D:\Inventor 2026\Bin\Public Assemblies\v30.1\Autodesk.Inventor.Interop.dll"

$inv = New-Object -ComObject Inventor.Application
$inv.Visible = $false
$inv.SilentOperation = $true

try {
    $doc = $inv.Documents.Add([int][Inventor.DocumentTypeEnum]::kPartDocumentObject, "", $true)
    $cd = $doc.ComponentDefinition
    $xy = $cd.WorkPlanes.Item(3)
    $sk = $cd.Sketches.Add($xy)
    $tg = $inv.TransientGeometry
    $gc = $sk.GeometricConstraints
    $dc = $sk.DimensionConstraints

    function mm([double]$v) { return $v * 0.1 }

    # Draw test lines and circles
    $p1 = $sk.SketchPoints.Add($tg.CreatePoint2d((mm 0), (mm 0)))
    $p2 = $sk.SketchPoints.Add($tg.CreatePoint2d((mm 50), (mm 0)))
    $p3 = $sk.SketchPoints.Add($tg.CreatePoint2d((mm 50), (mm 30)))
    $p4 = $sk.SketchPoints.Add($tg.CreatePoint2d((mm 0), (mm 30)))

    $l1 = $sk.SketchLines.AddByTwoPoints($p1, $p2)
    $l2 = $sk.SketchLines.AddByTwoPoints($p2, $p3)
    $l3 = $sk.SketchLines.AddByTwoPoints($p3, $p4)
    $l4 = $sk.SketchLines.AddByTwoPoints($p4, $p1)

    # Test Geometric Constraints
    $null = $gc.AddHorizontal($l1)
    $null = $gc.AddVertical($l2)
    $null = $gc.AddHorizontal($l3)
    $null = $gc.AddVertical($l4)

    # Test Dimension Constraints with clean text placement
    $kHoriz = [int][Inventor.DimensionOrientationEnum]::kHorizontalDim
    $kVert  = [int][Inventor.DimensionOrientationEnum]::kVerticalDim

    $dimW = $dc.AddTwoPointDistance($p1, $p2, $kHoriz, $tg.CreatePoint2d((mm 25), (mm -10)))
    $dimH = $dc.AddTwoPointDistance($p2, $p3, $kVert, $tg.CreatePoint2d((mm 60), (mm 15)))

    # Draw two circles for hole pitch and diameter test
    $c1 = $sk.SketchCircles.AddByCenterRadius($tg.CreatePoint2d((mm 15), (mm 15)), (mm 1.5))
    $c2 = $sk.SketchCircles.AddByCenterRadius($tg.CreatePoint2d((mm 35), (mm 15)), (mm 1.5))

    # Add diameter constraint
    $dimDia = $dc.AddDiameter($c1, $tg.CreatePoint2d((mm 10), (mm 20)))

    # Add distance between circle centers (horizontal pitch)
    $dimPitch = $dc.AddTwoPointDistance($c1.CenterSketchPoint, $c2.CenterSketchPoint, $kHoriz, $tg.CreatePoint2d((mm 25), (mm 22)))

    # Equal radius constraint on circle radii
    $null = $gc.AddEqualRadius($c1, $c2)

    Write-Host "Success! GeometricConstraints count: $($gc.Count), DimensionConstraints count: $($dc.Count)"
    Write-Host "DimW: $($dimW.Parameter.ModelValue * 10) mm"
    Write-Host "DimH: $($dimH.Parameter.ModelValue * 10) mm"
    Write-Host "DimDia: $($dimDia.Parameter.ModelValue * 10) mm"
    Write-Host "DimPitch: $($dimPitch.Parameter.ModelValue * 10) mm"

    $doc.Update2($true)
    $doc.Close($true)
} finally {
    $inv.Quit()
}
