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

    # Draw a rectangle
    $p1 = $sk.SketchPoints.Add($tg.CreatePoint2d(0, 0))
    $p2 = $sk.SketchPoints.Add($tg.CreatePoint2d(4, 0))
    $p3 = $sk.SketchPoints.Add($tg.CreatePoint2d(4, 2))
    $p4 = $sk.SketchPoints.Add($tg.CreatePoint2d(0, 2))

    $l1 = $sk.SketchLines.AddByTwoPoints($p1, $p2)
    $l2 = $sk.SketchLines.AddByTwoPoints($p2, $p3)
    $l3 = $sk.SketchLines.AddByTwoPoints($p3, $p4)
    $l4 = $sk.SketchLines.AddByTwoPoints($p4, $p1)

    # Add geometric constraints safely
    $gc = $sk.GeometricConstraints
    $null = $gc.AddHorizontal($l1)
    $null = $gc.AddVertical($l2)
    $null = $gc.AddHorizontal($l3)
    $null = $gc.AddVertical($l4)

    # Add dimension constraints
    $dc = $sk.DimensionConstraints
    $dimW = $dc.AddTwoPointDistance($p1, $p2, [int][Inventor.DimensionOrientationEnum]::kHorizontalDim, $tg.CreatePoint2d(2, -1))
    $dimH = $dc.AddTwoPointDistance($p2, $p3, [int][Inventor.DimensionOrientationEnum]::kVerticalDim, $tg.CreatePoint2d(5, 1))

    Write-Host "Success! GeometricConstraints count: $($gc.Count), DimensionConstraints count: $($dc.Count)"
    Write-Host "Before edit: dimW = $($dimW.Parameter.ModelValue * 10) mm, dimH = $($dimH.Parameter.ModelValue * 10) mm"

    # Now edit dimension parameter to 50mm (5cm)
    $dimW.Parameter.Value = 5.0
    $doc.Update2($true)
    Write-Host "After edit: dimW = $($dimW.Parameter.ModelValue * 10) mm"

    $doc.Close($true)
} finally {
    $inv.Quit()
}
