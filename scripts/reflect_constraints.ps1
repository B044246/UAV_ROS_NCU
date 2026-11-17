$ErrorActionPreference = "Stop"
Add-Type -Path "D:\Inventor 2026\Bin\Public Assemblies\v30.1\Autodesk.Inventor.Interop.dll"

$inv = New-Object -ComObject Inventor.Application
$inv.Visible = $false
$inv.SilentOperation = $true

try {
    $doc = $inv.Documents.Add([int][Inventor.DocumentTypeEnum]::kPartDocumentObject, "", $true)
    $cd = $doc.ComponentDefinition
    $sk = $cd.Sketches.Add($cd.WorkPlanes.Item(3))
    
    Write-Host "--- GeometricConstraints Methods ---"
    Get-Member -InputObject $sk.GeometricConstraints | Where-Object { $_.MemberType -eq 'Method' } | Select-Object -ExpandProperty Name | Sort-Object
    
    Write-Host "`n--- DimensionConstraints Methods ---"
    Get-Member -InputObject $sk.DimensionConstraints | Where-Object { $_.MemberType -eq 'Method' } | Select-Object -ExpandProperty Name | Sort-Object
    
    $doc.Close($true)
} finally {
    $inv.Quit()
}
