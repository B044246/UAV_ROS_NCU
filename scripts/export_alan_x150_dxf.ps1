# ==============================================================================
# Autodesk Inventor 2026 2D CNC DXF Exporter for SDMODEL ALAN X150 V5
# Extracts exact analytical B-Rep edges (LINE, CIRCLE, ARC) from the primary
# planar face of each native .ipt carbon-fiber plate at 1:1 millimeter scale:
#   - baseplate_4mm.dxf         (4.0 mm CFRP, XY plane, Qty 1)
#   - top_plate.dxf             (2.0 mm CFRP, XY plane, Qty 1)
#   - front_stanchions.dxf      (1.5 mm CFRP, XZ plane, Qty 2)
#   - rear_arch_sideplates.dxf  (1.5 mm CFRP, XZ plane, Qty 2)
#   - side_brace_bars.dxf       (1.5 mm CFRP, XZ plane, Qty 2)
# ==============================================================================
param(
    [string]$OutDir = "D:\uav_ros_ncu\cad_models\dxf"
)

$ErrorActionPreference = "Stop"
$InventorInteropPath = "D:\Inventor 2026\Bin\Public Assemblies\v30.1\Autodesk.Inventor.Interop.dll"
Add-Type -Path $InventorInteropPath

if (-not ("InvDxfHelper" -as [type])) {
    Add-Type -ReferencedAssemblies @($InventorInteropPath) -TypeDefinition @"
using System;
using System.Globalization;
using System.Text;
using Inventor;

public static class InvDxfHelper {
    private static void Project(Point pt, bool xyPlane, out double x, out double y) {
        x = pt.X * 10.0;
        y = (xyPlane ? pt.Y : pt.Z) * 10.0;
    }

    private static void UpdateBounds(double x, double y, ref double minX, ref double maxX, ref double minY, ref double maxY) {
        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
    }

    public static string ExportPlanarFaceDxf(object docObj, bool xyPlane,
        out double spanX, out double spanY, out int nLines, out int nCircles, out int nArcs) {
        var doc = (PartDocument)docObj;
        var body = doc.ComponentDefinition.SurfaceBodies[1];
        Face bestFace = null;
        double bestArea = -1.0;

        foreach (Face face in body.Faces) {
            if (face.SurfaceType != SurfaceTypeEnum.kPlaneSurface) continue;
            var plane = (Plane)face.Geometry;
            var nrm = plane.Normal;
            bool aligned = xyPlane ? (Math.Abs(nrm.Z) > 0.99) : (Math.Abs(nrm.Y) > 0.99);
            if (!aligned) continue;
            double area = face.Evaluator.Area;
            if (area > bestArea) {
                bestArea = area;
                bestFace = face;
            }
        }
        if (bestFace == null) {
            throw new InvalidOperationException("No aligned planar face found in " + doc.DisplayName);
        }

        var ic = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.Append("0\nSECTION\n2\nHEADER\n9\n`$INSUNITS\n70\n4\n0\nENDSEC\n");
        sb.Append("0\nSECTION\n2\nENTITIES\n");

        nLines = 0; nCircles = 0; nArcs = 0;
        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;

        foreach (EdgeLoop loop in bestFace.EdgeLoops) {
            string layer = loop.IsOuterEdgeLoop ? "OUTER_PROFILE" : "INNER_CUTOUTS";
            foreach (Edge edge in loop.Edges) {
                var gt = edge.GeometryType;
                if (gt == CurveTypeEnum.kLineSegmentCurve) {
                    var ls = (LineSegment)edge.Geometry;
                    double x1, y1, x2, y2;
                    Project(ls.StartPoint, xyPlane, out x1, out y1);
                    Project(ls.EndPoint, xyPlane, out x2, out y2);
                    UpdateBounds(x1, y1, ref minX, ref maxX, ref minY, ref maxY);
                    UpdateBounds(x2, y2, ref minX, ref maxX, ref minY, ref maxY);
                    sb.AppendFormat(ic, "0\nLINE\n8\n{0}\n10\n{1:F6}\n20\n{2:F6}\n30\n0.0\n11\n{3:F6}\n21\n{4:F6}\n31\n0.0\n",
                        layer, x1, y1, x2, y2);
                    nLines++;
                } else if (gt == CurveTypeEnum.kCircleCurve) {
                    var c = (Circle)edge.Geometry;
                    double cx, cy;
                    Project(c.Center, xyPlane, out cx, out cy);
                    double r = c.Radius * 10.0;
                    UpdateBounds(cx - r, cy - r, ref minX, ref maxX, ref minY, ref maxY);
                    UpdateBounds(cx + r, cy + r, ref minX, ref maxX, ref minY, ref maxY);
                    sb.AppendFormat(ic, "0\nCIRCLE\n8\n{0}\n10\n{1:F6}\n20\n{2:F6}\n30\n0.0\n40\n{3:F6}\n",
                        layer, cx, cy, r);
                    nCircles++;
                } else if (gt == CurveTypeEnum.kCircularArcCurve) {
                    var arc = (Arc3d)edge.Geometry;
                    double cx, cy, sx, sy, ex, ey, mx, my;
                    Project(arc.Center, xyPlane, out cx, out cy);
                    Project(arc.StartPoint, xyPlane, out sx, out sy);
                    Project(arc.EndPoint, xyPlane, out ex, out ey);
                    Project(edge.PointOnEdge, xyPlane, out mx, out my);
                    double r = arc.Radius * 10.0;
                    double ang1 = Math.Atan2(sy - cy, sx - cx) * 180.0 / Math.PI;
                    double ang2 = Math.Atan2(ey - cy, ex - cx) * 180.0 / Math.PI;
                    var nrm = arc.Normal;
                    bool flipArc = xyPlane ? (nrm.Z < 0) : (nrm.Y > 0);
                    if (flipArc) {
                        double tmp = ang1; ang1 = ang2; ang2 = tmp;
                    }
                    if (ang1 < 0) ang1 += 360.0;
                    if (ang2 < 0) ang2 += 360.0;
                    UpdateBounds(sx, sy, ref minX, ref maxX, ref minY, ref maxY);
                    UpdateBounds(ex, ey, ref minX, ref maxX, ref minY, ref maxY);
                    UpdateBounds(mx, my, ref minX, ref maxX, ref minY, ref maxY);
                    sb.AppendFormat(ic, "0\nARC\n8\n{0}\n10\n{1:F6}\n20\n{2:F6}\n30\n0.0\n40\n{3:F6}\n50\n{4:F6}\n51\n{5:F6}\n",
                        layer, cx, cy, r, ang1, ang2);
                    nArcs++;
                } else {
                    throw new NotSupportedException("Unsupported curve type: " + gt);
                }
            }
        }

        sb.Append("0\nENDSEC\n0\nEOF\n");
        spanX = maxX - minX;
        spanY = maxY - minY;
        return sb.ToString();
    }
}
"@
}

$PartsDir = "D:\uav_ros_ncu\cad_models\parts"
if (-not (Test-Path $OutDir)) {
    New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
}

$plates = @(
    @{ Name = "baseplate_4mm";        XY = $true;  ThicknessMm = 4.0; Qty = 1 },
    @{ Name = "top_plate";            XY = $true;  ThicknessMm = 2.0; Qty = 1 },
    @{ Name = "front_stanchions";     XY = $false; ThicknessMm = 1.5; Qty = 2 },
    @{ Name = "rear_arch_sideplates"; XY = $false; ThicknessMm = 1.5; Qty = 2 },
    @{ Name = "side_brace_bars";      XY = $false; ThicknessMm = 1.5; Qty = 2 }
)

Write-Host "============================================================================" -ForegroundColor Cyan
Write-Host "Exporting 1:1 mm 2D CNC DXF Profiles from Native .ipt B-Rep (Inventor 2026)" -ForegroundColor Cyan
Write-Host "============================================================================" -ForegroundColor Cyan

$inv = New-Object -ComObject Inventor.Application
$inv.Visible = $false
$inv.SilentOperation = $true

try {
    foreach ($p in $plates) {
        $iptPath = Join-Path $PartsDir "$($p.Name).ipt"
        $dxfPath = Join-Path $OutDir  "$($p.Name).dxf"
        if (-not (Test-Path $iptPath)) { throw "Missing part: $iptPath" }

        $doc = $inv.Documents.Open($iptPath, $false)
        [double]$spanX = 0; [double]$spanY = 0
        [int]$nLines = 0; [int]$nCircles = 0; [int]$nArcs = 0
        $dxfContent = [InvDxfHelper]::ExportPlanarFaceDxf($doc, $p.XY, [ref]$spanX, [ref]$spanY, [ref]$nLines, [ref]$nCircles, [ref]$nArcs)
        [System.IO.File]::WriteAllText($dxfPath, $dxfContent, [System.Text.UTF8Encoding]::new($false))
        $doc.Close($true)

        Write-Host ("  [PASS] {0,-22} ({1:F1}mm x{2}) | Span=({3:F2}x{4:F2}mm) | LINE={5,2} CIRCLE={6,2} ARC={7,2} -> {8}" -f `
            $p.Name, $p.ThicknessMm, $p.Qty, $spanX, $spanY, $nLines, $nCircles, $nArcs, $dxfPath) -ForegroundColor Green
    }
    Write-Host "ALL 5 CARBON FIBER 2D CNC DXF PROFILES EXPORTED SUCCESSFULLY!" -ForegroundColor Green
} finally {
    try { $inv.Quit() } catch {}
}
