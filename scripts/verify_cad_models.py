#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
UAV_ROS_NCU - SDMODEL ALAN X150 V5 + H7V1 CAD Deliverables Verification
=======================================================================
Validates all exported CAD deliverables in cad_models/:
1. Python AST syntax check
2. Existence and non-empty size of .iam, .step, .obj, .mtl, .stl, .glb and 11 .ipt parts
3. ISO 10303-21 STEP AP214 analytical B-Rep check (SI_UNIT MILLI, PLANE/CYLINDER, ZERO POLY_LOOP)
4. OBJ + MTL material consistency and 1:1 millimeter scale check
5. Binary STL millimeter scale check (~179.8 x 161.8 x 44.6 mm) and glTF/GLB header + meter scale check
"""

import os
import re
import sys
import struct
import py_compile

try:
    import trimesh
except ImportError:
    print("[ERROR] Missing trimesh package; install with: pip install trimesh")
    sys.exit(1)


def test_ast_syntax():
    print("=== [Test 1] Python AST Syntax Check ===")
    scripts_to_check = [
        "scripts/verify_cad_models.py",
    ]
    for s in scripts_to_check:
        py_compile.compile(os.path.abspath(s), doraise=True)
        print(f"  [PASS] AST Syntax OK: {s}")


def test_file_existence(cad_dir="cad_models"):
    print("\n=== [Test 2] Assembly & Native .ipt Parts Existence Check ===")
    required_assembly_files = [
        "alan_x150_h7v1_assembly.iam",
        "alan_x150_h7v1_assembly.step",
        "alan_x150_h7v1_assembly.obj",
        "alan_x150_h7v1_assembly.mtl",
        "alan_x150_h7v1_assembly.stl",
        "alan_x150_h7v1_assembly.glb",
    ]
    for f in required_assembly_files:
        fp = os.path.join(cad_dir, f)
        assert os.path.isfile(fp), f"Assembly file missing: {fp}"
        size = os.path.getsize(fp)
        assert size > 0, f"Assembly file is empty: {fp}"
        print(f"  [PASS] Assembly artifact present: {f} ({size:,} bytes)")

    required_parts = [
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
        "fpv_camera.ipt",
    ]
    parts_dir = os.path.join(cad_dir, "parts")
    assert os.path.isdir(parts_dir), f"Parts directory missing: {parts_dir}"
    for part in required_parts:
        fp = os.path.join(parts_dir, part)
        assert os.path.isfile(fp), f"Native Inventor part missing: {fp}"
        assert os.path.getsize(fp) > 0, f"Native Inventor part is empty: {fp}"
    print(f"  [PASS] All {len(required_parts)} native Inventor .ipt parts present in {parts_dir}")


def test_step_analytical(step_path):
    print(f"\n=== [Test 3] STEP Analytical B-Rep & Zero Triangle Check ({step_path}) ===")
    with open(step_path, "r", encoding="utf-8", errors="ignore") as f:
        content = f.read()

    assert "ISO-10303-21;" in content, "Missing ISO-10303-21 header"
    assert "END-ISO-10303-21;" in content, "Missing ISO end tag"
    assert "SI_UNIT(.MILLI.,.METRE.)" in content, "Missing millimeter SI_UNIT"
    assert "MANIFOLD_SOLID_BREP" in content, "Missing MANIFOLD_SOLID_BREP"

    poly_loops = len(re.findall(r"POLY_LOOP", content))
    brep_voids = len(re.findall(r"BREP_WITH_VOIDS", content))
    planes = len(re.findall(r"=PLANE\(", content))
    cylinders = len(re.findall(r"=CYLINDRICAL_SURFACE\(", content))
    cones = len(re.findall(r"=CONICAL_SURFACE\(", content))
    solids = len(re.findall(r"=MANIFOLD_SOLID_BREP\(", content))

    assert poly_loops == 0, f"STEP must have 0 POLY_LOOP triangle facets, found {poly_loops}"
    assert brep_voids == 0, f"STEP must have 0 BREP_WITH_VOIDS internal cavities, found {brep_voids}"
    assert solids == 11, f"Expected 11 MANIFOLD_SOLID_BREP solids (1 per unique .ipt), found {solids}"
    assert planes > 0 and cylinders > 0, "STEP missing analytical PLANE / CYLINDRICAL_SURFACE"
    print(f"  [PASS] Analytical STEP OK: {solids} solids (0 voids), {planes} planes, {cylinders} cylinders, {cones} cones, 0 POLY_LOOPs")


def test_obj_and_mtl(obj_path, mtl_path):
    print(f"\n=== [Test 4] Wavefront OBJ + MTL & 1:1 mm Scale Check ===")
    with open(mtl_path, "r", encoding="utf-8", errors="ignore") as f:
        mtl_content = f.read()
    materials = set(re.findall(r"newmtl\s+(\S+)", mtl_content))
    assert len(materials) > 0, "No materials defined in MTL"

    with open(obj_path, "r", encoding="utf-8", errors="ignore") as f:
        obj_content = f.read()
    used_materials = set(re.findall(r"usemtl\s+(\S+)", obj_content))
    for um in used_materials:
        assert um in materials, f"OBJ references undefined material in MTL: {um}"

    obj_mesh = trimesh.load(obj_path)
    ext = obj_mesh.extents
    assert ext[0] > 170.0 and ext[1] > 150.0 and 40.0 < ext[2] < 50.0, (
        f"OBJ extents not 1:1 mm scale (got {ext})"
    )
    print(f"  [PASS] OBJ + MTL OK: {len(used_materials)} materials, extents={ext.round(2).tolist()} mm")


def test_stl_and_glb(stl_path, glb_path):
    print(f"\n=== [Test 5] Binary STL (mm) & GLB (m) Format & Scale Check ===")
    with open(stl_path, "rb") as f:
        header = f.read(80)
        assert len(header) == 80, "STL header too short"
        num_triangles = struct.unpack("<I", f.read(4))[0]
        assert num_triangles > 0, "STL contains 0 triangles"

    stl_mesh = trimesh.load(stl_path)
    stl_ext = stl_mesh.extents
    assert stl_ext[0] > 170.0 and stl_ext[1] > 150.0 and 40.0 < stl_ext[2] < 50.0, (
        f"STL extents not 1:1 mm scale (got {stl_ext})"
    )
    print(f"  [PASS] Binary STL OK: {num_triangles:,} triangles, extents={stl_ext.round(2).tolist()} mm")

    with open(glb_path, "rb") as f:
        magic = f.read(4)
        assert magic == b"glTF", f"GLB magic header invalid: {magic}"
        version = struct.unpack("<I", f.read(4))[0]
        assert version == 2, f"GLB version is not 2: {version}"

    glb_mesh = trimesh.load(glb_path)
    glb_ext = glb_mesh.extents
    assert 0.17 < glb_ext[0] < 0.19 and 0.15 < glb_ext[1] < 0.175 and 0.04 < glb_ext[2] < 0.05, (
        f"GLB extents not glTF meter scale (got {glb_ext})"
    )
    print(f"  [PASS] GLB v{version} OK: extents={glb_ext.round(4).tolist()} m")


def test_cnc_dxf_and_tpu_mounts(cad_dir="cad_models"):
    print("\n=== [Test 6] 2D CNC DXF Profiles & 3D-Printable TPU Mounts Check ===")
    dxf_dir = os.path.join(cad_dir, "dxf")
    expected_dxfs = [
        "baseplate_4mm.dxf",
        "top_plate.dxf",
        "front_stanchions.dxf",
        "rear_arch_sideplates.dxf",
        "side_brace_bars.dxf",
    ]
    for df in expected_dxfs:
        dp = os.path.join(dxf_dir, df)
        assert os.path.isfile(dp), f"Missing CNC DXF: {dp}"
        with open(dp, "r", encoding="utf-8") as f:
            txt = f.read()
        assert "$INSUNITS\n70\n4" in txt, f"{df} missing mm $INSUNITS=4"
        assert "ENTITIES" in txt and "EOF" in txt, f"{df} invalid DXF structure"
        n_ent = len(re.findall(r"(?m)^(LINE|CIRCLE|ARC)$", txt))
        assert n_ent >= 10, f"{df} has too few geometric entities ({n_ent})"
        print(f"  [PASS] CNC DXF OK: {df} ({n_ent} analytical entities, mm)")

    tpu_dir = os.path.join(cad_dir, "tpu_mounts")
    expected_tpus = [
        "tpu_elrs_cap_mount.stl",
        "tpu_gps_compass_mount.stl",
        "tpu_flow_tof_mount.stl",
    ]
    for tf in expected_tpus:
        tp = os.path.join(tpu_dir, tf)
        assert os.path.isfile(tp), f"Missing TPU STL: {tp}"
        mesh = trimesh.load(tp)
        assert mesh.is_watertight, f"TPU STL not watertight: {tf}"
        assert mesh.volume > 1000.0, f"TPU STL volume too small: {tf} ({mesh.volume})"
        print(f"  [PASS] TPU STL OK: {tf} (watertight, vol={mesh.volume:,.1f} mm^3, ext={mesh.extents.round(2).tolist()} mm)")

    # Physical fit, clearance & level-compensation checks using manifold3d CSG
    import math
    import numpy as np
    import manifold3d as m3d

    def _as_manifold(stl_path):
        tm = trimesh.load(stl_path)
        m_obj = m3d.Mesh(
            vert_properties=np.asarray(tm.vertices, dtype=np.float32),
            tri_verts=np.asarray(tm.faces, dtype=np.uint32),
        )
        return tm, m3d.Manifold(m_obj)

    _, m_elrs = _as_manifold(os.path.join(tpu_dir, "tpu_elrs_cap_mount.stl"))
    assert len(m_elrs.decompose()) == 1, "tpu_elrs_cap_mount has disconnected bodies"
    cap_probe = m3d.Manifold.cylinder(24.0, 5.0, 5.0, circular_segments=48, center=True).translate([-10.0, 0.0, 7.9])
    sf_probe = m3d.Manifold.cylinder(36.0, 2.5, 2.5, circular_segments=48, center=True).rotate([90.0, 0.0, 0.0])
    ant_probe = m3d.Manifold.cylinder(36.0, 1.5, 1.5, circular_segments=48, center=True).rotate([90.0, 0.0, 0.0]).translate([-17.5, 0.0, 14.5])
    prop_l = m3d.Manifold.cylinder(7.0, 38.5, 38.5, circular_segments=64, center=True).translate([-27.533, 53.033, 6.0])
    prop_r = m3d.Manifold.cylinder(7.0, 38.5, 38.5, circular_segments=64, center=True).translate([-27.533, -53.033, 6.0])
    assert (m_elrs ^ cap_probe).volume() < 0.01, "tpu_elrs_cap_mount capacitor bore obstructed"
    assert (m_elrs ^ sf_probe).volume() < 0.01, "tpu_elrs_cap_mount standoff bore obstructed"
    assert (m_elrs ^ ant_probe).volume() < 0.01, "tpu_elrs_cap_mount ELRS antenna sleeve obstructed"
    assert ((m_elrs ^ prop_l).volume() + (m_elrs ^ prop_r).volume()) < 1e-3, "tpu_elrs_cap_mount intersects rear prop disc"

    tm_gps, m_gps = _as_manifold(os.path.join(tpu_dir, "tpu_gps_compass_mount.stl"))
    assert len(m_gps.decompose()) == 1, "tpu_gps_compass_mount has disconnected bodies"
    c = tm_gps.triangles_center
    mask = (np.abs(c[:, 0]) < 8.0) & (np.abs(c[:, 1]) < 8.0) & (c[:, 2] > 15.0) & (c[:, 2] < 22.0) & (tm_gps.face_normals[:, 2] > 0.8)
    th = math.radians(13.325)
    ry_top = np.array([[math.cos(th), 0.0, math.sin(th)], [0.0, 1.0, 0.0], [-math.sin(th), 0.0, math.cos(th)]])
    world_n = ry_top @ tm_gps.face_normals[mask].mean(axis=0)
    assert world_n[2] > 0.9999, f"tpu_gps_compass_mount not level after +13.325 deg top_plate mount: {world_n}"
    gps_probe = m3d.Manifold.cube([25.0, 25.0, 5.0], center=True).translate([0.0, 0.0, 20.1]).rotate([0.0, -13.325, 0.0]).translate([0.0, 0.0, 2.0])
    assert (m_gps ^ gps_probe).volume() < 1e-3, "tpu_gps_compass_mount 25x25mm GPS pocket obstructed"

    _, m_flow = _as_manifold(os.path.join(tpu_dir, "tpu_flow_tof_mount.stl"))
    assert len(m_flow.decompose()) == 1, "tpu_flow_tof_mount has disconnected bodies"
    pcb_probe = m3d.Manifold.cube([22.0, 22.0, 10.0], center=True).translate([0.0, 0.0, 4.9])
    assert (m_flow ^ pcb_probe).volume() < 1e-3, "tpu_flow_tof_mount 22x22mm top-load PCB cavity obstructed"
    print("  [PASS] TPU CSG Fit/Clearance OK: ELRS/Cap bores clear & 0 prop collision, GPS tray 0.00 deg level, Flow+ToF top-load 22x22mm clear")


def run_all_cad_verifications():
    print("=" * 76)
    print("UAV_ROS_NCU - SDMODEL ALAN X150 V5 + H7V1 CAD Verification")
    print("=" * 76)
    test_ast_syntax()
    test_file_existence()
    test_step_analytical("cad_models/alan_x150_h7v1_assembly.step")
    test_obj_and_mtl("cad_models/alan_x150_h7v1_assembly.obj", "cad_models/alan_x150_h7v1_assembly.mtl")
    test_stl_and_glb("cad_models/alan_x150_h7v1_assembly.stl", "cad_models/alan_x150_h7v1_assembly.glb")
    test_cnc_dxf_and_tpu_mounts()
    print("\n" + "=" * 76)
    print("ALL CAD DELIVERABLE VERIFICATIONS PASSED (6/6 PASS)")
    print("=" * 76)


if __name__ == "__main__":
    run_all_cad_verifications()
