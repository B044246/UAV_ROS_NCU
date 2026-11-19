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


def run_all_cad_verifications():
    print("=" * 76)
    print("UAV_ROS_NCU - SDMODEL ALAN X150 V5 + H7V1 CAD Verification")
    print("=" * 76)
    test_ast_syntax()
    test_file_existence()
    test_step_analytical("cad_models/alan_x150_h7v1_assembly.step")
    test_obj_and_mtl("cad_models/alan_x150_h7v1_assembly.obj", "cad_models/alan_x150_h7v1_assembly.mtl")
    test_stl_and_glb("cad_models/alan_x150_h7v1_assembly.stl", "cad_models/alan_x150_h7v1_assembly.glb")
    print("\n" + "=" * 76)
    print("ALL CAD DELIVERABLE VERIFICATIONS PASSED (5/5 PASS)")
    print("=" * 76)


if __name__ == "__main__":
    run_all_cad_verifications()
