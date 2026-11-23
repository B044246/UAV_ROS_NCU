#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
UAV_ROS_NCU - SDMODEL ALAN X150 V5 3D-Printable TPU Mounts Generator
====================================================================
Generates watertight, manifold 1:1 millimeter STL meshes for 3D printing (TPU 95A):
  1. tpu_elrs_cap_mount.stl      - Rear 5.0mm standoff snap-on mount for
                                   low-ESR capacitor (Phi 10mm) + XR2 Nano ELRS T-antenna
  2. tpu_gps_compass_mount.stl   - Top-plate -13.3 deg -> 0 deg level-compensated pod
                                   for outdoor 25x25mm GPS + I2C Compass module
  3. tpu_flow_tof_mount.stl      - Belly 30.5x30.5 / 20x20mm mount for indoor downward
                                   Optical Flow + ToF sensor (e.g. MTF-01 / PMW3901)
"""

import math
import os
import sys
import numpy as np
import manifold3d as m3d
import trimesh


def m3d_to_trimesh(man: m3d.Manifold) -> trimesh.Trimesh:
    mesh = man.to_mesh()
    verts = np.asarray(mesh.vert_properties, dtype=np.float64)[:, :3]
    faces = np.asarray(mesh.tri_verts, dtype=np.int64)
    tm = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    return tm


def box(sx: float, sy: float, sz: float, center=(0.0, 0.0, 0.0)) -> m3d.Manifold:
    b = m3d.Manifold.cube([sx, sy, sz], center=True)
    if any(abs(c) > 1e-9 for c in center):
        b = b.translate(list(center))
    return b


def cyl_z(radius: float, height: float, center=(0.0, 0.0, 0.0), segs: int = 48) -> m3d.Manifold:
    c = m3d.Manifold.cylinder(height, radius, radius, circular_segments=segs, center=True)
    if any(abs(v) > 1e-9 for v in center):
        c = c.translate(list(center))
    return c


def cyl_y(radius: float, length: float, center=(0.0, 0.0, 0.0), segs: int = 48) -> m3d.Manifold:
    c = m3d.Manifold.cylinder(length, radius, radius, circular_segments=segs, center=True)
    c = c.rotate([90.0, 0.0, 0.0])
    if any(abs(v) > 1e-9 for v in center):
        c = c.translate(list(center))
    return c


def cyl_x(radius: float, length: float, center=(0.0, 0.0, 0.0), segs: int = 48) -> m3d.Manifold:
    c = m3d.Manifold.cylinder(length, radius, radius, circular_segments=segs, center=True)
    c = c.rotate([0.0, 90.0, 0.0])
    if any(abs(v) > 1e-9 for v in center):
        c = c.translate(list(center))
    return c


def build_elrs_cap_mount() -> trimesh.Trimesh:
    """
    Snaps onto rear-lower horizontal 5.0mm standoff (X=-25.5, Z=13.0, span 40mm, collars at Y=+-12mm).
    Holds Phi 10.2mm low-ESR capacitor upright (unobstructed top-loading bore) + rear XR2 Nano ELRS
    T-antenna sleeve elevated 6.0mm above the 3-inch propeller disc (Z_world=27.5mm > 21.5mm).
    """
    # Dual standoff snap collars centered at (0, +-12, 0), axis along Y
    collar_r_out = 4.6
    collar_r_in = 2.55  # 5.1mm bore for snug TPU fit on 5.0mm standoff
    collar_w = 7.0
    collars = []
    for sy in (-12.0, 12.0):
        c_outer = cyl_y(collar_r_out, collar_w, center=(0.0, sy, 0.0))
        collars.append(c_outer)

    # Central bridge between Y=-15.5 and Y=+15.5, kept behind X=-3.0 to clear Phi 5.0mm standoff
    bridge = box(6.5, 31.0, 7.6, center=(-6.25, 0.0, 0.0))

    # Low-ESR Capacitor cradle centered at (-10.0, 0.0, +2.0) -> X_world=-35.5mm
    # Bottom retention lip at Z=-6.0..-4.2, bore Z=-4.2..+11.5 (open at top)
    cap_outer = cyl_z(7.0, 16.0, center=(-10.0, 0.0, 2.0))
    cap_base_pad = box(12.0, 12.0, 2.0, center=(-10.0, 0.0, -5.0))

    # Twin side struts straddling outside the capacitor cradle (Y=+-9.0mm, X=-17.5..-7.5 overlapping bridge)
    # rising to hold the ELRS T-antenna sleeve at X=-17.5mm, Z=+14.5mm (Z_world=27.5mm, clear of props & cap!)
    struts = []
    for sy in (-9.0, 9.0):
        struts.append(box(10.0, 3.6, 18.0, center=(-12.5, sy, 6.75)))
    crossbar = box(6.0, 21.6, 4.5, center=(-17.5, 0.0, 14.5))
    ant_tube_outer = cyl_y(3.2, 34.0, center=(-17.5, 0.0, 14.5))

    solid = collars[0] + collars[1] + bridge + cap_outer + cap_base_pad + struts[0] + struts[1] + crossbar + ant_tube_outer

    # Subtract all functional bores & flex slits LAST so nothing can obstruct them
    for sy in (-12.0, 12.0):
        solid = solid - cyl_y(collar_r_in, collar_w + 4.0, center=(0.0, sy, 0.0))
        solid = solid - box(8.0, collar_w + 4.0, 2.4, center=(4.5, sy, 0.0))

    cap_inner = cyl_z(5.15, 17.0, center=(-10.0, 0.0, 4.3))  # Z=-4.2..+12.8 (open top, 1.8mm floor)
    cap_slit = box(8.0, 2.8, 17.0, center=(-15.0, 0.0, 4.3))
    ant_tube_bore = cyl_y(1.6, 38.0, center=(-17.5, 0.0, 14.5))
    ant_feed_notch = box(6.0, 5.0, 8.0, center=(-14.5, 0.0, 14.5))

    solid = solid - cap_inner - cap_slit - ant_tube_bore - ant_feed_notch
    return m3d_to_trimesh(solid)


def build_gps_compass_mount() -> trimesh.Trimesh:
    """
    Mounts onto ALAN X150 top_plate.ipt rear M3 holes (29.0mm lateral pitch).
    Because top_plate.ipt is rotated +13.325 deg around +Y (front nose tilted down),
    rotating the pod -13.325 deg around +Y pitches the tray nose up so it sits level (0 deg).
    """
    # Base flange matching top_plate rear M3 spacing (Y = +-14.5mm, dia 3.3mm), stays inside rear edge (-4.475mm)
    base_plate = box(10.0, 38.0, 2.6, center=(0.5, 0.0, 1.3))

    # Riser neck elevating GPS away from 4S battery & ESC EMI, tilted -13.325 deg around +Y
    neck = box(14.0, 16.0, 17.0, center=(0.0, 0.0, 9.5))
    tray_outer = box(29.0, 29.0, 7.0, center=(0.0, 0.0, 19.0))
    tray_pocket = box(25.4, 25.4, 6.0, center=(0.0, 0.0, 20.5))
    wire_slot = box(8.0, 9.0, 6.0, center=(-12.5, 0.0, 20.5))
    pod = (neck + tray_outer - tray_pocket - wire_slot).rotate([0.0, -13.325, 0.0])
    pod = pod.translate([0.0, 0.0, 2.0])

    # Trim anything below Z=0 so bottom sits flat on print bed / top plate, then cut M3 mounting bores
    clip_bed = box(80.0, 80.0, 80.0, center=(0.0, 0.0, 40.0))
    m3_l = cyl_z(1.65, 10.0, center=(0.0, -14.5, 4.0))
    m3_r = cyl_z(1.65, 10.0, center=(0.0, 14.5, 4.0))
    solid = ((base_plate + pod) ^ clip_bed) - m3_l - m3_r
    return m3d_to_trimesh(solid)


def build_flow_tof_mount() -> trimesh.Trimesh:
    """
    Mounts beneath baseplate_4mm.ipt using 30.5x30.5mm M3 (or 20x20mm M2) stack pattern.
    Features a top-loading 22.4x22.4mm cavity (open at Z=0 against carbon baseplate)
    holding a 22x22mm Optical Flow + ToF module (MTF-01 / PMW3901) facing -Z.
    """
    # Top mounting plate (38x38x2.4mm -> 2.1mm TPU edge margin around 30.5x30.5 M3 bores)
    flange = box(38.0, 38.0, 2.4, center=(0.0, 0.0, 1.2))
    # Protective shroud hanging down (Z=0..12.0)
    shroud = box(27.0, 27.0, 12.0, center=(0.0, 0.0, 6.0))
    # Top-loading PCB cavity (22.4x22.4mm, Z=-0.5..10.1 -> open at Z=0 for installation!)
    cavity = box(22.4, 22.4, 10.6, center=(0.0, 0.0, 4.8))
    # Bottom optical window cutout (18x12mm) for flow lens + ToF emitter
    opt_window = box(18.0, 12.0, 6.0, center=(0.0, 0.0, 11.0))
    # Rear JST-GH connector slot
    cable_notch = box(10.0, 12.0, 8.0, center=(-12.0, 0.0, 3.5))

    solid = flange + shroud - cavity - opt_window - cable_notch
    for sx in (-15.25, 15.25):
        for sy in (-15.25, 15.25):
            solid = solid - cyl_z(1.65, 8.0, center=(sx, sy, 1.2))
    for sx in (-10.0, 10.0):
        for sy in (-10.0, 10.0):
            solid = solid - cyl_z(1.15, 8.0, center=(sx, sy, 1.2))

    return m3d_to_trimesh(solid)


def main():
    out_dir = os.path.join("cad_models", "tpu_mounts")
    os.makedirs(out_dir, exist_ok=True)

    builders = {
        "tpu_elrs_cap_mount.stl": build_elrs_cap_mount,
        "tpu_gps_compass_mount.stl": build_gps_compass_mount,
        "tpu_flow_tof_mount.stl": build_flow_tof_mount,
    }

    print("=" * 72)
    print("UAV_ROS_NCU - Building Watertight 3D-Printable TPU Mounts (STL, mm)")
    print("=" * 72)
    for fname, fn in builders.items():
        mesh = fn()
        assert mesh.is_watertight, f"{fname} is NOT watertight!"
        assert mesh.volume > 0.0, f"{fname} has non-positive volume: {mesh.volume}"
        fpath = os.path.join(out_dir, fname)
        mesh.export(fpath)
        ext = mesh.extents.round(2).tolist()
        print(
            f"  [PASS] {fname:<28} | Watertight={mesh.is_watertight} "
            f"| Vol={mesh.volume:,.1f} mm^3 | Extents={ext} mm"
        )
    print("ALL 3 TPU MOUNTS BUILT AND VERIFIED SUCCESSFULLY!")


if __name__ == "__main__":
    main()
