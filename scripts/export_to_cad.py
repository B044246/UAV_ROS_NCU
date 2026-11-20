#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
🛸 UAV_ROS_NCU - 180mm 試驗無人機 CAD 輸出與 Autodesk Inventor 對接管線
========================================================================
本腳本依據專案真實規格與 URDF 物理幾何模型 (`quadrotor.urdf.xacro`)，
精確生成 1:1 比例（公釐 mm 工程標準單位）的完整無人機 3D CAD 模型，
支援輸出為 Autodesk Inventor 原生支援之四大標準交換格式：

1. ISO 10303-21 STEP (.step / .stp)
   - 包含獨立實體實體（MANIFOLD_SOLID_BREP / Faceted B-Rep）
   - 可直接於 Inventor 開啟為實體多本體零件 (.ipt) 或組合件 (.iam)
   - 支援 2D 工程圖投射、標註公差、質量幾何特性計算與 FEA 應力分析

2. Wavefront OBJ (.obj + .mtl)
   - 包含完整命名的零件分組 (Groups/Objects)
   - 搭載材質庫：碳纖維紋理、PCB 綠漆、電機陽極藍、鋰聚黃色包覆與透明旋翼

3. 3D 製造網格 STL (.stl)
   - 提供全機組裝模型 (.stl) 與零組件分件庫 (components/*.stl)
   - 支援 3D 列印切片 (3D Printing) 與 Inventor 網格量測工作區

4. glTF / GLB 二進位模型 (.glb)
   - 支援 Windows 10/11 內建「3D 檢視器」或現代 CAD 瀏覽器即時點擊預覽

核心幾何規格 (完全對齊實機與 URDF)：
- 馬達對角軸距 (Wheelbase Diagonal)：180.0 mm (0.18 m)
- 機身邊長 (Frame Side Spacing)：130.0 mm (0.13 m，馬達中心距 127.3 mm)
- 對角含葉片外廓 (Diagonal Span with Blades)：240.0 mm (0.24 m)
- 旋翼半徑 (Propeller Radius)：38.0 mm (76.0 mm / 3 吋三葉槳)
- 中央機身碳纖板 (Fuselage Plate)：45.0 x 45.0 x 3.0 mm
- 飛控電路板 (FC Board H7V1)：30.0 x 30.0 x 1.6 mm (20x20mm M2/M3 孔位)
- 電機規格 (Brushless Motor)：1404 / 1504 (直徑 18.0 mm，高 12.0 mm)
- 機身高 (Total Stack Height)：約 45.0 mm (含起落與天線)
- 實機空重：132g / 搭配 3S/4S 電池起飛全重：220g
========================================================================
"""

import os
import sys
import math
import argparse
import datetime
import numpy as np

try:
    import trimesh
    from trimesh import creation, transformations
except ImportError:
    print("[ERROR] 缺少 trimesh 套件，請先執行: pip install trimesh")
    sys.exit(1)


# ==============================================================================
# 純量與純幾何輔助函式 (Pure Geometric Utilities)
# ==============================================================================

def split_connected_components(mesh):
    """將網格分割為各個相連獨立的封閉幾何體 (純 NumPy/Python，不依賴 scipy)"""
    edges = mesh.faces[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2)
    edges = np.sort(edges, axis=1)
    edge_to_faces = {}
    for face_idx, edge_tri in enumerate(edges.reshape(-1, 3, 2)):
        for e in edge_tri:
            pair = (int(e[0]), int(e[1]))
            edge_to_faces.setdefault(pair, []).append(face_idx)

    adj = {}
    for faces in edge_to_faces.values():
        if len(faces) == 2:
            f0, f1 = faces[0], faces[1]
            adj.setdefault(f0, []).append(f1)
            adj.setdefault(f1, []).append(f0)

    visited = set()
    components = []
    num_faces = len(mesh.faces)
    for f in range(num_faces):
        if f not in visited:
            comp_faces = []
            queue = [f]
            visited.add(f)
            while queue:
                curr = queue.pop()
                comp_faces.append(curr)
                for neighbor in adj.get(curr, []):
                    if neighbor not in visited:
                        visited.add(neighbor)
                        queue.append(neighbor)
            components.append(comp_faces)
    return components


def compute_vertex_normals(vertices, faces):
    """使用純 NumPy 高效向量化計算頂點法向量 (避免 scipy 缺失報錯)"""
    normals = np.zeros(vertices.shape, dtype=float)
    v0 = vertices[faces[:, 0]]
    v1 = vertices[faces[:, 1]]
    v2 = vertices[faces[:, 2]]
    face_norms = np.cross(v1 - v0, v2 - v0)
    np.add.at(normals, faces[:, 0], face_norms)
    np.add.at(normals, faces[:, 1], face_norms)
    np.add.at(normals, faces[:, 2], face_norms)
    lens = np.linalg.norm(normals, axis=1, keepdims=True)
    lens[lens == 0] = 1.0
    return normals / lens


def create_box(extents, center=(0, 0, 0)):
    """建立平移至指定中心的六面體網格"""
    b = creation.box(extents=extents)
    b.apply_translation(center)
    return b


def create_cylinder(radius, height, center=(0, 0, 0), direction=(0, 0, 1), sections=24):
    """建立平移與旋轉至指定方向的圓柱體網格"""
    c = creation.cylinder(radius=radius, height=height, sections=sections)
    dir_vec = np.array(direction, dtype=float)
    dir_norm = np.linalg.norm(dir_vec)
    if dir_norm > 1e-9:
        dir_vec = dir_vec / dir_norm
        z_axis = np.array([0.0, 0.0, 1.0])
        if abs(np.dot(dir_vec, z_axis) - 1.0) > 1e-6:
            if abs(np.dot(dir_vec, z_axis) + 1.0) < 1e-6:
                rot = transformations.rotation_matrix(math.pi, [1, 0, 0])
                c.apply_transform(rot)
            else:
                rot_axis = np.cross(z_axis, dir_vec)
                rot_axis = rot_axis / np.linalg.norm(rot_axis)
                angle = math.acos(np.clip(np.dot(z_axis, dir_vec), -1.0, 1.0))
                rot = transformations.rotation_matrix(angle, rot_axis)
                c.apply_transform(rot)
    c.apply_translation(center)
    return c


def create_chamfered_plate(width=45.0, length=45.0, thickness=3.0, chamfer_size=6.0, center_z=0.0):
    """建立四角精確 45 度倒角之碳纖維板 (逆時針流形拓撲，確保法向嚴格向外且體積為正)"""
    w2 = width / 2.0
    l2 = length / 2.0
    c = chamfer_size
    # 逆時針 (Counter-Clockwise) 2D 頂點順序
    pts_2d = [
        [w2, l2 - c],
        [w2 - c, l2],
        [-w2 + c, l2],
        [-w2, l2 - c],
        [-w2, -l2 + c],
        [-w2 + c, -l2],
        [w2 - c, -l2],
        [w2, -l2 + c]
    ]
    z_bot = center_z - thickness / 2.0
    z_top = center_z + thickness / 2.0

    verts = []
    # 底部 8 頂點 (0..7)
    for x, y in pts_2d:
        verts.append([x, y, z_bot])
    # 頂部 8 頂點 (8..15)
    for x, y in pts_2d:
        verts.append([x, y, z_top])

    faces = []
    # 底部法向向下 [-Z]，順時針三角剖分 (視角自 -Z 向上看為逆時針)
    for i in range(1, 7):
        faces.append([0, i + 1, i])
    # 頂部法向向上 [+Z]，逆時針三角剖分
    for i in range(1, 7):
        faces.append([8, 8 + i, 8 + i + 1])
    # 8 個側面圍牆矩形 (各切為 2 個三角形，向外法向)
    for i in range(8):
        b0 = i
        b1 = (i + 1) % 8
        t0 = i + 8
        t1 = ((i + 1) % 8) + 8
        faces.append([b0, b1, t1])
        faces.append([b0, t1, t0])

    mesh = trimesh.Trimesh(
        vertices=np.array(verts, dtype=float),
        faces=np.array(faces, dtype=int),
        process=False
    )
    return mesh


# ==============================================================================
# 零組件幾何建立器 (Component Builders)
# ==============================================================================

class DroneGeometryBuilder:
    """180mm 試驗無人機各部件幾何生成器 (標準單位: mm)"""

    def __init__(self):
        # 標稱規格參數 (對齊實機規格與 URDF xacro)
        self.wheelbase_diag = 180.0       # 對角軸距 180.0 mm
        self.motor_r = self.wheelbase_diag / 2.0  # 90.0 mm
        self.motor_x = self.motor_r * math.cos(math.radians(45))  # ~63.6396 mm
        self.motor_y = self.motor_r * math.sin(math.radians(45))  # ~63.6396 mm
        self.fuselage_width = 45.0       # 機身板 45.0 x 45.0 mm
        self.fuselage_thickness = 3.0    # 碳纖板厚 3.0 mm
        self.arm_thickness = 4.0         # 機臂厚 4.0 mm
        self.arm_width = 14.0            # 機臂寬 14.0 mm
        self.fc_size = 30.0              # 飛控 30.0 x 30.0 mm
        self.fc_thickness = 1.6          # PCB 厚 1.6 mm
        self.fc_mount_pitch = 20.0       # 20.0 x 20.0 mm 孔距
        self.prop_radius = 38.0          # 3 吋槳半徑 38.0 mm
        self.motor_radius = 9.0          # 1404 馬達半徑 9.0 mm (外徑 18.0 mm)
        self.motor_height = 12.0         # 馬達高度 12.0 mm
        self.battery_l = 60.0            # 電池長 60.0 mm
        self.battery_w = 32.0            # 電池寬 32.0 mm
        self.battery_h = 22.0            # 電池高 22.0 mm
        self.camera_size = 15.0          # FPV 鏡頭 15.0 x 15.0 x 15.0 mm

    def build_fuselage_plate(self):
        """中央航電碳纖底板 (45x45x3mm 具 6mm 倒角)"""
        plate = create_chamfered_plate(
            width=self.fuselage_width,
            length=self.fuselage_width,
            thickness=self.fuselage_thickness,
            chamfer_size=6.0,
            center_z=0.0
        )
        return plate

    def build_arms_x_frame(self):
        """45度 X 構型對角強化碳纖一體成形機臂 (對角長 180mm，厚 4mm，寬 14mm，含 4 處馬達底座)"""
        # 第一條對角機臂 (+45度: 前左至後右)
        arm1 = create_box(extents=(self.wheelbase_diag, self.arm_width, self.arm_thickness))
        rot1 = transformations.rotation_matrix(math.radians(45), [0, 0, 1])
        arm1.apply_transform(rot1)

        # 第二條對角機臂 (-45度: 後左至前右)
        arm2 = create_box(extents=(self.wheelbase_diag, self.arm_width, self.arm_thickness))
        rot2 = transformations.rotation_matrix(math.radians(-45), [0, 0, 1])
        arm2.apply_transform(rot2)

        # 四個馬達端點安裝圓形座 (直徑 19mm，厚 4mm)
        pads = []
        positions = [
            (self.motor_x, self.motor_y),
            (-self.motor_x, self.motor_y),
            (-self.motor_x, -self.motor_y),
            (self.motor_x, -self.motor_y)
        ]
        for mx, my in positions:
            pad = create_cylinder(radius=9.5, height=self.arm_thickness, center=(mx, my, 0.0), sections=24)
            pads.append(pad)

        arms_combined = trimesh.util.concatenate([arm1, arm2] + pads)
        return arms_combined

    def build_fc_board(self):
        """翔大 H7V1 / Kakute H7 飛控板 (30x30x1.6mm PCB + STM32H743 主晶片 + 4 柱隔離銅柱)"""
        fc_z_base = self.fuselage_thickness / 2.0 + 10.0  # 底板上方 10mm
        # PCB 本體 (綠色防焊層)
        pcb = create_box(extents=(self.fc_size, self.fc_size, self.fc_thickness),
                         center=(0, 0, fc_z_base + self.fc_thickness / 2.0))
        # STM32H743 主控 MCU (12x12x1.4mm LQFP)
        mcu = create_box(extents=(12.0, 12.0, 1.4),
                         center=(0, 0, fc_z_base + self.fc_thickness + 0.7))
        # Type-C USB 埠視覺 (7.5x3x2.5mm)
        usb = create_box(extents=(7.5, 3.0, 2.5),
                         center=(-self.fc_size / 2.0 + 3.75, self.fc_size / 2.0 - 1.5, fc_z_base + self.fc_thickness + 1.25))

        # 4 根 M2 隔離銅柱 (長 10mm)
        standoffs = []
        hp = self.fc_mount_pitch / 2.0
        for sx in [-hp, hp]:
            for sy in [-hp, hp]:
                so = create_cylinder(radius=1.8, height=10.0,
                                     center=(sx, sy, self.fuselage_thickness / 2.0 + 5.0), sections=16)
                standoffs.append(so)

        fc_combined = trimesh.util.concatenate([pcb, mcu, usb] + standoffs)
        return fc_combined

    def build_lipo_battery(self):
        """3S/4S ~650-850mAh 鋰聚合物電池 (60x32x22mm 掛載於機腹 -13mm 處)"""
        bat_center_z = -(self.fuselage_thickness / 2.0 + self.battery_h / 2.0 + 1.0)
        battery = create_box(extents=(self.battery_l, self.battery_w, self.battery_h),
                             center=(0, 0, bat_center_z))
        # 魔鬼氈固定束帶視覺
        strap = create_box(extents=(16.0, self.battery_w + 1.5, self.battery_h + 3.0),
                           center=(0, 0, bat_center_z))
        # XT30 電源公頭與矽膠線接頭
        cable = create_cylinder(radius=2.2, height=16.0,
                                center=(-self.battery_l / 2.0 - 5.0, 0, bat_center_z + 4.0),
                                sections=16)
        return trimesh.util.concatenate([battery, strap, cable])

    def build_motor(self, mx, my, name="motor"):
        """1404 / 1504 微型無刷馬達 (直徑 18mm，高 12mm，銀色定子 + 藍色轉子外殼 + 1.5mm 軸芯)"""
        base_z = self.arm_thickness / 2.0
        # 定子底座 (銀色，高 3.5mm，半徑 7.5mm)
        stator = create_cylinder(radius=7.5, height=3.5,
                                 center=(mx, my, base_z + 1.75), sections=24)
        # 轉子外殼 (陽極藍，高 8.5mm，半徑 9.0mm)
        bell = create_cylinder(radius=self.motor_radius, height=8.5,
                               center=(mx, my, base_z + 3.5 + 4.25), sections=24)
        # 馬達軸芯 (高 6mm，半徑 1.0mm)
        shaft = create_cylinder(radius=1.0, height=6.0,
                                center=(mx, my, base_z + 12.0 + 3.0), sections=16)
        return trimesh.util.concatenate([stator, bell, shaft])

    def build_propeller(self, mx, my, ccw=True, name="prop"):
        """3 吋三葉螺旋槳 (半徑 38mm，直徑 76mm，含槳轂與扭轉葉片)"""
        hub_z = self.arm_thickness / 2.0 + 12.0 + 2.5
        # 槳轂中心
        hub = create_cylinder(radius=5.0, height=5.0, center=(mx, my, hub_z), sections=24)

        blades = []
        blade_len = self.prop_radius - 4.5  # 33.5 mm
        for angle_deg in [0, 120, 240]:
            angle_rad = math.radians(angle_deg)
            # 單片葉片幾何
            blade = create_box(extents=(blade_len, 7.5, 1.8))
            # 葉片迎角扭轉 (+12度 或 -12度)
            twist_deg = 12.0 if ccw else -12.0
            r_twist = transformations.rotation_matrix(math.radians(twist_deg), [1, 0, 0])
            blade.apply_transform(r_twist)
            # 沿徑向平移
            blade.apply_translation([blade_len / 2.0 + 4.5, 0, 0])
            # 旋轉至三葉夾角
            r_blade = transformations.rotation_matrix(angle_rad, [0, 0, 1])
            blade.apply_transform(r_blade)
            # 平移至馬達位置
            blade.apply_translation([mx, my, hub_z])
            blades.append(blade)

        return trimesh.util.concatenate([hub] + blades)

    def build_fpv_camera(self):
        """前視 FPV 鏡頭與 15 度仰角 TPU 支架 (15x15x15mm 機頭前方外緣，光學鏡頭朝前 +X 並上仰 15°)"""
        cam_x = self.fuselage_width / 2.0 + 8.0  # +30.5mm
        cam_z = 15.0  # 高度 15mm
        # 鏡頭機身 (15x15x15mm)
        body = create_box(extents=(self.camera_size, self.camera_size, self.camera_size))
        # 鏡頭光學鏡筒 (直徑 9mm, 長 5mm, 向前 +X 凸出於相機機身前端)
        lens = create_cylinder(radius=4.5, height=5.0,
                               center=(self.camera_size / 2.0 + 2.5, 0.0, 0.0),
                               direction=(1, 0, 0), sections=20)
        camera_mesh = trimesh.util.concatenate([body, lens])

        # 向上仰角 15 度 (繞 Y 軸旋轉 -15度: 將朝向 +X 的光學鏡筒斜向上抬高)
        r_uptilt = transformations.rotation_matrix(math.radians(-15.0), [0, 1, 0])
        camera_mesh.apply_transform(r_uptilt)
        camera_mesh.apply_translation([cam_x, 0.0, cam_z])
        return camera_mesh

    def generate_all_components(self):
        """生成所有獨立零件模型字典"""
        components = {}
        print("  -> 生成中央航電碳纖底板 (Fuselage Plate)...")
        components["01_base_fuselage_plate"] = {
            "mesh": self.build_fuselage_plate(),
            "material": "Carbon_Fiber",
            "desc": "中央 45x45x3mm 航電主板"
        }

        print("  -> 生成 45 度 X 構型對角機臂 (Arms X-Frame)...")
        components["02_arms_x_frame"] = {
            "mesh": self.build_arms_x_frame(),
            "material": "Arm_Carbon",
            "desc": "180mm 馬達對角軸距碳纖機臂"
        }

        print("  -> 生成翔大 H7V1 / Kakute H7 飛控板 (FC Board)...")
        components["03_fc_board_h7v1"] = {
            "mesh": self.build_fc_board(),
            "material": "FC_PCB_Green",
            "desc": "30x30mm 翔大 H7V1 飛控與 STM32H743"
        }

        print("  -> 生成機腹 3S/4S 鋰聚電池包 (LiPo Battery)...")
        components["04_lipo_battery_pack"] = {
            "mesh": self.build_lipo_battery(),
            "material": "LiPo_Yellow",
            "desc": "60x32x22mm 電池與魔鬼氈束帶"
        }

        # 4 顆無刷馬達
        print("  -> 生成 4 顆 1404/1504 無刷馬達 (Brushless Motors)...")
        positions = [
            ("motor_0_fl", self.motor_x, self.motor_y, "前左 Motor 0 (+X,+Y)"),
            ("motor_1_rl", -self.motor_x, self.motor_y, "後左 Motor 1 (-X,+Y)"),
            ("motor_2_rr", -self.motor_x, -self.motor_y, "後右 Motor 2 (-X,-Y)"),
            ("motor_3_fr", self.motor_x, -self.motor_y, "前右 Motor 3 (+X,-Y)")
        ]
        motors = []
        for code, mx, my, desc in positions:
            m = self.build_motor(mx, my, name=code)
            motors.append(m)
        components["05_brushless_motors_1404"] = {
            "mesh": trimesh.util.concatenate(motors),
            "material": "Motor_Blue",
            "desc": "4 顆 1404/1504 18mm 無刷馬達"
        }

        # 4 顆 3 吋槳 (0, 2 CCW 反扭; 1, 3 CW 正扭)
        print("  -> 生成 4 顆 3 吋空氣動力旋翼 (Propellers)...")
        p0 = self.build_propeller(self.motor_x, self.motor_y, ccw=True, name="prop_0")
        p1 = self.build_propeller(-self.motor_x, self.motor_y, ccw=False, name="prop_1")
        p2 = self.build_propeller(-self.motor_x, -self.motor_y, ccw=True, name="prop_2")
        p3 = self.build_propeller(self.motor_x, -self.motor_y, ccw=False, name="prop_3")
        components["06_propellers_3inch_set"] = {
            "mesh": trimesh.util.concatenate([p0, p1, p2, p3]),
            "material": "Prop_Smoke",
            "desc": "4 顆 3 吋三葉旋翼 (對角全寬 240mm)"
        }

        print("  -> 生成前視 15 度仰角 FPV 鏡頭 (Camera FPV)...")
        components["07_camera_fpv_15deg"] = {
            "mesh": self.build_fpv_camera(),
            "material": "Camera_Red",
            "desc": "15x15mm FPV 穿越機鏡頭與仰角座"
        }

        return components


# ==============================================================================
# ISO 10303-21 STEP 實體 B-Rep 生成器 (Standard ISO STEP Solid CAD Generator)
# ==============================================================================

class StepSolidExporter:
    """生成相容 Autodesk Inventor / SolidWorks / Fusion 360 之 ISO 10303-21 STEP 檔"""

    @staticmethod
    def export(filename, components_dict, header_name="Quadrotor 180 Assembly"):
        """輸出多實體 (Multi-Solid) 組合件 STEP 檔案"""
        lines = []
        now_str = datetime.datetime.now().strftime("%Y-%m-%dT%H:%M:%S")
        lines.append("ISO-10303-21;")
        lines.append("HEADER;")
        lines.append("FILE_DESCRIPTION(('180mm Drone Assembly CAD Model','Autodesk Inventor Solid Model'),'2;1');")
        lines.append(f"FILE_NAME('{os.path.basename(filename)}','{now_str}',('NCU Drone Lab'),('National Central University'),'Open CAD Exporter v1.0','Autodesk Inventor','');")
        lines.append("FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));")
        lines.append("ENDSEC;")

        lines.append("DATA;")
        lines.append("#1=APPLICATION_CONTEXT('core data for automotive mechanical design processes');")
        lines.append("#2=APPLICATION_PROTOCOL_DEFINITION('draft international standard','automotive_design',2000,#1);")
        lines.append("#3=PRODUCT_CONTEXT('',#1,'mechanical');")
        lines.append(f"#4=PRODUCT('QUADROTOR_180','{header_name}','',(#3));")
        lines.append("#5=PRODUCT_DEFINITION_FORMATION('1','',#4);")
        lines.append("#6=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');")
        lines.append("#7=PRODUCT_DEFINITION('design','',#5,#6);")
        lines.append("#8=PRODUCT_DEFINITION_SHAPE('','',#7);")

        curr_id = 20
        solid_ids = []
        body_lines = []

        for comp_name, comp_data in components_dict.items():
            mesh = comp_data["mesh"]
            vertices = mesh.vertices
            shells = split_connected_components(mesh)

            for s_idx, face_indices in enumerate(shells):
                shell_name = f"{comp_name}_part_{s_idx+1}" if len(shells) > 1 else comp_name
                f_sub = mesh.faces[face_indices]
                unique_v_indices, inverse_v = np.unique(f_sub, return_inverse=True)
                local_faces = inverse_v.reshape(f_sub.shape)
                sub_vertices = vertices[unique_v_indices]

                pt_ids = []
                for v in sub_vertices:
                    body_lines.append(f"#{curr_id}=CARTESIAN_POINT('',({v[0]:.6f},{v[1]:.6f},{v[2]:.6f}));")
                    pt_ids.append(curr_id)
                    curr_id += 1

                face_ids = []
                for f in local_faces:
                    p0, p1, p2 = pt_ids[f[0]], pt_ids[f[1]], pt_ids[f[2]]
                    v0, v1, v2 = sub_vertices[f[0]], sub_vertices[f[1]], sub_vertices[f[2]]
                    norm = np.cross(v1 - v0, v2 - v0)
                    norm_len = np.linalg.norm(norm)
                    if norm_len > 1e-9:
                        norm = norm / norm_len
                    else:
                        norm = np.array([0.0, 0.0, 1.0])

                    ref = np.array([1.0, 0.0, 0.0]) if abs(norm[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
                    ref = ref - np.dot(ref, norm) * norm
                    ref_len = np.linalg.norm(ref)
                    if ref_len > 1e-9:
                        ref = ref / ref_len
                    else:
                        ref = np.array([0.0, 1.0, 0.0])

                    loop_id = curr_id; curr_id += 1
                    body_lines.append(f"#{loop_id}=POLY_LOOP('',(#{p0},#{p1},#{p2}));")
                    bound_id = curr_id; curr_id += 1
                    body_lines.append(f"#{bound_id}=FACE_OUTER_BOUND('',#{loop_id},.T.);")

                    dir_n_id = curr_id; curr_id += 1
                    body_lines.append(f"#{dir_n_id}=DIRECTION('',({norm[0]:.6f},{norm[1]:.6f},{norm[2]:.6f}));")
                    dir_r_id = curr_id; curr_id += 1
                    body_lines.append(f"#{dir_r_id}=DIRECTION('',({ref[0]:.6f},{ref[1]:.6f},{ref[2]:.6f}));")

                    axis_id = curr_id; curr_id += 1
                    body_lines.append(f"#{axis_id}=AXIS2_PLACEMENT_3D('',#{p0},#{dir_n_id},#{dir_r_id});")

                    plane_id = curr_id; curr_id += 1
                    body_lines.append(f"#{plane_id}=PLANE('',#{axis_id});")

                    face_id = curr_id; curr_id += 1
                    body_lines.append(f"#{face_id}=FACE_SURFACE('',(#{bound_id}),#{plane_id},.T.);")
                    face_ids.append(face_id)

                shell_id = curr_id; curr_id += 1
                face_list_str = ",".join([f"#{fid}" for fid in face_ids])
                body_lines.append(f"#{shell_id}=CLOSED_SHELL('',({face_list_str}));")

                solid_id = curr_id; curr_id += 1
                body_lines.append(f"#{solid_id}=MANIFOLD_SOLID_BREP('{shell_name}',#{shell_id});")
                solid_ids.append(solid_id)

        # 組合幾何空間定義與單位指派 (設定為 MILLIMETRE 公釐！)
        solids_str = ",".join([f"#{sid}" for sid in solid_ids])
        lines.append(f"#9=SHAPE_DEFINITION_REPRESENTATION(#8,#10);")
        lines.append(f"#10=SHAPE_REPRESENTATION('{header_name}',({solids_str}),#11);")
        lines.append("#11=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#12)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#13,#14,#15)) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'));")
        lines.append("#12=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#13,'distance_accuracy_value','confusion accuracy');")
        lines.append("#13=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));")
        lines.append("#14=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));")
        lines.append("#15=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());")

        lines.extend(body_lines)
        lines.append("ENDSEC;")
        lines.append("END-ISO-10303-21;")

        with open(filename, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        print(f"  [STEP] 已成功產出標準 CAD 實體模型: {filename} (實體數: {len(solid_ids)})")


# ==============================================================================
# Wavefront OBJ + MTL 材質生成器 (Multi-Body OBJ Assembly Exporter)
# ==============================================================================

class ObjAssemblyExporter:
    """生成帶有零件層級分組與材質定義的 OBJ+MTL 模型"""

    @staticmethod
    def write_mtl(mtl_filepath):
        """寫入材質定義檔"""
        mtl_content = """# Autodesk Inventor Compatible Materials
# UAV_ROS_NCU 180mm Drone Materials

newmtl Carbon_Fiber
Ka 0.15 0.15 0.15
Kd 0.18 0.18 0.18
Ks 0.35 0.35 0.35
Ns 60.0
d 1.0

newmtl Arm_Carbon
Ka 0.10 0.10 0.10
Kd 0.12 0.12 0.12
Ks 0.25 0.25 0.25
Ns 40.0
d 1.0

newmtl FC_PCB_Green
Ka 0.05 0.25 0.10
Kd 0.08 0.65 0.28
Ks 0.45 0.45 0.45
Ns 70.0
d 1.0

newmtl LiPo_Yellow
Ka 0.30 0.25 0.05
Kd 0.88 0.78 0.15
Ks 0.20 0.20 0.20
Ns 30.0
d 1.0

newmtl Motor_Blue
Ka 0.10 0.20 0.40
Kd 0.18 0.38 0.75
Ks 0.85 0.85 0.95
Ns 90.0
d 1.0

newmtl Prop_Smoke
Ka 0.08 0.08 0.08
Kd 0.20 0.20 0.20
Ks 0.60 0.60 0.60
Ns 75.0
d 0.75

newmtl Camera_Red
Ka 0.35 0.05 0.05
Kd 0.92 0.15 0.15
Ks 0.55 0.55 0.55
Ns 55.0
d 1.0
"""
        with open(mtl_filepath, "w", encoding="utf-8") as f:
            f.write(mtl_content)

    @staticmethod
    def export(obj_filepath, components_dict):
        """輸出包含物件標籤 `o` 與群組 `g` 的組合件 OBJ"""
        mtl_filename = os.path.splitext(os.path.basename(obj_filepath))[0] + ".mtl"
        mtl_filepath = os.path.join(os.path.dirname(obj_filepath), mtl_filename)
        ObjAssemblyExporter.write_mtl(mtl_filepath)

        lines = []
        lines.append("# Wavefront OBJ - 180mm Micro Drone Assembly")
        lines.append("# Autodesk Inventor & CAD Import Ready")
        lines.append(f"mtllib {mtl_filename}")

        vertex_offset = 1
        for comp_name, comp_data in components_dict.items():
            mesh = comp_data["mesh"]
            mat_name = comp_data["material"]
            lines.append(f"\no {comp_name}")
            lines.append(f"g {comp_name}")
            lines.append(f"usemtl {mat_name}")

            verts = mesh.vertices
            faces = mesh.faces
            vnorms = compute_vertex_normals(verts, faces)

            for v in verts:
                lines.append(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}")

            for norm in vnorms:
                lines.append(f"vn {norm[0]:.6f} {norm[1]:.6f} {norm[2]:.6f}")

            for f in faces:
                i0 = f[0] + vertex_offset
                i1 = f[1] + vertex_offset
                i2 = f[2] + vertex_offset
                lines.append(f"f {i0}//{i0} {i1}//{i1} {i2}//{i2}")

            vertex_offset += len(verts)

        with open(obj_filepath, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        print(f"  [OBJ] 已成功產出多本體組合件: {obj_filepath}")


# ==============================================================================
# 主要輸出控制流程 (Main CAD Pipeline Pipeline)
# ==============================================================================

def export_all_cad_models(output_dir="cad_models"):
    """執行全套 CAD 模型生成流程"""
    os.makedirs(output_dir, exist_ok=True)
    comp_dir = os.path.join(output_dir, "components")
    os.makedirs(comp_dir, exist_ok=True)

    print("=" * 76)
    print("🛸 UAV_ROS_NCU - 180mm 試驗無人機 CAD 輸出作業啟動")
    print(f"   目標輸出目錄: {os.path.abspath(output_dir)}")
    print("=" * 76)

    builder = DroneGeometryBuilder()
    components = builder.generate_all_components()

    # 1. 輸出單一零件檔案 (components/)
    print("\n📦 [階段 1] 輸出獨立零組件 STL、OBJ 與 STEP 檔案...")
    for comp_name, comp_data in components.items():
        mesh = comp_data["mesh"]
        stl_path = os.path.join(comp_dir, f"{comp_name}.stl")
        mesh.export(stl_path, file_type="stl")

        obj_path = os.path.join(comp_dir, f"{comp_name}.obj")
        single_dict = {comp_name: comp_data}
        ObjAssemblyExporter.export(obj_path, single_dict)

        step_path = os.path.join(comp_dir, f"{comp_name}.step")
        StepSolidExporter.export(step_path, single_dict, header_name=comp_name)

    # 2. 組合全機模型 (Full Drone Assembly)
    print("\n🚁 [階段 2] 合成 180mm 全機 CAD 組合件 (Assembly)...")
    all_meshes = [comp_data["mesh"] for comp_data in components.values()]
    full_assembly_mesh = trimesh.util.concatenate(all_meshes)

    # 輸出全機 STL
    asm_stl = os.path.join(output_dir, "quadrotor_180_assembly.stl")
    full_assembly_mesh.export(asm_stl, file_type="stl")
    print(f"  [STL] 全機整合網格已產出: {asm_stl}")

    # 輸出全機 OBJ + MTL
    asm_obj = os.path.join(output_dir, "quadrotor_180_assembly.obj")
    ObjAssemblyExporter.export(asm_obj, components)

    # 輸出全機 STEP (ISO 10303-21)
    asm_step = os.path.join(output_dir, "quadrotor_180_assembly.step")
    StepSolidExporter.export(asm_step, components, header_name="Quadrotor 180 Full Assembly")

    # 輸出 glTF/GLB (可用於 Windows 3D 檢視器即時雙擊預覽)
    try:
        asm_glb = os.path.join(output_dir, "quadrotor_180_assembly.glb")
        scene = trimesh.Scene()
        for cname, cdata in components.items():
            scene.add_geometry(cdata["mesh"], node_name=cname)
        scene.export(asm_glb)
        print(f"  [GLB] Windows 3D 預覽模型已產出: {asm_glb}")
    except Exception as e:
        print(f"  [WARNING] GLB 輸出跳過: {e}")

    # 3. 幾何尺寸量測與物理查核報告 (Dimension Verification)
    extents = full_assembly_mesh.extents
    print("\n" + "=" * 76)
    print("📐 幾何尺寸驗證報告 (Autodesk Inventor 1:1 實體核對基準)")
    print("=" * 76)
    print(f"  • X 軸跨度 (前後總長): {extents[0]:.2f} mm (含鏡頭與螺旋槳外廓)")
    print(f"  • Y 軸跨度 (左右總寬): {extents[1]:.2f} mm (含對稱螺旋槳外廓)")
    print(f"  • Z 軸跨度 (機身總高): {extents[2]:.2f} mm (電池底部至馬達軸頂)")
    print(f"  • 馬達對角中心軸距:   {builder.wheelbase_diag:.1f} mm (18.0 cm，正負 45° 對角)")
    print(f"  • 螺旋槳旋轉直徑:     {builder.prop_radius * 2.0:.1f} mm (3.0 吋三葉槳)")
    print(f"  • 中央航電板尺寸:     {builder.fuselage_width:.1f} x {builder.fuselage_width:.1f} x {builder.fuselage_thickness:.1f} mm")
    print(f"  • 飛控板尺寸規格:     {builder.fc_size:.1f} x {builder.fc_size:.1f} x {builder.fc_thickness:.1f} mm")
    print("=" * 76)
    print("✅ 全套 CAD 模型輸出完成！可直接於 Autodesk Inventor 開啟檢查。")
    print("=" * 76)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="輸出 180mm 試驗無人機 CAD 模型至 Autodesk Inventor 支援格式")
    parser.add_argument("--output-dir", default="cad_models", help="CAD 輸出目標資料夾 (預設: cad_models)")
    args = parser.parse_args()
    export_all_cad_models(output_dir=args.output_dir)
