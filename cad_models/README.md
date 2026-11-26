# 🛸 翔大 SDMODEL ALAN X150 V5 原生參數化 CAD 模型庫 (Autodesk Inventor 2026 Ready)

本目錄存放國立中央大學 (NCU) 無人機專題對齊台灣翔大模型 **SDMODEL ALAN X150 V5 實機幾何規格**，並透過 **Autodesk Inventor 2026 COM API** 依循正規機械 CAD 設計邏輯（**100% 全約束草圖 `51713` + 單體原型與 `CircularPattern`/`RectangularPattern`/`Mirror`/`Chamfer` 特徵陣列 + 組合件真實 B-Rep 配合與元件陣列**）原生參數化建置之 1:1 工程 CAD 模型。

> ✅ **正規專業繪圖邏輯 (DRY + 全約束)**：全數 11 個 `.ipt` 零件共 **36 道草圖 100% 達 `kFullyConstrainedConstraintStatus (51713)`**；底板僅繪製單臂/單護盤/單護耳/單組馬達鎖孔並透過 **`CircularPattern` ($\times 4$)** 生成四軸，組合件僅底板固定 (`Grounded`)，馬達與正反槳皆僅配合單顆再以 **`CircularOccurrencePattern` ($\times 4 / \times 2$)** 生成，**全機 46 道配合 100% 健康、零空腔且 0 干涉**。  
> ✅ **徹底消除三角網格**：所有 `.ipt` 零件內部皆為真正的 **解析平面 (`Plane`)、圓柱面 (`Cylinder`) 與圓錐面 (`Cone`)**，非解析面與三角 `POLY_LOOP` 皆為 **0**。  
> ✅ **實機側視不規則四邊形與拓寬 H7V1 航電艙**：重現「**前低 ($22\text{ mm}$) 後高 ($31\text{ mm}$)、斜置頂板由後上斜向前下 ($-13.3^\circ$)、上兩內角皆 $> 90^\circ$ ($114.9^\circ$ / $100.0^\circ$)、後方 G1 相切大 C 弧卸力保護板**」之抗墜落籠式結構，並拓寬內距至 **$40.0\text{ mm}$**（底板寬度 **$44.0\text{ mm}$**），完美容納 `SDMODEL H7V1` ($36\times 36\text{ mm}$) 與側向 Type-C / JST-SH 插頭。

---

## 一、 CAD 檔案清單與格式說明

| 檔案名稱 | 格式與標準 | 適用軟體 / 使用情境 | 核心特點 |
| :--- | :--- | :--- | :--- |
| ⭐ **`alan_x150_h7v1_assembly.iam`** | **Autodesk Inventor 組合件 (.iam)** | **Autodesk Inventor 2026+** | **原生關聯組合件 (21 個實例、46 道健康配合、3 組元件陣列、0 干涉)**。僅底板 Grounded，支援參數連動。 |
| 📁 **`parts/*.ipt`** | **原生參數化零件檔庫 (.ipt)** | **Autodesk Inventor 零件編輯器** | 收錄 11 個 100% 完全約束 (`51713`) 解析幾何單本體零件 (`FaceShells=1`)，共 164 個無重疊工程標註。 |
| 🌐 **`alan_x150_h7v1_assembly.step`** | **ISO 10303-21 STEP (AP214)** | **跨軟體通用實體 / 網頁 3D 檢視器** | Inventor 原生匯出解析 B-Rep 實體（11 個 `MANIFOLD_SOLID_BREP`、190 個平面、161 個圓柱面、4 個圓錐面，**0 個空腔與 `POLY_LOOP`**）。 |
| 🎨 **`alan_x150_h7v1_assembly.obj`** | **Wavefront OBJ** | **Blender、Rhino、網格檢視器** | 由 Inventor 原生匯出之幾何視覺模型。 |
| 🖨️ **`alan_x150_h7v1_assembly.stl`** | **3D 網格 (Binary STL)** | **Cura、Bambu Studio、PrusaSlicer** | 全機組裝切片網格（1:1 公釐單位，$179.76\times 161.77\times 43.43\text{ mm}$）。 |
| 👁️ **`alan_x150_h7v1_assembly.glb`** | **glTF 2.0 Binary** | **Windows 內建「3D 檢視器」**、Web 檢視器 | 由 Inventor 原生匯出（公尺比例），雙擊即時預覽。 |
| ✂️ **`dxf/*.dxf`** | **AutoCAD ASCII DXF (mm)** | **碳纖板 CNC 銑削加工** | 由 `scripts/export_alan_x150_dxf.ps1` 自 `.ipt` 解析 B-Rep 匯出 5 片碳纖板 1:1 輪廓（`OUTER_PROFILE` / `INNER_CUTOUTS` 圖層）。 |
| 🧩 **`tpu_mounts/*.stl`** | **Watertight TPU 95A STL (mm)** | **FDM 3D 列印配件** | 由 `scripts/build_tpu_mounts.py` 建置：`tpu_elrs_cap_mount.stl`（後鋁柱電容+高置避槳 ELRS 天線座）、`tpu_gps_compass_mount.stl`（$-13.325^\circ$ 補償頂板斜度使水平為 $0^\circ$ 之 GPS+羅盤座）、`tpu_flow_tof_mount.stl`（機腹上掀裝入光流+ToF座）。 |

---

## 二、 `cad_models/parts/` 原生零件庫清單

| 零件檔名 | 組合件實例數 | 核心特徵、陣列邏輯與關鍵尺寸 (mm) | 解析曲面統計 (`Other=0`) |
| :--- | :---: | :--- | :--- |
| `baseplate_4mm.ipt` | 1 *(Grounded)* | 4.0 mm 碳纖一體底板；單臂 ($45^\circ, R75$)+護盤 ($\Phi 20$)+護耳 (`CircPat x4`)+鎖孔 (`CircPat x4`) 再整體 `CircPat x4`；30.5/20 飛控孔 (`RectPat 2x2`)；散熱槽 (`RectPat 3x1`)；綁帶/插槽 (`Mirror XZ`) | 48 Plane, 90 Cyl |
| `front_stanchions.ipt` | 2 *(Mated)* | 1.5 mm 前側矮支撐短片；高 22 mm（$Z=4\to 26\text{ mm}$），前上內角 **$114.9^\circ > 90^\circ$**，同心 M3 孔與原生直槽 | 13 Plane, 4 Cyl |
| `rear_arch_sideplates.ipt` | 2 *(Mated)* | 1.5 mm 後側大弧形保護板；頂高 31 mm（$Z=35\text{ mm}$），後上同心耳 $R4.2$ + G1 相切 C 弧 ($R20.5, X_{\min}=-29.35$)，帶原生弧形槽減重窗 | 9 Plane, 10 Cyl |
| `top_plate.ipt` | 1 *(Mated)* | 2.0 mm 斜置頂板（$48.0 \times 39.0\text{ mm}$），原生 3D `Chamfer` (3 mm) + 綁帶槽 (`RectPat 3x1`) + 螺孔 (`RectPat 2x2`)，$-13.3^\circ$ 相切於前後上鋁柱 | 16 Plane, 10 Cyl |
| `standoff_horizontal.ipt` | 3 *(Mated)* | 40.0 mm 橫向紅色陽極鋁柱（端徑 $\Phi 5.0$、收腰 $\Phi 4.2$、內孔 $\Phi 2.5$，對稱 `Revolve`） | 2 Plane, 4 Cyl, 2 Cone |
| `side_brace_bars.ipt` | 2 *(Mated)* | 1.5 mm 側加強直桿（孔距 $39.05\text{ mm}$），同心前後 M3 孔與 G1 相切 M2 延伸固定耳 + 置中直槽 | 8 Plane, 8 Cyl |
| `h7v1_stack.ipt` | 1 *(Mated)* | 翔大 `SDMODEL H7V1` 飛控 + 4-in-1 電調（$36\times 36\text{ mm}$，銅柱 `RectPat 2x2`、ESC/FC 與貫穿 M3 通孔 `RectPat 2x2`、雙 JST-SH `Mirror YZ`、側向 Type-C） | 39 Plane, 16 Cyl |
| `fpv_camera.ipt` | 1 *(Mated)* | $14\times 12\times 10\text{ mm}$ Nano FPV 鏡頭，原點對稱，上仰 $15^\circ$ 配合於前籠內側 | 7 Plane, 1 Cyl |
| `motor_1404.ipt` | 1 + **`Pattern x4`** | 1404 無刷外轉子馬達（$\Phi 18.0\text{ mm}$、`Revolve` 本體 + 9x9 PCD M2 鎖孔 `CircPat x4`） | 8 Plane, 8 Cyl, 2 Cone |
| `propeller_3inch_ccw.ipt` | 1 + **`Pattern x2`** | 3 吋三葉一體旋翼 CCW（$\Phi 76.0\text{ mm} / R38.0$；槳轂 + $+15^\circ$ 單葉片 + `CircPat x3` 融合單本體） | 20 Plane, 5 Cyl |
| `propeller_3inch_cw.ipt` | 1 + **`Pattern x2`** | 3 吋三葉一體旋翼 CW（$\Phi 76.0\text{ mm} / R38.0$；$-15^\circ$ 反轉攻角融合單本體） | 20 Plane, 5 Cyl |

---

## 三、 快速操作與驗證指令

- **在 Autodesk Inventor 2026 重建所有 100% 全約束原生零件與組合件**：
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File scripts/build_alan_x150_inventor.ps1
  ```
- **執行全數 11 個 `.ipt` 全約束/無空腔驗證、46 道組合件配合與自由度檢查、0 干涉分析與參數連動測試**：
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File scripts/verify_alan_x150_inventor.ps1 -NoGui
  ```
- **審計各零件草圖約束狀態、特徵樹與標註數值明細**：
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File scripts/inspect_sketch_dimensions.ps1
  ```
- **直接於 Inventor 前景開啟既有組合件**：
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File scripts/open_in_inventor.ps1
  ```

詳細工程手冊與雙擊草圖改圖教學請參閱：  
👉 **[`docs/01_manuals/alan_x150_cad_guide.md`](../docs/01_manuals/alan_x150_cad_guide.md)**
