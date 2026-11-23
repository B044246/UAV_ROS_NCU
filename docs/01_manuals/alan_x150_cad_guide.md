# 🛸 翔大 SDMODEL ALAN X150 V5 原生參數化 CAD 工程手冊 (相容 H7V1 拓寬版)

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控專題）  
> **目標機型**：翔大模型（SDMODEL）ALAN X150 V5 實機幾何規格（對照實物照片與側視結構重構）  
> **相容飛控**：翔大 MIT H7V1 (`SDMODELH7V1` / STM32H743 @ 480MHz, 36x36mm, 30.5x30.5mm 孔距)  
> **Inventor 組合件**：[`cad_models/alan_x150_h7v1_assembly.iam`](../../cad_models/alan_x150_h7v1_assembly.iam)  
> **解析 STEP 模型**：[`cad_models/alan_x150_h7v1_assembly.step`](../../cad_models/alan_x150_h7v1_assembly.step)  
> **原生建置腳本**：[`scripts/build_alan_x150_inventor.ps1`](../../scripts/build_alan_x150_inventor.ps1)  
> **自動化驗證腳本**：[`scripts/verify_alan_x150_inventor.ps1`](../../scripts/verify_alan_x150_inventor.ps1)  
> **更新日期**：2026-11-19

---

## 一、 專業級 Inventor 繪圖邏輯 (Single-Instance + Pattern/Mirror + 全約束)

本專案徹底重構建模架構，完全遵循專業機械工程師於 **Autodesk Inventor 2026** 之正統設計邏輯（DRY 原則：單一原型繪製 + 特徵陣列/鏡射 + 原點全約束 + 組合件真實配合）：

1. **100% 完全約束草圖 (`kFullyConstrainedConstraintStatus = 51713`)**：
   - 全數 11 個 `.ipt` 零件共 **36 道草圖 100% 達 `51713` 完全約束**（無任何欠約束 `51714` 或過約束 `51715` 自由度）。
   - 每道草圖皆投影零件原點 (`WorkPoints.Item(1)`) 與基準軸 (`WorkAxes`) 作為構造參考線，建立對稱 (`Symmetry`)、共線 (`Collinear`)、相切 (`Tangent`)、同心 (`Concentric`)、垂直/水平、等半徑 (`EqualRadius`) 等幾何約束與 **164 組無重疊工程尺寸標註**。
2. **禁止重複暴力複製，採用專業陣列與鏡射特徵**：
   - **底板 (`baseplate_4mm.ipt`)**：僅繪製 **1 支機臂**、**1 個馬達護盤**、**1 顆花瓣護耳**（`CircularPattern` $\times 4$ 繞馬達軸）、**1 組馬達鎖孔 (9x9 + 12x12 PCD)**（`CircularPattern` $\times 4$ 繞馬達軸），再以單一 **`CircularPatternFeatures` ($\times 4$ 繞機身中心 Z 軸)** 自動生成 4 軸（臂腰與臂梢段直接標註相對於馬達中心，軸距伸縮時機臂與護盤同步延展不脫離）；飛控孔位 (`30.5x30.5` / `20x20`) 採單孔 + **`RectangularPatternFeatures` (2x2)**；散熱槽採單槽 + **`RectangularPatternFeatures` (3x1)**；電池與側板插槽採單側 + **`MirrorFeatures` (鏡射 XZ 面)**。
   - **斜頂板 (`top_plate.ipt`)**：原點置中矩形 + 原生 3D **`ChamferFeatures` (四角 3.0 mm 倒角)** + 單槽 **`RectangularPatternFeatures` (3x1)** + 單孔 **`RectangularPatternFeatures` (2x2)**。
   - **飛控堆疊 (`h7v1_stack.ipt`)**：單根銅柱 + 雙層 `36x36 mm` ESC/FC PCB，再以單孔貫穿全疊層 M3 通孔 + **`RectangularPatternFeatures` (2x2)**（零內部空腔 `FaceShells=1`），JST-SH 插座單側 + **`MirrorFeatures` (鏡射 YZ 面)**。
   - **無刷馬達 (`motor_1404.ipt`)**：`Revolve` 旋轉特徵本體 + 單個 M2 鎖孔 + **`CircularPatternFeatures` ($\times 4$)**。
3. **組合件真實機械配合與元件陣列 (`.iam`)**：
   - 僅 `baseplate_4mm:1` 設為固定基準 (`Grounded = True`)，其餘零組件皆解除固定並透過 **46 道實體 B-Rep 貼合/齊平/相切/角度配合約束** 精確定位（100% `kUpToDateHealth`，全 21 實例平移自由度 `TransDOF=0`，20/21 實例旋轉自由度 `RotDOF=0`）。
   - **馬達與旋翼禁止分別擺放 4 次**：僅放置 **1 顆 `motor_1404`** 配合至第 1 軸孔位後，以組合件 **`CircularOccurrencePattern` ($\times 4, 90^\circ$)** 生成 4 顆馬達；CCW 與 CW 旋翼各放置 **1 顆** 配合至馬達軸肩與出軸後，分別以 **`CircularOccurrencePattern` ($\times 2, 180^\circ$)** 生成對稱組。
4. **100% 解析幾何曲面 (Analytical B-Rep)**：
   - 所有 11 個獨立零件皆為單一無空腔實體（`FaceShells=1`），匯出 STEP AP214（**11 個 `MANIFOLD_SOLID_BREP`、0 個 `BREP_WITH_VOIDS`、190 個平面、161 個圓柱面、4 個圓錐面**）皆無任何非解析碎面或三角網格（`POLY_LOOP = 0`）。

---

## 二、 實機外觀重構：側視不規則四邊形抗摔結構與 H7V1 拓寬艙

1. **側視不規則四邊形卸力幾何（非水平矩形）**：
   - **前低後高**：前上鋁柱 $(X=+22.0, Z=26.0)\text{ mm}$（高出底板頂面 **$22.0\text{ mm}$**）；後上鋁柱 $(X=-16.0, Z=35.0)\text{ mm}$（高出底板頂面 **$31.0\text{ mm}$**）。
   - **斜置頂板 (`top_plate.ipt`)**：由「後上」斜向「前下」（斜率 **$-13.3^\circ$**，非水平），帶 3 道縱向電池綁帶槽，透過 `Tangent` 約束貼合於前後上鋁柱上方 $0.05\text{ mm}$ 氣隙處。
   - **上面 2 內角皆 $> 90^\circ$**：前短支撐片 (`front_stanchions.ipt`) 使前上內角為 **$114.9^\circ$**；後大弧形保護板 (`rear_arch_sideplates.ipt`) 頂部圓耳 ($R=4.2\text{ mm}$) 與 $(-16.0, 35.0)$ M3 孔完全同心，採 G1 相切大圓弧 C 型卸力曲線（$R=20.5\text{ mm}$，$X_{\min}=-29.35\text{ mm}$，與 3 吋槳維持 $>1.4\text{ mm}$ 安全氣隙）並帶原生弧形槽 (`AddArcSlotByCenterPointArc`) 減重窗。
2. **拓寬中央航電艙（相容翔大 H7V1）**：
   - 左右側板內距寬度由原廠 $19\text{ mm}$ 拓寬至 **$40.0\text{ mm}$**（底板寬度 **$44.0\text{ mm}$**），搭配 3 根 $40.0\text{ mm}$ 橫向紅色陽極鋁柱 (`standoff_horizontal.ipt`)，完美容納 `SDMODEL H7V1` ($36\times 36\text{ mm}$) 與側向 Type-C / JST-SH 插頭。
3. **3 吋一體三葉旋翼 (`propeller_3inch_ccw.ipt` / `cw.ipt`)**：
   - 採 $\Phi 9.5\text{ mm}$ 中心槳轂 + $\pm 15^\circ$ 傾斜工作平面單葉片（對稱於軸線、`R=3.2mm` 翼梢圓弧至 $R_{\text{tip}}=38.0\text{ mm}$）+ `CircularPatternFeatures` $360^\circ$ 陣列 3 葉片且永久 `Join` 融合與 $\Phi 1.5\text{ mm}$ 軸孔切除，成為 **100% 單一實體本體 (`SurfaceBodies.Count = 1`)**。

---

## 三、 核心幾何規格總覽 (1:1 實體對齊與 0 干涉驗證)

| 幾何特徵項 | 標稱數值 | 單位 | 備註說明 |
| :--- | :---: | :---: | :--- |
| **對角馬達軸距 (Wheelbase)** | **150.0** | mm | True-X 幾何，馬達旋轉中心半徑 $R = 75.0\text{ mm}$ ($(\pm 53.033, \pm 53.033)$) |
| **碳纖一體底板厚度** | **4.0** | mm | 中央拓寬至 $44.0\text{ mm}$，含 $30.5\times 30.5$ 與 $20\times 20$ 飛控孔位 |
| **中央航電艙內距寬度** | **40.0** | mm | 原廠 $19\text{ mm} \to 40.0\text{ mm}$ 淨寬，完整閃避 H7V1 側插頭與 Type-C |
| **側視四邊形前/後高度** | **前 22.0 / 後 31.0** | mm | 自 $Z=4.0\text{ mm}$ 底板頂面起算（總高 $26.0 / 35.0\text{ mm}$） |
| **斜頂板傾角與上內角** | **$-13.3^\circ$ / $114.9^\circ$ / $100.0^\circ$** | deg | 後上到前下斜置，上面兩內角皆 $> 90^\circ$ |
| **3 根橫向紅色鋁柱** | **$\Phi 5.0 \times 40.0$** | mm | 分鎖前上 $(22, 26)$、後上 $(-16, 35)$、後中下 $(-25.5, 13)$ |
| **適用螺旋槳與馬達** | **3 吋 ($\Phi 76.0$) / 1404** | mm | 單一融合實體旋翼（$R=38.0\text{ mm}$）與外徑 $18.0\text{ mm}$ 旋轉特徵馬達 |
| **草圖約束與組合件配合** | **36/36 全約束 / 46 配合** | - | 全數草圖狀態 `51713`，3 組元件陣列，100% 機構健康 (`TransDOF=0`) |
| **全機干涉分析結果** | **0 個干涉** | - | 經 Inventor `AnalyzeInterference` 針對全數 21 個實例實測通過 |

---

## 四、 Autodesk Inventor 原生檔案結構與手動調整教學

```text
cad_models/
├── alan_x150_h7v1_assembly.iam       <-- ⭐ 原生組合件 (21 實例，46 道健康配合，3 組陣列，0 干涉)
├── alan_x150_h7v1_assembly.step      <-- 🌐 原生匯出解析幾何 STEP AP214 (0 個 POLY_LOOP)
├── alan_x150_h7v1_assembly.glb       <-- 👁️ Windows 3D 檢視器即時預覽
├── alan_x150_h7v1_assembly.obj       <-- 🎨 Wavefront OBJ 視覺幾何
├── alan_x150_h7v1_assembly.stl       <-- 🖨️ 3D 列印/量測切片網格
└── parts/                            <-- 📁 11 個 100% 完全約束單本體零件庫 (*.ipt)
    ├── baseplate_4mm.ipt             <-- 4.0mm 一體碳纖底板 (單臂+護盤+孔位 CircularPattern/Mirror)
    ├── front_stanchions.ipt          <-- 1.5mm 前側矮支撐短片 (高 22mm，同心 M3 孔 + 原生直槽)
    ├── rear_arch_sideplates.ipt      <-- 1.5mm 後側大弧形保護板 (同心頂耳 + G1 相切 C 弧 + 原生弧槽)
    ├── top_plate.ipt                 <-- 2.0mm 斜置頂板 (置中矩形 + 3D Chamfer + 陣列槽/孔)
    ├── standoff_horizontal.ipt       <-- 40.0mm 橫向紅色陽極鋁柱 (對稱 Revolve)
    ├── side_brace_bars.ipt           <-- 1.5mm 側加強直桿 (同心前後 M3 + G1 相切天線 M2 固定耳)
    ├── h7v1_stack.ipt                <-- 翔大 H7V1 飛控 + 4-in-1 電調 (2x2 矩形陣列 + YZ 鏡射)
    ├── fpv_camera.ipt                <-- 14mm Nano FPV 鏡頭 (原點對稱)
    ├── motor_1404.ipt                <-- 1404 無刷馬達 (Revolve + M2 鎖孔 CircularPattern x4)
    ├── propeller_3inch_ccw.ipt       <-- 3 吋三葉一體反扭旋翼 (單本體 CircularPattern x3)
    └── propeller_3inch_cw.ipt        <-- 3 吋三葉一體正扭旋翼 (單本體 CircularPattern x3)
```

### 在 Inventor 中手動編輯草圖與參數連動：
1. 開啟 [`cad_models/alan_x150_h7v1_assembly.iam`](file:///d:/uav_ros_ncu/cad_models/alan_x150_h7v1_assembly.iam)（或 [`cad_models/parts/`](file:///d:/uav_ros_ncu/cad_models/parts) 內任一 `.ipt`）。
2. 在左側瀏覽器展開任一特徵，**雙擊其下的 `Sketch` 草圖**，所有驅動尺寸皆呈完全約束（深藍色/黑色線段）。修改例如 `baseplate_4mm.ipt` 草圖 2 的軸距半徑 `75.0 mm`，四軸機臂、護盤與馬達孔位將透過環形陣列自動同步，組合件內之 4 顆馬達與 4 顆螺旋翼亦將透過配合與元件陣列即時跟隨。

---

## 五、 草圖幾何約束、特徵陣列與工程尺寸標註明細表

| 零件名稱 (`.ipt`) | 草圖 / 特徵架構 | 關鍵精準標註 (Dimensions) | 約束與陣列邏輯 | 物理與機構意義說明 |
| :--- | :--- | :--- | :--- | :--- |
| **`baseplate_4mm.ipt`**<br>*(10 草圖, 17 特徵)* | 草圖 1 (中央機身) | `65.0 / 44.0 / 45.6 / 30.0 / 38.0 mm`<br>`8.5 / 8.0 / 1.5 / 2.0 mm` | `51713` 全約束 (57 幾何)<br>對稱 X 軸 / 共線 / 水平垂直 | 44.0 mm 拓寬航電艙、45.6 mm 側板凸台肩寬、前後機身總長 65.0 mm |
| | 草圖 2~6 (單軸臂組) | `45.0°`、`R=75.0 mm`、`20/58/69 mm`<br>`16.0 / 10.4 / 14.4 mm`、護盤 `Φ20.0`<br>護耳 `R9.2 / Φ6.0`、軸孔 `Φ5.0`<br>`PCD 9.0 / 12.0`、`Φ2.2`、`45.0°` | `51713` 全約束<br>護耳 & 鎖孔繞馬達軸 `CircPat x4`<br>單臂組繞 Z 軸 **`CircPat x4`** | **僅繪製單臂、單護盤、單護耳與單組鎖孔**，由兩層環形陣列生成 4 軸 True-X |
| | 草圖 7~10 (中央孔槽) | FC `30.5x30.5 (Φ3.2)`、`20x20 (Φ2.2)`<br>散熱槽 `13.0x2.6`、綁帶槽 `20.0x2.6`<br>側板插槽 `8.0x1.7` | `51713` 全約束 + 原生直槽<br>`RectPat 2x2` / `3x1`<br>**`Mirror XZ`** | 單孔/單槽矩形陣列 + 單側槽鏡射生成左右對稱配置 |
| **`front_stanchions.ipt`**<br>*(2 草圖, 2 特徵)* | 草圖 1 (外廓)<br>草圖 2 (孔槽) | 插榫 `6.0x3.5`、耳高 `26.0` (`R4.2`)<br>M3 孔 `Φ3.2`、減重槽 `W=2.4` | `51713` 全約束 (28+22 幾何)<br>M3 孔與頂耳**同心** + 原生直槽 | 前柱頂高 22 mm（底板上），前傾結構形成 $114.9^\circ$ 上內角 |
| **`rear_arch_sideplates.ipt`**<br>*(2 草圖, 2 特徵)* | 草圖 1 (C 弧外廓)<br>草圖 2 (孔與弧槽) | 插榫 `6.0x3.5`、耳高 `35.0` (`R4.2`)<br>C 弧 `R20.5` ($X_{\min}=-29.35$)<br>M3 孔 `Φ3.2`、弧槽 `R13.54 / W3.0` | `51713` 全約束 (35+23 幾何)<br>G1 **相切** C 弧 + **同心**上耳<br>**原生弧形槽** (`AddArcSlot`) | 後上耳與 `(-16, 35)` 鋁柱嚴格同心，背面大 C 弧預留 $>1.4\text{ mm}$ 槳隙 |
| **`top_plate.ipt`**<br>*(3 草圖, 6 特徵)* | 草圖 1~3 + `Chamfer` | 外廓 `48.0x39.0 mm`、倒角 `3.0 mm`<br>綁帶槽 `24.0x2.8` (`3x @ 7.0`)<br>孔距 `39.05x29.0` (`Φ3.2`) | `51713` 全約束 + **3D 倒角**<br>`RectPat 3x1` + `RectPat 2x2` | 原點置中矩形 + 3D 倒角特徵 + 陣列綁帶槽與四角 M3 孔 |
| **`standoff_horizontal.ipt`**<br>*(1 草圖, 1 特徵)* | 草圖 1 (`Revolve`) | 全長 `40.0`、六角頭長 `3.0`、斜角 `1.0`<br>`OD Φ5.0 / 腰徑 Φ4.2 / 內徑 Φ2.5` | `51713` 全約束 (22 幾何)<br>對稱 YZ 面旋轉特徵 | 40.0 mm 橫向陽極鋁柱，對應拓寬後 40 mm 淨寬機艙 |
| **`side_brace_bars.ipt`**<br>*(2 草圖, 2 特徵)* | 草圖 1 (外廓)<br>草圖 2 (孔槽) | 孔距 `39.05`、桿高 `7.6` (`R3.8`)<br>天線耳 `R3.2` (`X+0.5, Z+5.5`)<br>M3 `Φ3.2`、M2 `Φ2.2`、長槽 `23.4x2.4` | `51713` 全約束 (26+29 幾何)<br>三孔皆**同心** + 雙側 **G1 相切** | 兩端扣合前後上鋁柱，斜坡與後方皆平滑 G1 相切天線 M2 耳 |
| **`motor_1404.ipt`**<br>*(2 草圖, 3 特徵)* | 草圖 1 (`Revolve`)<br>草圖 2 (`CircPat`) | 定子 `Φ16x2.5`、轉子 `Φ18` (`Z2.8..11`)<br>頂肩 `Φ15`、槳座 `Φ9x12.5`、軸 `Φ1.5x16.5`<br>底 M2 螺絲孔 `Φ2.0` (`PCD 9.0`) | `51713` 全約束 (31+5 幾何)<br>`Revolve` + **`CircPat x4`** | 1404 外轉子馬達含真實 9x9 PCD 鎖孔（供組合件齒隙/軸線配合） |
| **`propeller_3inch_ccw/cw.ipt`**<br>*(3 草圖, 4 特徵)* | 草圖 1~3 (`CircPat`) | 槳轂 `Φ9.5x5.0`、攻角 `±15.0°`<br>葉片 `2.0 / 18.0 / 34.8 mm`、`R3.2`<br>弦長 `6.4 / 8.4 mm`、軸孔 `Φ1.5` | `51713` 全約束 (對稱/垂直對齊)<br>單葉片 + **`CircPat x3`** | 單一融合實心本體 (`R_tip = 38.0 mm`) |
| **`h7v1_stack.ipt`**<br>*(6 草圖, 9 特徵)* | 草圖 1~6 + 陣列鏡射 | 柱 `Φ4.0` / 貫穿孔 `Φ3.2` (`30.5x30.5`)<br>ESC/FC PCB `36.0x36.0`、MCU `14x14`<br>Type-C `9x6` (`+19.0`)、JST `4x12` | `51713` 全約束 (`FaceShells=1`)<br>`RectPat 2x2` + **`Mirror YZ`** | 完整還原 H7V1 + 4-in-1 ESC 實體介面空間與 M3 貫穿孔 |
| **`fpv_camera.ipt`**<br>*(2 草圖, 2 特徵)* | 草圖 1~2 | 機身 `14.0x12.0x10.0 mm`<br>鏡頭 `Φ9.0x5.5 mm` | `51713` 全約束 (原點置中) | 14mm Nano 鏡頭（組合件上仰 $15^\circ$ 配合） |

---

## 六、 重新建置與自動化驗證指令

```powershell
# 1. 透過 Inventor 2026 COM API 重新建置全套 100% 全約束原生零件、組合件與解析 STEP
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/build_alan_x150_inventor.ps1

# 2. 執行全數 11 個 .ipt 全約束/無空腔驗證、46 道配合與自由度檢查、0 干涉與組合件參數連動測試
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/verify_alan_x150_inventor.ps1 -NoGui

# 3. 審計全數 36 道草圖約束狀態 (51713) 與 164 個標註數值明細
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/inspect_sketch_dimensions.ps1

# 4. 驗證 Python STEP/OBJ/STL/GLB 與 2D CNC DXF / TPU 固定座 STL
python scripts/verify_cad_models.py

# 5. 由原生 .ipt 匯出 5 片碳纖板 1:1 mm 2D CNC 加工 DXF (cad_models/dxf/*.dxf)
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/export_alan_x150_dxf.ps1

# 6. 生成 3 款 3D 列印 TPU 95A 固定座 STL (cad_models/tpu_mounts/*.stl)
python scripts/build_tpu_mounts.py
```
