# 🛸 翔大 SDMODEL ALAN X150 V5 原生參數化 CAD 模型庫 (Autodesk Inventor 2026 Ready)

本目錄存放國立中央大學 (NCU) 無人機專題對齊台灣翔大模型 **SDMODEL ALAN X150 V5 實機幾何規格**，並透過 **Autodesk Inventor 2026 COM API** 直接以草圖 (`Sketch`)、引伸 (`Extrude`)、旋轉 (`Revolve`) 與環形陣列 (`CircularPattern`) **100% 原生參數化建置** 之 1:1 工程 CAD 模型。

> ✅ **徹底消除三角網格**：所有 `.ipt` 零件內部皆為真正的 **解析平面 (`Plane`)、圓柱面 (`Cylinder`) 與圓錐面 (`Cone`)**，並完整保留可編輯草圖與特徵樹；全機組合件於 Inventor 干涉分析為 **0 干涉 (`0 Interferences`)**。  
> ✅ **實機側視不規則四邊形與拓寬 H7V1 航電艙**：重現原廠「**前低 ($22\text{ mm}$) 後高 ($31\text{ mm}$)、斜置頂板由後上斜向前下 ($-13.3^\circ$)、上兩內角皆 $> 90^\circ$ ($114.9^\circ$ / $100.0^\circ$)、後方大弧形卸力保護板**」之抗墜落籠式結構，同時將左右側板內距由原廠 $19\text{ mm}$ 拓寬至 **$40.0\text{ mm}$**（底板寬度 **$44.0\text{ mm}$**），完美容納翔大 `SDMODEL H7V1` ($36\times 36\text{ mm}$) 及其側向 Type-C / JST-SH 插頭。

---

## 一、 CAD 檔案清單與格式說明

| 檔案名稱 | 格式與標準 | 適用軟體 / 使用情境 | 核心特點 |
| :--- | :--- | :--- | :--- |
| ⭐ **`alan_x150_h7v1_assembly.iam`** | **Autodesk Inventor 組合件 (.iam)** | **Autodesk Inventor 2026+** | **原生關聯組合件 (21 個零組件實例)**。採真實幾何定位與 **0 干涉** 配置，支援約束調整、干涉分析與工程圖投影。 |
| 📁 **`parts/*.ipt`** | **原生參數化零件檔庫 (.ipt)** | **Autodesk Inventor 零件編輯器** | 收錄 11 個 100% 解析幾何單本體零件，可直接雙擊草圖 (`Sketch`) 修改孔距、槽位與曲線尺寸。 |
| 🌐 **`alan_x150_h7v1_assembly.step`** | **ISO 10303-21 STEP (AP214)** | **跨軟體通用實體 / 網頁 3D 檢視器** | 由 Inventor 原生匯出之解析 B-Rep 實體（186 個平面、152 個圓柱面、4 個圓錐面，**0 個三角網格 `POLY_LOOP`**）。 |
| 🎨 **`alan_x150_h7v1_assembly.obj`** | **Wavefront OBJ** | **Blender、Rhino、網格檢視器** | 由 Inventor 原生匯出之幾何視覺模型。 |
| 🖨️ **`alan_x150_h7v1_assembly.stl`** | **3D 網格 (Binary STL)** | **Cura、Bambu Studio、PrusaSlicer** | 全機組裝切片網格（公釐單位），供 3D 列印防護配件與尺寸比對。 |
| 👁️ **`alan_x150_h7v1_assembly.glb`** | **glTF 2.0 Binary** | **Windows 內建「3D 檢視器」**、Web 檢視器 | 由 Inventor 原生匯出，雙擊即可即時 360° 旋轉檢查全機外觀。 |

---

## 二、 `cad_models/parts/` 原生零件庫清單

| 零件檔名 | 實例數 | 核心特徵與關鍵尺寸 (mm) | 解析曲面統計 (`Other=0`) |
| :--- | :---: | :--- | :--- |
| `baseplate_4mm.ipt` | 1 | 4.0 mm 碳纖一體底板；150 mm True-X 軸距；收腰機臂 + 花瓣馬達座 ($\Phi 5.0$ / 9x9 / 12x12 M2)；44 mm 中央拓寬艙 + 30.5/20 飛控孔 + 減重/綁帶/側板插槽 | 48 Plane, 90 Cyl |
| `front_stanchions.ipt` | 2 | 1.5 mm 前側矮支撐短片；高 22 mm（$Z=4\to 26\text{ mm}$），向前下微傾使前上內角為 **$114.9^\circ > 90^\circ$**，含中央減重槽 | 13 Plane, 4 Cyl |
| `rear_arch_sideplates.ipt` | 2 | 1.5 mm 後側大弧形保護板；頂高 31 mm（$Z=35\text{ mm}$），後上內角 **$100.0^\circ > 90^\circ$**，後方大圓弧卸力結構（$X=-29.5\text{ mm}$，確保與 3 吋槳維持 $>1.3\text{ mm}$ 安全淨距）與圓弧減重窗 | 10 Plane, 9 Cyl |
| `top_plate.ipt` | 1 | 2.0 mm 斜置頂板（$48.0 \times 39.0\text{ mm}$），帶 3 道縱向電池綁帶槽，由後上 ($Z=35$) 斜向前下 ($Z=26$)，斜率 $-13.3^\circ$ | 16 Plane, 10 Cyl |
| `standoff_horizontal.ipt` | 3 | 40.0 mm 橫向紅色陽極鋁柱（端徑 $\Phi 5.0\text{ mm}$、收腰 $\Phi 4.2\text{ mm}$、`Revolve` 旋轉特徵），分鎖前上、後上、後中下三處 | 2 Plane, 4 Cyl, 2 Cone |
| `side_brace_bars.ipt` | 2 | 1.5 mm 側加強直桿（孔距 $39.05\text{ mm}$），帶減重槽與後端延伸天線/相機固定耳 | 7 Plane, 8 Cyl |
| `h7v1_stack.ipt` | 1 | 翔大 `SDMODEL H7V1` 飛控 + 4-in-1 電調（$36\times 36\text{ mm}$，30.5 孔距，含 STM32H743、側向 Type-C 與 JST-SH 插座） | 39 Plane, 12 Cyl |
| `fpv_camera.ipt` | 1 | $14\times 12\times 10\text{ mm}$ Nano FPV 鏡頭，上仰 $15^\circ$ 安裝於前籠內側 | 7 Plane, 1 Cyl |
| `motor_1404.ipt` | 4 | 1404 無刷外轉子馬達（$\Phi 18.0\text{ mm}$、本體高 $12.0\text{ mm}$ + $\Phi 1.5\text{ mm}$ 出軸，`Revolve` 單本體） | 4 Plane, 4 Cyl, 2 Cone |
| `propeller_3inch_ccw.ipt` | 2 | 3 吋三葉一體旋翼 CCW（直徑 $76.0\text{ mm}$ / 半徑 $38.0\text{ mm}$；槳轂 + $15^\circ$ 傾斜工作平面葉片 + 3x 環形陣列永久融合單本體） | 20 Plane, 5 Cyl |
| `propeller_3inch_cw.ipt` | 2 | 3 吋三葉一體旋翼 CW（直徑 $76.0\text{ mm}$ / 半徑 $38.0\text{ mm}$；$-15^\circ$ 反轉攻角單本體） | 20 Plane, 5 Cyl |

---

## 三、 快速操作與驗證指令

- **在 Autodesk Inventor 2026 重建所有原生參數化零件與組合件**：
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File scripts/build_alan_x150_inventor.ps1
  ```
- **執行全數 11 個 `.ipt` 解析曲面驗證、干涉分析並於 Inventor 前景開啟**：
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File scripts/verify_alan_x150_inventor.ps1
  ```
- **直接於 Inventor 前景開啟既有組合件**：
  ```powershell
  powershell -NoProfile -ExecutionPolicy Bypass -File scripts/open_in_inventor.ps1
  ```

詳細工程手冊與雙擊草圖改圖教學請參閱：  
👉 **[`docs/01_manuals/alan_x150_cad_guide.md`](../docs/01_manuals/alan_x150_cad_guide.md)**
