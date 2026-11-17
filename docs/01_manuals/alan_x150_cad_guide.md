# 🛸 翔大 SDMODEL ALAN X150 V5 原生參數化 CAD 工程手冊 (相容 H7V1 拓寬版)

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控專題）  
> **目標機型**：翔大模型（SDMODEL）ALAN X150 V5 實機幾何規格（對照實物照片與側視結構重構）  
> **相容飛控**：翔大 MIT H7V1 (`SDMODELH7V1` / STM32H743 @ 480MHz, 36x36mm, 30.5x30.5mm 孔距)  
> **Inventor 組合件**：[`cad_models/alan_x150_h7v1_assembly.iam`](../../cad_models/alan_x150_h7v1_assembly.iam)  
> **解析 STEP 模型**：[`cad_models/alan_x150_h7v1_assembly.step`](../../cad_models/alan_x150_h7v1_assembly.step)  
> **原生建置腳本**：[`scripts/build_alan_x150_inventor.ps1`](../../scripts/build_alan_x150_inventor.ps1)  
> **自動化驗證腳本**：[`scripts/verify_alan_x150_inventor.ps1`](../../scripts/verify_alan_x150_inventor.ps1)  
> **更新日期**：2026-11-16

---

## 一、 核心工程突破：徹底消除三角網格，全面轉為 Inventor 原生參數化實體

本版全面棄用 `trimesh` 三角網格轉檔，改由 PowerShell 直接呼叫 **Autodesk Inventor 2026 COM API** (`WorkPlanes`, `Sketches`, `SketchLines`, `SketchArcs`, `SketchCircles`, `ExtrudeFeatures`, `RevolveFeatures`, `CircularPatternFeatures`) 從零建置：

- **100% 解析幾何曲面 (Analytical B-Rep)**：所有 11 個 `.ipt` 零件僅由真正的 **平面 (`Plane`)、圓柱面 (`Cylinder`)、圓錐面 (`Cone`)** 構成，非解析碎面與三角 `POLY_LOOP` 數量皆為 **0**。
- **全幾何約束與工程標註補齊 (Full Geometric Constraints & Dimensions)**：所有草圖皆建立正規水平/垂直/共心/等半徑約束（超過 450+ 道幾何約束），並標註機械尺寸（長寬、孔距、直徑、半徑、卸力弧度）。標註文字採工程製圖規範向外偏移擺放，徹底消除原先落於 `(0,0,0)` 重疊雜亂之問題。
- **完整可編輯特徵樹**：每個零件皆保留原生 `Sketch` 與 `Extrude` / `Revolve` / `CircularPattern` 特徵，可在 Inventor 中雙擊草圖直接修改尺寸。
- **單位規範**：Inventor COM API 內部運算單位為 **公分 (cm)**（$1\text{ cm} = 10\text{ mm}$），腳本內部自動換算，並強制將所有檔案顯示單位設為 **公釐 (`kMillimeterLengthUnits`)**。

---

## 二、 實機外觀重構：側視不規則四邊形抗摔結構與 H7V1 拓寬艙

1. **側視不規則四邊形卸力幾何（非水平矩形）**：
   - **前低後高**：前上鋁柱 $(X=+22.0, Z=26.0)\text{ mm}$（高出底板頂面 **$22.0\text{ mm}$**）；後上鋁柱 $(X=-16.0, Z=35.0)\text{ mm}$（高出底板頂面 **$31.0\text{ mm}$**）。
   - **斜置頂板 (`top_plate.ipt`)**：由「後上」斜向「前下」（斜率 **$-13.3^\circ$**，非水平），帶 3 道縱向電池綁帶槽。
   - **上面 2 內角皆 $> 90^\circ$**：前短支撐片 (`front_stanchions.ipt`) 使前上內角為 **$114.9^\circ$**；後大弧形保護板 (`rear_arch_sideplates.ipt`) 使後上內角為 **$100.0^\circ$**，背面採大圓弧 C 型卸力曲線（$X=-29.5\text{ mm}$，與 3 吋槳保有 $>1.3\text{ mm}$ 安全氣隙）並帶圓弧減重窗。
2. **拓寬中央航電艙（相容翔大 H7V1）**：
   - 左右側板內距寬度由原廠 $19\text{ mm}$ 拓寬至 **$40.0\text{ mm}$**（底板寬度 **$44.0\text{ mm}$**），搭配 3 根 $40.0\text{ mm}$ 橫向紅色陽極鋁柱 (`standoff_horizontal.ipt`，分鎖前上/後上/後中下)，完美容納 `SDMODEL H7V1` ($36\times 36\text{ mm}$) 與側向 Type-C / JST-SH 插頭。
3. **3 吋一體三葉旋翼 (`propeller_3inch_ccw.ipt` / `cw.ipt`)**：
   - 採 $\Phi 9.5\text{ mm}$ 中心槳轂 + $\pm 15^\circ$ 傾斜工作平面單葉片 + `CircularPatternFeatures` $360^\circ$ 陣列 3 葉片且永久 `Join` 融合與 $\Phi 1.5\text{ mm}$ 軸孔切除，成為 **100% 單一實體本體 (`SurfaceBodies.Count = 1`)**，絕不散落。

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
| **全機干涉分析結果** | **0 個干涉** | - | 經 Inventor `AnalyzeInterference` 針對全數 21 個實例實測通過 |

---

## 四、 Autodesk Inventor 原生檔案結構與手動調整教學

```text
cad_models/
├── alan_x150_h7v1_assembly.iam       <-- ⭐ 原生組合件 (21 個零件實例，0 干涉)
├── alan_x150_h7v1_assembly.step      <-- 🌐 原生匯出解析幾何 STEP AP214 (0 個 POLY_LOOP)
├── alan_x150_h7v1_assembly.glb       <-- 👁️ Windows 3D 檢視器即時預覽
├── alan_x150_h7v1_assembly.obj       <-- 🎨 Wavefront OBJ 視覺幾何
├── alan_x150_h7v1_assembly.stl       <-- 🖨️ 3D 列印/量測切片網格
└── parts/                            <-- 📁 11 個 100% 原生參數化單本體零件庫 (*.ipt)
    ├── baseplate_4mm.ipt             <-- 4.0mm 一體碳纖底板
    ├── front_stanchions.ipt          <-- 1.5mm 前側矮支撐短片 (高 22mm)
    ├── rear_arch_sideplates.ipt      <-- 1.5mm 後側大弧形保護板 (高 31mm)
    ├── top_plate.ipt                 <-- 2.0mm 斜置頂板 (3 道電池綁帶槽)
    ├── standoff_horizontal.ipt       <-- 40.0mm 橫向紅色陽極鋁柱 (Revolve)
    ├── side_brace_bars.ipt           <-- 1.5mm 側加強直桿
    ├── h7v1_stack.ipt                <-- 翔大 H7V1 飛控 + 4-in-1 電調 (36x36mm)
    ├── fpv_camera.ipt                <-- 14mm Nano FPV 鏡頭
    ├── motor_1404.ipt                <-- 1404 無刷馬達 (Revolve)
    ├── propeller_3inch_ccw.ipt       <-- 3 吋三葉一體反扭旋翼 (單本體)
    └── propeller_3inch_cw.ipt        <-- 3 吋三葉一體正扭旋翼 (單本體)
```

### 在 Inventor 中手動編輯草圖：
1. 開啟 [`cad_models/alan_x150_h7v1_assembly.iam`](file:///d:/uav_ros_ncu/cad_models/alan_x150_h7v1_assembly.iam)（或 [`cad_models/parts/`](file:///d:/uav_ros_ncu/cad_models/parts) 內任一 `.ipt`）。
2. 在左側瀏覽器展開任一特徵，**雙擊其下的 `Sketch` 草圖** 即可直接修改尺寸並自動同步組合件。

---

## 五、 草圖幾何約束與工程尺寸標註明細表 (Parametric Constraints & Dimensions Reference)

所有零件之草圖均已去除舊版無效或落於 `(0,0,0)` 的雜亂標註，全面改為依據機械設計標準擺放之幾何約束（水平、垂直、共心、等半徑、平行、垂直）與驅動尺寸：

| 零件名稱 (`.ipt`) | 草圖特徵 | 主要工程標註 (Dimensions) | 幾何約束 (Constraints) | 物理與機構意義說明 |
| :--- | :--- | :--- | :--- | :--- |
| **`baseplate_4mm.ipt`** | 草圖 1 (機身輪廓) | `d0=65.0mm`<br>`d1=44.0mm`<br>`d2=45.6mm`<br>`d3=30.0mm`<br>`d4=30.0mm`<br>`d5=8.5mm`<br>`d6=8.0mm` | 52 道幾何約束<br>(水平/垂直/端點閉合) | • `d0`: 機身縱向全長<br>• `d1`: 航電艙拓寬寬度（容納 H7V1）<br>• `d2`: 側凸台加強肩寬<br>• `d3/d4`: 機頭/機尾前後跨距<br>• `d5/d6`: 側翼前後凸台長度 |
| | 草圖 2 (機臂輪廓) | `d9=16.0mm`<br>`d10=10.4mm` | 12 道幾何約束 | • `d9`: 機臂根部寬度<br>• `d10`: 機臂中段抗扭截面寬度 |
| | 草圖 3 (馬達盤) | `d13=20.0mm` | 1 道幾何約束 | • `d13`: 馬達安裝盤外圓直徑 $\Phi 20.0\text{ mm}$ |
| | 草圖 26 (中央孔位) | `d60=3.2mm`<br>`d61=30.5mm`<br>`d62=30.5mm`<br>`d63=2.2mm`<br>`d64=20.0mm`<br>`d65=20.0mm`<br>`d66=5.0mm`<br>`d67=2.2mm` | 140 道幾何約束<br>(共心/等徑/正交對稱) | • `d60`: M3 飛控安裝孔徑 $\Phi 3.2$<br>• `d61/d62`: H7V1 飛控孔距 $30.5\times 30.5\text{ mm}$<br>• `d63`: M2 電調安裝孔徑 $\Phi 2.2$<br>• `d64/d65`: 迷你堆疊孔距 $20.0\times 20.0\text{ mm}$<br>• `d66`: 馬達主軸中心孔 $\Phi 5.0$<br>• `d67`: 馬達螺絲 PCD 孔徑 $\Phi 2.2$ |
| **`front_stanchions.ipt`** | 草圖 1 (外形輪廓) | `d0=6.0mm`<br>`d1=3.5mm`<br>`d2=25.5mm`<br>`d3=7.4mm`<br>`d4=4.2mm` | 26 道幾何約束 | • `d0/d1`: 榫接插榫寬度與高度<br>• `d2`: 前柱孔中心高度（底板上 22mm）<br>• `d3`: 前柱腰部抗震寬度<br>• `d4`: 頂部卸力導圓半徑 R4.2 |
| | 草圖 2 (螺絲孔) | `d7=3.2mm` | 11 道幾何約束 | • `d7`: 前上鋁柱固定螺孔 $\Phi 3.2\text{ mm}$ |
| **`rear_arch_sideplates.ipt`** | 草圖 1 (弧形本體) | `d0=6.0mm`<br>`d1=3.5mm`<br>`d2=33.97mm`<br>`d3=4.76mm`<br>`d4=20.57mm` | 31 道幾何約束 | • `d0/d1`: 底板固定插榫尺寸<br>• `d2`: 後耳頂部孔高度（底板上 31mm）<br>• `d3`: 後上防撞突耳半徑 R4.76<br>• `d4`: 後側 C 型圓弧卸力外半徑 R20.57 |
| | 草圖 2 (孔位切除) | `d7=3.2mm`<br>`d8=3.2mm`<br>`d9=9.5mm`<br>`d10=22.0mm` | 13 道幾何約束 | • `d7/d8`: 後上/後中下 M3 固定孔徑 $\Phi 3.2$<br>• `d9/d10`: 兩鋁柱安裝孔之水平/垂直跨距 |
| **`top_plate.ipt`** | 草圖 1 (頂板外廓) | `d0=48.0mm`<br>`d1=39.0mm` | 20 道幾何約束 | • `d0`: 頂板縱向全長<br>• `d1`: 頂板橫向總寬 |
| | 草圖 2 (安裝孔/槽) | `d4=3.2mm`<br>`d5=39.05mm`<br>`d6=29.0mm` | 37 道幾何約束 | • `d4`: 四角固定孔徑 $\Phi 3.2$<br>• `d5`: 前後固定孔縱向間距<br>• `d6`: 左右固定孔橫向間距 |
| **`standoff_horizontal.ipt`** | 草圖 1 (鋁柱斷面) | `d0=40.0mm`<br>`d1=3.0mm`<br>`d2=1.25mm` | 22 道幾何約束 | • `d0`: 橫向鋁柱總長度（對應 40mm 淨寬）<br>• `d1`: 兩端六角鎖附頭部長度<br>• `d2`: 柱身外半徑階梯差 |
| **`motor_1404.ipt`** | 草圖 1 (馬達截面) | `d0=16.5mm`<br>`d1=8.0mm`<br>`d2=2.5mm` | 31 道幾何約束 | • `d0`: 馬達軸向總高度<br>• `d1`: 定子底座半徑（外徑 $\Phi 16.0$）<br>• `d2`: 底座安裝法蘭厚度 |
| **`propeller_3inch_ccw/cw.ipt`** | 草圖 1 (槳轂外圓) | `d0=9.5mm` | 1 道幾何約束 | • `d0`: 旋翼中心加強槳轂外徑 $\Phi 9.5\text{ mm}$ |
| | 草圖 2 (單葉翼型) | `d4=32.5mm`<br>`d5=6.4mm`<br>`d6=3.21mm` | 14 道幾何約束 | • `d4`: 葉片長度（至總半徑 $38.0\text{ mm}$）<br>• `d5`: 翼根弦長<br>• `d6`: 翼梢流線圓角半徑 |
| | 草圖 3 (軸孔切除) | `d12=1.5mm` | 1 道幾何約束 | • `d12`: 1404 馬達標準軸徑貫穿孔 $\Phi 1.5\text{ mm}$ |
| **`h7v1_stack.ipt`** | 草圖 1~4 (飛控疊層) | `d0=4.0mm`<br>`d1/d2=30.5mm`<br>`d6/d7=36.0mm`<br>`d16/d17=14.0mm`<br>`d18=9.0mm` | 79 道幾何約束 | • `d0`: 尼龍銅柱直徑 $\Phi 4.0$<br>• `d1/d2`: M3 飛控安裝孔距 $30.5\times 30.5\text{ mm}$<br>• `d6/d7`: H7V1 PCB 板長寬 $36.0\times 36.0\text{ mm}$<br>• `d16/d17`: STM32H743 LQFP 封裝尺寸<br>• `d18`: Type-C 側向插座長度 $9.0\text{ mm}$ |

---

## 六、 重新建置與自動化驗證指令

```powershell
# 1. 透過 Inventor 2026 COM API 重新建置全套原生零件、組合件與解析 STEP
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/build_alan_x150_inventor.ps1

# 2. 驗證 11 個 .ipt 全數為解析曲面、STEP 無三角網格、組合件 0 干涉並開啟 Inventor 前景顯示
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/verify_alan_x150_inventor.ps1
```
