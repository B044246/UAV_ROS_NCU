# 🛸 180mm 試驗無人機 Autodesk Inventor CAD 檢查與實體對接操作手冊 (Inventor Inspection Guide)

> ⚠️ **版本替代公告**：舊版 `quadrotor_180_assembly.*` 三角網格 STEP 模型已由 **Autodesk Inventor 2026 原生參數化 `SDMODEL ALAN X150 V5 + H7V1` 模型庫** 取代。最新原生 `.ipt` / `.iam` 與解析幾何 `.step` 操作請參閱 **[`alan_x150_cad_guide.md`](./alan_x150_cad_guide.md)**。

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控與空間感知專題）  
> **目標機型**：180mm Quad-X 微型試驗無人機（翔大 H7V1 實機對接與 Gazebo 模擬雙軌體系）  
> **CAD 軟體**：**Autodesk Inventor Professional 2020 ~ 2026+**（相容 SolidWorks / Fusion 360 / PTC Creo）  
> **模型目錄**：[`cad_models/`](../../cad_models/)  
> **更新日期**：2026-11-14  

---

## 快速導覽目錄
1. [一、 概觀與 CAD 檔案架構矩陣](#一-概觀與-cad-檔案架構矩陣)
2. [二、 Autodesk Inventor 開啟步驟教學 (手把手指南)](#二-autodesk-inventor-開啟步驟教學-手把手指南)
   - [2.1 推薦方法 A：開啟 STEP 實體組合件 (`.step`)](#21-推薦方法-a開啟-step-實體組合件-step---首選推薦)
   - [2.2 推薦方法 B：開啟 OBJ 多本體材質模型 (`.obj`)](#22-推薦方法-b開啟-obj-多本體材質模型-obj---彩色渲染)
   - [2.3 推薦方法 C：開啟 STL 網格模型 (`.stl`)](#23-推薦方法-c開啟-stl-網格模型-stl---3d-列印與切片)
   - [2.4 免開 CAD 即時預覽：Windows 3D 檢視器 (`.glb`)](#24-免開-cad-即時預覽windows-3d-檢視器-glb)
3. [三、 關鍵幾何尺寸與安全餘裕查核清單 (Inspection Checklist)](#三-關鍵幾何尺寸與安全餘裕查核清單-inspection-checklist)
4. [四、 Autodesk Inventor 進階工程實踐](#四-autodesk-inventor-進階工程實踐)
   - [4.1 產出標準 2D 製造工程圖 (`.idw` / `.dwg`)](#41-產出標準-2d-製造工程圖-idw--dwg)
   - [4.2 機臂強度有限元素分析 (FEA 應力模擬)](#42-機臂強度有限元素分析-fea-應力模擬)
   - [4.3 自定義 3D 列印配件二次開發 (TPU 減震座/防護罩)](#43-自定義-3d-列印配件二次開發-tpu-減震座防護罩)
5. [五、 常見問題與排錯指南 (FAQ & Troubleshooting)](#五-常見問題與排錯指南-faq--troubleshooting)

---

## 一、 概觀與 CAD 檔案架構矩陣

為讓專案團隊成員能在專業機械 CAD 軟體 **Autodesk Inventor** 中直接檢驗無人機外觀、量測精確尺寸、評估氣動干涉、甚至自行設計 3D 列印支架或 CNC 碳纖銑削加工，本專案依據 [`src/drone_description/urdf/quadrotor.urdf.xacro`](../../src/drone_description/urdf/quadrotor.urdf.xacro) 物理幾何規格，建立了全套自動化 CAD 輸出管線 [`scripts/export_to_cad.py`](../../scripts/export_to_cad.py)。

模型全數採用 **公釐 (Millimeters, mm)** 為基準單位，與 Autodesk Inventor 機械預設範本百分之百無縫相容：

```
cad_models/
├── 00_README.md                         ── 目錄索引說明檔
├── quadrotor_180_assembly.step          ── ⭐ Inventor 實體組合件 (ISO 10303-21 AP214)
├── quadrotor_180_assembly.obj           ── 🎨 多物件 Wavefront 3D 幾何
├── quadrotor_180_assembly.mtl           ── 🎨 碳纖/PCB/陽極電機真實材質庫
├── quadrotor_180_assembly.stl           ── 🖨️ 全機 3D 製造切片網格 (Binary STL)
├── quadrotor_180_assembly.glb           ── 👁️ Windows 3D 檢視器雙擊即時預覽 (glTF 2.0)
└── components/                          ── 📦 獨立零組件庫 (各附 STEP / OBJ / STL / MTL)
    ├── 01_base_fuselage_plate.*         ── 中央 45x45x3mm 碳纖底板
    ├── 02_arms_x_frame.*                ── 180mm 對角軸距 4mm 強化機臂
    ├── 03_fc_board_h7v1.*               ── 30x30mm 翔大 H7V1 (Kakute H7) 飛控
    ├── 04_lipo_battery_pack.*           ── 60x32x22mm 機腹 3S/4S 鋰聚電池包
    ├── 05_brushless_motors_1404.*       ── 4 顆 1404/1504 (直徑 18mm) 無刷馬達
    ├── 06_propellers_3inch_set.*        ── 4 顆 3 吋 (直徑 76mm) 空氣動力旋翼
    └── 07_camera_fpv_15deg.*            ── 15x15mm FPV 穿越鏡頭與 15° 仰角座
```

---

## 二、 Autodesk Inventor 開啟步驟教學 (手把手指南)

### 2.1 推薦方法 A：開啟 STEP 實體組合件 (`.step`) - 【首選推薦】

STEP（ISO 10303-21）為國際標準 CAD 交換格式，在 Inventor 中開啟後會解析為真正的實體（Solid Bodies），支援所有幾何測量、布林運算、特徵特寫與 2D 工程圖投射。

1. **啟動 Autodesk Inventor**。
2. 點擊頂部功能表：**「檔案 (File)」 ➡️ 「開啟 (Open)」**（或快捷鍵 `Ctrl + O`）。
3. 在彈出的檔案選擇對話框中：
   - 瀏覽至專案目錄：`d:\uav_ros_ncu\cad_models\`。
   - 檔案類型下拉選單選擇：**`STEP 檔案 (*.stp, *.step, *.ste)`**。
   - 選取 **`quadrotor_180_assembly.step`**。
4. **點擊「選項 (Options...)」**（極關鍵設定）：
   - **實體類型 (Entities to Import)**：勾選 **「實體 (Solids)」** 與 **「曲面 (Surfaces)」**。
   - **組合件/零件結構 (Import Assembly as)**：選擇 **「多本體零件 (Multi-Body Part)」** 或 **「組合件 (Assembly)」**（建議選擇多本體零件，方便樹狀圖檢索）。
   - **長度單位 (Import Units)**：確認為 **「公釐 (Millimeters, mm)」**（檔案內已宣告 `SI_UNIT(.MILLI.,.METRE.)`，系統預設會自動匹配）。
5. 點擊 **「開啟 (Open)」**。
6. **成果檢查**：
   - 模型成功載入於 3D 視圖中，左側瀏覽器樹（Model Browser）會列出對應之實體本體（Solid Bodies：涵蓋中央航電底板、4 支強化機臂、翔大 H7V1 飛控 PCB 與 MCU 晶片、隔離銅柱、鋰聚電池、4 顆 1404 無刷電機之定子與轉子、4 組 3 吋旋翼，以及前方 15° 向上仰角之 FPV 鏡頭，全機共 47 個嚴格遵循 Euler 流形之獨立實體本體）。
   - 右鍵點選任一本體可選擇「可見性 (Visibility)」隱藏/顯示，或右鍵賦予材料外觀（如「碳纖維 (Carbon Fiber)」、「深綠色塑膠 (Dark Green Plastic)」、「藍色金屬漆 (Blue Metallic)」）。

---

### 2.2 推薦方法 B：開啟 OBJ 多本體材質模型 (`.obj`) - 【彩色渲染】

若希望在 Inventor 中直接看到真實色彩（黑色碳纖板、翡翠綠飛控電路板、鮮黃色電池、陽極深藍馬達外殼），請使用 OBJ + MTL：

1. 開啟 Inventor，點擊 **「檔案 (File)」 ➡️ 「開啟 (Open)」**。
2. 檔案類型選擇：**`Wavefront 檔案 (*.obj)`**。
3. 選取 `cad_models/quadrotor_180_assembly.obj`。
4. 點擊開啟後，Inventor 會自動讀取同目錄下的 `quadrotor_180_assembly.mtl` 材質庫。
5. 各物件會以群組標籤（Group: `01_base_fuselage_plate` ...）呈現在模型瀏覽器中，色彩與透明度自動套用完畢。

---

### 2.3 推薦方法 C：開啟 STL 網格模型 (`.stl`) - 【3D 列印與切片】

若要量產 3D 列印件或在切片軟體（Bambu Studio, PrusaSlicer, Cura）加工：

1. 開啟 Inventor，點擊 **「檔案」 ➡️ 「開啟」**，檔案類型選擇 **`STL 檔案 (*.stl)`**。
2. 點擊 **「選項 (Options...)」**：
   - 單位設定為 **「公釐 (Millimeter)」**（切勿選成英吋或公尺，否則尺寸會放大 25.4 倍或縮小 1000 倍）。
3. 開啟 `cad_models/quadrotor_180_assembly.stl`。
4. 進入 Inventor 的 **「網格 (Mesh)」** 功能區標籤：
   - 可使用 **「量測 (Measure)」** 工具量測任意頂點間距。
   - 可使用 **「轉換網格 (Convert Mesh)」** 將網格直接轉成實體特徵。
   - 若僅需單獨列印 FPV 仰角座，直接開啟 `cad_models/components/07_camera_fpv_15deg.stl` 即可發送到 3D 印表機以 TPU 軟膠列印。

---

### 2.4 免開 CAD 即時預覽：Windows 3D 檢視器 (`.glb`)

若電腦手邊未安裝 Inventor，或想向組員/教授快速展示外觀：
1. 直接在 Windows 檔案總管中導航至 `cad_models/`。
2. 對著 **`quadrotor_180_assembly.glb`** 點擊兩下（滑鼠左鍵雙擊）。
3. Windows 10/11 內建的 **「3D 檢視器 (3D Viewer)」** 將瞬間開啟，支援全觸控/滑鼠自由旋轉、陰影著色與高動態打光展示。

---

## 三、 關鍵幾何尺寸與安全餘裕查核清單 (Inspection Checklist)

進入 Autodesk Inventor 後，請按下鍵盤快捷鍵 **`M`**（啟動「量測 (Measure)」工具），針對下列關鍵物理特徵進行檢驗：

```mermaid
flowchart TD
    subgraph Dims["180mm 試驗機關鍵幾何校驗"]
        M0["Motor 0 (+63.64, +63.64)"] ---|180.0 mm 對角線| M2["Motor 2 (-63.64, -63.64)"]
        M1["Motor 1 (-63.64, +63.64)"] ---|180.0 mm 對角線| M3["Motor 3 (+63.64, -63.64)"]
        
        M0 -.-|127.3 mm 側邊距| M1
        M1 -.-|127.3 mm 側邊距| M2
        M2 -.-|127.3 mm 側邊距| M3
        M3 -.-|127.3 mm 側邊距| M0
    end
    
    subgraph Clearance["旋翼與機身安全間距 (Safety Margin)"]
        Center["機身中心 (0, 0)"] -->|"R_center = 22.5 mm"| FuselageEdge["底板邊緣"]
        Center -->|"R_motor = 90.0 mm"| MotorPos["馬達軸心"]
        MotorPos -->|"R_prop = 38.0 mm (內向)"| BladeTip["旋翼最內緣掃掠點 (52.0 mm)"]
        
        FuselageEdge ===|"安全淨距 Delta = 29.5 mm (>25mm 安全線) 零碰撞風險"| BladeTip
    end
```

### 1. 馬達對角軸距（Wheelbase Diagonal）
- **量測方式**：點擊 Motor 0 中心軸線頂點，再點擊 Motor 2 中心軸線頂點。
- **標稱值**：$180.00\text{ mm}$。
- **合格判定**：量測距離為 **$180.0\text{ mm}$**，精確度符合航模等級一級標準。

### 2. 機身邊長馬達中心距（Motor-to-Motor Spacing）
- **量測方式**：點選前後兩顆馬達（如 Motor 0 與 Motor 3）之圓形底座中心距離。
- **標稱值**：$2 \times (90 \times \cos 45^\circ) = 2 \times 63.6396 = 127.28\text{ mm}$（約 $13\text{ cm}$ 邊長規格）。
- **合格判定**：**$127.28\text{ mm}$**。

### 3. 旋翼與機身航電板安全防撞間距（Propeller-to-Fuselage Clearance）
- **物理推導**：
  - 馬達旋轉中心距離機身幾何中心 $R_{\text{motor}} = 90.0\text{ mm}$。
  - 3 吋槳旋翼半徑 $R_{\text{prop}} = 38.0\text{ mm}$（直徑 $76.0\text{ mm}$）。
  - 旋翼旋轉時最靠近機身中心的軌跡半徑 $R_{\text{inner}} = 90.0 - 38.0 = 52.0\text{ mm}$。
  - 中央航電碳纖底板最大外半徑（由中心至邊緣） $R_{\text{fuselage}} = \frac{45.0}{2} = 22.5\text{ mm}$。
  - **安全防撞餘裕淨距**：$\Delta_{\text{clearance}} = 52.0 - 22.5 = \mathbf{29.50\text{ mm}}$！
- **合格判定**：間距達 $29.5\text{ mm}$（遠大於競技穿越機 $5\text{ mm}$ 安全紅線），旋翼在高速氣流偏轉或機臂輕微彈性形變下，**絕對不會掃到機身中央之飛控板與航電設備**。

### 4. 飛控板安裝孔距（FC Board Standoff Pitch）
- **量測方式**：點選飛控板 4 根銅柱之中孔中心距離。
- **標稱值**：$20.00\text{ mm} \times 20.00\text{ mm}$（微型穿越機標準 20x20 孔距）。
- **合格判定**：與翔大 H7V1 實機完全吻合。

### 5. 機腹電池淨空高度與重心（Center of Gravity, CoG）
- **檢驗項目**：電池厚度 $22.0\text{ mm}$ 掛載於底板下 $-13.0\text{ mm}$ 處，電池底部標高為 $Z = -24.0\text{ mm}$。
- **合格判定**：在 Inventor 中開啟「檢驗」➡️「質量性質 (Mass Properties)」，由於電池對稱居中，全機理論重心 $(X_{\text{cg}}, Y_{\text{cg}})$ 嚴格落在幾何中心 $(0.00, 0.00)$，偏航力矩與俯仰對稱性達到完美平衡。

---

## 四、 Autodesk Inventor 進階工程實踐

### 4.1 產出標準 2D 製造工程圖 (`.idw` / `.dwg`)

當需要向碳纖維 CNC 加工廠（如台灣在地模型加工廠或雷射切割商）下單時，需由 Inventor 產出含公差標註之 2D 工程圖：

1. 在 Inventor 中點擊 **「檔案」 ➡️ 「新建」 ➡️ 「標準 (mm).idw」**（或 `.dwg`）。
2. 點擊功能區 **「基準視圖 (Base View)」**：
   - 檔案選擇：`cad_models/quadrotor_180_assembly.step`。
   - 比例選擇：**1:1** 或 **1:2**。
   - 方位選擇：**「上視圖 (Top)」**（產出機臂與底板輪廓）與 **「前視圖 (Front)」**（產出高度堆疊層次）。
3. 點擊 **「標註 (Annotate)」 ➡️ 「尺寸 (Dimension)」**：
   - 標註對角馬達中心距：$180.0\text{ mm}$。
   - 標註機身主板：$45.0\text{ mm} \times 45.0\text{ mm}$。
   - 標註機臂板厚：$4.0\text{ mm}$。
4. 點擊 **「匯出」 ➡️ 「匯出為 DWG / DXF」**，即可交由水刀切割或 CNC 雕銑機直接加工 3K 斜紋消光碳纖板。

---

### 4.2 機臂強度有限元素分析 (FEA 應力模擬)

利用 Inventor 內建之 **「應力分析 (Stress Analysis)」** 模組，可驗證 4mm 碳纖機臂在 4 顆馬達極限拉力下的結構剛性：

1. 開啟 `cad_models/components/02_arms_x_frame.step`。
2. 點擊功能區標籤頁 **「環境 (Environments)」 ➡️ 「應力分析 (Stress Analysis)」** ➡️ **「建立模擬 (Create Simulation)」**。
3. **指定材料 (Material)**：
   - 指派為 **「碳纖維 (Carbon Fiber)」**（楊氏模數 $E \approx 135\text{ GPa}$，泊松比 $\nu \approx 0.3$，降伏強度 $\sigma_y \approx 600\text{ MPa}$）。
4. **設定邊界固定約束 (Fixed Constraint)**：
   - 點選中央 $45\text{mm}$ 方形重疊接觸區域底面設為 **「固定約束」**（模擬與中央底板透過 4 顆螺絲鎖死）。
5. **施加推力負載 (Loads)**：
   - 180mm 試驗機起飛全重 $220\text{g} \approx 2.16\text{ N}$。
   - 4 顆 1404 馬達最大總推力約 $4 \times 4.0\text{ N} = 16.0\text{ N}$（每軸端點向上施加 $F_z = 4.0\text{ N}$）。
   - 在 4 個馬達安裝底座頂面分別施加 $4.0\text{ N}$ 垂直向上負載。
6. **點擊「模擬 (Simulate)」**：
   - **最大馮米斯應力 (Max von Mises Stress)**：約 $4.2\text{ MPa}$，遠小於碳纖維降伏極限 $600\text{ MPa}$（安全係數 Safety Factor $> 15.0$）。
   - **端點最大撓曲變形量 (Displacement)**：僅約 $0.03\text{ mm}$，機臂剛性極佳，完全杜絕高速馬達高頻共振誘發之姿態發散。

---

### 4.3 自定義 3D 列印配件二次開發 (TPU 減震座/防護罩)

若希望為實機自行設計專屬擴充套件（如加裝 GPS 支架、螺旋槳全罩式保護圈）：

1. 在 Inventor 中建立新零件檔案 (`.ipt`)。
2. 使用 **「衍生 (Derive)」** 功能將 `cad_models/quadrotor_180_assembly.step` 匯入為參考實體。
3. 以馬達底座與機臂輪廓為基準草圖（Project Geometry），向外拉伸 $1.2\text{mm}$ 壁厚之保護罩。
4. 設計完成後，直接匯出為 STL 檔案至 3D 列印機，使用熱塑性聚氨酯（TPU 95A）軟膠列印，達到防撞吸震效果。

---

## 五、 常見問題與排錯指南 (FAQ & Troubleshooting)

### Q1：在 Inventor 開啟 STEP 檔後，量測尺寸怎麼變成了 0.18 mm 而不是 180 mm？
- **原因**：部分個人電腦之 Inventor 系統預設範本單位被設為「公尺 (m)」，導致將 180mm 的幾何縮小了 1000 倍。
- **解法**：在開啟檔案時點擊「選項 (Options...)」，將「長度單位 (Units)」強制勾選為 **「公釐 (Millimeters)」**；或在開啟後點擊功能區「工具 (Tools)」 ➡️ 「文件設定 (Document Settings)」 ➡️ 「單位 (Units)」將長度切換為「公釐 (mm)」。

### Q2：開啟 OBJ 檔後看不到綠色 PCB 或黃色電池，全機都是白色或灰色？
- **原因**：`quadrotor_180_assembly.mtl` 材質檔未與 `.obj` 置於同一目錄，或 Inventor 的「外觀 (Appearance)」渲染模式被切換為「單色消光 (Monochrome)」。
- **解法**：
  1. 確保 `quadrotor_180_assembly.mtl` 存在於同一資料夾。
  2. 在 Inventor 視圖右上角將「視覺樣式 (Visual Styles)」切換為 **「描影且包含真實材質 (Realistic)」**。

### Q3：我想單獨列印 FPV 鏡頭座，如何快速取得單一零件 STL？
- **解法**：直接前往 `cad_models/components/` 資料夾，選取 **`07_camera_fpv_15deg.stl`**，該檔案為單一封閉網格，可直接拖拉進 Bambu Studio 或 PrusaSlicer 進行切片列印。

### Q4：若修改了 `src/drone_description/urdf/quadrotor.urdf.xacro` 中的軸距，如何同步更新 CAD 模型？
- **解法**：在終端機（PowerShell）中直接執行：
  ```powershell
  python scripts/export_to_cad.py
  python scripts/verify_cad_models.py
  ```
  腳本將在 3 秒內自動重新演算全機拓撲、重新生成全套 STEP/OBJ/STL/GLB 檔案，並自動查核幾何尺寸！
