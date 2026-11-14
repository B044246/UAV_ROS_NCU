# 🛸 180mm 試驗無人機 CAD 模型庫 (Autodesk Inventor Ready)

本目錄存放國立中央大學 (NCU) 180mm 微型四軸試驗無人機之 1:1 標準工程 CAD 3D 模型。模型完全對齊專案 URDF 物理模型檔 [`quadrotor.urdf.xacro`](../src/drone_description/urdf/quadrotor.urdf.xacro) 與台灣翔大模型 `SDMODEL H7V1` 實機規格。

---

## 一、 CAD 檔案清單與格式說明

| 檔案名稱 | 格式與標準 | 適用軟體 / 使用情境 | 核心特點 |
| :--- | :--- | :--- | :--- |
| ⭐ **`quadrotor_180_assembly.step`** | **ISO 10303-21 STEP (AP214/AP203)** | **Autodesk Inventor（首選推薦）**、SolidWorks、Fusion 360、CATIA | **多本體實體模型 (Multi-Solid B-Rep)**。包含 47 個嚴格遵循 Euler 流形之獨立實體本體（對應 7 大零組件），可在 Inventor 中直接建立 2D 尺寸標註工程圖、干涉碰撞檢查、質量幾何特性計算與 FEA 應力分析。公釐 (mm) 工程標準單位。 |
| 🎨 **`quadrotor_180_assembly.obj`**<br/>**`quadrotor_180_assembly.mtl`** | **Wavefront OBJ + MTL** | **Autodesk Inventor 2020+**、Blender、Rhino | **多物件樹結構與材質庫**。包含碳纖維主板、綠色飛控 PCB、金色接腳、陽極藍電機外殼與黃色鋰聚電池真實材質渲染。 |
| 🖨️ **`quadrotor_180_assembly.stl`** | **3D 網格 (Binary STL)** | **Inventor Mesh 工作區**、Cura、Bambu Studio、PrusaSlicer | **全機單一組裝網格**。用於 3D 列印全機防護罩切片、空間干涉比對與快速 3D 量測。 |
| 👁️ **`quadrotor_180_assembly.glb`** | **glTF 2.0 Binary** | **Windows 內建「3D 檢視器」**、Web 3D 瀏覽器 | **即時免安裝點擊預覽**。在 Windows 檔案總管中雙擊即可 360 度旋轉檢查全機配色與構造。 |
| 📁 **`components/`** | **分件庫 (STEP / OBJ / STL)** | 獨立零件加工、CNC 洗床出圖、TPU 支架 3D 列印 | 收錄 7 大獨立零組件（底板、機臂、飛控、電池、馬達、螺旋槳、FPV 鏡頭）之獨立檔案。 |

---

## 二、 實機幾何規格對照表 (Autodesk Inventor 1:1 實體量測基準)

| 幾何特徵項 | 實機測量標稱值 | CAD 模型輸出值 | 誤差與公差 | 備註說明 |
| :--- | :--- | :--- | :--- | :--- |
| **馬達對角軸距** | 180.0 mm | **180.0 mm** | 0.0 mm | 對角電機旋轉中心距 ($R=90\text{mm}$) |
| **機身馬達間距** | 127.3 mm ~ 130.0 mm | **127.28 mm** | 0.0 mm | 45° Quad-X 邊長間距 ($2 \times 63.64\text{mm}$) |
| **螺旋槳直徑** | 76.0 mm (3.0 吋) | **76.0 mm** | 0.0 mm | 半徑 38.0 mm 空氣動力扭轉三葉槳 |
| **對角含葉片外廓** | 240.0 mm ~ 256.0 mm | **256.0 mm** | 0.0 mm | 最大旋轉外徑包絡 ($180 + 2 \times 38\text{mm}$) |
| **中央機身底板** | 45.0 x 45.0 x 3.0 mm | **45.0 x 45.0 x 3.0 mm** | 0.0 mm | 碳纖維主板，含 6mm 倒角與 FC 孔位 |
| **飛控電路板** | 30.0 x 30.0 x 1.6 mm | **30.0 x 30.0 x 1.6 mm** | 0.0 mm | 翔大 H7V1 (Kakute H7) 20x20mm 孔距 |
| **無刷馬達規格** | 1404 / 1504 | **直徑 18.0 mm，高 12.0 mm** | 0.0 mm | 銀色定子 + 陽極藍轉子外殼 |
| **全機垂直總堆疊高** | 45.0 mm ~ 52.0 mm | **50.19 mm** | 0.0 mm | 機腹電池底部至馬達軸心頂端 |
| **機身空重 / 起飛全重**| 132g / 220g | **132g / 220g** | 0.0 g | 搭配 3S/4S 650-850mAh 電池 |

---

## 三、 快速操作指令

- **重新生成所有 CAD 模型**：
  ```powershell
  python scripts/export_to_cad.py
  ```
- **執行 CAD 幾何尺寸與格式驗證**：
  ```powershell
  python scripts/verify_cad_models.py
  ```

詳細的 Autodesk Inventor 開啟步驟、單位設定與量測 SOP，請參閱：  
👉 **[`docs/01_manuals/inventor_cad_inspection_guide.md`](../docs/01_manuals/inventor_cad_inspection_guide.md)**
