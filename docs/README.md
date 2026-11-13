# 🛸 UAV_ROS_NCU 專案文檔與技術手冊主索引目錄 (Master Documentation Index)

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控與空間感知專題）  
> **當前分支**：`boyu`  
> **目標硬體**：台灣翔大模型 **SDMODEL H7V1 (`SDMODELH7V1`)** / 台灣方舟科技 **ArkLab HJ743**（STM32H743 @ 480MHz）與 Gazebo Harmonic 200Hz SITL 雙軌系統  
> **更新日期**：2026-11-13  

歡迎查閱 `UAV_ROS_NCU` 專案技術文件庫！本目錄採現代 **Docs-as-Code** 體系分類，將專案中的飛控核心數學、實機接線、答辯問答與理論講堂結構化管理。所有文件皆受 Git 版本控制並與程式碼同步演進。

---

## 快速跳轉分類導覽

```
docs/
├── 00_index.md (本主索引文件)
├── 01_manuals/                 ── 實戰操作手冊與硬體接線
├── 02_meeting_and_qa/          ── 教授報告、組員答辯與考前速查
├── 03_troubleshooting/         ── Docker/WSL2/GPU 故障排查
├── theory_masterclass/         ── 四軸無人機動力學與控制理論全書
└── autodev_logs/               ── 每日自動研發與巡檢歷史日誌
```

---

## 1. 📘 實戰操作與硬體手冊 (`docs/01_manuals/`)

| 文件名稱 | 核心內容說明 | 適用對象 / 使用時機 |
| :--- | :--- | :--- |
| 🚀 **[boost_full_stack_manual.md](./01_manuals/boost_full_stack_manual.md)** | **【最核心全棧手冊】** 記錄底層 200Hz/100Hz C++ 飛控（5 態 Spool 軟啟動、AFF 角加速度前饋、線上懸停推力學習）、MAVLink 橋接器（H7V1 姿態/速度座標系校正、EKF3 水平健康度、2S~8S 低電壓返航、室內 VIO `VISION_POSITION_ESTIMATE`）與上層 8-態 FSM + L1 幾何航跡追隨器；含完整數學推導、`verify_boost_stack.py` 驗證與 SOP。 | 程式碼修改、實驗室調參、全功能實戰測試 |
| 🛠️ **[xiangda_h7v1_handbook.md](./01_manuals/xiangda_h7v1_handbook.md)** | **【翔大 H7V1 專屬實機手冊】** 台灣翔大模型 `SDMODEL H7V1` (`SDMODELH7V1`) 官方硬體規格（單 BMI270、BMP280、128MB W25Nxx Flash）、`SERIAL0~7` 完整腳位表（避開內部藍牙 `SERIAL2`）、`BATT_*` 電壓電流設定，以及**手邊僅有 H7V1 裸板時的 Type-C 單板驗證 SOP** 與周邊擴充指南。 | **主力實機飛控 (H7V1)** 裸板測試、硬體接線、實機飛行 |
| 🔌 **[arklab_hj743_handbook.md](./01_manuals/arklab_hj743_handbook.md)** | **【備用飛控與代碼整改指南】** 台灣方舟科技 ArkLab HJ743 (STM32H743) 完整引腳定義、TELEM1 接線規範、MAVLink 參數檔使用說明，以及 4 個手把手代碼整改實戰。 | 備用飛控參考、自主修改 C++/Python 代碼 |

---

## 2. 🎓 會議答辯、組員解密與速查 (`docs/02_meeting_and_qa/`)

| 文件名稱 | 核心內容說明 | 適用對象 / 使用時機 |
| :--- | :--- | :--- |
| 👨‍🏫 **[professor_presentation.md](./02_meeting_and_qa/professor_presentation.md)** | **【向教授報告答辯全攻略】** 包含 4 大階段串級控制邏輯架構、教授必問經典考題應答要點、10 分鐘口頭報告講稿骨架與投影片設計指引。 | 專題會議前夕、期中期末口試口頭報告 |
| 👥 **[teammate_inquiry_brief.md](./02_meeting_and_qa/teammate_inquiry_brief.md)** | **【組員問題大解密】** 深入解密 ArduPilot 開源套件龐大結構、長時模擬墜機真正原因（混控積分飽和未反饋）、板載感測器（IMU/氣壓計/磁力計）數據流向。 | 組員技術討論、程式碼審查、解答疑難雜症 |
| ⚡ **[quick_study_cheatsheet.md](./02_meeting_and_qa/quick_study_cheatsheet.md)** | **【10 分鐘考前/答辯速查表】** 精簡提煉控制器數學公式、關鍵參數表格與一問一答速查，去除繁瑣文字，直擊核心重點。 | 上台前 10 分鐘快速複習、考前重點衝刺 |

---

## 3. 🛠️ 環境配置與排錯指南 (`docs/03_troubleshooting/`)

| 文件名稱 | 核心內容說明 | 適用對象 / 使用時機 |
| :--- | :--- | :--- |
| 🐳 **[docker_wsl_guide.md](./03_troubleshooting/docker_wsl_guide.md)** | **【Dev Container 與 WSL2 排錯指南】** 解析 Docker 守護進程未啟動、WSL2 與 Docker 網路橋接異常、XLaunch 3D GPU GUI 加速與 DISPLAY 顯示問題排除。 | 容器啟動失敗、模擬器畫面黑屏或打不開時 |

---

## 4. 📐 四軸無人機理論大師講堂 (`docs/theory_masterclass/`)

深入剖析現代四軸無人機必備之應用數學、剛體物理與控制理論：

- 🧭 **[00_curriculum_overview.md](./theory_masterclass/00_curriculum_overview.md)**：四軸無人機大師理論全書總覽與課綱路徑。
- 📐 **[module_01_linear_algebra_and_geometry.md](./theory_masterclass/module_01_linear_algebra_and_geometry.md)**：模組一：旋轉矩陣、SO(3) 李代數、四元數與座標系轉換。
- 🌪️ **[module_02_quadrotor_dynamics.md](./theory_masterclass/module_02_quadrotor_dynamics.md)**：模組二：牛頓-尤拉剛體動力學方程與螺旋槳空氣動力學。
- 🎛️ **[module_03_control_theory_and_pid.md](./theory_masterclass/module_03_control_theory_and_pid.md)**：模組三：經典串級控制、sqrt_controller 非線性平滑減速與 AC_PID 濾波抗飽和。
- 🚀 **[module_04_state_space_and_advanced.md](./theory_masterclass/module_04_state_space_and_advanced.md)**：模組四：狀態空間模型、可觀可控性、LQR 與卡爾曼濾波 (EKF) 導論。

---

## 5. 📜 每日自動研發歷史日誌 (`docs/autodev_logs/`)

記錄專案自動巡檢、代碼健康度檢查與歷次開發里程碑日誌（2026-10-23 至 2026-11-04）。
- 詳見：**[docs/autodev_logs/](./autodev_logs/)**

---

### 💡 專案快速啟動快捷指令 (Quick Commands)
```bash
# 1. 執行全棧自動化驗證測試
python3 verify_boost_stack.py

# 2. 啟動 Gazebo SITL 模擬飛行
./run_flight_test.sh

# 3. 啟動互動式鍵盤遙控 HUD
./teleop.sh

# 4. 啟動 ArkLab HJ743 實體飛控通訊 (桌面無槳安全模式)
ros2 launch drone_description hardware_hj743.launch.py port:=/dev/ttyACM0 baud:=921600
```
