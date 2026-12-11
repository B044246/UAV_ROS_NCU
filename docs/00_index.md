# 🛸 UAV_ROS_NCU 專案文檔與技術手冊主索引目錄 (Master Documentation Index)

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控與空間感知專題）  
> **當前分支**：`autodev/2026-11-22`  
> **目標硬體**：台灣翔大模型 **SDMODEL H7V1 (`SDMODELH7V1`)** / 台灣方舟科技 **ArkLab HJ743**（STM32H743 @ 480MHz）與 Gazebo Harmonic 200Hz SITL 雙軌系統  
> **更新日期**：2026-12-01  

歡迎查閱 `UAV_ROS_NCU` 專案技術文件庫！本目錄採現代 **Docs-as-Code** 體系分類，將專案中的 ROS 2 系統架構、飛控核心數學、實機接線、答辯問答、專題深度知識庫與理論講堂結構化管理。所有文件皆受 Git 版本控制並與程式碼同步演進。

---

## 快速跳轉分類導覽

```
docs/
├── 00_index.md (本主索引文件)
├── README.md                   ── 文檔庫精簡入口指標
├── 01_manuals/                 ── 實戰操作手冊與硬體接線
├── 02_meeting_and_qa/          ── 教授報告、組員答辯與考前速查
├── 03_troubleshooting/         ── Docker/WSL2 系統故障排查
├── 04_knowledge_base/          ── 專題核心知識庫（ROS 2 底層、飛控、導航、GPU 加速、教材地圖）
├── theory_masterclass/         ── 四軸無人機動力學與控制理論全書
└── autodev_logs/               ── 每日自動研發與巡檢歷史日誌
```

---

## 1. 📘 實戰操作與硬體手冊 (`docs/01_manuals/`)

| 文件名稱 | 核心內容說明 | 適用對象 / 使用時機 |
| :--- | :--- | :--- |
| 🧭 **[ros2_foundations_and_project_architecture.md](./01_manuals/ros2_foundations_and_project_architecture.md)** | **【ROS 2 Jazzy 核心基礎與全系統架構全書】** 專為重新打穩 ROS 2 基礎設計，100% 對齊 `src/` 實碼：涵蓋 `docs/` 重整導覽、Workspace/Colcon 與雙重 Overlay 陷阱、Computation Graph（Node/Timer/Spin/單執行緒阻塞/`use_sim_time` 實況）、全 9 節點圖譜與 Topic/Service/Action/Parameter 總表（含 33+15+29+11 參數盤點）、QoS 與 `ROS_DOMAIN_ID`、Launch 與 `ros_gz_bridge`、TF2/URDF/REP 103/105/145，以及 CLI 除錯手冊與實碼提醒。 | **ROS 2 基礎重建必讀**、全專案架構總覽、除錯速查 |
| 🛰️ **[mission_planner_sim_and_hardware_guide.md](./01_manuals/mission_planner_sim_and_hardware_guide.md)** | **【ArduPilot Mission Planner 模擬設定、操作與實機協作全攻略】** 釐清官方地面站 vs ROS 2 導航節點差異，手把手教導如何以 Gazebo Harmonic (`sim_mavlink_gcs_bridge.py`) 或內建 SITL 連線 Windows Mission Planner (UDP 14550)，完整涵蓋 HUD/地圖 `Fly To Here`/`PLAN` 航點上傳/PID 線上調參，以及與實體 `SDMODEL H7V1` 飛控三方協作安全規範。 | **Mission Planner 地面站必讀**、Gazebo 模擬聯調、航線規劃、實機協作 |
| 🛸 **[h7v1_and_system_operation_guide.md](./01_manuals/h7v1_and_system_operation_guide.md)** | **【H7V1 實機與 Gazebo 模擬全棧操作教學指引】** 手把手教導如何操作本專案：手邊僅有 H7V1 裸板時的 Type-C 桌面單板測試 SOP（BMI270 IMU 50Hz `/imu/data`、`/ardupilot/attitude`、`/ardupilot/motor_outputs`、`test_h7v1_bench_suite.py` 自動混控體檢、一鍵內建虛擬 RC 搖桿 HUD `-RcOverride`、實機 PWM 驅動 Gazebo 與 RViz2 `/tf` 同步 3D 升空 `-PwmLiftSim`、合成 VIO/GPS 注入 EKF3 `-SynthSensor` 與 RViz2 `-Rviz`）、官方 Mission Planner / QGC 雙向 UDP 14550 透傳、Gazebo 模擬器全功能操作與未來穿越機硬體加裝指南。 | **新手必讀**、H7V1 桌面單板測試與合成試飛、模擬器手把手操作、地面站雙向對接 |
| 🚀 **[boost_full_stack_manual.md](./01_manuals/boost_full_stack_manual.md)** | **【最核心全棧手冊】** 記錄底層 200Hz/100Hz C++ 飛控（5 態 Spool 軟啟動、AFF 角加速度前饋、線上懸停推力學習）、MAVLink 橋接器（H7V1 姿態/速度座標系校正、EKF3 水平健康度、2S~8S 低電壓返航、室內 VIO `VISION_POSITION_ESTIMATE`）與上層 8-態 FSM + L1 幾何航跡追隨器；含完整數學推導、`verify_boost_stack.py` 驗證與 SOP。 | 程式碼修改、實驗室調參、全功能實戰測試 |
| 🛠️ **[xiangda_h7v1_handbook.md](./01_manuals/xiangda_h7v1_handbook.md)** | **【翔大 H7V1 專屬實機手冊】** 台灣翔大模型 `SDMODEL H7V1` (`SDMODELH7V1`) 官方硬體規格（單 BMI270、BMP280、128MB W25Nxx Flash）、`SERIAL0~7` 完整腳位表、`BATT_*` 電壓電流設定、桌面裸板參數檔 vs **ALAN X150 4S 實飛專用參數檔（室外 GPS+羅盤 / 室內 VIO+光流）**、Type-C 單板驗證與 3D 數位孿生 SOP。 | **主力實機飛控 (H7V1)** 裸板測試、實飛參數、硬體接線 |
| 📐 **[inventor_cad_inspection_guide.md](./01_manuals/inventor_cad_inspection_guide.md)** | **【Autodesk Inventor CAD 檢查與實體對接操作手冊】** 手把手教導如何在 Autodesk Inventor 2020~2026+ 中開啟 `cad_models/` 之 180mm 試驗機 CAD 模型：STEP 實體多本體組合件 (`.step`)、OBJ+MTL 材質模型 (`.obj`)、STL 製造切片網格 (`.stl`) 與 Windows 即時預覽 (`.glb`)。含馬達軸距、旋翼防撞餘裕淨距 (29.5mm)、2D 工程圖 (`.idw`) 匯出與 FEA 應力模擬 SOP。 | **CAD/結構工程必讀**、機身尺寸複核、Inventor 操作、3D 列印配件二次開發 |
| 🛸 **[alan_x150_cad_guide.md](./01_manuals/alan_x150_cad_guide.md)** | **【翔大 ALAN X150 V5 原生參數化 CAD 手冊 (相容 SDMODEL H7V1)】** 透過 Autodesk Inventor 2026 COM API 依正規機械 CAD 邏輯建置 11 個 100% 全約束單實體零件、46 道健康配合 21 實例零干涉組合件與解析 STEP（11 實體、0 碎面），並提供 **5 片碳纖板 1:1 mm CNC 2D DXF 匯出** (`cad_models/dxf/*.dxf`) 與 **3 款 3D 列印 TPU 固定座 STL** (`cad_models/tpu_mounts/*.stl`：ELRS 天線+電容、GPS+羅盤、下視光流+ToF)。 | **ALAN X150 機型必讀**、CNC DXF 加工、3D 列印 TPU 配件 |
| 🔧 **[alan_x150_sim_mounting_guide.md](./01_manuals/alan_x150_sim_mounting_guide.md)** | **【實機裝備裝載至電腦模擬器完整操作指南】** 完整對照您的實機採購清單（ALAN X150 V5 CAD、SDMODEL H7V1 + PDB、SEQURE E70 G2 70A ESC、GEPRC SPEEDX2 1404 3850KV、GEPRC Storm2.0 4S 850mAh 150C、Gemfan Hurricane 3020-3、RadioMaster XR2 Nano ELRS 及可選 GPS/羅盤/下視測距）如何一鍵透過 `profile:=alan_x150_4s` 裝載於 Gazebo Harmonic 模擬器並驗證各項感測器話題。 | **實機裝配進模擬必讀**、4S/1404/150mm 模擬參數、可選感測器掛載 |
| 🔌 **[arklab_hj743_handbook.md](./01_manuals/arklab_hj743_handbook.md)** | **【備用飛控與代碼整改指南】** 台灣方舟科技 ArkLab HJ743 (STM32H743) 完整引腳定義、TELEM1 接線規範、MAVLink 參數檔使用說明，以及 4 個手把手代碼整改實戰。 | 備用飛控參考、自主修改 C++/Python 代碼 |
| 🧰 **[uav_hardware_component_selection_guide.md](./01_manuals/uav_hardware_component_selection_guide.md)** | **【無人機全零部件選型、配電與動力匹配精通手冊】** 從零基礎到精熟無人機組裝：電氣與訊號拓撲（強電/弱電隔離）、飛控晶片架構（F4/F7/H743、BMI270/ICM42688）、4-in-1 電調與 DShot300/600 雙向轉速回傳、無刷馬達定子尺寸與 KV 物理意義、螺旋槳螺距氣動計算、LiPo S數與 C 數放電校核、推重比 (TWR) 五部曲閉環計算、專案 180mm / 5 吋 FPV / 450mm ROS 機型清單、以及防煙阻斷器與防炸機安全 SOP。 | **零基礎硬體自組必讀**、動力計算、全零組件選型、防炸機避坑指南 |

---

## 2. 🎓 會議答辯、組員解密與速查 (`docs/02_meeting_and_qa/`)

| 文件名稱 | 核心內容說明 | 適用對象 / 使用時機 |
| :--- | :--- | :--- |
| 👨‍🏫 **[professor_presentation.md](./02_meeting_and_qa/professor_presentation.md)** | **【向教授報告答辯全攻略】** 包含 4 大階段串級控制邏輯架構、教授必問經典考題應答要點、10 分鐘口頭報告講稿骨架與投影片設計指引。 | 專題會議前夕、期中期末口試口頭報告 |
| 📋 **[h7v1_professor_progress_report.md](./02_meeting_and_qa/h7v1_professor_progress_report.md)** | **【教授專題進度彙報：H7V1 實機測試與感測器狀態報告】** 彙整 `SDMODEL H7V1` (`COM3`) 實測數據：BMI270 / BMP280 取樣率與噪聲、BetaFlight-X 無槳混控極性、128MB DataFlash、合成定位 EKF 回應與全棧自動化驗證結果。 | **最新進度彙報**、向教授展示 H7V1 實機與感測器測試成果 |
| 👥 **[teammate_inquiry_brief.md](./02_meeting_and_qa/teammate_inquiry_brief.md)** | **【組員問題大解密】** 深入解密 ArduPilot 開源套件龐大結構、長時模擬墜機真正原因（混控積分飽和未反饋）、板載感測器（IMU/氣壓計/磁力計）數據流向。 | 組員技術討論、程式碼審查、解答疑難雜症 |
| ⚡ **[quick_study_cheatsheet.md](./02_meeting_and_qa/quick_study_cheatsheet.md)** | **【10 分鐘考前/答辯速查表】** 精簡提煉控制器數學公式、關鍵參數表格與一問一答速查，去除繁瑣文字，直擊核心重點。 | 上台前 10 分鐘快速複習、考前重點衝刺 |
| 📚 **[ardupilot_control_references.md](./02_meeting_and_qa/ardupilot_control_references.md)** | **【底層飛控權威資料來源與文獻手冊】** 嚴謹收錄 ArduPilot 官方開源原始碼路徑、官方開發者手冊、Leonard Hall 研討會影音、AIAA 同行評審學術論文，以及與本專案 C++ 代碼之百分之百精確映射。 | 撰寫專題論文、技術報告、答辯溯源引證 |
| 🔰 **[control_principles_and_beginner_guide.md](./02_meeting_and_qa/control_principles_and_beginner_guide.md)** | **【底層飛控設計哲學與小白操作指南】** 用生活比喻（騎機車、開車煞車、平衡木）解密為何不用一行線性 PID，橫向深度對比 LQR、反步法、滑模與 MPC 的工程取捨，提供端到端 Mermaid 數據流向與 Gazebo/實機小白手把手飛行 SOP。 | 零基礎入門、理解演算法痛點與取捨、照著步驟手動實飛 |
| 📊 **[visual_control_intuition_guide.md](./02_meeting_and_qa/visual_control_intuition_guide.md)** | **【直角坐標圖解、變數數據流與感測器反應指南】** 以 Mermaid 直角坐標曲線 (`sqrt_controller`、PID 風擾時間響應)、180mm H7V1 一秒鐘真實數值全鏈路接力（`m → m/s → m/s² → rad → rad/s → N → PWM/RPM`）、五大感測器腦中劇本與視覺化練習取代死算數學題。 | **看不懂純公式時必讀**、建立感測器-公式-馬達直覺反應 |

---

## 3. 🛠️ 環境配置與排錯指南 (`docs/03_troubleshooting/`)

| 文件名稱 | 核心內容說明 | 適用對象 / 使用時機 |
| :--- | :--- | :--- |
| 🐳 **[docker_wsl_guide.md](./03_troubleshooting/docker_wsl_guide.md)** | **【Dev Container 與 WSL2 排錯指南】** 解析 Docker 守護進程未啟動、WSL2 與 Docker 網路橋接異常、XLaunch 3D GPU GUI 加速與 DISPLAY 顯示問題排除。 | 容器啟動失敗、模擬器畫面黑屏或打不開時 |

---

## 4. 📚 專題核心知識庫與教材地圖 (`docs/04_knowledge_base/`)

將長期開發與《Mastering ROS 2 (4th Ed)》研讀所沉澱的核心架構、演算法公式、環境 SOP 與學習地圖，依五大主題模組結構化歸檔（共 11 篇專題文檔）：

### 4.1 模組一：ROS 2 通訊底層與系統架構 (`01_ros2_architecture/`)
| 文件名稱 | 核心知識點 | 對應程式碼錨點 |
| :--- | :--- | :--- |
| 🧱 **[client_libraries_and_executors.md](./04_knowledge_base/01_ros2_architecture/client_libraries_and_executors.md)** | 純 C 核心 `rcl`、`rclcpp` vs `rclpy`（C++ 內環 + Python 外環權衡）、Executor 執行緒調度與零拷貝 IPC | `native_flight_controller.cpp`<br/>`mission_planner.py` |
| ⚡ **[transport_protocols_tcp_udp.md](./04_knowledge_base/01_ros2_architecture/transport_protocols_tcp_udp.md)** | TCP vs UDP 本質對比、隊頭阻塞（HoL Blocking）相位延遲推導、Shared Memory (SHM) 本機零拷貝 | `sim.launch.py` (`/odom`) |
| 🌐 **[rmw_and_dds_deep_dive.md](./04_knowledge_base/01_ros2_architecture/rmw_and_dds_deep_dive.md)** | RMW 抽象層（Fast-DDS / Cyclone-DDS / Zenoh 動態切換）、DDS 全域資料空間、SPDP/SEDP 與 `ROS_DOMAIN_ID` 連接埠公式 | `RMW_IMPLEMENTATION` / `ROS_DOMAIN_ID` |
| 🎛️ **[qos_engineering_guide.md](./04_knowledge_base/01_ros2_architecture/qos_engineering_guide.md)** | Reliability / Durability / History / Deadline、`Depth=1` 防緩衝膨脹、QoS 相容性矩陣與 C++/Python 樣板 | `native_flight_controller.cpp`<br/>`mission_planner.py` |

### 4.2 模組二：飛控演算法與控制理論 (`02_flight_control/`)
| 文件名稱 | 核心知識點 | 對應程式碼錨點 |
| :--- | :--- | :--- |
| 🧭 **[attitude_control_and_pd.md](./04_knowledge_base/02_flight_control/attitude_control_and_pd.md)** | 四元數轉尤拉角奇異點防護、100Hz 內環 PD 控制律與 0.70kg 阻尼增益矩陣 | `native_flight_controller.cpp#L65-L144` |
| 🎚️ **[filtering_and_motor_mixer.md](./04_knowledge_base/02_flight_control/filtering_and_motor_mixer.md)** | PT1 一階低通濾波離散化、Quad-X 混控矩陣與 Roll/Pitch 優先動態解飽和演算法 | `native_flight_controller.cpp#L169-L248` |
| 🌍 **[world_frame_decoupling.md](./04_knowledge_base/02_flight_control/world_frame_decoupling.md)** | 雙向 $R_z(\psi)$ 旋轉解耦、中環 D-on-M 速度 PID + 10Hz PT1 + 條件抗飽和與傾角推力餘弦補償 | `mission_planner.py#L634-L664, L1003-L1135` |

### 4.3 模組三：任務規劃與自主導航 (`03_mission_navigation/`)
| 文件名稱 | 核心知識點 | 對應程式碼錨點 |
| :--- | :--- | :--- |
| 🔄 **[flight_state_machine.md](./04_knowledge_base/03_mission_navigation/flight_state_machine.md)** | 8 態有限狀態機（STANDBY..EMERGENCY）轉換圖、無擾動風場積分轉移與平滑斜坡起飛 / 地面防翻車 | `mission_planner.py#L13-L23, L429-L502` |
| 🛰️ **[guidance_and_failsafe.md](./04_knowledge_base/03_mission_navigation/guidance_and_failsafe.md)** | L1 / Carrot-Chasing 非線性航段追蹤、6 方位 3D 柔性地理圍籬與里程計/EKF3 雙重看門狗 | `mission_planner.py#L286-L346, L715-L791` |

### 4.4 模組四 & 五：模擬環境加速與教材進度 (`04_simulation_and_env/` & `05_curriculum_roadmap/`)
| 文件名稱 | 核心知識點 | 對應錨點 |
| :--- | :--- | :--- |
| 🖥️ **[wsl2_gpu_acceleration_guide.md](./04_knowledge_base/04_simulation_and_env/wsl2_gpu_acceleration_guide.md)** | ASUS TUF 雙顯卡（Intel + RTX 4050）D3D12 直通、VcXsrv、`glxinfo` 驗證與 Gazebo 多重 `/clock` 排除 SOP | `.devcontainer/devcontainer.json`<br/>`Dockerfile` |
| 🗺️ **[mastering_ros2_roadmap.md](./04_knowledge_base/05_curriculum_roadmap/mastering_ros2_roadmap.md)** | 《Mastering ROS 2 (4th Ed)》全書 16 章與本專案實作對齊總表與三階段學習路線 | 全專案 `src/` 套件 |

---

## 5. 📐 四軸無人機理論大師講堂 (`docs/theory_masterclass/`)

深入剖析現代四軸無人機必備之應用數學、剛體物理與控制理論：

- 🧭 **[00_curriculum_overview.md](./theory_masterclass/00_curriculum_overview.md)**：四軸無人機大師理論全書總覽與課綱路徑。
- 📐 **[module_01_linear_algebra_and_geometry.md](./theory_masterclass/module_01_linear_algebra_and_geometry.md)**：模組一：旋轉矩陣、SO(3) 李代數、四元數與座標系轉換。
- 🌪️ **[module_02_quadrotor_dynamics.md](./theory_masterclass/module_02_quadrotor_dynamics.md)**：模組二：牛頓-尤拉剛體動力學方程與螺旋槳空氣動力學。
- 🎛️ **[module_03_control_theory_and_pid.md](./theory_masterclass/module_03_control_theory_and_pid.md)**：模組三：經典串級控制、sqrt_controller 非線性平滑減速與 AC_PID 濾波抗飽和。
- 🚀 **[module_04_state_space_and_advanced.md](./theory_masterclass/module_04_state_space_and_advanced.md)**：模組四：狀態空間模型、可觀可控性、LQR 與卡爾曼濾波 (EKF) 導論。

---

## 6. 🗺️ 全系統知識地圖與文檔/代碼精確對照表 (Master Knowledge Map)

針對專案使用者與研發者最關切的**「底層飛控全套邏輯、結構與數學原理」**，本表建立了理論手冊、演算法公式、專案原始碼行號與自動化驗證腳本的四維精確對照，所有文件皆已於本專案完備收錄：

| 理論核心 / 功能模組 | 理論推導與概念解說文件 | 原始碼實作檔案與精確行號 | 核心方程式 / 演算法精華 | 自動化單元與整合驗證 |
| :--- | :--- | :--- | :--- | :--- |
| **空間旋轉與座標轉換** (ENU $\leftrightarrow$ NED/FRD) | [`module_01#第2講`](./theory_masterclass/module_01_linear_algebra_and_geometry.md#第-2-講so3-旋轉矩陣與四大航太座標系轉換) | [`mission_planner.py#L656-L664`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L656-L664) | $v^W = R_z(\psi) v^B$<br/>解除機體偏航耦合造成的橢圓進動 | `verify_flight.py`<br/>`verify_boost_stack.py: Test 1` |
| **Tilt-Twist 李代數姿態解耦** | [`module_01#第3.3節`](./theory_masterclass/module_01_linear_algebra_and_geometry.md#33-傾斜-扭轉分解-tilt-twist-separation-推力向量與航向旋轉的幾何解耦) | [`mission_planner.py#L1064-L1134`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L1064-L1134) | $q = q_{\text{tilt}} \otimes q_{\text{twist}}$<br/>杜絕大偏航指令誘發機身翻滾掉高 | `verify_boost_stack.py: Test 2 & 3` |
| **主慣性軸特徵值對角化** | [`module_01#第4講`](./theory_masterclass/module_01_linear_algebra_and_geometry.md#第-4-講慣性矩陣-inertia-tensor-與主慣性軸特徵值對角化) | [`quadrotor.urdf.xacro#L51-L56`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro#L51-L56)<br/>[`quadrotor.urdf.xacro#L90-L96`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro#L90-L96) | $I = \text{diag}(I_{xx}, I_{yy}, I_{zz})$<br/>消除非對角慣性積交叉動態干擾 | Gazebo 物理引擎剛體模擬 |
| **6-DOF 牛頓-尤拉非線性動力學** | [`module_02#第5講`](./theory_masterclass/module_02_quadrotor_dynamics.md#第-5-講牛頓-尤拉運動方程式-newton-euler-formulation) | [`mission_planner.py#L1071-L1075`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L1071-L1075) | $m\ddot{p} = R F_z - mg$<br/>$I\dot{\omega} + \omega \times I\omega = \tau$<br/>$\text{Pitch}=\text{atan2}(a_x, g)$ | Gazebo 物理整合閉環測試 |
| **旋翼混控分配 (Quad-X Mixer)** | [`module_02#第6.2節`](./theory_masterclass/module_02_quadrotor_dynamics.md#62-混控映射矩陣-quad-x-mixer-matrix) | [`ac_attitude_control.hpp#L400-L436`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L400-L436) | $[T, \tau_\phi, \tau_\theta, \tau_\psi]^T = M \cdot [T_0, T_1, T_2, T_3]^T$ | `verify_boost_stack.py: Test 2 & 4` |
| **姿態優先動態解飽和混控** | [`module_02#第6.3節`](./theory_masterclass/module_02_quadrotor_dynamics.md#63-工業級靈魂ardupilot-ap_motorsmatrix-姿態優先解飽和演算法) | [`ac_attitude_control.hpp#L358-L462`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L358-L462) | 15% Headroom $\to$ Roll/Pitch 優先縮放 $\to$ 裁減偏航力矩保護機身不翻車 | `verify_boost_stack.py: Test 2` (`AP_MotorsMatrix`) |
| **旋翼地面效應與學習防線** | [`module_02#第6.4節`](./theory_masterclass/module_02_quadrotor_dynamics.md#64-地面效應空氣動力學-ground-effect-aerodynamics-與自適應門檻-z--040textm-gate) | [`ac_attitude_control.hpp#L324-L342`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L324-L342)<br/>[`mission_planner.py#L836-L865`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L836-L865) | $\frac{T_{\text{IGE}}}{T_{\text{OGE}}} = \frac{1}{1-(R/4z)^2}$<br/>嚴格 $z > 0.40\text{m}$ 門檻防止懸停推力被地效污染 | `verify_boost_stack.py: Test 2 & 3` |
| **馬達 5 態軟啟動狀態機** | [`boost_full_stack_manual.md`](./01_manuals/boost_full_stack_manual.md#22-arducopter-5-階段馬達軟啟動狀態機-ap_spoolstatemachine-與安全解鎖控制) | [`ac_attitude_control.hpp#L192-L289`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L192-L289) | `SHUT_DOWN` $\to$ `SPIN_WHEN_ARMED` $\to$ `SPOOLING_UP` $\to$ `THROTTLE_UNLIMITED` | `verify_boost_stack.py: Test 2 & 4` |
| **串級雙閉環架構與頻寬分離** | [`module_03#第7講`](./theory_masterclass/module_03_control_theory_and_pid.md#第-7-講傳遞函數頻域響應與串級雙閉環架構) | [`ardupilot_flight_controller_node.cpp#L125-L126`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L125-L126) (200Hz)<br/>[`mission_planner.py#L226-L227`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L226-L227) (50Hz) | 頻寬分離率 4:1，內環超快撫平氣流，消除外環自激振盪 | `verify_boost_stack.py: Test 4` |
| **工業級抗飽和濾波 PID** | [`module_03#第8講`](./theory_masterclass/module_03_control_theory_and_pid.md#第-8-講工業級-pid-的工程數學與防禦性演算法) | [`ac_attitude_control.hpp#L49-L180`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L49-L180) | D-on-M 消除打舵衝擊 + PT1 一階濾波 + 條件性雙向阻斷積分飽和 + AFF 前饋 | `verify_boost_stack.py: Test 2` (`AC_PID`) |
| **非線性平方根平滑減速** | [`module_03#第9講`](./theory_masterclass/module_03_control_theory_and_pid.md#第-9-講非線性平方根控制器-square-root-controller) | [`ac_attitude_control.hpp#L17-L44`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L17-L44) | $v(e) = \sqrt{2 a_{\max}(e - \frac{1}{2}d_{\text{linear}})}$<br/>物理最大角加速度平滑過渡 | `verify_boost_stack.py: Test 2` (`sqrt_controller`) |
| **L1 幾何航段追蹤與 Carrot-Chasing** | [`module_03#第9.4節`](./theory_masterclass/module_03_control_theory_and_pid.md#94-外環幾何導引律l1-航段追蹤與自適應-carrot-chasing-演算法) | [`mission_planner.py#L286-L346`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L286-L346) | 正交投影求 XTE + 自適應動態前瞻距離 $L(xte) + P_{\text{carrot}}$ 牽引速度 | `verify_patrol.py`<br/>`verify_rth.py`<br/>`verify_boost_stack.py: Test 3` |
| **自動航向對準 (Auto-Yaw)** | [`module_03#第9.4節`](./theory_masterclass/module_03_control_theory_and_pid.md#94-外環幾何導引律l1-航段追蹤與自適應-carrot-chasing-演算法) | [`mission_planner.py#L890-L896`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L890-L896)<br/>[`mission_planner.py#L927-L934`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L927-L934) | $\psi = \text{atan2}(v_y, v_x)$ 機頭永遠順滑正對前進航線 | `verify_boost_stack.py: Test 3` |
| **線上自適應懸停推力學習** | [`boost_full_stack_manual.md`](./01_manuals/boost_full_stack_manual.md#23-線上自適應懸停推力估測器-hoverthrustlearner--mot_thst_hover_learn) | [`ac_attitude_control.hpp#L297-L348`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L297-L348) | 一階低通濾波線上估測自重變化與電壓衰減 | `verify_boost_stack.py: Test 2 & 3` |
| **導航 8 態有限狀態機 (FSM)** | [`boost_full_stack_manual.md`](./01_manuals/boost_full_stack_manual.md#41-工業級-8-態有限狀態機-flightstate-fsm-與邊界感知無擾動風場積分保持-bumpless-transfer) | [`mission_planner.py#L13-L23`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L13-L23)<br/>[`mission_planner.py#L429-L499`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L429-L499) | 嚴格管理 STANDBY / TAKEOFF / HOVER / MANUAL / PATROL / RTH / LANDING / EMERGENCY | `verify_boost_stack.py: Test 3` |
| **定常風場干擾積分保持** | [`boost_full_stack_manual.md`](./01_manuals/boost_full_stack_manual.md#41-工業級-8-態有限狀態機-flightstate-fsm-與邊界感知無擾動風場積分保持-bumpless-transfer) | [`mission_planner.py#L917-L918`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L917-L918)<br/>[`mission_planner.py#L989-L990`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L989-L990) | 切換航點保留 85% 速度積分，抵消定常側風不漂移 | `verify_boost_stack.py: Test 3` |
| **空間感知防撞與看門狗保護** | [`boost_full_stack_manual.md`](./01_manuals/boost_full_stack_manual.md#45-里程計斷線看門狗保護-odom-timeout-watchdog-failsafe) | [`mission_planner.py#L715-L728`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L715-L728)<br/>[`mission_planner.py#L758-L785`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L758-L785) | 6 邊界線性排斥力場 + 1.0s 里程計超時自動觸發 EMERGENCY 緩降 | `verify_boost_stack.py: Test 3` |
| **ArduPilot EKF3 24 維 ES-EKF** | [`module_04#第11.3節`](./theory_masterclass/module_04_state_space_and_advanced.md#113-ardupilot-ekf3-24-維誤差狀態卡爾曼濾波-es-ekf-與健康度診斷) | [`ardupilot_mavlink_bridge.py#L284-L305`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L284-L305)<br/>[`ardupilot_mavlink_bridge.py#L990-L1008`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L990-L1008) | $\delta\mathbf{x} \in \mathbb{R}^{24}$ 姿態/速度/零偏/磁場/風場誤差傳播 + `EKF_STATUS_REPORT` 位元遮罩 | `verify_boost_stack.py: Test 3` |
| **Minimum Snap 軌跡最優化** | [`module_04#第12講`](./theory_masterclass/module_04_state_space_and_advanced.md#第-12-講minimum-snap-軌跡平滑演算法) | 延伸前瞻演算法 | $\min \int \|\vec{p}^{(4)}(t)\|^2 dt$<br/>7 次多項式連續軌跡生成 | 理論推導與 QP 最佳化基礎 |

---

## 7. 📜 每日自動研發歷史日誌 (`docs/autodev_logs/`)

記錄專案自動巡檢、代碼健康度檢查與歷次開發里程碑日誌（2026-10-23 至 2026-12-01）。
- 最新實機與全棧檢測報告：**[2026-12-01 H7V1 單板實測與全棧自動化驗證報告](./autodev_logs/2026-12-01_h7v1_bench_and_full_stack_report.md)**
- 詳見：**[docs/autodev_logs/](./autodev_logs/)**

---

### 💡 專案快速啟動快捷指令 (Quick Commands)
```bash
# 1. 執行全棧、H7V1 與 CAD 自動化驗證測試
python3 verify_boost_stack.py
python3 scripts/verify_h7v1_features.py
python3 scripts/verify_cad_models.py

# 2. 一鍵啟動 Windows + WSLg 虛擬飛控完整模擬 (含 Gazebo 3D + FPV 視窗 + Mission Planner)
powershell -ExecutionPolicy Bypass -File scripts/launch_virtual_fc_sim.ps1 -LaunchFpvView

# 3. 一鍵啟動 H7V1 實機 + Gazebo 3D 數位孿生 (ALAN X150 4S)
powershell -ExecutionPolicy Bypass -File scripts/launch_h7v1_live_suite.ps1

# 4. 匯出 1:1 mm CNC 2D DXF 與產生 3D 列印 TPU 固定座
powershell -NoProfile -ExecutionPolicy Bypass -File scripts/export_alan_x150_dxf.ps1
python scripts/build_tpu_mounts.py
```
