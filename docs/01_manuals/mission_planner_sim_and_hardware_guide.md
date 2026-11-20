# 🛰️ ArduPilot Mission Planner 模擬器設定、操作與實體飛控協作全攻略 (`mission_planner_sim_and_hardware_guide.md`)

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控與空間感知專題）  
> **適用地面站**：**ArduPilot Mission Planner**（Windows 官方地面站軟體，亦相容 QGroundControl）  
> **模擬引擎**：ROS 2 Jazzy + Gazebo Harmonic (`sim.launch.py`) / Mission Planner 內建 SITL  
> **目標實機飛控**：台灣翔大模型 **`SDMODEL H7V1`**（`SDMODELH7V1` / STM32H743 @ 480MHz）  
> **ROS 2 基礎與節點架構對照**：[`ros2_foundations_and_project_architecture.md`](./ros2_foundations_and_project_architecture.md)（含全部 Topic / Built-in Parameter Service / Launch 架構圖）  
> **對應核心程式**：
> - Gazebo ↔ Mission Planner 橋接器：[`src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py)
> - 實機 H7V1 ↔ Mission Planner / ROS 2 橋接器：[`src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py)
> - 上層導航狀態機節點：[`src/drone_mission_planner/drone_mission_planner/mission_planner.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py)
> - 模擬 / 實機啟動檔：[`src/drone_description/launch/sim.launch.py`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py) | [`src/drone_description/launch/hardware_h7v1.launch.py`](file:///D:/uav_ros_ncu/src/drone_description/launch/hardware_h7v1.launch.py)

---

## 目錄
1. [先釐清兩個「Mission Planner」：官方地面站 vs 本專案 ROS 2 節點](#1-先釐清兩個mission-planner官方地面站-vs-本專案-ros-2-節點)
2. [三種模擬配合方案對照：哪一種適合您現在的目標？](#2-三種模擬配合方案對照哪一種適合您現在的目標)
3. [方案一實戰：Gazebo Harmonic + 本專案飛控 + Windows Mission Planner (UDP 14550)](#3-方案一實戰gazebo-harmonic--本專案飛控--windows-mission-planner-udp-14550)
4. [方案二實戰：Mission Planner 內建 SITL（免 Gazebo、純學原版韌體設定）](#4-方案二實戰mission-planner-內建-sitl免-gazebo純學原版韌體設定)
5. [Mission Planner 關鍵設定詳解（連線、H7V1 參數、校準與對應表）](#5-mission-planner-關鍵設定詳解連線h7v1-參數校準與對應表)
6. [Mission Planner 實戰操作教學（DATA / PLAN / CONFIG）](#6-mission-planner-實戰操作教學data--plan--config)
7. [實體飛控協作架構：Mission Planner + ROS 2 機載電腦 + 翔大 H7V1](#7-實體飛控協作架構mission-planner--ros-2-機載電腦--翔大-h7v1)
8. [常見疑難排查 (Troubleshooting)](#8-常見疑難排查-troubleshooting)

---

## 1. 先釐清兩個「Mission Planner」：官方地面站 vs 本專案 ROS 2 節點

在本專案中同時會聽到 **Mission Planner** 這個名稱，它們分別代表不同層級的軟體：

| 名稱 | 軟體性質 | 執行位置 | 核心職責 |
| :--- | :--- | :--- | :--- |
| **ArduPilot Mission Planner (GCS)** | ArduPilot 官方圖形化地面站軟體（Windows `.exe`） | 地面操作端筆電 (Windows) | 顯示 3D 人工水平儀 (HUD)、GPS 地圖、燒錄 `SDMODELH7V1` 韌體、感測器六面校準、讀寫飛控參數、在地圖上規劃航線 (`PLAN`) 與緊急接管 (`RTL` / `LAND`) |
| **ROS 2 `mission_planner.py` 節點** | 本專案的機載自主導航控制節點（Python） | 模擬容器 / 機載電腦 (Raspberry Pi / Jetson) | 50Hz 8-態有限狀態機 (`STANDBY`/`TAKEOFF`/`HOVER`/`PATROL`/`RTH`/`LANDING`/`EMERGENCY`)、L1 幾何航跡追隨、世界系速度 PID 與 6 方位空間防撞圍欄 |

兩者之間透過 **MAVLink 2 協定（UDP 14550）** 協作：地面站（Mission Planner GCS）下發「去哪裡 / 切換模式 / 改參數」，而模擬器或實機飛控回傳「現在姿態 / 位置 / 電壓 / 馬達輸出」。

---

## 2. 三種模擬配合方案對照：哪一種適合您現在的目標？

| 模擬方案 | 架構組合 | 優點 | 限制與適用時機 |
| :--- | :--- | :--- | :--- |
| **方案一：本專案 Gazebo + ROS 2 + Mission Planner** *(推薦主力)* | `sim.launch.py`（Gazebo Harmonic + 200Hz C++ 內環 + 50Hz ROS 導航）+ **`sim_mavlink_gcs_bridge.py`** ↔ Windows Mission Planner (UDP 14550) | **開箱即用！** 直接共用本專案 180mm 試驗機 URDF 物理模型、FPV 鏡頭 `/camera/image_raw`，同時支援 Mission Planner 的 HUD、中央大學衛星地圖、`Fly To Here`、`Write WPs` 航線與 `PID` 線上調參 | 飛控為本專案 C++ 仿 ArduPilot 雙閉環核心（非原版 ArduCopter 數百項 Pre-Arm 檢查）；**最適用演算法整合與專題整體測試** |
| **方案二：Mission Planner 內建 ArduCopter SITL** | Windows Mission Planner 內建 **`模擬器 (Simulation)`** 頁籤 (`Multirotor`) | **零 Linux/WSL 設定、10 秒啟動！** 跑的是 **100% 官方原版 ArduCopter 韌體**，擁有完整 1,000+ 參數、Pre-Arm 檢查、EKF3 與 Failsafe 行為 | 無 Gazebo 3D 物理與 ROS 2 `/camera/image_raw`；**最適合純熟練 Mission Planner 操作與學習 ArduPilot 原生參數** |
| **方案三：外部官方 ArduPilot SITL (`sim_vehicle.py`) + ROS 2** | ArduPilot 官方原始碼編譯 SITL（或搭配 `ardupilot_gazebo` 外掛）↔ `ardupilot_mavlink_bridge.py` (`launch_mavlink_bridge:=true`) | 與實體 `SDMODEL H7V1` 執行完全相同的原版 EKF3 與 GUIDED 速度閉環，且可透過 `ardupilot_mavlink_bridge` 接入 ROS 2 | 需額外在 Linux 下載與編譯 ArduPilot 原始碼樹（約數 GB）；**適合深度開發原版韌體功能時使用** |

---

## 3. 方案一實戰：Gazebo Harmonic + 本專案飛控 + Windows Mission Planner (UDP 14550)

### 3.1 資料流與架構圖

```mermaid
flowchart LR
    subgraph WSL2["WSL2 / Docker (ROS 2 Jazzy + Gazebo Harmonic)"]
        GZ["Gazebo Harmonic<br/>180mm 四軸物理模型 + IMU + FPV 相機"] <-->|/odom & 4軸推力| FC["ardupilot_flight_controller_node<br/>(200Hz sqrt_controller + AC_PID + AP_MotorsMatrix)"]
        FC <-->|/cmd_attitude & /ardupilot/cmd_arm| MP_ROS["mission_planner.py<br/>(50Hz 8-態 FSM + L1 航跡導引)"]
        MP_ROS <-->|/drone/goto_pose, /drone/patrol_waypoints, /teleop_cmd| GCS_BR["sim_mavlink_gcs_bridge.py<br/>(MAVLink 2 UDP 雙向橋接)"]
        GZ -->|/odom| GCS_BR
        FC -->|/velocity_controller/commands| GCS_BR
    end

    subgraph WIN["Windows 主機"]
        MP_WIN["ArduPilot Mission Planner (GCS)<br/>DATA HUD / 地圖 / PLAN 航點 / CONFIG 參數"]
    end

    GCS_BR <==>|"UDP 14550 (MAVLink 2)"| MP_WIN
```

### 3.2 啟動步驟

1. **在 Windows 安裝並開啟 ArduPilot Mission Planner**：
   - 官方下載安裝：[ArduPilot Mission Planner Releases](https://firmware.ardupilot.org/Tools/MissionPlanner/MissionPlanner-latest.msi)。
   - 開啟 Mission Planner，右上角連線下拉選單選擇 **`UDP`**（不要選 COM 埠）。
   - 點擊右上角 **`開始連接 (Connect)`** $\rightarrow$ 跳出 Port 輸入視窗時輸入 **`14550`** $\rightarrow$ 按 **OK**（此時視窗會顯示等待連線倒數，先放著等待 WSL2 啟動送出心跳包，或先開 WSL2 再點連線皆可）。

2. **在 WSL2 / Dev Container 編譯並啟動 Gazebo 模擬**：
   ```bash
   source /opt/ros/jazzy/setup.bash
   cd /mnt/d/uav_ros_ncu   # 若在 Dev Container 內則為 /workspace

   # 編譯最新套件 (推薦使用隔離編譯路徑 ~/.uav_ros_install 避免 WSL2 NTFS I/O 與陳舊 install/ 衝突)
   colcon --log-base ~/.uav_ros_log build \
     --build-base ~/.uav_ros_build \
     --install-base ~/.uav_ros_install \
     --packages-select ardupilot_drone_core drone_mission_planner drone_description
   source ~/.uav_ros_install/setup.bash
   # (注意：請勿在同一終端機混用 ~/.uav_ros_install 與專案內 install/setup.bash，詳見 ROS 2 基礎全書 Module 1.2)

   # 啟動 Gazebo 模擬（預設 launch_gcs_bridge:=true，自動開啟 UDP 14550 橋接）
   # - 180mm 3S 基準機型 (220g)：
   ros2 launch drone_description sim.launch.py launch_dashboard:=true
   # - ALAN X150 V5 + H7V1 + 1404 3850KV + 4S 850mAh 實機裝備組 (244g / 15.8V 4S / CAD GLB 外觀)：
   #   詳見 alan_x150_sim_mounting_guide.md
   ros2 launch drone_description sim.launch.py profile:=alan_x150_4s launch_dashboard:=true
   ```
   > 💡 **WSL2 網路小提示**：
   > - 若 WSL2 為 `Mirrored` 模式，使用預設 `gcs_url:=127.0.0.1:14550` 即可直連 Windows。
   > - 若 WSL2 為傳統 `NAT` 模式，`sim_mavlink_gcs_bridge.py` 會自動讀取 `/etc/resolv.conf` 中的 Windows 宿主機 IP 並同步雙發；若仍未連線（例如被 Windows 防火牆阻擋），請於啟動時顯式指定 Windows IP，並於 Windows 防火牆放行 UDP 14550：
   >   ```bash
   >   ros2 launch drone_description sim.launch.py gcs_url:=<Windows_IP>:14550
   >   ```

3. **確認連線成功**：
   - Gazebo 視窗出現 180mm 四軸並平滑起飛至 `2.0 m` 懸停。
   - Windows Mission Planner 在 1～2 秒內完成 **`Getting Params`** 進度條，並於 **`飛行數據 (DATA)`** 畫面看到：
     - 人工水平儀 (HUD) 即時反映姿態、高度 `2.0 m`、模式 `GUIDED`、`ARMED`、`GPS: 3D Fix`。
     - 地圖定位於 **國立中央大學 (NCU: `24.9678° N, 121.1953° E`)** 座標原點！

---

## 4. 方案二實戰：Mission Planner 內建 SITL（免 Gazebo、純學原版韌體設定）

若您手邊暫時不開 Gazebo / WSL2，想快速熟悉 **原版 ArduCopter 韌體行為與地面站 UI**：

1. 開啟 Windows **Mission Planner**。
2. 點選頂部選單 **`模擬器 (Simulation)`** 頁籤（若未看到，可在 **`配置/調試 (CONFIG)` -> `Planner` -> `Layout`** 切換為 `Advanced`）。
3. 點選 **`Multirotor`（多旋翼）** 圖示（預設機型選 `quad` / `X`）。
4. Mission Planner 會自動下載並於本機背景啟動 `ArduCopter.exe` SITL，並自動以 TCP 連線。
5. 此時即可無風險練習：
   - **Pre-Arm 檢查機制**（例如未校準、無 GPS 時為何拒絕解鎖）。
   - **Flight Modes**（`STABILIZE` / `ALT_HOLD` / `LOITER` / `GUIDED` / `AUTO` / `RTL` / `LAND`）差異。
   - **Failsafe 測試**（模擬遙控失聯 `FS_THR_ENABLE`、低電壓返航 `BATT_FS_LOW_ACT`）。

---

## 5. Mission Planner 關鍵設定詳解（連線、H7V1 參數、校準與對應表）

### 5.1 連線方式總整理

| 使用情境 | Mission Planner 右上角選單 | 參數 / 埠號 | 備註 |
| :--- | :--- | :--- | :--- |
| **Gazebo 模擬 (`sim.launch.py`)** | **`UDP`** | Port **`14550`** | 本專案 `sim_mavlink_gcs_bridge.py` 預設主動推流至 `127.0.0.1:14550`（與 WSL 宿主機） |
| **Gazebo 模擬 (手動反連模式)** | **`UDPCI`** | `<WSL_IP>:14551` | 啟動時加上 `listen_port:=14551` 即可由 Mission Planner 主動發起連線 |
| **實體 H7V1 + ROS 2 共存 (`hardware_h7v1.launch.py`)** | **`UDP`** | Port **`14550`** | 由 `ardupilot_mavlink_bridge.py` 獨佔 `/dev/ttyACM0` 並雙向透傳至 UDP 14550，兩者不搶 COM 埠！ |
| **實體 H7V1 單獨接 Windows 燒韌體 / 初次校準** | **`COMx`** (`Auto` / `115200`) | Windows 裝置管理員 `COMx` | 燒錄 `SDMODELH7V1` 韌體或尚未啟動 ROS 2 時使用（注意勿同時在 WSL2 `usbipd attach`） |

### 5.2 實體飛控 `SDMODEL H7V1` 必備參數設定清單

透過 Mission Planner **`配置/調試 (CONFIG)` -> `Full Parameter List`（全部參數表）-> `載入參數 (Load from file)`** 匯入 [`src/ardupilot_drone_core/config/h7v1_serial_params.param`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/h7v1_serial_params.param) 後，核心設定如下：

| 參數名稱 | 設定值 | 意義與實機接線注意 |
| :--- | :--- | :--- |
| `FRAME_CLASS` / `FRAME_TYPE` | `1` (Quad) / `12` (BetaFlight X) | `SDMODELH7V1` 預設 `FRAME_TYPE=12` 直接對應 4-in-1 ESC 排線順序；若為傳統 ArduPilot 順序改為 `1` |
| `SERIAL0_PROTOCOL` / `SERIAL0_BAUD` | `2` (MAVLink2) / `115` | USB Type-C 桌面調參或機載電腦 USB 直連 |
| `SERIAL1_PROTOCOL` / `SERIAL1_BAUD` | `2` (MAVLink2) / `921` (921600) | **`TX1/RX1` 高速連接機載電腦 (Raspberry Pi / Jetson)**（出廠預設為 33 DJI OSD，已改為 MAVLink2） |
| `SERIAL2_*` | *(保留出廠內部設定)* | ⚠️ **`SERIAL2` 在板內接藍牙模組，無外部焊盤，嚴禁覆寫** |
| `SERIAL3_PROTOCOL` / `SERIAL3_BAUD` | `2` (MAVLink2) / `921` | **`TX3/RX3` 連接無線數傳電台 (Telemetry Radio) 直接給 Mission Planner 遙測** |
| `SERIAL4_PROTOCOL` / `SERIAL6_PROTOCOL` / `SERIAL7_PROTOCOL` | `5` (GPS) / `23` (RCIN) / `16` (ESC TLM) | GPS 接 `TX4/RX4`、ELRS/CRSF 接收機接 `TX6/RX6`、電調 `TLM` 接 `RX7` |
| `BATT_MONITOR` / `VOLT_PIN` / `CURR_PIN` / `VOLT_MULT` | `4` / `10` / `11` / `10.1` | 翔大 H7V1 官方 ADC 腳位與分壓倍率 |
| `LOG_BACKEND_TYPE` | `1` (File) | H7V1 採板載 128MB NAND Flash (`littlefs`)，無 SD 卡槽 |
| `MOT_PWM_TYPE` | `6` (DShot600) | 實機接 4-in-1 ESC 時於 Mission Planner 設定（免電調油門行程校準） |

### 5.3 Gazebo 模擬參數 ↔ Mission Planner 參數對照表

在方案一 Gazebo 模擬中，`sim_mavlink_gcs_bridge.py` 會在啟動及連線讀取參數時自動透過 ROS 2 `GetParameters` 向 C++ 200Hz 控制器同步最新數值並暴露於 Mission Planner 的 **Full Parameter List**；在地面站修改後亦會透過 `SetParameters` 即時生效：

| Mission Planner 參數 | 本專案檔案位置 | `180_micro` (3S) / `alan_x150_4s` (4S) 預設值 | 物理意義 |
| :--- | :--- | :--- | :--- |
| `ATC_ANG_RLL_P` / `PIT_P` / `YAW_P` | `arducopter_180_micro_params.yaml` / `arducopter_alan_x150_4s_params.yaml` | `4.5` / `4.5` / `3.0` | 外環角度 P 增益 (`sqrt_controller`) |
| `ATC_RAT_RLL_P` / `I` / `D` / `AFF` | `arducopter_*_params.yaml` | `0.025/0.008/0.0008/0.0005` (`180_micro`)<br>`0.022/0.007/0.0007/0.0004` (`alan_x150_4s`) | 內環 200Hz 角速度 PID 與角加速度前饋 |
| `MOT_THST_HOVER` | `sim.launch.py` (`hover_thrust`) | `2.16 N` (`180_micro`) / `2.393 N` (`alan_x150_4s`) | 懸停基準推力（模擬器中為總重力 $mg$） |
| `MOT_SPIN_MIN` / `MOT_SPIN_ARM` | `arducopter_*_params.yaml` | `0.04`/`0.02` (`180_micro`) / `0.045`/`0.025` (`alan_x150_4s`) | 最小怠速保底與解鎖怠速 |
| `FENCE_RADIUS` / `FENCE_ALT_MAX` | `mission_planner.py` (`fence_radius` / `fence_alt_max`) | `4.0 m` / `6.0 m` | 軟體空間感知安全圍欄（支援 Mission Planner 即時調整） |

---

## 6. Mission Planner 實戰操作教學（中英對照：`飛行數據 DATA` / `飛行計劃 PLAN` / `配置/調試 CONFIG`）

完成方案一連線後，您可以在 Windows Mission Planner 進行以下真實操作，並同時在 Gazebo 3D 視窗觀察無人機反應（下方按鈕名稱皆已對照繁體中文版 UI 與英文原名）：

### 6.1 飛行數據與即時控制（`飛行數據 (DATA)` 頁籤）
1. **檢視 HUD 與狀態**：
   - 左側人工水平儀會隨 Gazebo 姿態即時傾斜，右側高度條顯示相對高度（起飛後穩定於 `2.0 m`）。
   - 下方 **`狀態 (Status)`** / **`儀表 (Gauges)`** / **`儀錶板 (Quick)`** 分頁可檢視 `ch1out ~ ch4out` 等即時輸出，顯示 4 顆馬達由牛頓推力換算的 `1000~2000 µs` PWM 變化。
2. **切換飛行模式（`動作 (Actions)` / `執行` 子頁籤 -> 模式下拉選單 + `設置模式 (Set Mode)`，或點擊下方快捷鍵）**：
   - **`AUTO` / `自動 (Auto)`**：觸發 `mission_planner.py` 進入 **`PATROL`** 狀態，沿航點進行 L1 幾何航跡巡航！
   - **`RTL` / `返航 (RTL)`**：觸發 **`RTH`** 一鍵返航，無人機自動沿直線航段飛回起飛原點上方懸停。
   - **`LAND`**：觸發 **`LANDING`** 原地鎖定水平並垂直緩降觸地。
   - **`GUIDED` / `LOITER`**：中斷巡航/返航並原地定點懸停 (`HOVER`)。
3. **解鎖 / 上鎖與起飛（`動作 (Actions)` / `執行` 子頁籤）**：
   - **`解鎖/ 上鎖 (Arm/Disarm)`**：透過 `/ardupilot/cmd_arm` 控制底層 `AP_SpoolStateMachine` 切斷馬達 (`SHUT_DOWN`) 或重新軟啟動 (`SPOOLING_UP`)。
   - **`Takeoff`（起飛）** + **`執　　行 (Do Action)`**：若已觸地待機，先點擊 **`解鎖/ 上鎖 (Arm/Disarm)`** 再選 `Takeoff`（預設 2.0m）並點 **`執　　行 (Do Action)`**（部分版本顯示 `執行`），即自動觸發平滑斜坡起飛。
4. **地圖右鍵定點導引（`飛到這里` / `飛到航點` / `Fly To Here`）**：
   - 確保模式為 **`GUIDED`**。
   - 在右側中央大學地圖上（起飛原點半徑 ±3.7m 圍欄內）點擊滑鼠右鍵 $\rightarrow$ 選擇 **`飛到這里`**（依語系可能顯示 `飛到航點`、`飞到这里` 或 `Fly To Here`）$\rightarrow$ 輸入高度（如 `2.5` m）。
   - `sim_mavlink_gcs_bridge.py` 會將 WGS84 經緯度換算回局部 ENU 座標並發布至 `/drone/goto_pose`，Gazebo 中的無人機即會轉向並平穩飛往該點定點懸停！

### 6.2 任務航線規劃（`飛行計劃 (PLAN)` 頁籤）
1. **讀取專案預設航線**：
   - 切換至上方 **`飛行計劃 (PLAN)`** 頁籤 $\rightarrow$ 點擊右側 **`讀取航路 (Read WPs)`**（部分版本顯示 `下载航点`）。
   - 地圖上會立即出現本專案預設的 5 點方形巡航航線（Home + 5 個圍繞 NCU 起飛點的 3D 航點）。
2. **自訂航線並上傳 Gazebo 執行**：
   - 在地圖起飛點周圍（建議 ±3.5m 範圍內，避免觸發 4m 圍欄夾限）依序點擊新增 3~5 個航點，設定各點相對高度（如 `1.8m ~ 3.0m`）。
   - 點擊右側 **`寫入航路 (Write WPs)`**（部分版本顯示 `写入航点`），將航點寫入 `sim_mavlink_gcs_bridge.py` $\rightarrow$ `/drone/patrol_waypoints`。
   - 切回 **`飛行數據 (DATA)`** 頁籤，將模式設為 **`AUTO`**（或點 **`自動 (Auto)`**），即可看見 Gazebo 無人機照著您在 Mission Planner 畫出的新航線飛行！

### 6.3 線上參數檢視與調參（`配置/調試 (CONFIG)` 頁籤）
1. 進入 **`配置/調試 (CONFIG)` -> `Full Parameter List`（全部參數表）**。
2. 點擊 **`搜尋參數 (Find)`** 搜尋 `ATC_RAT_RLL_P` 或 `MOT_THST_HOVER`，修改數值後點擊右側 **`寫入參數 (Write Params)`**。
3. 數值會透過 ROS 2 `/ardupilot_flight_controller/set_parameters` 服務即時寫入運行中的 200Hz C++ 控制器（可在 `sim.launch.py` 終端機看到 `🔄 [Dynamic Reconfigure] 飛控控制參數已即時更新！`）。

---

## 7. 實體飛控協作架構：Mission Planner + ROS 2 機載電腦 + 翔大 H7V1

當您從 Gazebo 模擬切換到實體 **`SDMODEL H7V1`** 時，系統採用「**三方無衝突協同架構**」：

### 7.1 桌面單板 / 有線連線模式 (`hardware_h7v1.launch.py`)
```text
[翔大 H7V1 飛控板] <-- USB Type-C (/dev/ttyACM0 @ 921600) --> [ROS 2 ardupilot_mavlink_bridge.py]
                                                                    ├── 發布 /imu/data, /odom, /battery_state, /ardupilot/motor_outputs
                                                                    ├── 轉發 /vision_odom (室內無 GPS VIO) -> EKF3
                                                                    └── 雙向 UDP 14550 透傳 <==> [Windows Mission Planner]
```
- **為什麼這樣設計？** USB COM 埠在同一時間只能被一個程式打開。透過 `ardupilot_mavlink_bridge.py` 獨佔 `/dev/ttyACM0` 並內建雙向 UDP 14550 透傳，**ROS 2 演算法與 Mission Planner 地面站可以同時連線、互不搶埠**！
- **啟動指令（含 Gazebo 3D 數位孿生連動）**：
  - **Windows 一鍵全開（Bridge + ROS 2 + Gazebo 3D Twin + Telemetry HUD + Mission Planner）**：
    ```powershell
    # 預設為純實機姿態同步；若想手拿 H7V1 傾斜就帶動 3D 模型平移，請加 -TiltTranslate
    powershell -ExecutionPolicy Bypass -File scripts\launch_h7v1_live_suite.ps1
    powershell -ExecutionPolicy Bypass -File scripts\launch_h7v1_live_suite.ps1 -TiltTranslate
    ```
  - **或手動分步啟動**：
    ```powershell
    # 1. Windows PowerShell 啟動 COM3 <-> WSL2 /dev/ttyACM0 + UDP 14550 橋接
    python scripts\h7v1_com_udp_bridge.py --port COM3 --baud 115200
    ```
    ```bash
    # 2. WSL2 啟動實機橋接 + Gazebo 3D 數位孿生 (ALAN X150 + H7V1 即時姿態同步)
    source /opt/ros/jazzy/setup.bash
    source ~/.uav_ros_install/setup.bash
    ros2 launch drone_description hardware_h7v1.launch.py \
      port:=/dev/ttyACM0 baud:=115200 launch_gazebo_twin:=true twin_profile:=alan_x150_4s
    ```
- **Windows Mission Planner**：右上角選 `UDP` -> 點 **`開始連接 (Connect)`** -> 輸入 `14550`，即可在室內進行 **`初始配置 (SETUP)` -> `硬體設備(必要)` -> `加速度計校準 (Accel Calibration)`**、**`硬體設備(選擇性)` -> `馬達測試 (Motor Test)`**（**務必拆槳！**）、觀看真實 BMI270 姿態與實機電壓，並同步在 Gazebo 3D 視窗看到實體飛控帶動 `ALAN X150 + H7V1` 3D 模型即時旋轉！
- **為什麼實機數位孿生只改變角度、沒有在空間移動？**
  - 桌上的 H7V1 裸板沒有 GPS 鎖定、沒有光流/VIO (`/vision_odom`)，也沒有裝槳起飛，因此 ArduPilot `LOCAL_POSITION_NED` 固定在 `[0, 0]`，Gazebo 預設只同步**真實姿態角度**。
  - 若想**手拿 H7V1 傾斜就帶動 3D 模型在 Gazebo 裡平移滑行**（體感遙控模式），可加上 `twin_tilt_translate:=true`：
    ```bash
    ros2 launch drone_description hardware_h7v1.launch.py \
      port:=/dev/ttyACM0 baud:=115200 launch_gazebo_twin:=true twin_tilt_translate:=true
    ```
  - 若想體驗**完整 3D 物理空間自主飛行 / 鍵盤遙控 / `飛到這里 (Fly To Here)` / 航線巡航**，請改啟動完整物理模擬（不需插實機板）：
    ```bash
    ros2 launch drone_description sim.launch.py profile:=alan_x150_4s launch_dashboard:=true
    ```

### 7.2 戶外 / 機載電腦實飛協作模式（雙硬體通道分離）
實機組裝起飛時，**機載電腦**與 **地面站數傳** 各走獨立硬體串口，彼此硬體隔離更安全：
1. **`SERIAL1` (`TX1/RX1` @ 921600 bps)** $\longleftrightarrow$ 機載電腦 (Raspberry Pi 5 / Jetson Orin Nano) 跑 ROS 2 `hardware_h7v1.launch.py` (`control_mode:=velocity`, `launch_mission:=true`)。
2. **`SERIAL3` (`TX3/RX3` @ 921600 bps)** $\longleftrightarrow$ 無線數傳電台 (SiK 433/915MHz) $\longleftrightarrow$ 筆電 Mission Planner（不依賴 Wi-Fi，飛行距離遠且延遲低）。
3. **`SERIAL6` (`RX6/TX6` @ CRSF)** $\longleftrightarrow$ 飛手實體遙控器 (ELRS)。

### 7.3 實機飛控控制優先權與安全接管順序
> **最高安全鐵則：實體遙控器切段開關 $>$ Mission Planner 地面站 $>$ ROS 2 上位機電腦**
1. 若 ROS 2 `mission_planner.py` 在 `GUIDED` 模式發生異常偏移或感測器發散：
   - **飛手第一時間**撥動遙控器模式開關切回 `LOITER` / `ALT_HOLD` / `STABILIZE`，ArduPilot 韌體會立即中止上位機 `SET_POSITION_TARGET_LOCAL_NED` 控制權。
   - **或於 Mission Planner** 點擊 `RTL` / `LAND` / `Disarm`。
2. `mission_planner.py` 亦內建 **`require_ekf_healthy:=true`**（實機預設開啟）與 **`/odom` 看門狗**：若 `SDMODEL H7V1` 的 EKF3 未通過水平位置健康檢查（例如室內無 GPS 且無 `/vision_odom`），系統會鎖定於 `STANDBY` 禁止盲飛。

---

## 8. 常見疑難排查 (Troubleshooting)

1. **Mission Planner 按 `開始連接 (Connect)` (UDP 14550) 後一直卡在 `Connecting...` / `Timeout`？**
   - 確認 WSL2 終端機有印出 `📡 [Gazebo GCS Bridge] 已啟動 Mission Planner MAVLink 2 UDP 橋接 -> 127.0.0.1:14550`（或實機橋接的 `已啟動地面站 (GCS) UDP 雙向透傳`）。
   - 檢查 Windows 防火牆是否封鎖了 Mission Planner 接收 UDP 14550 封包（首次開啟 Mission Planner 建議勾選允許「私人」與「公用」網路）。
   - 若使用 WSL2 NAT 模式，請在 Windows `ipconfig` 查詢 `vEthernet (WSL)` IP，啟動時加上 `gcs_url:=<該IP>:14550`。
2. **Mission Planner 顯示 `Getting Params...` 卡住或無地圖？**
   - 確認您使用的是最新版本程式並已重新 `colcon build` 與 `source ~/.uav_ros_install/setup.bash`（或對應編譯目錄的 `setup.bash`），確保執行的是新版 `sim_mavlink_gcs_bridge.py`（含 `AUTOPILOT_VERSION` 與 `PARAM_VALUE` 回覆）。
3. **在 Mission Planner 地圖點 `飛到這里` / `飛到航點` (`Fly To Here`)，為什麼無人機只飛到距離原點 3.7m 處就停住？**
   - 這是本專案 `mission_planner.py` 內建的 **軟體安全空間圍欄**（預設 `fence_radius = 4.0 m` $\rightarrow$ `X, Y ∈ [-4.0, +4.0] m`、`fence_alt_max = 6.0 m` $\rightarrow$ `Z ∈ [0.35, 6.0] m`）與 `0.3m` 邊界緩衝保護，防止模擬機或室內測試機飛太遠。`fence_radius` 與 `fence_alt_max` 已升級為 **動態 ROS 2 參數**（[`mission_planner.py#L61-L62,L259-L265`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L61-L62)），可直接使用 `ros2 param set /mission_planner fence_radius 8.0` 或於 Mission Planner 修改 `FENCE_RADIUS` / `FENCE_ALT_MAX` 即時生效，無需改碼！
4. **同時接了實體 H7V1 USB 線，為什麼 Mission Planner 用 COM 埠連不上？**
   - 若已透過 `usbipd attach --wsl` 將 USB 透傳給 WSL2，Windows 端的 COM 埠就會消失。此時請**不要在 Mission Planner 選 COM 埠**，直接啟動 `hardware_h7v1.launch.py` 並讓 Mission Planner 連 **`UDP 14550`** 即可！
