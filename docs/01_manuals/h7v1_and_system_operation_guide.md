# 🛸 翔大 H7V1 實體飛控與 Gazebo 模擬全棧操作教學指引 (`h7v1_and_system_operation_guide.md`)

> **專案名稱**：`UAV_ROS_NCU`（中央大學無人機自主飛控與空間感知專題）  
> **目標硬體**：台灣翔大模型 **`SDMODEL H7V1`**（STM32H743 @ 480MHz，ArduPilot 官方目標 `SDMODELH7V1`）  
> **模擬環境**：ROS 2 Jazzy + Gazebo Harmonic (SITL 200Hz 雙閉環串級控制)  
> **建立日期**：2026-11-13（2026-11-16 校核修正）  
> **ROS 2 基礎與節點架構對照**：[`ros2_foundations_and_project_architecture.md`](./ros2_foundations_and_project_architecture.md)（含全部 Topic、QoS、參數與 CLI 除錯手冊）  
> **對應核心程式**：
> - 實機通訊橋接：[`src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py)
> - 實機啟動檔：[`src/drone_description/launch/hardware_h7v1.launch.py`](file:///D:/uav_ros_ncu/src/drone_description/launch/hardware_h7v1.launch.py)
> - 模擬啟動檔：[`src/drone_description/launch/sim.launch.py`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py)
> - 即時 HUD 儀表板：[`src/drone_mission_planner/drone_mission_planner/telemetry_dashboard.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/telemetry_dashboard.py)

---

## 目錄
1. [系統全貌與實體 vs 模擬對照總覽](#1-系統全貌與實體-vs-模擬對照總覽)
2. [第一階段 SOP：手邊僅有「翔大 H7V1 裸板」桌面 Type-C 測試](#2-第一階段-sop手邊僅有翔大-h7v1-裸板桌面-type-c-測試)
3. [第二階段 SOP：內建 IMU、姿態、馬達與電壓數據驗證](#3-第二階段-sop內建-imu姿態馬達與電壓數據驗證)
4. [第三階段 SOP：官方地面站 (Mission Planner / QGC) 雙向 UDP 透傳](#4-第三階段-sop官方地面站-mission-planner--qgc-雙向-udp-透傳)
5. [第四階段 SOP：Gazebo 模擬器全功能操作教學 (含 FPV 鏡頭視角)](#5-第四階段-sopgazebo-模擬器全功能操作教學-含-fpv-鏡頭視角)
6. [第五階段：未來加裝穿越機硬體指南 (鏡頭、馬達電調、接收機、GPS)](#6-第五階段未來加裝穿越機硬體指南-鏡頭馬達電調接收機gps)
7. [常見疑難排查 (Troubleshooting FAQ)](#7-常見疑難排查-troubleshooting-faq)

---

## 1. 系統全貌與實體 vs 模擬對照總覽

本專案採用**「虛實雙軌體系」**，讓您在沒有實體無人機或正在組裝階段時，能先在電腦模擬器驗證所有飛控與導航演算法；而在取得實體飛控板後，能以完全一致的 ROS 2 話題無縫切換。

### 1.1 資料流與硬體對照表

| 資料項目 | 實體環境 (翔大 H7V1 單板 / 實機) | 模擬環境 (Gazebo Harmonic SITL) | 對應之 ROS 2 標準話題 | 格式與說明 |
| :--- | :--- | :--- | :--- | :--- |
| **慣性測量 (IMU)** | 板載 **`BMI270`** 6-軸晶片 (SPI4 匯流排，50Hz) | Gazebo `gz-sim-imu-system` 感測器 (100Hz) | **`/imu/data`**<br>**`/imu/data_raw`** | `sensor_msgs/msg/Imu`<br>`/imu/data` 含加速度 ($m/s^2$)、角速度 ($rad/s$) 與融合姿態四元數；`/imu/data_raw` 為**未融合原始數據**（無四元數，`orientation_covariance[0] = -1.0`，符合 ROS REP 145） |
| **機體姿態 (Attitude)** | ArduPilot EKF3 姿態解算 (`ATTITUDE` 封包) | Gazebo 原生旋轉四元數與角速度反饋 | **`/ardupilot/attitude`**<br>**`/ardupilot/pose`** | `geometry_msgs/msg/Vector3Stamped` (Roll, Pitch, Yaw 角度)<br>`geometry_msgs/msg/PoseStamped` |
| **空間里程計 (Odometry)** | ArduPilot EKF3 局部估測 (`LOCAL_POSITION_NED`) | Gazebo `gz-sim-odometry-publisher-system` | **`/odom`** | `nav_msgs/msg/Odometry`<br>World ENU 座標系位姿 + Body FLU 機體系速度 |
| **馬達輸出數據 (Motors)** | M1~M4 輸出 PWM/DShot (`SERVO_OUTPUT_RAW`) | 底層控制器輸出 `/velocity_controller/commands` 轉 4 顆馬達升力 | **`/ardupilot/motor_outputs`**<br>**`/velocity_controller/commands`** | `std_msgs/msg/Float64MultiArray`<br>實機輸出 4 軸馬達 PWM 微秒值 (1000~2000µs) 與油門百分比 |
| **穿越機鏡頭 (Camera)** | 類比 FPV / 數位圖傳 (走 5.8GHz 圖傳天線)<br>或機載電腦 USB/CSI 相機 | Gazebo 前視 15° 俯仰 FPV 相機外掛 | **`/camera/image_raw`** | `sensor_msgs/msg/Image`<br>640x480 @ 30fps 彩色畫面，可用 `rqt_image_view` 即時預覽 |
| **地面站 (GCS)** | 1. 終端機 HUD (`telemetry_dashboard`)<br>2. 官方 Mission Planner / QGC (UDP:14550) | 1. 終端機 HUD (`telemetry_dashboard`)<br>2. 官方 Mission Planner / QGC (UDP:14550 via `sim_mavlink_gcs_bridge`) | **`/ardupilot/status`**<br>UDP 14550 雙向通道 | 即時人工水平儀、高度速度、地圖航線 (`PLAN`)、`Fly To Here`、PID 調參與馬達長條圖 |

---

## 2. 第一階段 SOP：手邊僅有「翔大 H7V1 裸板」桌面 Type-C 測試

當您目前**手邊只有一張翔大 H7V1 飛控裸板**（尚未焊接馬達、電調、未接電池、無外接 GPS / 外接羅盤）：

> 🖥️ **桌面捷徑提示**：Mission Planner 捷徑已放置並同步至實際桌面：  
> • 實際使用者桌面：`C:\Users\TUF Gaming\OneDrive - 國立中央大學\桌面\Mission Planner.lnk`  
> • 本機標準目錄：`C:\Users\TUF Gaming\Desktop\Mission Planner.lnk`

```
[模式 1：直連 Windows COM 埠]
  [H7V1 裸板] ──(Type-C)──> [Windows COMx @ 115200] ──> [Mission Planner]
  * 執行：六面加速度計校準、匯入 h7v1_bareboard_bench.param (關閉羅盤 COMPASS_ENABLE=0 與 ARMING_CHECK=0)。

[模式 2：Gazebo 模擬器對接 (Option 1)]
  [Gazebo SITL 模擬] ──(sim_mavlink_gcs_bridge)──> [UDP 127.0.0.1:14550] ──> [Mission Planner]
  * 執行：無人機起飛懸停、航線規劃 PLAN、Fly To Here 與鍵盤遙控。

[模式 3：ROS 2 實機橋接與地面站共存]
  [H7V1 裸板] ──(Type-C /dev/ttyACM0)──> [ROS 2 hardware_h7v1.launch.py] ──(UDP 14550)──> [Mission Planner]
  * 執行：ROS 2 與 Mission Planner 同步接收 50Hz IMU、姿態地平儀與馬達輸出。
```

### 步驟 2.1：硬體連接與 Windows 埠號確認
1. 使用具資料傳輸能力的 **USB Type-C 線**將 H7V1 連接至電腦。
2. 在 Windows 按 `Win + X` $\rightarrow$ 選擇 **[裝置管理員]** $\rightarrow$ 展開 **[連接埠 (COM 和 LPT)]**。
3. 確認出現 **`ArduPilot (COMx)`** 或 **`STMicroelectronics Virtual COM Port (COMx)`**。

### 步驟 2.2：在 Mission Planner 匯入裸板安全參數與加速度校準
1. 開啟 Mission Planner，右上角選擇對應之 **`COMx`**，鮑率選擇 **`115200`**，點選 **[Connect]**。
2. 進入 **[CONFIG] $\rightarrow$ [Full Parameter List]**，點選 **[Load from file]**，載入：
   [`src/ardupilot_drone_core/config/h7v1_bareboard_bench.param`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/h7v1_bareboard_bench.param)
   點選 **[Write Params]**（自動關閉無外接羅盤警告 `COMPASS_ENABLE=0`、解除起飛檢查 `ARMING_CHECK=0` 與油門失控保護 `FS_THR_ENABLE=0`）。
3. 進入 **[SETUP] $\rightarrow$ [Mandatory Hardware] $\rightarrow$ [Accel Calibration]**，完成 6 面加速度校準。

### 步驟 2.3：將串口透傳至 WSL2 並啟動 ROS 2 實機橋接 (共存模式)
若需切換至 ROS 2 演算法開發：
1. 先在 Mission Planner 中點選 **[Disconnect]** 釋放 COM 埠。
2. 以**系統管理員身分**開啟 Windows PowerShell，執行專案內建的透傳腳本：
   ```powershell
   powershell -ExecutionPolicy Bypass -File scripts\setup_h7v1_serial.ps1
   ```
3. 進入 WSL2 終端機，執行權限配置並確認裝置就緒：
   ```bash
   bash scripts/setup_h7v1_serial.sh
   ls -l /dev/ttyACM*
   ```
4. 啟動 H7V1 實機通訊橋接（自動開啟 UDP 14550 透傳）：
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/.uav_ros_install/setup.bash 2>/dev/null || true
   ros2 launch drone_description hardware_h7v1.launch.py port:=/dev/ttyACM0 baud:=921600
   ```
5. 回到 Windows Mission Planner，右上角改選 **`UDP`**，點選 **[Connect]**，通訊埠輸入 **`14550`** 即可同時雙向連線！

### 步驟 2.4：單板進階模擬、一鍵虛擬 RC 遙控與合成定位體檢（僅插 H7V1 適用）
當手邊只有 H7V1 裸板（無電調/馬達/電池/遙控接收機/GPS）且維持官方原版 **`ArduCopter V4.7.1`** 韌體時，可依循「**原理 $\rightarrow$ 應用 $\rightarrow$ 操作**」啟用以下單板模擬與自動化體檢功能：

#### A. 15 秒自動化單板健康體檢 (`test_h7v1_bench_suite.py`)
* **運作原理**：透過 MAVLink 2 對板載 `BMI270` IMU、`BMP280` 氣壓計與 128MB `DataFlash` 進行高速取樣，並短暫發送虛擬遙控通道 `RC_CHANNELS_OVERRIDE` 解鎖 `STABILIZE` 模式，在無馬達情況下直接讀取 `SERVO_OUTPUT_RAW` 驗證 `FRAME_TYPE=12` (BetaFlight-X) 四軸混控差速方向，最後自動釋放通道並強制 `DISARMED`。
* **工程應用**：焊接電調與裝槳前，100% 確認飛控感測器噪聲正常且 Roll / Pitch / Yaw 四軸混控極性無反接風險（避免首飛翻機）。
* **操作指令**（確認 Mission Planner 已按 `Disconnect` 釋放 `COM3`）：
  ```powershell
  python scripts\test_h7v1_bench_suite.py --port COM3 --baud 115200 --synth-mode both
  ```

#### B. 一鍵雙棲虛擬試飛 ＋ 內建虛擬 RC 搖桿 HUD ＋ PWM 升空 ＋ RViz2
* **運作原理**：
  1. `h7v1_com_udp_bridge.py` 將獨佔之 Windows `COM3` 雙向分流至 WSL2 `/dev/ttyACM0` 與地面站 `UDP 127.0.0.1:14550`。
  2. 開啟 `-RcOverride` 時，HUD 視窗自動切換為**虛擬 RC 搖桿模式 (`teleop_keyboard --ros-args -p rc_stick_mode:=true`)**，免敲任何 `ros2 topic pub` 指令即可單鍵送出 `1000~1900 µs` 搖桿訊號。
  3. 開啟 `-PwmLiftSim` 時，`gazebo_h7v1_twin.py` 讀取 H7V1 真實解算之 `M1~M4` PWM 換算總推力，當推力大於 `0.244 kg` 重力時同步驅動 **Gazebo 3D 模型**與 **RViz2 `/tf` (`odom -> base_link`)** 垂直升空，並隨手持板子的傾角投影水平飛移。
  4. 開啟 `-SynthSensor vio|gps|both` 時，自動將虛擬位姿包裝為室內 `VISION_POSITION_ESTIMATE` + `DISTANCE_SENSOR` 或室外 `GPS_INPUT` 回灌給 H7V1 的 EKF3。
* **操作步驟**：
  1. 於 PowerShell 執行一鍵啟動指令：
     ```powershell
     powershell -ExecutionPolicy Bypass -File scripts\launch_h7v1_live_suite.ps1 -PwmLiftSim -RcOverride -SynthSensor both -Rviz
     ```
  2. 在 **Mission Planner** 右上角選 **`UDP`** $\rightarrow$ 點選 **`Connect`** $\rightarrow$ 輸入 **`14550`**。
  3. 點選彈出的 **WSL2 虛擬 RC 遙控器 HUD 視窗**，直接按鍵盤（免按 Enter）：
     - 按 **`1`**：切換飛控為 `STABILIZE` 模式（`2` 為 `ALT_HOLD`、`3` 為 `LOITER`）。
     - 按 **`K`**：自動送出怠速 `Thr=1000 µs` 並安全解鎖 **`ARMED`**（再按一次 `K` 立即釋放通道並強制上鎖 **`DISARMED`**；按 `Ctrl+C` 關閉視窗亦會自動上鎖保護）。
     - 連按 **`R`**（或 **`F`**）：每次加減油門 `±50 µs`；當 `Ch3` 推升至約 `1350~1500 µs` 時，即可看到 M1～M4 PWM 長條圖上升，且 Gazebo 與 RViz2 機身同步離地升空！
     - 按 **`W/S/A/D`** 與 **`Q/E`**：微調俯仰 / 滾轉 / 偏航搖桿 `±50 µs`，即時觀察 H7V1 BetaFlight-X 四軸馬達差速混控反應；手拿實體 H7V1 微微前傾或側傾，3D 機身即順著推力方向水平飛移。
     - 按 **`Space`**：姿態搖桿立即回中 (`1500 µs`)；按 **`Z`**（或 `0`）：油門立即歸零回怠速 (`1000 µs`)。

---

## 3. 第二階段 SOP：內建 IMU、姿態、馬達與電壓數據驗證

啟動後，終端機會印出：
```text
✅ 已成功連線至 翔大 H7V1 (SDMODELH7V1) / ArduPilot！(System ID: 1, Component ID: 1)
📡 已發送資料串流請求: 姿態=50Hz, IMU=50Hz, 馬達=20Hz, 位置=50Hz, 電量/EKF=10Hz
📡 已啟動地面站 (GCS) UDP 雙向透傳: 轉發至 127.0.0.1:14550
```

### 驗證 1：讀取板載 BMI270 內建 IMU 資訊
開啟另一個終端機，查看 50Hz 標準 ROS 2 IMU 話題：
```bash
# 查看融合後的標準 IMU 數據 (含四元數姿態、角速度、加速度)
ros2 topic echo /imu/data

# 或查看未融合的原始 BMI270 加速度與陀螺儀讀數
ros2 topic echo /imu/data_raw
```
* **實機桌面動態測試**：
  - 將 H7V1 水平靜置於桌上：`linear_acceleration.z` 應接近 `+9.8 m/s²`（重力加速度向上反作用力），`x` 與 `y` 接近 `0.0 m/s²`。
  - 將 H7V1 垂直立起（機頭朝天）：`linear_acceleration.x` 應變為 `+9.8 m/s²`。
  - 快速手持轉動飛控板：`angular_velocity`（陀螺儀角速度）應立即產生非零反應。

### 驗證 2：讀取真實姿態角度與位姿
```bash
# 查看即時三軸歐拉角 (Roll, Pitch, Yaw，單位：度)
ros2 topic echo /ardupilot/attitude

# 查看標準 PoseStamped 位姿話題
ros2 topic echo /ardupilot/pose
```
* **同向性測試**：
  - 機頭朝下俯仰（Nose Down）$\rightarrow$ `Pitch` 角度往負方向變化。
  - 機身向左傾斜（Left Roll）$\rightarrow$ `Roll` 角度往負方向變化。
  - 水平順時針自旋 $\rightarrow$ `Yaw` 角度連續平滑變化。

### 驗證 3：馬達 PWM 輸出訊號監控
```bash
# 查看飛控板輸出的 M1~M4 伺服微秒值 (1000~2000µs)
ros2 topic echo /ardupilot/motor_outputs
```
* 當飛控處於 **DISARMED (上鎖)** 狀態時，輸出均為 `1000 µs`（馬達停止）。
* 當切換飛行模式或進行桌面電機測試時，可即時查看四軸微秒數值變化。

### 驗證 4：USB 供電與低電壓保護過濾
因為目前僅插 Type-C 未接高壓動力電池，飛控板回報之電池電壓為 `65535 (UINT16_MAX)` 或 `< 5.0V`。  
本專案已建置智慧過濾機制：
* 自動識別為 `present = False`（未接動力電池 / USB 供電模式）。
* **不會誤觸發低電壓緊急自動返航 (`CRITICAL_RTL`)**，確保桌面單板測試不會被警報中斷。

---

## 4. 第三階段 SOP：官方地面站 (Mission Planner / QGC) 雙向 UDP 透傳

### 4.1 雙地面站架構原理
過去常見痛點：USB 串口一旦被 ROS 2 程式佔用，**Mission Planner 或 QGroundControl 就無法再開啟該 COM 埠**。  
為解決此問題，本專案 `ardupilot_mavlink_bridge.py` 內建了 **MAVLink UDP 雙向透傳引擎**：
* 橋接器獨佔 `/dev/ttyACM0` 串口與飛控進行 921600 bps 高速通訊。
* 橋接器將所有飛控封包複製廣播至本機 UDP 連接埠 `14550`。
* 外部地面站發給 UDP 14550 的指令（校準、調參、航點上傳），橋接器自動透傳回實體飛控板！

### 4.2 連線操作步驟
1. 確保 `hardware_h7v1.launch.py` 正在運行。
2. 在 Windows 主機開啟 **Mission Planner**（或 **QGroundControl**）。
3. 於右上角連線下拉選單中：
   - 連線類型選擇 **`UDP`**（勿選 COM 埠）。
   - 點選上方綠色按鈕 **[Connect]**。
   - 彈出 Port 視窗時輸入：**`14550`**，按確定。
4. 即可在 1 秒內連線成功！您將看到：
   - Mission Planner 的 3D 人工水平儀與 HUD 即時跟隨 H7V1 擺動。
   - 可直接使用 **[初始設定] $\rightarrow$ [必要硬體]** 執行加速度計六面校準。
   - 與 ROS 2 終端機 HUD (`telemetry_dashboard`) **完全無衝突、同時即時雙向運作**！

---

## 5. 第四階段 SOP：Gazebo 模擬器全功能操作教學 (含 FPV 鏡頭視角)

如果您想在無硬體風險的環境下練習自動起飛、懸停、航點巡邏、一鍵返航或體驗穿越機視角：

### 5.1 一鍵啟動 Gazebo 物理模擬環境
在終端機執行：
```bash
source /opt/ros/jazzy/setup.bash
source ~/.uav_ros_install/setup.bash 2>/dev/null || true

# 啟動 Gazebo 物理引擎、200Hz 串級飛控、馬達升力橋接與 HUD 儀表板
ros2 launch drone_description sim.launch.py launch_dashboard:=true
```

### 5.2 觀察無人機行為與 FPV 穿越機鏡頭
1. **自動起飛與定高**：
   - 模擬啟動後，`ardupilot_flight_controller_node` 進行五態馬達軟啟動（Spool-up）。
   - 上層 `mission_planner` 接管導航，無人機平滑爬升至 2.0 公尺懸停，進入 `STEADY HOVER`。
2. **開啟穿越機 FPV 前視鏡頭畫面**：
   另開終端機執行 ROS 2 影像檢視工具：
   ```bash
   ros2 run rqt_image_view rqt_image_view
   ```
   在左上角下拉選單選擇 **`/camera/image_raw`**，即可看到安裝於無人機前端、具備 15° 俯仰仰角的真實 FPV 第一人稱穿越視角！
3. **鍵盤即時手動操控**：
   另開終端機執行鍵盤遙控腳本：
   ```bash
   bash teleop.sh
   ```
   - `W` / `S`（或 `↑` / `↓`）：前進 / 後退（機體 $V_x$）
   - `A` / `D`（或 `←` / `→`）：左移 / 右移（機體 $V_y$）
   - `R` / `F`：調高 / 調低目標高度（每次 `±0.2 m`，範圍 `0.5 ~ 5.8 m`）
   - `Q` / `E`：左轉 / 右轉偏航自旋角速度（`±15°/s`，範圍 `±45°/s`）
   - `P`：開啟自主範圍巡航探索模式 (`PATROL`)
   - `L`：啟動平滑垂直降落 (`LANDING`)
   - `M`：切回手動速度遙控 (`MANUAL`)
   - `K`：⚠️ **緊急切斷馬達上鎖 / 重新解鎖 (`DISARMED` / `ARMED`)**（切勿誤當下降鍵！）
   - `Space` / `X`：主動煞車定點懸停 (`HOVER`)
   - `H`：一鍵自動返航起飛點 (`RTH`)

### 5.3 執行自動巡邏與返航驗證腳本
```bash
# 驗證 4 點航跡巡邏 (方形軌跡) 與交叉航跡誤差 (XTE) 收斂
bash run_patrol_test.sh

# 驗證任意位置之一鍵安全返航 (Smooth RTH) 與定點降落
bash run_rth_test.sh
```

---

## 6. 第五階段：未來加裝穿越機硬體指南 (鏡頭、馬達電調、接收機、GPS)

當您後續添購外設、準備組裝完整穿越機時，請依以下指引配置：

### 6.1 四合一電調 (4-in-1 ESC) 與無刷馬達
1. **排線連接**：使用 8-pin SH1.0 排線連接 H7V1 與電調排線座（包含 `B+` 電池正極、`GND` 地線、`M1~M4` 訊號線、`CUR` 電流感測線、`TLM` 電調遙測線）。
2. **電調協議**：H7V1 支援 **DShot600 / DShot300**。在 ArduPilot 參數中設定：
   ```text
   MOT_PWM_TYPE,6        # 6 = DShot600 高速數位電調訊號
   SERVO_BLH_AUTO,1      # 自動啟用 BLHeli_32 / AM32 遙測
   ```
3. **電調轉速與溫度回傳 (`TLM`)**：
   - 將電調的 `TLM` 焊盤連接至 H7V1 的 **`RX7`** 焊盤。
   - 飛控將自動讀取四軸無刷馬達的真實轉速 (RPM)、電調溫度與電流，並透過 `ESC_STATUS` 封包發布至 ROS 2 話題 `/ardupilot/esc_telemetry`。

### 6.2 穿越機 FPV 鏡頭與圖傳 (Video System)
穿越機影像架構依您選擇的圖傳方案分為兩種：

#### 方案 A：FPV 競速/花飛視訊系統 (類比 5.8GHz 或 DJI O3 / Walksnail)
* **類比圖傳**：
  - 鏡頭的視訊線 (`CAM_OUT`) 焊接至 H7V1 的 **`CAM`** 焊盤。
  - 圖傳發射器的視訊輸入 (`VTX_IN`) 焊接至 H7V1 的 **`VTX`** 焊盤。
  - H7V1 板載的 **AT7456E OSD 晶片**會將高度、電池電壓、飛行模式即時文字疊加在視訊畫面上。
* **DJI O3 / Walksnail 高清數位圖傳**：
  - 圖傳模組的 `TX/RX` 焊接至 H7V1 的 `TX1/RX1` (`SERIAL1`) 或 `TX3/RX3` (`SERIAL3`)。
  - 在 ArduPilot 中設定 `SERIALx_PROTOCOL = 33` (DJI HD OSD) 或 `42` (DisplayPort OSD)。
* ⚠️ **特別說明**：此類圖傳影像訊號直接透過 5.8GHz 天線傳至飛手的 FPV 眼鏡/螢幕，**不經過 ROS 2**。

#### 方案 B：機載智慧視覺系統 (ROS 2 空間感知與 Visual SLAM)
* 若無人機需執行自主導航、物件追蹤或視覺里程計（VIO）：
  - 於機載電腦（樹莓派 5、Jetson Orin Nano）連接 **USB 廣角相機** 或 **MIPI CSI 相機**（如 IMX219 / IMX477 / RealSense D435i）。
  - 在機載電腦啟動標準 ROS 2 影像發布節點：
    ```bash
    ros2 run v4l2_camera v4l2_camera_node --ros-args -r /image_raw:=/camera/image_raw
    ```
  - 即可以與 Gazebo 模擬器完全相同的 `/camera/image_raw` 話題進行後續影像處理與演算法開發。

### 6.3 遙控器接收機 (ELRS / TBS Crossfire)
* 將接收機的 `TX` 接至 H7V1 的 **`RX6`**、接收機的 `RX` 接至 **`TX6`**。
* 參數檔已預先配置：`SERIAL6_PROTOCOL = 23` (RCIN 支援 CRSF 高速協議)。

### 6.4 室外 GPS + 磁羅盤模組
* GPS 的 `TX/RX` 接至 H7V1 的 **`RX4/TX4`** (`SERIAL4_PROTOCOL = 5`)。
* 磁羅盤的 `SDA/SCL` 接至 H7V1 的 **`I2C1 (SDA/SCL)`** 焊盤。

---

## 7. 常見疑難排查 (Troubleshooting FAQ)

### Q1：執行啟動檔時出現 `[Errno 13] Permission denied: '/dev/ttyACM0'`？
* **原因**：Linux 當前使用者尚未加入 `dialout` 串口權限群組。
* **解法**：執行以下指令並重新開啟終端機（或執行本專案腳本）：
  ```bash
  sudo usermod -a -G dialout $USER
  sudo chmod 666 /dev/ttyACM0
  ```

### Q2：在 Windows 執行 `setup_h7v1_serial.ps1` 出現找不到裝置？
* **檢查項目**：
  1. USB Type-C 線是否具備資料傳輸功能（部分充電線僅有供電引腳）。
  2. 確認 Windows 裝置管理員是否有出現 STMicroelectronics 虛擬串口。
  3. 若顯示 `usbipd: error: Access denied`，請務必以「系統管理員身分」開啟 PowerShell。

### Q3：室內桌面測試時，為何 EKF 健康度 `/ardupilot/ekf_healthy` 顯示 `False`？
* **正常現象說明**：
  翔大 H7V1 裸板在室內桌面測試且**無外接 GPS / 無室內定位**時，ArduPilot EKF3 缺少水平位置參考源，因此水平定位健康旗標（Horiz Pos/Vel）為 False。
* 本專案已實作**分級健康度安全機制**：
  - 在手動模式（`STABILIZE` / `ALT_HOLD`）下，僅要求垂直高度與姿態健康（裸板氣壓計與 BMI270 正常即可）。
  - 只有在自動航線模式（`GUIDED` / `AUTO`）下才會嚴格要求水平健康度，防止未收斂時盲飛。

### Q4：在 Windows Mission Planner 連線 UDP 14550 逾時？
* **檢查項目**：
  1. 確認 WSL2 的 ROS 2 節點正在運行且終端機顯示 `已啟動地面站 (GCS) UDP 雙向透傳: 轉發至 127.0.0.1:14550`。
  2. 若使用 WSL2 鏡像網路模式（Mirrored Networking），Windows 本機直接連 `127.0.0.1:14550` 即可；若為 NAT 模式，可於啟動時指定 Windows IP：
     ```bash
     ros2 launch drone_description hardware_h7v1.launch.py gcs_url:=<Windows_IP>:14550
     ```

---

> ** Central University UAV Team · central.uav.project@ncu.edu.tw **
