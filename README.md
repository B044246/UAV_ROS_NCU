# UAV ROS NCU - 四軸無人機 ROS 2 & Gazebo 物理模擬與實體飛控系統

本專案為國立中央大學無人機專題之四軸飛行器（Quadrotor）模擬、自主控制與實體飛控對接系統。系統架構基於 **ROS 2 Jazzy Jalisco / Humble** 與 **Gazebo Sim 8 (Harmonic)**，支援**雙模式運作**：
1. **虛擬物理模擬模式**：結合 ArduPilot 原生 C++ 姿態內環控制器（200Hz 雙閉環串級）與 Gazebo Harmonic 物理引擎，實現端到端模擬。
2. **實體飛控板對接模式**：透過 MAVLink 串口橋接，直接連線 **翔大 H7V1 實體飛控板 (STM32H7 / ArduCopter 4.4+)**，實現機載電腦 (Companion Computer) 與下位機飛控的軟硬體協同導航。

---

## 系統架構圖 (System Architecture)

```mermaid
graph TD
    subgraph 上位機：高層決策與任務導航 (Companion Computer / ROS 2)
        MP[drone_mission_planner<br/>mission_planner] -->|/cmd_attitude<br/>(總推力, 目標 Roll/Pitch/Yaw)| FC
        KB[drone_mission_planner<br/>teleop_keyboard] -->|/teleop_cmd| BR
        HUD[drone_mission_planner<br/>telemetry_dashboard]
    end

    subgraph 模式 A：Gazebo 虛擬模擬飛行
        FC[ardupilot_drone_core<br/>AC_AttitudeControl + AP_MotorsMatrix] -->|/velocity_controller/commands| MB[motor_bridge]
        MB -->|/quadrotor/cmd_thrust_0..3| PB[ros_gz_bridge]
        PB --> GZ[Gazebo Harmonic<br/>4 軸推進器 + DART 引擎]
        GZ -->|/odom| PB
        PB -->|/odom| FC
        PB -->|/odom| MP
        PB -->|/odom| HUD
    end

    subgraph 模式 B：翔大 H7V1 實體飛控板對接 (實機飛行)
        BR[ardupilot_drone_core<br/>ardupilot_mavlink_bridge] <-->|MAVLink v2 (921,600 bps)<br/>/dev/ttyACM0 或 SERIAL1 (USART1)| H7[翔大 H7V1 飛控板 (SDMODELH7V1)<br/>STM32H743 480MHz + 128MB Flash<br/>ArduCopter EKF3 + 400Hz PID]
        H7 --> ESC[DShot 電子調速器 & 無刷馬達]
        H7 --> SENS[BMI270 IMU / BMP280 氣壓計 / 外接 GPS & I2C1 羅盤]
        BR -->|/odom (50Hz, base_link FLU)| MP
        BR -->|/odom (50Hz, base_link FLU)| HUD
        BR -->|/battery_state| HUD
        BR -->|/flight_mode & /ardupilot/ekf_healthy| HUD
        MP -.->|/cmd_vel 或 /cmd_attitude| BR
    end
```

---

## 核心套件說明 (Package Overview)

| 套件名稱 | 語言 | 描述 |
| :--- | :--- | :--- |
| **`ardupilot_drone_core`** | C++ / Python | **【主飛控與通訊橋】** 包含 ArduPilot (`ArduCopter`) 工業級雙閉環串級控制器 `AC_AttitudeControl_Multi`（`sqrt_controller` + 200Hz 角速度內環 `AC_PID`）與 `AP_MotorsMatrix` 動態混控，並提供實體飛控串口橋接節點 `ardupilot_mavlink_bridge.py`（支援實體翔大 H7V1 串口與 SITL 雙向 MAVLink 通訊、50Hz 姿態推流、電池遙測與心跳看門狗）。 |
| **`drone_description`** | Xacro / Python | 定義四軸無人機 URDF 物理模型與 Gazebo 外掛，並提供主模擬啟動腳本 `sim.launch.py` 與**實機專用啟動腳本 `hardware_h7v1.launch.py`**（無模擬器負載，純串口直連）。 |
| **`drone_mission_planner`** | Python | 包含導航大腦 `mission_planner`（世界系速度解耦、6 方位空間感知防撞、自主巡航與一鍵返航 RTH）、互動式 HUD 儀表板 `telemetry_dashboard`（即時顯示姿態、馬達動態、實體電池電壓與飛行模式）及鍵盤遙控 `teleop_keyboard`。 |
| **`native_drone_core`** | C++ (rclcpp) | 初版 100Hz 原生 PD 姿態穩定控制器（作為對照基準保留，可透過 `flight_stack:=native` 切換）。 |
| **`drone_dashboard`** | Python / Qt | 提供無人機飛行狀態監控介面。 |

---

## 關鍵技術修復與改良 (Key Engineering Improvements)

1. **DART 物理引擎連續旋轉關節相容性**：
   - Gazebo Harmonic 搭配 DART 時，URDF 中的 `continuous` 關節若無上下限會被物理引擎強制視為固定關節（Fixed Joint）。本專案全面升級為 `revolute` 關節並配置適當行程極限，使螺旋槳得以真實旋轉並產生動態升力。
2. **馬達混控矩陣符號修正 (Motor Mixer Fix)**：
   - 依據 ROS REP 103 右手坐標系（+X 前、+Y 左、+Z 上），嚴格校正俯仰（Pitch）與滾轉（Roll）力矩的正負反饋方向，消除正反饋翻滾失控問題。
3. **推進器物理單位直連 (Direct Thrust Interface)**：
   - 修正誤用平方根轉角速度的邏輯，直接以牛頓（Newtons）推力訊號發布至 `gz-sim-thruster-system`，確保精準克服 11.77 N 機體重力。
4. **閉環垂直定高懸停控制器**：
   - 於任務層整合高度與垂直速度微分反饋，實現平穩起飛並於 2.0 公尺處零超調精確懸停（穩定誤差 < 2mm，姿態誤差 0.0°）。
5. **翔大 H7V1 實機分層航電架構落地**：
   - 上位機 (ROS 2) 與下位機 (ArduPilot) 透過 MAVLink 2 協定無縫對接，上位機無需重構，保留所有高層決策與 HUD 介面，並以 921,600 bps 高速傳輸遙測與導航指令。

---

## NVIDIA 獨立顯卡硬體加速模式 (模擬模式適用)

此分支已設定完成 Windows 10/11 雙顯卡筆電搭配 Docker / WSL2 的 GPU 硬體加速管線：
- **適用環境**：具備 NVIDIA 獨立顯卡之筆電 / 桌機。
- **配置技術**：透過 Direct3D 12 (`GALLIUM_DRIVER=d3d12`) 與 `/dev/dxg` 映射，直接將 Gazebo 3D 渲染負載從 CPU 卸載至 RTX 獨立顯卡。
- **啟用方式**：切換至此分支後，在 VS Code 按下 `F1` 執行 `Dev Containers: Rebuild Container` 即可自動調用獨顯。

---

## 快速開始：模式 A - Gazebo 物理模擬

### 1. 環境需求與軟體安裝 (Prerequisites)
- **VS Code** 與 **Dev Containers** 擴充套件 (`ms-vscode-remote.remote-containers`)
- **Docker Desktop** (建議啟用 WSL 2 backend)
- **VcXsrv / XLaunch (Windows X11 視窗伺服器)**：
  - 用於將 Docker 容器內的 Gazebo 3D 模擬畫面投影至 Windows 桌面。
  - 下載安裝：[VcXsrv Windows X Server (SourceForge)](https://sourceforge.net/projects/vcxsrv/)

### 2. Windows XLaunch 關鍵設定步驟 (解決沒畫面的關鍵！)
每次啟動專案前，請務必先在 Windows 中開啟 **XLaunch** 並依照下列步驟配置：
1. **Display settings**：建議選擇 **`One window without titlebar`**，**Display number** 填寫 **`0`**。
2. **Client startup**：選擇 **`Start no client`** $\rightarrow$ 下一步。
3. **Extra settings (最重要步驟！)**：勾選 `Clipboard`、`Primary Selection`、`Native opengl`，並⭐ **務必勾選 `Disable access control`**。
4. **完成並允許防火牆**：勾選「私人網路」與「公用網路」允許通過。

### 3. 開啟專案容器並編譯 (Open in Container & Build)
1. 用 VS Code 開啟本專案資料夾。
2. 按 `F1` 鍵選擇 **`Dev Containers: Reopen in Container`**。
3. 在容器終端機中編譯工作區：
   ```bash
   cd /workspace
   colcon build
   source install/setup.bash
   ```

### 4. 執行模擬與現在的操作方式 (How to Run & Control)
請開啟兩個終端機：

#### 終端機 1：啟動物理模擬 (Gazebo 3D 視窗)
```bash
ros2 launch drone_description sim.launch.py
```
- 無人機會自動解鎖、平穩起飛，並在 **2.0 公尺** 高度穩定懸停待命！
- 軟體空間感知系統自動啟動，以 6 方位虛擬雷達守護空間邊界（$X \in [\pm 4.0]\text{m}, Y \in [\pm 4.0]\text{m}, Z \in [0.35, 6.0]\text{m}$）。

#### 終端機 2：啟動即時遙測 HUD 儀表板與鍵盤遙控
```bash
bash teleop.sh
```
*(或執行 `ros2 run drone_mission_planner teleop_keyboard`)*

---

## 快速開始：模式 B - 翔大 H7V1 實體飛控板對接

本模式適用於實機硬體飛行與室內地面台架測試。

### 1. 飛控韌體與參數一鍵匯入
1. 使用 Type-C USB 線將 翔大 H7V1 飛控板連接至電腦。
2. 開啟 **Mission Planner** 或 **QGroundControl**，燒錄穩定版 **ArduCopter (4.4+)**。
3. 在 Mission Planner 的「全部參數清單 (Full Parameter List)」中，點擊 **[載入/Load]** 匯入專案預設參數檔：
   - 檔案路徑：[`src/ardupilot_drone_core/config/h7v1_serial_params.param`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/h7v1_serial_params.param)
4. 點擊 **[寫入參數/Write Params]** 並重啟飛控板（已自動設定 TELEM1 為 921,600 bps MAVLink 2 並開啟 50Hz 姿態資料串流）。

### 2. 串口權限與 USB 透傳 (一鍵腳本)
* **若上位機為 Windows 筆電搭配 Dev Container / Docker**：
  在 Windows PowerShell 終端以管理員身分執行透傳助手：
  ```powershell
  powershell -ExecutionPolicy Bypass -File scripts\setup_h7v1_serial.ps1
  ```
  依提示透過 `usbipd` 一鍵將飛控板 USB 埠透傳進 WSL2/Docker。
* **若上位機為 Linux / 機載電腦 (樹莓派 / Jetson)**：
  在終端執行權限設定腳本：
  ```bash
  bash scripts/setup_h7v1_serial.sh
  ```

### 3. 一鍵啟動實機通訊與即時儀表板 (零 Gazebo 負載)
在上位機終端執行專為實機打造的啟動檔：
```bash
# 預設串口為 /dev/ttyACM0，鮑率 921600 bps
ros2 launch drone_description hardware_h7v1.launch.py

# 若使用 USB 轉 TTL 模組 (如 /dev/ttyUSB0)，可指定參數：
ros2 launch drone_description hardware_h7v1.launch.py port:=/dev/ttyUSB0 baud:=921600
```
- 終端將即時連線 H7V1，輸出 `✅ 已成功連線至 翔大 H7V1 / ArduPilot！`。
- 自動啟動 HUD 儀表板，即時監控飛控當前模式、真實電池電壓 (V)、電流 (A) 與 EKF3 姿態。

### 4. 地面台架安全驗收 SOP (Safety Bench Test)
> ⚠️ **最高安全原則：室內或台架測試時，嚴禁安裝螺旋槳 (Props OFF)！**
1. **連線交握**：啟動 `hardware_h7v1.launch.py`，確認收到飛控 Heartbeat。
2. **姿態檢驗**：用手手持飛控板前後俯仰、左右傾斜，確認 HUD 上的 Pitch / Roll 數值與實際動作完全同向同步。
3. **安全接管**：撥動實體遙控器切換開關，確認模式在 `STABILIZE`、`LOITER`、`GUIDED` 之間切換自如。
4. **馬達怠速驗證 (無槳)**：在 GUIDED 模式下發送解鎖指令，觀察馬達低速平穩運轉，按下急停立即上鎖。

---

## 鍵盤操控與空間巡航指令一覽 (Interactive Teleop Controls)

控制採用**速度閉環與軟體電子圍欄防護 (Geofence Soft-Braking)**，接近邊界會自動主動柔性減速，絕不衝出安全範圍：

| 操作動作 | 按鍵 | 效果說明 (按一下即調整，免 Enter) |
| :--- | :--- | :--- |
| **前後平移 (Vx)** | **`W`** 或 **`↑`**（加速 +0.3m/s）<br>**`S`** 或 **`↓`**（減速 -0.3m/s） | 前後定速前進/倒退，前方接近邊界 (<0.6m) 自動柔性制動煞停 |
| **左右平移 (Vy)** | **`A`** 或 **`←`**（左移 +0.3m/s）<br>**`D`** 或 **`→`**（右移 -0.3m/s） | 左右平移定速巡航，側向接近邊界 (<0.6m) 自動柔性制動煞停 |
| **高度升降 (Altitude)** | **`R`**（上升）<br>**`F`**（下降） | 每次按鍵微調目標高度 **±0.2 公尺**（約束於 0.5m ~ 5.8m 安全高度內） |
| **轉向偏航 (Yaw)** | **`Q`**（左轉逆時針）<br>**`E`**（右轉順時針） | 每次按鍵微調偏航角速度 **±15°/s**（上限 ±45°/s） |
| **🏠 一鍵返航 (RTH)** | **`H`** | **一鍵 L1 航跡返航！** 無人機自動從空中任意位置沿直線航段導航飛回起飛原點，並於 Home 點精準定點懸停 |
| **🤖 開啟自主巡航模式** | **`P`** | **一鍵開啟 L1 幾何航跡巡航！** 無人機自動在安全邊界內沿航段巡航 5 個三維航點（含橫向誤差 XTE 修正與機頭前瞻對齊） |
| **🛬 平滑垂直降落 (LAND)** | **`L`** | **原地鎖定垂直緩降！** 立即鎖定當前水平座標並煞停水平速度，以 -0.4m/s 垂直降落並於觸地時自動切斷推力 |
| **⚡ 緊急斷電 / 重解鎖** | **`K`** | **緊急馬達斷電 / 重新安全解鎖開關！** 直接向 `/ardupilot/cmd_arm` 發送上鎖 (`SHUT_DOWN`) 或重解鎖指令 |
| **🎮 切回手動遙控模式** | **`M`** | 切換回手動速度遙控模式 |
| **🛑 一鍵急停煞車定點** | **`Space (空白鍵)`** 或 **`X`** | **煞車！** 速度瞬間歸零，並鎖定當前 GPS/里程計座標原地定點定高懸停 |
| **退出遙控** | **`Ctrl + C`** | 安全恢復終端機原始設定並關閉 |

---

## 自動化飛行驗證腳本與技術手冊 (Automated Test Scripts & Manuals)

- **全棧單元與閉環整合驗證 (Round 1 + Round 2)**：`python3 verify_boost_stack.py`
- **自動化起飛與懸停平穩性測試**：`bash run_flight_test.sh`
- **自動化空間感知與 L1 邊界巡航測試**：`bash run_patrol_test.sh`
- **自動化一鍵返航 (RTH) 閉環導航測試**：`bash run_rth_test.sh`
- **獨立即時遙測儀表板 (監看 8-態 FSM、SpoolState、XTE 與空間雷達)**：`bash show_telemetry.sh`
- **全棧操作教學指引（新手必讀）**：[`docs/01_manuals/h7v1_and_system_operation_guide.md`](file:///D:/uav_ros_ncu/docs/01_manuals/h7v1_and_system_operation_guide.md)（含 H7V1 裸板單板測試、內建 BMI270 IMU 資訊、Mission Planner UDP 14550 透傳、Gazebo FPV 鏡頭視圖與未來加裝硬體教學）
- **完整技術與硬體手冊**：[`docs/01_manuals/boost_full_stack_manual.md`](file:///D:/uav_ros_ncu/docs/01_manuals/boost_full_stack_manual.md) | [`docs/01_manuals/xiangda_h7v1_handbook.md`](file:///D:/uav_ros_ncu/docs/01_manuals/xiangda_h7v1_handbook.md) | [`docs/00_index.md`](file:///D:/uav_ros_ncu/docs/00_index.md)

---

## 授權條款 (License)
Apache-2.0 License
