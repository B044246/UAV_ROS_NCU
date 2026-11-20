# 🚁 組員問題全方位解密與專題答辯制高點指南
## （ArduPilot 核心精萃架構、模擬墜機/計時器根因校正、感測器軟硬體對稱全書）

> **專案環境**：`UAV_ROS_NCU`（分支：`feature/ardupilot-integration`，Commit `0446552`）  
> **核心目標**：徹底解答組員提出的疑惑（ArduPilot 檔案太大、模擬一段時間後墜機/是否有計時器、底層飛控邏輯與感測器），讓你不僅知道組員看到的表面現象，更掌握連他們都不知道的**底層物理、程式碼漏洞與航電架構真相**。

---

## 🎯 一、 核心問題快速直答總覽 (30 秒速查)

| 組員問的問題 | 組員看到的表面現象 (Surface Level) | 你掌握的底層真相 (Architectural Reality) |
| :--- | :--- | :--- |
| **Q1：ArduPilot 是用哪些套件？為什麼他看到檔案超大，還有一堆感測器驅動？** | 上 GitHub 看了官方 ArduPilot 倉庫，發現數百萬行代碼，包含 MPU6000、氣壓計、GPS、ChibiOS 等巨量底層驅動，誤以為專案要編譯整座山。 | **我們根本沒有引入官方臃腫的整套倉庫！** 我們採取的是**「演算法核心精萃移植」**：只提煉了姿態控制最精華的 3 大演算法（`sqrt_controller`、`AC_PID`、`AP_MotorsMatrix`，總共不到 1,000 行現代 C++20），唯一的外部依賴僅有 Python 的 `pymavlink`（純通訊庫）。 |
| **Q2：模擬飛一段時間會停止，是否有裝計時器？** | 執行測試腳本時，飛機飛了大約 10 秒（或 20 秒、35 秒），Gazebo 視窗與終端進程突然全部自動關閉，懷疑有計時器在搞鬼。 | **是的！自動化測試腳本確實裝了計時器！** 專案的 `run_flight_test.sh` 呼叫了 `verify_flight.py`，裡面寫死了 `while time.time() - start_time < 10.0:`，只要 10 秒內成功起飛懸停，腳本判定 PASS 後就會**主動執行 `kill / pkill` 關閉所有進程**（這是標準的 CI/CD 自動化測試設計）。 |
| **Q3：如果不跑腳本，讓它一直飛，為什麼早期版本模擬一段時間後會控制紊亂墜機？（現況與已修復項目對照）** | 以為是控制器算式寫錯，或是姿態算式發散。 | **早期版本根因與現行程式碼實況**：<br>1. **馬達飽和回饋斷鏈（✅ 已修復）**：早期 `limit_integrator` 未與混控飽和連動，現行版已將 `limit_roll_pitch_prev_` / `limit_yaw_prev_` 閉環回授至 `AC_PID`（[`ardupilot_flight_controller_node.cpp#L529-L531`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L529-L531)）。<br>2. **時鐘同步現況（⚠️ 尚未啟用 `use_sim_time`）**：現行 `sim.launch.py` 已橋接 `/clock`，但節點仍使用 `create_wall_timer` + 固定 `dt_` (`0.005s`/`0.02s`)（詳見 [`ros2_foundations_and_project_architecture.md`](../01_manuals/ros2_foundations_and_project_architecture.md#24-use_sim_time-與-clock理論機制-vs-本專案現行實況)）；只要維持硬體加速 RTF $\approx 1.0$ 即可穩定，若 RTF 暴跌仍建議改用動態 $\Delta t$。<br>3. **URDF 旋翼關節**：現行 [`quadrotor.urdf.xacro#L136-L142`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro#L136-L142) 仍為 `revolute` 關節並設極寬限位 **`[-10000, 10000]` rad**（並搭配無關節阻尼的物理外掛 `Thruster` 直接施力）。 |
| **Q4：底層飛控邏輯是什麼？到底裝了什麼感測器？** | 看到 HUD 儀表板有「前、後、左、右、頂、底」六向距離，以為無人機模型上裝了實體光達、超音波或深度相機。 | **區分「虛擬圍欄」與「真實模擬感測器」**：<br>1. **HUD 六向距離確實是「軟體虛擬圍欄」**：模型上**沒有光達或超音波**，六向距離是 `mission_planner.py` 用 `/odom` 座標與 `fence_radius`/`fence_alt_max` 相減算出來的。<br>2. **但 Gazebo URDF 確實掛載了 100Hz IMU 與 30fps FPV 相機**：[`quadrotor.urdf.xacro#L203-L243`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro#L203-L243) 啟用了 `gz-sim-imu-system` (`/imu/data` @ 100Hz) 與 `gz-sim-sensors-system` (`/camera/image_raw` 640x480 @ 30fps)，並於 [`sim.launch.py#L77-L79`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py#L77-L79) 橋接至 ROS 2；控制閉環則讀取 `gz-sim-odometry-publisher-system` 發布的 `/odom` 真值。<br>3. **翔大 H7V1 (`SDMODELH7V1`) 實機**：啟用板載 `BMI270` IMU、`BMP280` 氣壓計、外接羅盤/GPS（或室內 `/vision_odom`）與 24 狀態 EKF3。 |

---

## 🧩 二、 深度解析 1：ArduPilot 原始碼龐大 vs. 本專案核心提煉架構

```mermaid
graph TD
    subgraph Official ["官方龐大 ArduPilot (數百萬行代碼 - 本專案完全剔除)"]
        HAL["AP_HAL 硬體抽象層 (ChibiOS / Linux 底層暫存器操作)"]
        SENS["上百種晶片驅動 (AP_InertialSensor, AP_Compass, AP_Baro, AP_GPS)"]
        EKF["AP_NavEKF3 24 狀態擴展卡爾曼濾波矩陣運算"]
    end

    subgraph Distilled ["本專案：演算法核心精萃移植 (不到 1000 行現代 C++20)"]
        SC["1. AP_Math::sqrt_controller<br/>(平方根非線性比例外環，防大角度暴衝)"]
        PID["2. AC_PID (200Hz 內環)<br/>(測量值負微分 + PT1 低通濾波 + 條件抗飽和)"]
        MM["3. AP_MotorsMatrix<br/>(姿態優先於偏航之三階解飽和混控)"]
        NODE["ardupilot_flight_controller_node.cpp<br/>(200Hz 即時 C++ 姿態控制器)"]
        BR["ardupilot_mavlink_bridge.py<br/>(輕量 MAVLink v2 串口/UDP 雙向橋)"]
    end

    subgraph Repo ["專案相依套件 (極致輕量)"]
        ROS["標準 ROS 2 核心套件 (std_msgs, nav_msgs, geometry_msgs)"]
        PYM["pymavlink (pip install 即可，純協議解析，無硬體庫)"]
    end

    BR --> PYM
    NODE --> SC
    NODE --> PID
    NODE --> MM
```

### 1. 組員看到的是什麼？
組員自己去 Clone 官方倉庫 `github.com/ArduPilot/ardupilot`，看到的是包含數十種無人機（直升機、固定翼、四軸、潛水艇、無人車）、相容數百種飛行控制板、包含各種 I2C/SPI/CAN 匯流排晶片驅動的巨型嵌入式作業系統。

### 2. 我們專案真正寫了什麼？（帶代碼證據）
我們在專案中**只提煉了姿態動態學最核心的「控制數學核心」**，分工極為精簡清爽：
1. **[`ac_attitude_control.hpp`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp)**：
   - 提取 `sqrt_controller`：當誤差大於線性轉折距離時，自動切換至運動學減速曲線 $\omega = \sqrt{2 \alpha_{\max} (\Delta\theta - \frac{1}{2}d_{\text{lin}})}$，保證角加速度絕不超過 $\alpha_{\max}$。
   - 提取 `AC_PID`：實作**測量值負微分（Derivative-on-Measurement）**，徹底消除階躍指令時的「微分衝擊（Derivative Kick）」，並串聯 20Hz PT1 一階低通濾波器濾除高頻抖動與目標角加速度前饋 (`AFF`)。
   - 提取 `AP_MotorsMatrix` 與 `AP_SpoolStateMachine`：實作**姿態優先於偏航（Roll/Pitch Priority over Yaw）**的三階解飽和演算法、5 態馬達軟啟動狀態機與線上懸停推力學習器 (`HoverThrustLearner`)。
2. **[`ardupilot_flight_controller_node.cpp`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp)**：
   - 建立 200Hz（5ms）定頻閉環節點，將上述演算法打包為 ROS 2 標準節點。
3. **[`ardupilot_mavlink_bridge.py`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py)**：
   - 透過標準 Python 庫 `pymavlink` 建立 MAVLink v2 通訊橋，實現與實體 **翔大 H7V1 (`SDMODELH7V1`)** 板子（或外部 SITL）雙向對接。

---

## ⏱️ 三、 深度解析 2：模擬停止的計時器 vs. 早期版本自由飛行墜機的三大根因（歷史問題與實碼現況）

### 1. 組員問的「是否有裝計時器使其停止？」—— 確鑿的代碼證據

組員如果執行了專案根目錄的自動化測試腳本，**確實會被計時器強制停止**：
- **證據 1：[`verify_flight.py` L43](file:///D:/uav_ros_ncu/verify_flight.py#L43)**
  ```python
  start_time = time.time()
  while time.time() - start_time < 10.0:  # <--- 就是這個 10 秒計時器！
      rclpy.spin_once(node, timeout_sec=0.2)
      ...
  # 滿 10 秒後檢查 max_z > 0.5 判定起飛驗收成功 (L71)
  ```
- **證據 2：[`run_flight_test.sh` L24-L35](file:///D:/uav_ros_ncu/run_flight_test.sh#L24-L35)**
  ```bash
  # 當 verify_flight.py 滿 10 秒返回後，腳本立刻強制結束所有進程：
  kill -SIGINT $LAUNCH_PID 2>/dev/null
  pkill -f gz 2>/dev/null
  pkill -f flight_controller 2>/dev/null
  pkill -f motor_bridge 2>/dev/null
  pkill -f mission_planner 2>/dev/null
  ```
- **其他腳本**：[`verify_patrol.py`](file:///D:/uav_ros_ncu/verify_patrol.py#L51) 設了 **20 秒**；[`verify_rth.py`](file:///D:/uav_ros_ncu/verify_rth.py#L46) 設了 **35 秒**。
> **告訴組員**：*「沒錯！自動化驗證腳本設計了 10 秒/20 秒計時器，驗證通過後會主動結束模擬進程，這是 CI/CD 自動化測試的正規設計。」*

---

### 2. 如果不跑腳本，為什麼早期版本自由飛行長時間後會「控制紊亂並墜機」？（實碼現況查核）

如果組員在舊版環境直接下 `ros2 launch drone_description sim.launch.py` 讓無人機在 Gazebo 裡長時懸停，卻在幾十秒後看見飛機劇烈震盪、側翻墜毀。以下逐一比對歷史問題與**現行 `src/` 程式碼實際狀態**：

1. **馬達飽和閉環回饋至 `limit_integrator`（✅ 已在現行程式碼完整修復）**：
   - 早期版本混控層算出的 `limit_roll_pitch` / `limit_yaw` 未傳遞給下一次迴圈的 `AC_PID`，導致馬達飽和時積分器持續 Windup。
   - **現行實作**：[`ardupilot_flight_controller_node.cpp#L449-L450,L529-L531`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L449-L450) 已透過成員變數 `limit_roll_pitch_prev_` 與 `limit_yaw_prev_` 跨週期閉環回授至 `AC_PID::update_with_accel_ff`（並實作雙向條件抗飽和）。
2. **時鐘同步與固定步長（⚠️ 現行實碼仍使用 Wall Timer + 固定 `dt`）**：
   - 當電腦沒開 GPU 硬體加速導致 Gazebo RTF 掉到 $0.2 \sim 0.3$ 時，若飛控不綁定 `/clock` 且硬編碼固定步長，物理時間與控制積分步長會出現比例偏差。
   - **現行實碼真相**：`sim.launch.py#L76` 已將 `/clock` 橋接至 ROS 2，但各節點尚未傳入 `use_sim_time: True`——[`ardupilot_flight_controller_node.cpp#L125,L136`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L125-L136) 仍使用 `create_wall_timer(5ms)` 與固定 `dt_ = 0.005`（詳見 [`ros2_foundations_and_project_architecture.md`](../01_manuals/ros2_foundations_and_project_architecture.md#24-use_sim_time-與-clock理論機制-vs-本專案現行實況)）。在 RTF $\approx 1.0$ 的 GPU/WSL2 環境中完全正常；若在低算力純 CPU 環境長飛則需留意 RTF。
3. **URDF 旋翼關節定義（📌 現行實碼仍為 `revolute` ±10000 rad）**：
   - [`quadrotor.urdf.xacro#L136-L142`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro#L136-L142) 目前定義四軸關節為 `type="revolute"` 且 `<limit lower="-10000" upper="10000" .../>`（並未改為 `continuous`）。因為 Gazebo 採用 `gz-sim-thruster-system` 直接施加牛頓升力，若未來要長時間高速旋轉轉子視覺，可再改為 `continuous`。

---

## 📡 四、 深度解析 3：底層飛控邏輯與感測器配置（模擬 vs. 實體 翔大 H7V1）

組員問：「底層飛控邏輯是什麼？到底裝了什麼感測器？」此處將兩者拆解得清清楚楚：

### 1. 虛擬模擬環境（Gazebo Harmonic）
在模擬器中，**沒有光達、超音波或氣壓計硬體，但 URDF 已掛載模擬 IMU 與 FPV 相機**：
- **控制閉環依賴地面真值里程計，同時提供 100Hz IMU 與 30fps FPV 相機**：
  - [`gz-sim-odometry-publisher-system`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro#L173-L179)：直接從物理引擎讀取剛體真值並透過 `parameter_bridge` remap 至 `/odom` 供飛控與導航使用。
  - [`gz-sim-imu-system`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro#L203-L215)：於 `base_link` 輸出 **100Hz IMU**（橋接至 `/imu/data`）。
  - [`gz-sim-sensors-system`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro#L218-L243)：於前視 15° 仰角 `camera_link` 輸出 **640x480 @ 30fps FPV 彩色影像**（橋接至 `/camera/image_raw` 與 `/camera/camera_info`，見 [`sim.launch.py#L77-L79`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py#L77-L79)）。
- **儀表板上的「六向空間雷達」仍是軟體幾何算出來的**：
  組員在 HUD 看到的 `Front, Back, Left, Right, Top, Bottom` 距離，是由 [`mission_planner.py#L674-L687`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L674-L687) 拿當前座標跟安全圍欄參數（`fence_radius` 預設 4.0m、`fence_alt_max` 預設 6.0m）做數學減法算出的**「軟體虛擬圍欄」**，模型上確實沒有光達或超音波感測器！
- **底層控制邏輯（4 階串級）**：
  1. 世界座標系位置 P $\to$ 速度 PID（50Hz，在 `mission_planner.py`）
  2. 期望加速度投影回機體 $R_z(-\psi)$ $\to$ 重力反解目標 Roll/Pitch 姿態角與傾角推力補償（50Hz）
  3. ArduPilot `sqrt_controller` 姿態角外環限制角加速度（200Hz，在 `ac_attitude_control.hpp`）
  4. 200Hz `AC_PID` 角速度內環（含 PT1 濾波與 AFF 前饋）$\to$ `AP_MotorsMatrix` 姿態優先解飽和混控，輸出 4 顆馬達推力（牛頓 N）

---

### 2. 翔大 H7V1 (`SDMODELH7V1`) 實體飛控板環境（真實飛機）
在實體機上，採取標準的**分層航電架構（機載電腦 Companion Computer ＋ 專業飛控板）**：

```mermaid
graph LR
    subgraph Companion ["上位機：機載電腦 (樹莓派 / Jetson / ROS 2)"]
        MP["mission_planner.py<br/>(高層自主導航 50Hz)"]
        BR["ardupilot_mavlink_bridge.py<br/>(MAVLink v2 串口橋)"]
        HUD["telemetry_dashboard.py<br/>(即時監控姿態與電池)"]
    end

    subgraph FC ["下位機：台灣翔大 SDMODEL H7V1 (STM32H743 @ 480MHz)"]
        EKF["ArduCopter EKF3<br/>(24 狀態卡爾曼濾波器 / 400Hz)"]
        INNER["400Hz 姿態角速度硬即時閉環"]
        PWM["PWM 1~8 (DShot / Bi-dir DShot)<br/>預設 FRAME_TYPE=12 (BetaFlight X)"]
    end

    subgraph RealSensors ["SDMODEL H7V1 板載與外接感測器群"]
        IMU["板載單顆 BMI270 IMU (SPI4)<br/>高頻加速度計 + 陀螺儀 (無內建羅盤)"]
        BARO["板載 BMP280 氣壓計 (I2C1 0x76)<br/>高度氣壓感知 + 128MB W25Nxx Flash"]
        MAG["外置磁力計 (I2C1 SDA/SCL)<br/>地磁絕對航向"]
        GPS["外接 GPS (SERIAL4 UART4)<br/>或室內 VIO (/vision_odom -> EKF3)"]
        ADC["板載 B+ 分壓 (Pin 10, MULT=10.1)<br/>+ 外接 ESC 電流計 (Pin 11 CUR)"]
    end

    RealSensors --> EKF
    EKF --> INNER
    INNER --> PWM
    BR <-->|"Type-C (SERIAL0) 或 USART1 (SERIAL1 TX1/RX1)<br/>921,600 bps (MAVLink v2)"| FC
    MP <--> BR
    BR --> HUD
```

- **處理器與黑盒子**：STMicroelectronics **STM32H743**（480MHz 雙精度浮點運算 FPU），內建 **128MB W25Nxx NAND Flash**（`littlefs`，`LOG_BACKEND_TYPE=1`，無 SD 卡槽），官方韌體目標為 **`SDMODELH7V1`**（繼承自 `KakuteH7v2`）。
- **真實感測器群（依 ArduPilot `hwdef/SDMODELH7V1` 官方規格）**：
  1. **板載單顆 `BMI270` IMU（`SPI4`）**：高頻感測三軸角速度與線性加速度（板載無內建磁羅盤）。
  2. **板載 `BMP280` 數位氣壓計（`I2C1`, 位址 `0x76`）**：感測環境微氣壓變化，解算相對高度。
  3. **外置磁力計（羅盤）**：透過 `I2C1` (`SDA/SCL`) 接入，遠離大電流磁場校正航向。
  4. **定位模組**：室外接 `SERIAL4` (`UART4 TX4/RX4`) GPS；室內無 GPS 環境可透過 `/vision_odom` 注入 `VISION_POSITION_ESTIMATE` 或外接光流/測距儀。
  5. **電池電壓與電流監測**：板載 `B+` 分壓偵測（`BATT_MONITOR=4, BATT_VOLT_PIN=10, BATT_CURR_PIN=11, BATT_VOLT_MULT=10.1`，支援 2S~8S LiPo）。
- **上位機與飛控板的通訊**：
  - 透過 **Type-C USB (`SERIAL0`)** 或 **`SERIAL1` (`USART1 TX1/RX1`)**（備用 `SERIAL3 USART3`；注意 `SERIAL2` 為板內 BT-LE 外部不可用），以 **921,600 bps 鮑率** 跑 **MAVLink v2** 協定。

---

## 🛡️ 五、 專題答辯降維打擊矩陣：組員提問直接秒殺回答話術

面對組員或教授提問，直接用以下這套「直擊本質、兼具深度」的話術回答：

### 1. 當組員問：「ArduPilot 檔案那麼大，我們到底是怎麼用的？」
> 🗣️ **回答話術**：  
> 「你看到的是官方倉庫，那裡面包含直升機、無人車以及上百種感測器晶片的硬體驅動，有數百萬行代碼。**我們專案不是盲目搬運官方倉庫，而是進行了『演算法核心精萃移植』**。  
> 我們把 ArduPilot 最核心的數學珍珠——`sqrt_controller` 平方根減速曲線、測量值微分與角加速度前饋的 `AC_PID`、`AP_SpoolStateMachine` 5 態軟啟動、以及『姿態優先於偏航』的 `AP_MotorsMatrix` 混控演算法，用現代 C++ 精簡重構在 `ac_attitude_control.hpp` 裡，乾淨又具備工業級穩定度！」

### 2. 當組員問：「模擬跑一下子就自己停掉，是不是你寫了計時器讓它關閉？」
> 🗣️ **回答話術**：  
> 「**沒錯，如果你是跑 `run_flight_test.sh`，裡面確實有計時器！** 裡面的驗證腳本 `verify_flight.py` 設了 10 秒計時器，當它確認無人機在 10 秒內成功起飛懸停後，判定測試 PASS 就會主動發送指令結束進程，這是標準的 CI/CD 自動化測試設計。巡航測試是 20 秒，返航測試是 35 秒。」

### 3. 當組員問：「為什麼早期版本不跑腳本直接跑模擬，放著飛一段時間會晃動摔機？」
> 🗣️ **回答話術**：  
> 「最關鍵的 **馬達推力飽和回饋** 已經修復：我們把 `AP_MotorsMatrix` 的 `limit_roll_pitch / limit_yaw` 閉環回授給 `AC_PID` 實現雙向條件抗飽和；同時要注意目前 Gazebo 與節點還沒有開啟 `use_sim_time`（以牆鐘固定 `dt` 運作），在正常 GPU 加速 RTF≈1.0 下飛行非常穩定，但若無 GPU 導致模擬變慢時需留意時鐘比例。URDF 旋翼關節則維持 `revolute` ±10000 rad 並以無阻尼推力外掛驅動。」

### 4. 當組員問：「我們底層飛控到底是怎麼控制的？儀表板上的雷達是裝了什麼感測器？」
> 🗣️ **回答話術**：  
> 「HUD 上的六向雷達確實是**軟體算出來的虛擬安全圍欄**，模型上沒有裝光達或超音波；但 Gazebo URDF **確實有掛載 100Hz 模擬 IMU (`/imu/data`) 與 30fps 前視 FPV 相機 (`/camera/image_raw`)** 供視覺與感測測試，而飛控閉環則直接讀取物理引擎的 `/odom` 里程計真值。  
> 切換到**翔大 H7V1 (`SDMODELH7V1`) 實體飛控板**時，就會啟用板載的 `BMI270` IMU、`BMP280` 氣壓計與外接羅盤/GPS/視覺里程計，透過 STM32H743 晶片內部的 EKF3 卡爾曼濾波進行真實姿態與位置解算。」

---

## 🚀 六、 總結：給你的核心底氣

現在，你不僅完全清楚組員看到的表面現象，更掌握了他們完全不知道的底層物理真相：
1. **套件規模**：他們以為要編譯整個 ArduPilot 倉庫，你掌握了我們是**「演算法核心精萃移植」**。
2. **停止機制**：他們以為是程式有問題，你清楚知道那是 **CI 驗收腳本的 10 秒/20 秒計時器**。
3. **穩定性進化**：馬達飽和回饋與實機 `/odom` 機體速度座標系轉換皆已透過 `verify_boost_stack.py` 驗證修復；並清楚現行 `use_sim_time` 尚未開啟的實碼邊界。
4. **感測器體系**：他們以為模擬裝了光達，你明白**HUD 六向雷達是幾何軟體圍欄，Gazebo 另有 100Hz IMU 與 30fps FPV 相機，而實機則是翔大 H7V1 (`SDMODELH7V1`: `BMI270` + `BMP280` + 128MB Flash + EKF3)**。

這份架構認知足以讓你在組員與教授面前展現出完全掌控專案頂層架構的大將之風！
