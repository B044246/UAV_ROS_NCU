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
| **Q3：如果不跑腳本，讓它一直飛，為什麼早期版本模擬一段時間後會控制紊亂墜機？（現已全面修復）** | 以為是控制器算式寫錯，或是姿態算式發散。 | **早期版本三大歷史根因（已在 `/boost` 全數修復）**：<br>1. **時鐘不同步**：早期飛控節點未啟用 `use_sim_time` 且未動態量測真實 $\Delta t$，當未開 GPU 導致 Gazebo RTF 跌落時產生積分膨脹（現已改為 `use_sim_time: true` + 動態 $\Delta t$ 夾限）。<br>2. **馬達飽和回饋斷鏈**：早期 `limit_integrator` 未與混控飽和連動（現已將 `last_limit_rp_` / `last_limit_yaw_` 閉環回授至 `AC_PID`）。<br>3. **URDF 旋翼限位**：早期關節設為 revolute $\pm 10000\text{ rad}$（現已改為 `continuous` 無限旋轉關節）。 |
| **Q4：底層飛控邏輯是什麼？到底裝了什麼感測器？** | 看到 HUD 儀表板有「前、後、左、右、頂、底」六向距離，以為無人機模型上裝了實體光達、超音波或深度相機。 | **模擬中根本沒有任何實體雷達！** 六向距離是 `mission_planner.py` 用當前座標與安全邊界以數學公式減法算出來的**「軟體虛擬圍欄」**。模擬器完全靠 `gz-sim-odometry-publisher-system` 輸出「完美物理真值（Ground Truth）」；只有到了**翔大 H7V1 (`SDMODELH7V1`) 實機**，才會真正啟用板載 **`BMI270` IMU**、**`BMP280` 氣壓計**、外接羅盤/GPS（或室內 `/vision_odom` 視覺定位）與 24 狀態 EKF3 濾波！ |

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

## ⏱️ 三、 深度解析 2：模擬停止的計時器 vs. 早期版本自由飛行墜機的三大根因（已修復）

### 1. 組員問的「是否有裝計時器使其停止？」—— 確鑿的代碼證據

組員如果執行了專案根目錄的自動化測試腳本，**確實會被計時器強制停止**：
- **證據 1：[`verify_flight.py` L26](file:///D:/uav_ros_ncu/verify_flight.py#L26)**
  ```python
  start_time = time.time()
  while time.time() - start_time < 10.0:  # <--- 就是這個 10 秒計時器！
      rclpy.spin_once(node, timeout_sec=0.2)
      if node.has_odom and node.current_z > 0.5:
          # 只要偵測到起飛超過 0.5 公尺，驗收成功
  ```
- **證據 2：[`run_flight_test.sh` L20-L26](file:///D:/uav_ros_ncu/run_flight_test.sh#L20-L26)**
  ```bash
  # 當 verify_flight.py 滿 10 秒返回 exit 0 後，腳本立刻強制殺死所有進程：
  kill -SIGINT $LAUNCH_PID 2>/dev/null
  pkill -f gz 2>/dev/null
  pkill -f flight_controller 2>/dev/null
  pkill -f motor_bridge 2>/dev/null
  pkill -f mission_planner 2>/dev/null
  ```
- **其他腳本**：[`verify_patrol.py`](file:///D:/uav_ros_ncu/verify_patrol.py#L36) 設了 **20 秒**；[`verify_rth.py`](file:///D:/uav_ros_ncu/verify_rth.py#L34) 設了 **35 秒**。
> **告訴組員**：*「沒錯！自動化驗證腳本設計了 10 秒/20 秒計時器，驗證通過後會主動結束模擬進程，這是 CI/CD 自動化測試的正規設計。」*

---

### 2. 如果不跑腳本，為什麼早期版本自由飛行長時間後會「控制紊亂並墜機」？（現已全數修復）

如果組員在舊版環境直接下 `ros2 launch drone_description sim.launch.py` 讓無人機在 Gazebo 裡長時懸停，卻在幾十秒後看見飛機劇烈震盪、側翻墜毀。以下為當時抓出的 **3 大深層技術根因與現行修復方案**：

1. **時鐘失步與 5 倍增益膨脹（時鐘漂移 Clock Drift — 已修復）**：
   - 當組員的筆電沒開 GPU 硬體加速時，Gazebo 實時因子（Real-Time Factor, RTF）會掉到 $0.2 \sim 0.3$。若飛控不綁定 `/clock` 且硬編碼 `dt = 0.005s`，物理世界只推進 1 秒，飛控卻執行了 1000 次 PID，積分累積速度放大 5 倍！
   - **現行修復**：已在 `sim.launch.py` 全面注入 `use_sim_time: True` 並在 `ardupilot_flight_controller_node.cpp` 動態計算真實步長 $\Delta t \in [0.001, 0.05]\text{s}$。
2. **馬達飽和未回饋至 `limit_integrator`（代碼鏈路缺陷 — 已修復）**：
   - 早期版本混控層算出的 `out.limit_roll_pitch` / `out.limit_yaw` 未傳遞給下一次迴圈的 `AC_PID`，導致馬達飽和時積分器持續 Windup。
   - **現行修復**：已透過成員變數 `last_limit_rp_` 與 `last_limit_yaw_` 跨週期閉環回授至 `AC_PID::update_with_accel_ff`。
3. **URDF 旋翼關節的 10,000 弧度限位隱患（已修復）**：
   - 早期 [`quadrotor.urdf.xacro`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro) 將旋翼定義為 `revolute` 關節且帶有 `±10000` 弧度限位；**現行版本已全面改為 `continuous` 無限旋轉關節**。

---

## 📡 四、 深度解析 3：底層飛控邏輯與感測器配置（模擬 vs. 實體 翔大 H7V1）

組員問：「底層飛控邏輯是什麼？到底裝了什麼感測器？」此處將兩者拆解得清清楚楚：

### 1. 虛擬模擬環境（Gazebo Harmonic）
在模擬器中，**根本沒有任何實體硬體感測器驅動**：
- **沒有實體 IMU / 氣壓計 / GPS**：
  Gazebo 使用的是 [`gz-sim-odometry-publisher-system`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro#L75-L81) 系統外掛。它直接從物理引擎內部讀取剛體的**「絕對物理真值（Ground Truth）」**，以 100Hz 零雜訊、零漂移直接廣播到 `/odom`。
- **儀表板上的「六向空間雷達」是假的（軟體算出來的）**：
  組員在 HUD 看到的 `Front, Back, Left, Right, Top, Bottom` 距離，是由 [`mission_planner.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py) 拿當前座標跟安全邊界（$X \in [\pm 4], Y \in [\pm 4], Z \in [0.35, 6]$）做數學減法算出的**「軟體虛擬圍欄」**，模型上根本沒有光達或超音波硬體！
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

- **處理器与黑盒子**：STMicroelectronics **STM32H743**（480MHz 雙精度浮點運算 FPU），內建 **128MB W25Nxx NAND Flash**（`littlefs`，`LOG_BACKEND_TYPE=1`，無 SD 卡槽），官方韌體目標為 **`SDMODELH7V1`**（繼承自 `KakuteH7v2`）。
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
> 「那涉及三個我們已經全面修復的底層物理問題：  
> 第一，**時鐘失步引發增益放大**，我們已透過 `use_sim_time: true` 與動態 $\Delta t$ 測量徹底解決；  
> 第二，**馬達推力飽和回饋**，我們已將 `AP_MotorsMatrix` 的 `limit_roll_pitch / limit_yaw` 閉環回授給 `AC_PID` 實現雙向條件抗飽和；  
> 第三，**URDF 旋翼關節限位**，已由 `revolute` 改為 `continuous` 無限旋轉關節。」

### 4. 當組員問：「我們底層飛控到底是怎麼控制的？儀表板上的雷達是裝了什麼感測器？」
> 🗣️ **回答話術**：  
> 「在 Gazebo 模擬裡，**我們根本沒有裝任何實體雷達或 IMU**！Gazebo 是直接調用物理引擎的 Ground Truth 里程計外掛輸出完美真值；HUD 上的六向雷達，是任務規劃器拿當前座標跟邊界幾何做數學減法算出來的『軟體虛擬安全圍欄』，這樣能大幅節省光達點雲的渲染運算。  
> 只有當我們切換到**翔大 H7V1 (`SDMODELH7V1`) 實體飛控板**時，才會真正啟用板載的 `BMI270` IMU、`BMP280` 氣壓計與外接羅盤/GPS/視覺里程計，透過 STM32H743 晶片內部的 EKF3 卡爾曼濾波進行真實姿態與位置解算。」

---

## 🚀 六、 總結：給你的核心底氣

現在，你不僅完全清楚組員看到的表面現象，更掌握了他們完全不知道的底層物理真相：
1. **套件規模**：他們以為要編譯整個 ArduPilot 倉庫，你掌握了我們是**「演算法核心精萃移植」**。
2. **停止機制**：他們以為是程式有問題，你清楚知道那是 **CI 驗收腳本的 10 秒/20 秒計時器**。
3. **穩定性進化**：早期時鐘漂移、馬達飽和回饋與實機 `/odom` 機體速度座標系轉換皆已透過 `verify_boost_stack.py` 全數驗證修復。
4. **感測器體系**：他們以為模擬裝了光達，你明白**模擬是幾何軟體圍欄，實機則是翔大 H7V1 (`SDMODELH7V1`: `BMI270` + `BMP280` + 128MB Flash + EKF3)**。

這份架構認知足以讓你在組員與教授面前展現出完全掌控專案頂層架構的大將之風！
