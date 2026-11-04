# 🚁 UAV_ROS_NCU 底層飛控與上層任務全棧優化說明暨實戰操作報告書 (`/boost` 完整版)

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控與空間感知專題）  
> **目標硬體**：台灣方舟科技 **ArkLab HJ743**（STM32H743VIT6, 480MHz, 雙 IMU 冗餘, ArduCopter 4.4+）與 Gazebo Harmonic 200Hz SITL 雙軌架構  
> **專案內同步路徑**：[docs/boost_full_stack_optimization_and_operation_manual.md](file:///D:/uav_ros_ncu/docs/boost_full_stack_optimization_and_operation_manual.md)  
> **文件定位**：本報告書詳細記錄本次針對**底層 C++ 200Hz 飛控核心**、**MAVLink 實機通訊橋接層**與**上層 Python 50Hz 任務導航規劃器**所執行的 6 大核心工程升級，包含完整數學物理推導、修改前後代碼逐行對照、自動化測試驗證結果，以及模擬器與實機之完整標準作業程序（SOP）。

---

## 目錄
1. [第一部分：全棧架構升級總覽 (Executive Architecture Summary)](#第一部分全棧架構升級總覽-executive-architecture-summary)
2. [第二部分：底層飛控核心 (`ardupilot_drone_core`) 深度優化解析](#第二部分底層飛控核心-ardupilot_drone_core-深度優化解析)
   - [2.1 `AC_PID` 誤差項 PT1 低通濾波器 (`FLTE`) 與測量值微分 (`D-on-M`) 數學原理](#21-ac_pid-誤差項-pt1-低通濾波器-flte-與測量值微分-d-on-m-數學原理)
   - [2.2 馬達安全解鎖狀態機 (`Arm/Disarm`)、怠速保底 (`MOT_SPIN_MIN`) 與飽和診斷遙測](#22-馬達安全解鎖狀態機-armdisarm怠速保底-mot_spin_min-與飽和診斷遙測)
   - [2.3 ROS 2 線上動態調參機制 (`Dynamic Parameter Reconfiguration`)](#23-ros-2-線上動態調參機制-dynamic-parameter-reconfiguration)
3. [第三部分：MAVLink 實機橋接層 (`ardupilot_mavlink_bridge.py`) 深度優化解析](#第三部分mavlink-實機橋接層-ardupilot_mavlink_bridgepy-深度優化解析)
   - [3.1 分段線性懸停油門標定與電池壓降動態補償演算法](#31-分段線性懸停油門標定與電池壓降動態補償演算法)
   - [3.2 雙軌控制與通道仲裁：`/cmd_vel` 世界座標系 ENU $\to$ NED 3D 速度閉環導航](#32-雙軌控制與通道仲裁cmd_vel-世界座標系-enu-to-ned-3d-速度閉環導航)
4. [第四部分：上層任務導航 (`drone_mission_planner`) 深度優化解析](#第四部分上層任務導航-drone_mission_planner-深度優化解析)
   - [4.1 工業級 8 態有限狀態機 (`FlightState` FSM) 架構設計](#41-工業級-8-態有限狀態機-flightstate-fsm-架構設計)
   - [4.2 平滑起飛高度參考軌跡 $z_{\text{ref}}(t)$：徹底消除離地瞬間 ($z=0.15\text{m}$) 推力暴衝](#42-平滑起飛高度參考軌跡-z_textreft徹底消除離地瞬間-z015textm-推力暴衝)
   - [4.3 中環速度 PID 測量值微分 (`D-on-M` + 10Hz PT1) 與條件抗積分飽和](#43-中環速度-pid-測量值微分-d-on-m--10hz-pt1-與條件抗積分飽和)
   - [4.4 里程計斷線看門狗保護 (`Odom Timeout Watchdog Failsafe`)](#44-里程計斷線看門狗保護-odom-timeout-watchdog-failsafe)
5. [第五部分：完整操作手冊 (Standard Operating Procedures - SOP)](#第五部分完整操作手冊-standard-operating-procedures---sop)
   - [5.1 自動化全棧單元與整合驗證 (`verify_boost_stack.py`)](#51-自動化全棧單元與整合驗證-verify_boost_stackpy)
   - [5.2 Gazebo 模擬器飛行、自主巡航、一鍵返航與平滑降落操作流程](#52-gazebo-模擬器飛行自主巡航一鍵返航與平滑降落操作流程)
   - [5.3 ROS 2 線上即時調參與緊急斷電操作指令](#53-ros-2-線上即時調參與緊急斷電操作指令)
   - [5.4 ArkLab HJ743 實體飛控板接線與實機連線操作流程](#54-arklab-hj743-實體飛控板接線與實機連線操作流程)
6. [第六部分：教授與組員提問應對速查表 (Defense Q&A)](#第六部分教授與組員提問應對速查表-defense-qa)

---

## 第一部分：全棧架構升級總覽 (Executive Architecture Summary)

在先前的版本中，我們已完成 **ArkLab HJ743 硬體參數移植**與 **C++ 馬達飽和抗積分回傳閉環 (`limit_roll_pitch_prev_`)**。本次 `/boost` 升級進一步解決了底層與上層之間剩餘的 **6 大工程瓶頸**：

```mermaid
flowchart TB
    subgraph Upper["上層任務導航層 (drone_mission_planner @ 50Hz)"]
        FSM["8-態有限狀態機 (FlightState FSM)<br/>STANDBY → TAKEOFF → HOVER ⇄ MANUAL / PATROL / RTH → LANDING / EMERGENCY"]
        TRAJ["平滑起飛/降落軌跡生成器 z_ref(t)<br/>消除 z=0.15m 階躍暴衝"]
        VPID["世界系解耦 + 中環速度 PID<br/>測量值微分 (D-on-M + 10Hz PT1) + 條件抗飽和"]
        WDOG["里程計看門狗 (Odom Watchdog)<br/>逾時 1.0s 自動觸發 EMERGENCY 水平緩降"]
        FSM --> TRAJ --> VPID
        WDOG -.-> FSM
    end

    subgraph DualTrack["雙軌控制介面 (Dual-Track ROS 2 Topics)"]
        T_ATT["/cmd_attitude (geometry_msgs/Twist)<br/>Roll, Pitch, YawRate, 總推力 (N)"]
        T_VEL["/cmd_vel (geometry_msgs/Twist)<br/>World ENU (vx, vy, vz, yaw_rate)"]
        T_ARM["/ardupilot/cmd_arm (std_msgs/Bool)<br/>緊急上鎖/解鎖控制"]
    end

    subgraph LowerSim["底層飛控軌 A：C++ 200Hz 模擬飛控核心 (ardupilot_flight_controller_node)"]
        SQRT["外環姿態控制：sqrt_controller<br/>C1 平滑平方根減速曲線"]
        ACPID["內環角速度控制：200Hz AC_PID<br/>FLTE 誤差濾波 + FLTD 微分濾波 + 雙向抗飽和"]
        MIX["四軸混控：AP_MotorsMatrix<br/>Roll/Pitch 優先於 Yaw 解飽和 + MOT_SPIN_MIN(0.05N)"]
        DYN["支援 ros2 param set 線上動態調參"]
        SQRT --> ACPID --> MIX
    end

    subgraph LowerHW["底層飛控軌 B：實機 MAVLink 橋接 (ardupilot_mavlink_bridge.py)"]
        CALIB["分段線性油門標定 (6.86N → 0.45)<br/>+ 電池壓降動態補償 (V_nom / V_bat)"]
        NED["ENU → Local NED 3D 速度轉換<br/>SET_POSITION_TARGET_LOCAL_NED"]
        HJ743["ArkLab HJ743 實體飛控板<br/>STM32H743 @ 400Hz EKF3 & 內環控制"]
        CALIB --> HJ743
        NED --> HJ743
    end

    VPID ==> T_ATT & T_VEL
    T_ATT ==> SQRT
    T_ATT ==> CALIB
    T_VEL ==> NED
    T_ARM ==> LowerSim & LowerHW
```

### 本次修改檔案清單與核心實質變動：
1. [`include/ardupilot_drone_core/ac_attitude_control.hpp`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp)：
   - 為 [`AC_PID`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L49-L165) 新增誤差項一階 PT1 低通濾波器（`flte_hz_`）與前饋增益（`ff_`），修正原先偏航軸 `ATC_RAT_YAW_FLTE` 誤傳入微分濾波器的問題；將雙向條件抗積分飽和升級為 `integrator_ >= 0.0` / `<= 0.0` 嚴格鎖定（確保地面起飛前 `I=0` 初態絕不累積積分），並開放 `get_integrator()`、`get_error()`、`get_derivative()` 診斷介面。
   - 為 [`AP_MotorsMatrix::output_armed_stabilizing`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L175-L279) 加入可配置之 `mot_spin_min`（預設 `0.05 N`）與油門餘裕比 `throttle_headroom_ratio`（預設 `0.85`），確保解鎖飛行中任一馬達推力絕不低於保底怠速。
2. [`src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp)：
   - 新增馬達安全解鎖狀態機（`is_armed_`），訂閱 `/ardupilot/cmd_arm` 並持續發布 `/ardupilot/armed_state` 與 `/ardupilot/saturation_flags`（包含上鎖/待機時的歸零狀態與三軸 I-term 即時狀態），並接入 `MOT_THST_HEADROOM` 油門餘裕參數。
   - 實作 [`on_parameter_change`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L225-L267) 動態參數回呼，支援飛行中透過 `ros2 param set` 無縫微調外環與內環 PID 增益。
3. [`src/ardupilot_drone_core/config/arducopter_params.yaml`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/arducopter_params.yaml)：
   - 新增 `MOT_THST_HEADROOM: 0.85`、`MOT_SPIN_MIN: 0.05` 與 `AUTO_ARM_ON_START: true`，並與 C++ 節點預設值完全對齊。
4. [`src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py)：
   - 實作 [`_resolve_endpoint`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L151-L166) 智慧解析實體串口（`/dev/ttyACM0`）與網路位址（`udp:127.0.0.1:14550`），防止 `pymavlink` 將 `/dev/ttyACM0:921600` 誤判為網路 `host:port` 拋出 DNS 錯誤，並支援無硬體時的**離線熱插拔自動重連監聽**。
   - 實作 [`compute_normalized_thrust`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L316-L340) 分段線性推力標定與電池電壓壓降補償，取代原本寫死的 `msg.linear.z / (6.86 * 2.0)`。
   - 新增 [`cmd_vel_callback`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L342-L380) 訂閱 `/cmd_vel` 並導入 `control_mode`（`'velocity'` / `'attitude'` / `'auto'`）控制源仲裁機制，徹底杜絕同時發送 `SET_POSITION_TARGET_LOCAL_NED` 與 `SET_ATTITUDE_TARGET` 造成 ArduCopter `GUIDED` 子模式互搶。
5. [`src/drone_mission_planner/drone_mission_planner/mission_planner.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py)：
   - 導入 [`FlightState`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L13-L22) 標準 8 態有限狀態機（`STANDBY`, `TAKEOFF`, `HOVER`, `MANUAL`, `PATROL`, `RTH`, `LANDING`, `EMERGENCY`）。
   - 導入平滑起飛/降落高度參考軌跡 $z_{\text{ref}}(t)$、中環速度測量值微分（`D-on-M` + 10Hz PT1 濾波）、雙向條件抗積分飽和、可配置之 `control_mode`（`'dual'` / `'attitude'` / `'velocity'`）雙軌發布，以及支援估算觸地自動斷電（`/ardupilot/cmd_arm`）與恢復連線平滑重同步之里程計看門狗保護。
   - 修正 `LANDING` 狀態切換邏輯：無論從 `PATROL`、`RTH` 或高速 `MANUAL` 觸發降落，皆立即鎖定當前水平座標 $(x, y)$ 並主動反推煞停水平速度，垂直原地降落。
6. [`src/drone_mission_planner/drone_mission_planner/teleop_keyboard.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/teleop_keyboard.py) 與 [`telemetry_dashboard.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/telemetry_dashboard.py)：
   - 新增 `[L]` 鍵一鍵平滑降落指令與 HUD 狀態顯示，並於遙測儀表板同步顯示 `/drone/flight_state`（8 態 FSM）與 `/ardupilot/armed_state`（解鎖狀態）。

---

## 第二部分：底層飛控核心 (`ardupilot_drone_core`) 深度優化解析

### 2.1 `AC_PID` 誤差項 PT1 低通濾波器 (`FLTE`) 與測量值微分 (`D-on-M`) 數學原理
* **程式碼位置**：[`include/ardupilot_drone_core/ac_attitude_control.hpp`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L74-L143)

#### 為什麼 Yaw 軸需要 `FLTE`（誤差低通濾波），而 Roll/Pitch 軸需要 `FLTD`（微分低通濾波）？
在四軸無人機動力學中：
* **Roll / Pitch 軸**：靠對角馬達推力差產生力矩，力臂乘上推力反應極快，需要微分項 $K_d$ 提供阻尼。為避免陀螺儀高頻震動被微分放大，必須對測量角速度的負微分施加 **PT1 濾波 (`FLTD = 20Hz`)**。
* **Yaw 軸（偏航）**：靠螺旋槳空氣阻力反扭矩（Reaction Torque）轉動，反應較慢且通常設 $K_d = 0$。若不對偏航角速度誤差 $e_\psi = \omega_{\psi,\text{target}} - \omega_{\psi,\text{meas}}$ 進行濾波，陀螺儀 Z 軸的高頻雜訊會直接穿透 $K_p$ 導致四顆馬達出力高頻抖動。

#### 數學方程與離散化實現：
定義誤差截止頻率 $f_{\text{flte}}$（預設 `5.0 Hz`），時間常數 $\tau_e$ 與離散平滑係數 $\alpha_e$ 為：
$$\tau_e = \frac{1}{2\pi f_{\text{flte}}}, \quad \alpha_e = \frac{\Delta t}{\tau_e + \Delta t}$$
$$e_{\text{filt}}[k] = e_{\text{filt}}[k-1] + \alpha_e \left(e_{\text{raw}}[k] - e_{\text{filt}}[k-1]\right)$$
當 $f_{\text{flte}} = 5\text{ Hz}$、內環控制週期 $\Delta t = 0.005\text{ s}$（200Hz）時：
$$\tau_e = \frac{1}{2\pi \times 5} \approx 0.03183\text{ s}, \quad \alpha_e = \frac{0.005}{0.03183 + 0.005} \approx 0.13575$$
這與我們在 C++ 單元測試中實測輸出的 `filtered_err = 0.135755` 完全吻合！

---

### 2.2 馬達安全解鎖狀態機 (`Arm/Disarm`)、怠速保底 (`MOT_SPIN_MIN`) 與飽和診斷遙測
* **程式碼位置**：[`src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L261-L390)

1. **安全上鎖斷電 (`!is_armed_`)**：
   - 當收到 `/ardupilot/cmd_arm` 為 `false` 時，立即呼叫 `pid_rate_roll_.reset()` 清空三軸積分器與濾波器歷史狀態，並強制發布 `{0.0, 0.0, 0.0, 0.0}` 推力至馬達。
2. **空中怠速保底 (`mot_spin_min_ = 0.05 N`)**：
   - 在已解鎖且飛行中（`target_thrust_ > 0.05`），混控器 [`AP_MotorsMatrix::output_armed_stabilizing`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L210-L268) 在分配 Roll/Pitch 與裁減 Yaw 時，嚴格保證任一顆馬達推力下限為 `mot_spin_min_`（`0.05 N`），防止劇烈機動時單顆無刷馬達停轉鎖死。
3. **混控飽和診斷話題 (`/ardupilot/saturation_flags`)**：
   - 以 200Hz 發布 7 維診斷陣列：`[limit_roll_pitch, limit_yaw, limit_throttle, is_armed, roll_I, pitch_I, yaw_I]`，讓你能隨時用 `ros2 topic echo /ardupilot/saturation_flags` 觀察抗積分飽和閉環是否正在保護飛控。

---

### 2.3 ROS 2 線上動態調參機制 (`Dynamic Parameter Reconfiguration`)
* **程式碼位置**：[`src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L216-L259)

透過註冊 `this->add_on_set_parameters_callback(...)`，並將內外環增益緩存於成員變數 `rat_rll_p_`、`ang_rll_p_` 等，在收到 `ros2 param set` 指令的瞬間直接更新 [`apply_pid_gains()`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L173-L178)，無須重啟模擬器或飛控節點即可即時比較不同 PID 參數的收斂表現。

---

## 第三部分：MAVLink 實機橋接層 (`ardupilot_mavlink_bridge.py`) 深度優化解析

### 3.1 分段線性懸停油門標定與電池壓降動態補償演算法
* **程式碼位置**：[`src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L276-L301)

#### 為什麼原本寫死的 `msg.linear.z / 13.72` 在實機上有高風險？
1. 不同機架與槳葉搭配下，0.70kg 無人機的真實懸停油門比 $u_{\text{hover}}$ 可能是 `0.42` 或 `0.48`，而非固定的 `0.50`。
2. 4S 鋰電池從滿電 `16.8V` 放電至 `14.0V` 時，若維持相同 PWM 油門百分比，馬達轉速與推力會隨電壓下降而大幅衰減，導致無人機越飛越低。

#### 升級後之分段線性標定與壓降補償公式：
給定期望推力 $F_{\text{des}}$、標稱懸停推力 $F_{\text{hover}} = 6.86\text{ N}$、懸停油門比 $u_{\text{hover}} = 0.45$、最大總推力 $F_{\max} = 16.0\text{ N}$：
$$u_{\text{base}}(F_{\text{des}}) = \begin{cases} u_{\text{hover}} \cdot \dfrac{F_{\text{des}}}{F_{\text{hover}}}, & 0 \le F_{\text{des}} \le F_{\text{hover}} \\[8pt] u_{\text{hover}} + (1 - u_{\text{hover}}) \cdot \dfrac{F_{\text{des}} - F_{\text{hover}}}{F_{\max} - F_{\text{hover}}}, & F_{\text{des}} > F_{\text{hover}} \end{cases}$$
再乘上電池壓降動態補償因子 $\kappa_V$（限制於 $[0.85, 1.25]$ 安全區間）：
$$\kappa_V = \text{clamp}\left(\frac{V_{\text{nominal}}}{V_{\text{battery}}},\; 0.85,\; 1.25\right), \quad u_{\text{norm}} = \text{clamp}\left(u_{\text{base}} \cdot \kappa_V,\; 0.0,\; 1.0\right)$$

---

### 3.2 雙軌控制與通道仲裁：`/cmd_vel` 世界座標系 ENU $\to$ NED 3D 速度閉環導航
* **程式碼位置**：[`src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L342-L452)

1. **ENU $\to$ Local NED 3D 速度正交轉換**：
   當連接 **ArkLab HJ743** 實機並切入 `GUIDED` 模式時，橋接器訂閱上層發出的 `/cmd_vel`（ROS 2 標準世界 ENU 座標系：$x$ 東、$y$ 北、$z$ 天），自動執行正交座標轉換至 ArduPilot 標準 `MAV_FRAME_LOCAL_NED`（$N$ 北、$E$ 東、$D$ 地）：
   $$\begin{bmatrix} v_N \\ v_E \\ v_D \end{bmatrix}_{\text{NED}} = \begin{bmatrix} 0 & 1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & -1 \end{bmatrix} \begin{bmatrix} v_x \\ v_y \\ v_z \end{bmatrix}_{\text{ENU}}, \quad \dot{\psi}_{\text{NED}} = -\dot{\psi}_{\text{ENU}}$$
   交由 HJ743 板載 STM32H743 的 **400Hz EKF3 與內環控制器**直接閉環追蹤三維速度！
2. **MAVLink 控制通道仲裁機制 (`control_mode`)**：
   在 ArduCopter 的 `GUIDED` 模式中，若同時以 50Hz 發送 `SET_POSITION_TARGET_LOCAL_NED` 與 `SET_ATTITUDE_TARGET`，飛控內部會在 `Guided_Velocity` 與 `Guided_Angle` 兩個子模式間劇烈互搶。因此我們設計了 `control_mode` 參數（預設 `'velocity'`）：
   - `'velocity'` 模式：僅將 `/cmd_vel` 轉發為 `SET_POSITION_TARGET_LOCAL_NED`，忽略 `/cmd_attitude`。
   - `'attitude'` 模式：僅將 `/cmd_attitude` 轉發為 `SET_ATTITUDE_TARGET`。
   - `'auto'` 模式：當 `/cmd_vel` 活躍時優先使用速度控制，逾時 0.5 秒無 `/cmd_vel` 時自動降級回姿態控制。

---

## 第四部分：上層任務導航 (`drone_mission_planner`) 深度優化解析

### 4.1 工業級 8 態有限狀態機 (`FlightState` FSM) 架構設計
* **程式碼位置**：[`src/drone_mission_planner/drone_mission_planner/mission_planner.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L13-L22)

```mermaid
stateDiagram-v2
    [*] --> STANDBY : 節點啟動
    STANDBY --> TAKEOFF : 收到首次 /odom 定位
    TAKEOFF --> HOVER : 抵達目標高度 (|z - target_z| < 0.15m)
    HOVER --> MANUAL : 收到鍵盤速度指令 (W/A/S/D)
    MANUAL --> HOVER : 鬆開按鍵 / 按下 Space 急停煞車
    HOVER --> PATROL : 按下 [P] 鍵 (angular.y = 1.0)
    MANUAL --> PATROL : 按下 [P] 鍵
    PATROL --> HOVER : 按下 [M] 或 Space
    HOVER --> RTH : 按下 [H] 鍵 (angular.y = 2.0)
    MANUAL --> RTH : 按下 [H] 鍵
    PATROL --> RTH : 按下 [H] 鍵
    RTH --> HOVER : 按下 [M] / Space 或返航收斂鎖定
    HOVER --> LANDING : 按下 [L] 鍵 (angular.y = -2.0)
    MANUAL --> LANDING : 按下 [L] 鍵 (原地水平煞車 + 垂直緩降)
    PATROL --> LANDING : 按下 [L] 鍵 (解除舊航點鎖定 + 原地垂直緩降)
    RTH --> LANDING : 按下 [L] 鍵
    LANDING --> TAKEOFF : 地面重新給速度指令
    TAKEOFF --> EMERGENCY : /odom 逾時 > 1.0s
    HOVER --> EMERGENCY : /odom 逾時 > 1.0s
    MANUAL --> EMERGENCY : /odom 逾時 > 1.0s
    PATROL --> EMERGENCY : /odom 逾時 > 1.0s
    RTH --> EMERGENCY : /odom 逾時 > 1.0s
    EMERGENCY --> HOVER : /odom 訊號恢復 (平滑重同步 z_ref)
```

每次透過 [`transition_to(new_state)`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L204-L249) 切換至 `HOVER`、`RTH`、`PATROL`、`LANDING` 或 `EMERGENCY` 時，系統會自動清空殘留的水平速度積分項 `integral_vx = 0.0, integral_vy = 0.0`；特別是進入 `LANDING` 時，會立即將水平目標 `(target_x, target_y)` 鎖定為當前座標 `(current_x, current_y)`，確保即使在自主巡航或高速飛行中按下 `[L]` 鍵，無人機也會立即原地水平煞車並垂直緩降，絕不會邊降落邊飛向舊航點。

---

### 4.2 平滑起飛高度參考軌跡 $z_{\text{ref}}(t)$：徹底消除離地瞬間 ($z=0.15\text{m}$) 推力暴衝
* **程式碼位置**：[`src/drone_mission_planner/drone_mission_planner/mission_planner.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L417-L470)

* **舊版缺陷**：當 $z < 0.15\text{ m}$ 時固定輸出 `hover_thrust + 1.5 = 8.36 N`；一旦 $z$ 跨過 $0.15\text{ m}$，高度誤差瞬間變成 $e_z = 2.0 - 0.15 = 1.85\text{ m}$，使 $P$ 項噴出 $5.5 \times 1.85 = 10.18\text{ N}$，總推力瞬間撞上 `11.0 N` 飽和上限！
* **新版平滑軌跡**：
  在 `TAKEOFF` 狀態下，系統以恆定爬升率 $v_{\text{climb}} = 1.2\text{ m/s}$ 推進參考高度 $z_{\text{ref}}(t)$：
  $$z_{\text{ref}}[k] = \min\left(z_{\text{target}},\; z_{\text{ref}}[k-1] + v_{\text{climb}} \cdot \Delta t\right)$$
  高度 PID 控制器全程平滑追蹤 $z_{\text{ref}}(t)$，在跨過 $z = 0.15\text{ m}$ 離地門檻時推力完全連續無跳變，且地面階段（$z < 0.15\text{ m}$）依然嚴格鎖死 $\text{Roll} = \text{Pitch} = 0^\circ$ 防止地面摩擦翻車。

---

### 4.3 中環速度 PID 測量值微分 (`D-on-M` + 10Hz PT1) 與條件抗積分飽和
* **程式碼位置**：[`src/drone_mission_planner/drone_mission_planner/mission_planner.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L561-L598)

* **消除鍵盤打舵微分衝擊（Derivative Kick）**：
  當操作員按下 `W` 鍵使目標速度階躍增加 $0.3\text{ m/s}$ 時，舊版對速度誤差微分 $\frac{\Delta e_v}{\Delta t} = \frac{0.3}{0.02} = 15.0\text{ m/s}^2$ 會產生劇烈脈衝。新版改對**世界系實際測量速度取負微分**並通過 10Hz PT1 低通濾波器：
  $$d_{v,\text{raw}}[k] = -\frac{v_{\text{meas}}[k] - v_{\text{meas}}[k-1]}{\Delta t}, \quad d_{v,\text{filt}}[k] = d_{v,\text{filt}}[k-1] + \alpha_v \left(d_{v,\text{raw}}[k] - d_{v,\text{filt}}[k-1]\right)$$
  如此一來，按鍵瞬間微分項為 `0.0`，而在無人機加速過程中提供平滑阻尼，煞車停懸更穩健！

---

### 4.4 里程計斷線看門狗保護 (`Odom Timeout Watchdog Failsafe`)
* **程式碼位置**：[`src/drone_mission_planner/drone_mission_planner/mission_planner.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L378-L411)

若因感測器異常或通訊中斷導致超過 `odom_timeout_sec`（預設 `1.0` 秒）未收到 `/odom` 更新，規劃器立即切換至 `FlightState.EMERGENCY`：
1. **強制水平緩降**：立即將目標傾角與平滑器歸零（$\text{Roll} = 0, \text{Pitch} = 0, \text{YawRate} = 0$），並以 `90%` 懸停推力（或 `/cmd_vel` 的 $v_z = -0.5\text{ m/s}$）水平原地緩降，絕不維持斷線前的傾斜角度盲飛衝撞。
2. **估算觸地自動斷電**：由於 `/odom` 斷線期間 `current_z` 不再更新，系統會根據斷線前高度估算剩餘高度 $\hat{z}_{\text{rem}}(t) = \max(0,\; z_{\text{last}} - v_{\text{descend}} \cdot \Delta t_{\text{emerg}})$；當估算觸地或超過 `emergency_max_descent_sec`（預設 `5.0s`）時，自動切斷推力為 `0.0 N` 並向 `/ardupilot/cmd_arm` 發送上鎖斷電訊號，避免觸地後馬達持續空轉。
3. **訊號恢復無縫重同步**：若在緩降途中 `/odom` 恢復連線，自動將 `z_ref` 與 `target_z` 同步至當前實際高度 `current_z` 並切回 `HOVER`（或重新解鎖），不會發生高度階躍暴衝。

---

## 第五部分：完整操作手冊 (Standard Operating Procedures - SOP)

### 5.1 自動化全棧單元與整合驗證 (`verify_boost_stack.py`)
我們新增了全自動驗證腳本 [`verify_boost_stack.py`](file:///D:/uav_ros_ncu/verify_boost_stack.py)，一次涵蓋 Python AST 語法檢查、C++ 飛控數學核心單元測試、ROS 2 上層 8 態 FSM 與 MAVLink 標定測試，以及 C++ 200Hz 節點閉環整合測試。

在 WSL (`Ubuntu-24.04`) 或開發容器中執行：
```bash
source /opt/ros/jazzy/setup.bash
cd /mnt/d/uav_ros_ncu

# 1. 編譯三大核心套件
colcon --log-base ~/.uav_ros_log build \
  --build-base ~/.uav_ros_build \
  --install-base ~/.uav_ros_install \
  --packages-select ardupilot_drone_core drone_mission_planner drone_description

# 2. 載入環境並執行全棧自動化測試
source ~/.uav_ros_install/setup.bash
python3 verify_boost_stack.py
```

---

### 5.2 Gazebo 模擬器飛行、自主巡航、一鍵返航與平滑降落操作流程

#### 步驟 1：啟動 Gazebo 模擬與雙閉環飛控棧
```bash
ros2 launch drone_description sim.launch.py
```
* 啟動後，`mission_planner` 會在收到 `/odom` 時自動由 `STANDBY` 進入 `TAKEOFF`，沿平滑高度軌跡 $z_{\text{ref}}(t)$ 升空至 `2.0m` 後自動進入 `HOVER` 定點懸停。

#### 步驟 2：開啟全彩遙測與鍵盤操控 HUD
另開一個終端機執行：
```bash
ros2 run drone_mission_planner teleop_keyboard
```
* **鍵盤快捷鍵操作一覽**：
  * **`[W / S / A / D]` 或 方向鍵**：前後左右速度向量控制（進入 `MANUAL` 狀態，接近 $\pm 4.0\text{m}$ 邊界自動觸發柔性排斥減速）。
  * **`[R / F]`**：調高 / 調低目標懸停高度（每次 $\pm 0.2\text{m}$）。
  * **`[Q / E]`**：左轉 / 右轉偏航角速度（鬆手後由閉環航向鎖定維持機頭角度）。
  * **`[P]`**：啟動 **自主空間巡航模式 (`PATROL`)**，依序巡航 5 個三維邊界航點。
  * **`[H]`**：啟動 **一鍵自主返航 (`RTH`)**，自動拉升至安全高度飛回起飛原點 $(0, 0, 2.0\text{m})$。
  * **`[L]`**：啟動 **平滑垂直降落 (`LANDING`)**，立即鎖定當前水平座標並煞停水平速度，以 $-0.4\text{m/s}$ 垂直緩降至地面，在 $z < 0.14\text{m}$ 自動切斷馬達推力。
  * **`[Space / X]`**：主動煞車並鎖定當前位置懸停 (`HOVER`)。

---

### 5.3 ROS 2 線上即時調參與緊急斷電操作指令

在飛行過程中，你可以隨時在另一個終端機進行**即時線上調參**或**緊急斷電測試**：

```bash
# 1. 即時監控 8-態 FSM 狀態與底層混控飽和/積分器遙測
ros2 topic echo /drone/flight_state
ros2 topic echo /ardupilot/saturation_flags

# 2. 線上動態調整 C++ 200Hz 內環滾轉 P 增益 (立即生效，免重啟節點)
ros2 param set /ardupilot_flight_controller ATC_RAT_RLL_P 0.52

# 3. 線上動態調整外環平方根控制器最大角加速度限制
ros2 param set /ardupilot_flight_controller ATC_ACCEL_R_MAX 20.0

# 4. 緊急上鎖斷電 (Disarm - 馬達立即輸出 0.0N)
ros2 topic pub --once /ardupilot/cmd_arm std_msgs/msg/Bool "{data: false}"

# 5. 重新安全解鎖 (Re-Arm)
ros2 topic pub --once /ardupilot/cmd_arm std_msgs/msg/Bool "{data: true}"
```

---

### 5.4 ArkLab HJ743 實體飛控板接線與實機連線操作流程

1. **寫入飛控板參數**：
   使用 USB Type-C 連接 **ArkLab HJ743** 至電腦，開啟 Mission Planner，載入專案內建之 [`src/ardupilot_drone_core/config/hj743_serial_params.param`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/hj743_serial_params.param) 並點擊「寫入參數 (Write Params)」。
2. **啟動實機專屬 Launch 檔（零 Gazebo 負載）**：
   ```bash
   # 桌面無槳通訊測試 (預設 auto_arm_and_takeoff:=false，安全不轉槳)
   ros2 launch drone_description hardware_hj743.launch.py port:=/dev/ttyACM0 baud:=921600

   # 外場實機自主任務導航啟動
   ros2 launch drone_description hardware_hj743.launch.py \
     port:=/dev/ttyACM0 baud:=921600 launch_mission:=true launch_teleop:=true
   ```
3. **實機雙軌切換與油門標定調整**：
   若實機電池為 3S（標稱 `12.0V`）或實測懸停油門比為 `0.42`，可動態指定參數：
   ```bash
   ros2 run ardupilot_drone_core ardupilot_mavlink_bridge.py --ros-args \
     -p port:=/dev/ttyACM0 -p hover_thrust_ratio:=0.42 -p nominal_voltage:=12.0
   ```

---

## 第六部分：教授與組員提問應對速查表 (Defense Q&A)

| 提問問題 | 專業工程回答要點 | 對應程式碼實證位置 |
| :--- | :--- | :--- |
| **Q1：你們的起飛邏輯為什麼不會像一般 PID 一樣剛離地就暴衝過衝？** | 我們在 `TAKEOFF` 狀態設計了平滑高度參考軌跡 $z_{\text{ref}}(t) = \min(z_{\text{target}}, z_{\text{ref}} + v_{\text{climb}}\Delta t)$，讓高度控制器跟隨連續斜坡而非 $2.0\text{m}$ 階躍，且在 $z < 0.15\text{m}$ 時強制鎖死 $\text{Roll}=\text{Pitch}=0^\circ$ 防止地面摩擦打滑翻車。 | [`mission_planner.py#L456-L507`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L456-L507) |
| **Q2：當操作員按鍵打舵或切換航點時，速度目標突然改變，為什麼不會產生微分衝擊 (Derivative Kick)？** | 無論是上層 50Hz 中環速度 PID 還是底層 200Hz 內環角速度 `AC_PID`，我們都採用工業級 **測量值微分 (Derivative on Measurement, D-on-M)** $-\frac{dx_{\text{meas}}}{dt}$ 搭配一階 **PT1 低通濾波器**，對目標階躍完全免疫，同時保有純阻尼效果。 | [`mission_planner.py#L601-L639`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L601-L639)<br>[`ac_attitude_control.hpp#L118-L139`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L118-L139) |
| **Q3：實機飛行時電池電壓一直掉，你們怎麼處理推力衰減？** | 我們在 MAVLink 橋接層實作了分段線性懸停油門標定（將 `6.86N` 錨定於 `hover_thrust_ratio=0.45`），並即時讀取 `SYS_STATUS` 的電池電壓 $V_{\text{bat}}$，乘上 $\kappa_V = \text{clamp}(V_{\text{nom}}/V_{\text{bat}}, 0.85, 1.25)$ 進行動態壓降補償；同時也支援直接發送 `/cmd_vel` 交由 ArkLab HJ743 內部 400Hz EKF3 閉環定高定速，並具備防止雙軌同發衝突的仲裁機制。 | [`ardupilot_mavlink_bridge.py#L338-L413`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L338-L413) |
| **Q4：如果飛到一半定位或里程計 (`/odom`) 斷線，無人機會怎樣？** | 我們在 `MissionPlanner` 內建了 `odom_timeout_sec = 1.0s` 的看門狗保護（Watchdog Failsafe）。一旦逾時，FSM 立即強制切入 `EMERGENCY` 狀態，將平滑姿態角與目標 Roll/Pitch/YawRate 歸零水平，以 90% 懸停推力垂直緩降，並在估算高度觸地或逾時後自動切斷馬達推力與發送上鎖 (`/ardupilot/cmd_arm = False`)；若訊號中途恢復則無縫重同步高度與航向。 | [`mission_planner.py#L418-L449`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L418-L449)<br>[`mission_planner.py#L362-L380`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L362-L380) |
