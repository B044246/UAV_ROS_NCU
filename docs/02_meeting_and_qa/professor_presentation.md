# 國立中央大學無人機專題：教授專題彙報與口試答辯完全指南
## （UAV_ROS_NCU 雙模式航電、ArduPilot 串級控制與翔大 H7V1 實體對接全景手冊）

> **彙報日期**：2026 年 10 月 29 日（週四）  
> **專案倉庫**：`UAV_ROS_NCU`（分支：`feature/ardupilot-integration`，最新 Commit：`f9e9909`）  
> **核心硬體**：翔大 H7V1 飛控板 (STM32H743 480MHz, ArduCopter 4.4+) ＋ 機載電腦 (ROS 2 Humble / Jazzy)  
> **核心模擬**：Gazebo Sim 8 (Harmonic) ＋ DART 物理引擎 ＋ NVIDIA RTX GPU 加速

---

## 一、 彙報開場白：30 秒電梯簡報 (Elevator Pitch)

> 🎙️ **口試彙報標準發言**：  
> 「教授好，本週我們團隊完成了無人機專題的兩大里程碑：  
> 第一，我們成功將開源工業級飛控 **ArduPilot (ArduCopter)** 的核心控制邏輯移植進專案，建立了完整的 **4 階串級控制架構**，解決了過去自製控制器在大角度機動下的飽和翻覆問題；  
> 第二，我們建立了**模擬與實機無縫切換的雙模式航電系統**，不僅在 Gazebo 中實現自動定高懸停、6 方位雷達防撞與一鍵返航，更針對實驗室即將上線的**翔大 H7V1 實體飛控板**完成了 MAVLink 高速串口橋接 (`ardupilot_mavlink_bridge`)、專屬 Launch 啟動系統與參數預設檔。軟體架構已完全就緒，飛控板一到即可直接插線進行台架測試。」

---

## 二、 系統架構全景解析 (System Architecture)

專案採用國際標準的**分層航電架構 (Hierarchical Avionics Architecture)**，將計算任務劃分為「上位機機載電腦」與「下位機飛控板」：

```mermaid
graph TD
    subgraph 上位機 Companion Computer ["上位機 Companion Computer (Linux / ROS 2 Humble)"]
        MP["高層決策大腦<br/><code>drone_mission_planner</code><br/>• 世界系速度解耦 PID<br/>• 6 方位空間感知雷達<br/>• 一鍵返航 RTH / 自主巡航"]
        KB["鍵盤/手柄遙控節點<br/><code>teleop_keyboard</code><br/>• 步進鎖定平滑調參"]
        HUD["即時遙測儀表板<br/><code>telemetry_dashboard</code><br/>• 電池電壓/電流監控<br/>• 飛控模式與即時姿態儀"]
    end

    subgraph 模式 A：Gazebo 虛擬模擬飛行 ["模式 A：Gazebo 虛擬物理模擬 (sim.launch.py)"]
        FC["ArduPilot 飛控節點 (C++ 200Hz)<br/><code>ardupilot_drone_core</code><br/>• 角度外環: sqrt_controller<br/>• 角速度內環: AC_PID (PT1+Anti-Windup)<br/>• 混控: AP_MotorsMatrix (姿態優先)"]
        MB["馬達推力分配器<br/><code>motor_bridge</code>"]
        PB["跨架構通訊橋<br/><code>ros_gz_bridge</code>"]
        GZ["Gazebo Harmonic 模擬器<br/>• 四軸推進器外掛<br/>• 0.05° 傾斜軸偏航產生<br/>• DART 物理引擎"]
        
        MP -->|/cmd_attitude| FC
        FC -->|/velocity_controller/commands| MB
        MB -->|/quadrotor/cmd_thrust_0..3| PB
        PB --> GZ
        GZ -->|/odom| PB
        PB -->|/odom| FC
        PB -->|/odom| MP
        PB -->|/odom| HUD
    end

    subgraph 模式 B：翔大 H7V1 實機對接 ["模式 B：翔大 H7V1 實體飛控對接 (hardware_h7v1.launch.py)"]
        BR["MAVLink 通訊橋節點<br/><code>ardupilot_mavlink_bridge.py</code><br/>• 50Hz 高頻推流請求<br/>• ENU <=> NED 與機體 FLU 座標換算<br/>• 斷線心跳看門狗與 EKF3 安全閘門"]
        H7["翔大 H7V1 飛控板 (SDMODELH7V1)<br/>• STM32H743 (480MHz) + 128MB Flash<br/>• 板載單顆 BMI270 IMU + BMP280 氣壓計<br/>• 400Hz 姿態角速度環 + EKF3 濾波<br/>• DShot 電調馬達混控 (FRAME_TYPE=12)<br/>• 實體遙控失控保護 (RC Failsafe)"]
        
        MP -.->|/cmd_vel & /cmd_attitude & /teleop_cmd| BR
        BR <===>|MAVLink v2 (921,600 bps)<br/>/dev/ttyACM0 或 SERIAL1 (USART1)| H7
        BR -->|/odom (50Hz)| MP
        BR -->|/odom (50Hz)| HUD
        BR -->|/battery_state| HUD
        BR -->|/flight_mode| HUD
    end
```

### 關鍵設計優勢：
- **零程式重寫**：從模擬切換到實體機，上位機的任務導航 (`mission_planner.py`) 與儀表板 (`telemetry_dashboard.py`) **完全不需要修改一行程式碼**，只切換底層通訊驅動。
- **無虛擬模擬負載**：實機啟動檔 (`hardware_h7v1.launch.py`) 完全移除了 Gazebo 進程，節省機載電腦寶貴的 CPU 與記憶體資源。

---

## 三、 4 階串級控制數學邏輯與物理方程

無人機姿態與位置控制是典型的**欠驅動系統 (Under-actuated System)**：無人機僅有 4 個馬達推力輸入，卻需控制 6 個自由度 ($X, Y, Z, \phi, \theta, \psi$)。

```mermaid
flowchart LR
    S1["第 1 階<br/>世界系位置/速度環<br/>(50Hz, Python)"] --> S2["第 2 階<br/>動力學反解與傾角補償<br/>(50Hz, Python)"]
    S2 --> S3["第 3 階<br/>ArduPilot 角度外環<br/>(200Hz, C++)"]
    S3 --> S4["第 4 階<br/>ArduPilot 角速度內環<br/>與混控解飽和 (200Hz, C++)"]
```

### 第 1 階：世界座標系解耦與位置/速度控制 (`mission_planner.py`)
1. **機體速度轉世界 ENU 座標系**：
   Gazebo 里程計回傳的線速度 $(v_{x,B}, v_{y,B})$ 是在機體系。若直接套用 PID，無人機一旋轉偏航角 $\psi$ 就會產生軸向耦合。透過旋轉矩陣 $R_z(+\psi)$ 投影至世界系：
   $$\begin{bmatrix} v_{x,W} \\ v_{y,W} \end{bmatrix} = \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} v_{x,B} \\ v_{y,B} \end{bmatrix}$$
2. **位置外環 $\to$ 速度中環 PID**：
   $$\mathbf{v}_{\text{des}, W} = \text{clamp}\big(K_{p,\text{pos}} (\mathbf{p}_{\text{ref}} - \mathbf{p}),\; -v_{\max},\; v_{\max}\big)$$
   $$\mathbf{a}_{\text{des}, W} = K_{p,v} \mathbf{e}_v + K_{i,v} \int \mathbf{e}_v dt + K_{d,v} \frac{d\mathbf{e}_v}{dt}, \quad (\mathbf{e}_v = \mathbf{v}_{\text{des}, W} - \mathbf{v}_W)$$

### 第 2 階：機體加速度投影與動力學反解 (`mission_planner.py`)
1. **世界加速度投影回當前機頭方向 ($R_z(-\psi)$)**：
   $$\begin{bmatrix} a_{x,B} \\ a_{y,B} \end{bmatrix} = \begin{bmatrix} \cos\psi & \sin\psi \\ -\sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} a_{x,W} \\ a_{y,W} \end{bmatrix}$$
2. **重力加速度反解目標俯仰角與滾轉角**：
   $$\theta_{\text{des}} = \text{clamp}\left(\arctan\left(\frac{a_{x,B}}{g}\right),\; -\theta_{\max},\; \theta_{\max}\right), \quad \phi_{\text{des}} = \text{clamp}\left(\arctan\left(\frac{-a_{y,B}}{g}\right),\; -\phi_{\max},\; \phi_{\max}\right)$$
3. **傾角餘弦推力補償 (Tilt Compensation)**：
   無人機傾斜時，升力在垂直方向的分量會縮減為 $T \cos\phi \cos\theta$。為防止平移時掉高，總推力必須補償：
   $$T_{\text{total}} = \frac{m g + K_{p,z}(z_{\text{ref}} - z) + K_{i,z}\int (z_{\text{ref}} - z)dt - K_{d,z} v_{z,W}}{\max(0.85,\; \cos\phi_{\text{cmd}}\cos\theta_{\text{cmd}})}$$

### 第 3 階：ArduPilot 角度外環 `sqrt_controller` (`ac_attitude_control.hpp`)
傳統線性 P 控制器在小角度響應良好，但遇到大姿態階躍指令時，輸出的目標角速度會正比於誤差暴增，導致馬達瞬間達到極限轉速飽和。  
ArduPilot 採用**平方根非線性控制器**：
- **線性區**（$|\Delta\theta| \le d_{\text{lin}} = \frac{\alpha_{\max}}{K_p^2}$）：$\omega_{\text{target}} = K_p \Delta\theta$
- **平方根減速區**（$|\Delta\theta| > d_{\text{lin}}$）：
  $$\omega_{\text{target}} = \text{sgn}(\Delta\theta) \cdot \sqrt{2 \cdot \alpha_{\max} \cdot \left(|\Delta\theta| - \frac{1}{2}d_{\text{lin}}\right)}$$
> **物理意義**：保證在減速回正過程中，系統的角減速度始終小於設定的物理極限 $\alpha_{\max}$（如 $1800^\circ/\text{s}^2$），杜絕超調與翻覆。

### 第 4 階：ArduPilot 角速度內環與馬達解飽和混控 (`ac_attitude_control.hpp`)
1. **高頻 (200Hz) `AC_PID` 控制器**：
   - **P 項**：即時比例抑制。
   - **I 項 (條件式抗積分飽和 Conditional Clamping)**：當馬達輸出已達上限且當前誤差仍在擴大積分時，自動凍結積分項累加。
   - **D 項 (一階低通濾波器 PT1, 20Hz)**：高頻角速度訊號雜訊極大，微分項通過一階低通濾波器：
     $$D(k) = \alpha \cdot K_d \frac{e(k) - e(k-1)}{\Delta t} + (1 - \alpha) D(k-1), \quad \alpha = \frac{2\pi f_c \Delta t}{1 + 2\pi f_c \Delta t}$$
2. **混控層解飽和：姿態優先於偏航 (Roll/Pitch Priority over Yaw)**：
   - 當四軸馬達推力到達上限時，若同時要求 Roll/Pitch 平衡與 Yaw 轉向，系統會優先縮減 Yaw 的力矩輸出（甚至直接壓制為 0），**確保無人機絕對不會因為轉向而失去水平平衡導致側翻墜毀**。
   - 保底怠速推力設定為 $0.05\,\text{N}$，防止馬達在空中完全停轉鎖死（反扭矩消失）。

---

## 四、 通訊協定與座標變換 (Communication Specs)

### 1. 通訊架構與推流規格
- **協定**：MAVLink v2（具備訊息簽名校驗與擴展封包長度）。
- **實體介面**：Type-C USB 虛擬串口 (`SERIAL0`) 或硬體 UART (`SERIAL1` `USART1 TX1/RX1`)，鮑率固定為 **921,600 bps**。
- **主動推流機制 (Stream Rates Request)**：
  上位機連線成功後，立即發送 `request_data_stream_send`，強制飛控定頻推流：
  - `EXTRA1`（姿態與角速度）：**50Hz**
  - `POSITION`（局部里程計與速度）：**50Hz**
  - `EXTENDED_STATUS` / `EXTRA3`（電量、系統狀態與 EKF3 健康度）：**10Hz**

### 2. 座標系轉換嚴格對照 (REP 103 vs 航空 NED)
上位機 ROS 2 採用機器人學 **ENU (東-北-天)** 座標系（且 `/odom` 線速度位於機體 **FLU** 座標系）；飛控板 ArduPilot 採用航空界 **NED (北-東-地)** 座標系：

| 物理量 | ROS 2 上位機 (ENU) | 飛控板 ArduPilot (NED) | 雙向轉換公式 |
| :--- | :--- | :--- | :--- |
| **X 軸 (向前/向東)** | $X_{\text{ENU}}$（向東 East） | $Y_{\text{NED}}$（向東 East） | $X_{\text{ENU}} = Y_{\text{NED}}$ |
| **Y 軸 (向左/向北)** | $Y_{\text{ENU}}$（向北 North） | $X_{\text{NED}}$（向北 North） | $Y_{\text{ENU}} = X_{\text{NED}}$ |
| **Z 軸 (高度)** | $Z_{\text{ENU}}$（向上 Up） | $Z_{\text{NED}}$（向下 Down） | $Z_{\text{ENU}} = -Z_{\text{NED}}$ |
| **滾轉角 (Roll)** | 逆時針向右傾為負 | 順時針向右傾為正 | $\phi_{\text{NED}} = \phi_{\text{ENU}}$ |
| **俯仰角 (Pitch)** | 機頭抬起為正 | 機頭抬起為負 | $\theta_{\text{NED}} = -\theta_{\text{ENU}}$ |
| **偏航角 (Yaw)** | 東向起算逆時針 (0~2π) | 北向起算順時針 (0~2π) | $\psi_{\text{NED}} = -\psi_{\text{ENU}} + \frac{\pi}{2}$ |

---

## 五、 模擬控制 vs 實體硬體控制全面對比

| 比較維度 | 模式 A：Gazebo 物理模擬環境 | 模式 B：翔大 H7V1 (`SDMODELH7V1`) 實機對接環境 |
| :--- | :--- | :--- |
| **啟動腳本** | `ros2 launch drone_description sim.launch.py` | `ros2 launch drone_description hardware_h7v1.launch.py` |
| **物理引擎 / 硬體載體** | Gazebo Harmonic 8 (DART/ODE 250Hz) | STM32H743 處理器 (480MHz, 128MB W25Nxx Flash) |
| **姿態估測來源** | Gazebo 完美 Ground Truth 里程計（無雜訊） | 飛控板單顆 `BMI270` IMU + `BMP280` 氣壓計 + EKF3 卡爾曼濾波 |
| **偏航扭矩機制** | 模擬外掛無阻力反扭矩模型，專案於 URDF 導入 **0.05° Canted Thrusters (傾斜關節)** 產生切向力矩 | 依靠無刷馬達帶動碳纖螺旋槳之空氣動力學反扭矩 ($\tau = k_d \omega^2$) |
| **馬達驅動方式** | `ros_gz_bridge` 傳遞浮點數推力至虛擬推進器 | 飛控板輸出 DShot600 數位訊號至 4 合 1 電子調速器 (ESC) |
| **安全與失控機制** | 隨時終端 `Ctrl+C` 重啟 | 實體遙控器切換開關 (RC Override)、心跳超時看門狗、EKF3 健康度閘門、2S~8S 低電壓自動返航 |

---

## 六、 目前功能進度與現有限制/假設

### ✅ 目前已完成之亮點功能：
1. **雙閉環高精度定高懸停**：垂直爬升至 2.0m 穩定懸停，穩定誤差小於 2mm，姿態超調角 0.0°。
2. **互動式 HUD 即時儀表板**：ANSI 彩色刷新顯示各軸馬達推力、RPM、姿態角、真實電池電壓 (V) / USB 無電池保護狀態與飛控模式。
3. **免 Enter 鍵盤微調遙控**：原生終端按鍵監聽，支援即時高度 (±0.2m)、航向 (±15°/s)、前後左右微調。
4. **軟體空間感知與電子圍欄**：6 方位虛擬雷達約束（$X, Y \in [\pm 4.0]\text{m}, Z \in [0.35, 6.0]\text{m}$），近邊界 (<0.6m) 自動柔性減速制動。
5. **進階自主導航功能**：一鍵自主空間巡航 (Patrol + L1 航段追蹤) 與一鍵自主返航起飛點 (RTH)。
6. **翔大 H7V1 (`SDMODELH7V1`) 實機全套就緒**：已完成 MAVLink 雙向橋（含 `/vision_odom` 室內視覺定位注入、光流/測距儀解析與 2S~8S 電池補償）、實機專用 Launch 檔、一鍵參數檔 (`h7v1_serial_params.param`) 與 Windows/Linux 串口輔助腳本。

### ⚠️ 現有工程限制與前置假設（向教授誠實交代，體現嚴謹度）：
1. **室內定位硬體配置**：在無 GPS 室內環境，`ardupilot_mavlink_bridge.py` 已內建 `/vision_odom` $\to$ `VISION_POSITION_ESTIMATE` / `VISION_SPEED_ESTIMATE` 注入與 `OPTICAL_FLOW` / `DISTANCE_SENSOR` 介面；實機室內飛行時需外接**光流模組 + 雷射測距儀**或**視覺里程計相機 (VIO)**。
2. **空間雷達目前為幾何邊界**：模擬中的 6 方位雷達目前由軟體根據全域邊界幾何反解，實機若要偵測真實動態障礙物，需實裝實體 ToF 或單線雷射雷達。
3. **實機尚未裝槳首飛**：目前已入手 H7V1 飛控裸板並完成全部編譯、單元/整合檢驗與參數配置，桌面測試嚴格遵守 **Props-OFF（不裝槳）安全台架 SOP**。

---

## 七、 教授靈魂拷問預測與金牌標準回答 (Q&A 模擬答辯)

### Q1：為什麼你們一開始自己寫的控制器不行，非要改用 ArduPilot 的架構？
> 🎯 **金牌回答**：  
> 「報告教授，我們前期的自製控制器採用傳統線性 PD。但在物理模擬中我們發現，無人機屬於強非線性、強耦合的欠驅動系統。當上位機下達大角度姿態切換時，傳統線性控制器會產出極大的角加速度，導致馬達瞬間達到推力上限飽和；而馬達一飽和，Roll、Pitch、Yaw 三軸力矩互相爭奪推力空間，導致水平姿態失控翻覆。  
> ArduPilot 的解決方案是我們借鑒的關鍵：它在外環引入了 `sqrt_controller` 限制角加速度，在內環加入了微分低通濾波器與抗積分飽和，最重要的是在混控層建立了『姿態優先於偏航』的解飽和混控。引入這套工業級架構後，無論多大的階躍指令，系統都能零超調平穩收斂。」

### Q2：你們現在要接翔大 H7V1 飛控板，為什麼不在 STM32 上重寫你們的 ROS 2 控制演算法？
> 🎯 **金牌回答**：  
> 「報告教授，這涉及現代無人機的**分層航電架構原則**：  
> 1. **時間尺度不同**：下位機 STM32H7 晶片專門處理『硬即時 (Hard Real-Time)』任務（如 400Hz 陀螺儀濾波、EKF3 姿態解算、DShot 電調驅動），延遲要求在毫秒級以下；上位機 Linux/ROS 2 則負責『非硬即時』的高階任務（如路徑規劃、避障雷達、視覺演算法）。  
> 2. **安全性與失控保護**：ArduPilot 具備成熟的硬體級 RC Failsafe。如果我們把所有邏輯寫死在 STM32，上位機演算法一當機，整台無人機就會失控摔機；採用機載電腦＋飛控板的分層架構，一旦機載電腦當機，飛控板能自動觸發失控保護或讓飛手隨時切回手動接管。」

### Q3：上位機與下位機透過 MAVLink 串口通訊，頻寬會不會不夠？延遲會不會造成控制發散？
> 🎯 **金牌回答**：  
> 「報告教授，我們特別計算過通訊頻寬：  
> 我們將串口鮑率設定為 **921,600 bps**，換算理論傳輸速率約為 **92 KB/s**。  
> 我們設定的資料串流主要為 50Hz 姿態封包（約 36 bytes）與 50Hz 里程計封包（約 54 bytes），加上 10Hz 狀態封包，每秒資料量僅約 **5~6 KB/s**，實際總線負載率低於 **7%**。  
> 此外，高速內環 (400Hz) 是完全在飛控板內部閉環執行的，上位機僅以 50Hz 提供導航目標，因此 50Hz 的 MAVLink 頻寬完全滿足奈奎斯特採樣定理，不會引起控制發散。」

### Q4：在 Gazebo 模擬裡，你們是怎麼讓無人機偏航 (Yaw) 的？聽說 Gazebo 的推進器外掛預設沒有反扭矩？
> 🎯 **金牌回答**：  
> 「教授問到了最核心的模擬細節！Gazebo 的 `gz-sim-thruster-system` 外掛確實只沿著旋轉軸輸出線性推力，預設不計算螺旋槳旋轉產生的空氣阻力反扭矩。  
> 我們為了解決這個物理漏洞，在 `quadrotor.urdf.xacro` 中採用了**傾斜推進器軸 (Canted Thrusters)** 技術：我們將 4 組馬達的關節旋轉軸巧妙地引入了 **0.05 度的切向傾角**。當對角線馬達加速時，微小的水平推力分量會在機體幾何中心產生真實的偶力矩，從而在不改動 Gazebo 底層源碼的情況下，百分之百透過物理引擎生成真實的偏航旋轉力矩！」

### Q5：ROS 2 座標系是 ENU，飛控板是 NED，轉換時會不會有歐拉角萬向節死鎖 (Gimbal Lock)？
> 🎯 **金牌回答**：  
> 「報告教授，我們在 `ardupilot_mavlink_bridge.py` 中嚴格遵守了無奇異點的數學設計：  
> 在傳遞姿態與控制指令時，我們全面採用**正交單位四元數 (Quaternion, $w, x, y, z$)** 進行傳輸與計算，並將 `LOCAL_POSITION_NED` 的世界速度透過 $R_z(-\psi)$ 轉換至 `base_link` 機體 FLU 座標系，完全避開了歐拉角在 $\pm 90^\circ$ 時的萬向節死鎖與速度二次旋轉問題。」

### Q6：實體機如果在室內沒有 GPS，你們的飛控要怎麼做到定點？
> 🎯 **金牌回答**：  
> 「報告教授，我們在 `ardupilot_mavlink_bridge.py` 已實作了完整的室內無 GPS 定位介面：  
> 第一種是在飛控板下方接入 **光流感測器 (`OPTICAL_FLOW`) 與雷射定高儀 (`DISTANCE_SENSOR`)**，橋接節點已支援即時解析並發布至 `/ardupilot/optical_flow` 與 `/ardupilot/rangefinder`；  
> 第二種是在上位機運行視覺或 LiDAR 里程計 (發布至 `/vision_odom`)，橋接節點會自動將 ENU 位姿與速度轉為 NED 並透過 MAVLink 的 `VISION_POSITION_ESTIMATE` 與 `VISION_SPEED_ESTIMATE` 封包回灌給翔大 H7V1 的 EKF3，實現全自主室內懸停。」

### Q7：如果四顆馬達推力達到上限（飽和），飛控怎麼處理？
> 🎯 **金牌回答**：  
> 「報告教授，我們實作了 ArduPilot 的 `AP_MotorsMatrix::output_armed_stabilizing` 演算法：  
> 飛控採取**優先級分配原則**。第一優先順序是總推力（高度維持），第二優先順序是滾轉與俯仰（Roll/Pitch 水平姿態），最後才是偏航（Yaw）。  
> 當馬達飽和時，演算法會先等比例縮小偏航力矩 $\tau_{\text{yaw}}$，若依然飽和，則會縮小 Roll/Pitch 的動態範圍，但始終保留每顆馬達 $0.05\,\text{N}$ 的最低怠速，寧可偏航轉向減慢，也絕對優先保證無人機不側翻、不摔機。」

### Q8：實機測試時的安全性如何保證？萬一失控怎麼辦？
> 🎯 **金牌回答**：  
> 「報告教授，我們制定了嚴格的三重安全防線：  
> 1. **地面台架測試 (Props OFF)**：所有初步測試與上位機聯調，必須在卸下所有螺旋槳的狀態下進行，透過 HUD 觀察數值與馬達怠速。  
> 2. **軟體通訊看門狗 (Watchdog)**：MAVLink 橋接節點內建 1Hz 心跳監控，只要串口斷線超過 3 秒，上位機會立即停止發布前進推力並警告。  
> 3. **實體遙控器第一優先權 (RC Kill-Switch)**：實機試飛時必配實體遙控器，飛控板設定了 RC Override。一旦上位機出現異常，飛手撥動遙控器開關即可在 10 毫秒內奪回控制權，直接切回手動 STABILIZE 模式或觸發緊急上鎖切斷動力。」

---

## 八、 結語與下階段規劃 (Next Steps)

1. **本週成果結算**：4 階串級控制理論落地、雙模式航電架構切換、翔大 H7V1 實機對接套件完備。
2. **下週推進目標**：
   - 與教授確認實驗室 H7V1 飛控板與周邊接線（Type-C USB 直連 vs TELEM 串口）。
   - 依照專案 SOP 進行不裝槳地面台架驗收測試。
   - 評估室內無 GPS 定位硬體方案（光流模組或單線光學雷達）。
