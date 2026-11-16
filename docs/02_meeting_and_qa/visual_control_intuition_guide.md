# 📊 UAV_ROS_NCU 飛控直角坐標圖解、變數數據流與感測器反應指南

> **寫給不想死背公式的你**：  
> 光看一行 $\tau = K_p e + K_i \int e dt + K_d \dot{e}$ 一定會忘，因為腦中沒有**「畫面」**與**「真實數字流動感」**。  
> 這份視覺化速查把整個 `D:\uav_ros_ncu`（翔大 `SDMODEL H7V1` 與 200Hz SITL）壓縮成四張直覺工具：**① 直角坐標曲線、② 一秒實機數字接力、③ 五大感測器腦中劇本、④ 不做數學題的視覺練功法**。

---

## 一、方程式怎麼把飛機「控制到理想狀態」？（直角坐標圖解）

四軸無人機靠 **外環位置/速度 (50Hz) → 中間傾角轉換 → 內環角速度 (200Hz~400Hz)** 逐層把誤差壓回 $0$。最關鍵的兩張直角坐標圖如下：

### 1.1 直角坐標圖 A：誤差 $\Delta\theta$（橫軸） vs 目標角速度 $\omega_{\text{target}}$（縱軸）

比較「傳統線性 P（虛線）」與專案使用的 [`sqrt_controller`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L17-L44)（實線）：
以 180mm 試驗機預設參數為例（[`arducopter_180_micro_params.yaml`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/arducopter_180_micro_params.yaml#L8-L13) 取 $p = 5.5$，假設保守角加速度上限 $\alpha_{\max} = 12.0\text{ rad/s}^2$ 舉例；實機預設 `ATC_ACCEL_R_MAX = 25.0`）：
- **轉折點**：$e_{\text{lin}} = \frac{\alpha_{\max}}{p^2} = \frac{12.0}{5.5^2} \approx 0.397\text{ rad} \approx 22.7^\circ$。
- **小於 $22.7^\circ$**：走直線 $\omega = p \cdot e$（像彈簧，細微修正反應快）。
- **大於 $22.7^\circ$**：轉入平方根曲線 $\omega = \sqrt{2 \alpha_{\max} (e - 0.5 e_{\text{lin}})}$（像汽車恆定減速度煞車，不讓角速度無限暴衝）。

```mermaid
xychart-beta
    title "誤差角度 vs 目標角速度 (Linear P vs sqrt_controller, p=5.5, a_max=12)"
    x-axis "角度誤差 Δθ (deg)" [0, 5, 10, 15, 20, 25, 30, 35, 40, 45]
    y-axis "目標角速度 ω_target (deg/s)" 0 --> 260
    line "線性 P (會暴衝飽和)" [0, 27.5, 55, 82.5, 110, 137.5, 165, 192.5, 220, 247.5]
    line "sqrt_controller (平方根煞車)" [0, 27.5, 55, 82.5, 110, 136, 156, 174, 190, 205]
```

> **圖內關係一句話看懂**：斜率就是「加速度有多急」。線性 P 一路直衝上去，角度大就叫馬達全力猛轉結果煞不住翻車；`sqrt_controller` 在超過轉折點後故意放緩斜率，剛好在 $\Delta\theta \to 0^\circ$ 時把轉速煞到 $0$。

---

### 1.2 直角坐標圖 B：時間 $t$（橫軸） vs 高度 / 位置響應（縱軸）—— P、I、D 各自在忙什麼？

想像飛機從 $0\text{ m}$ 起飛到理想高度 $2.0\text{ m}$，並且在 $t = 4.0\text{ s}$ 時突然被一陣持續下壓風力吹住：

```mermaid
xychart-beta
    title "時間響應對比：純 P 震盪 / PD 被風吹低 / PID+斜坡精準收斂 (目標 2.0 m)"
    x-axis "時間 t (s)" [0, 0.5, 1, 1.5, 2, 2.5, 3, 4, 4.5, 5, 6, 7, 8]
    y-axis "實際高度 z(t) (m)" 0 --> 2.6
    line "理想目標 (2.0m)" [2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0]
    line "只有 P (衝過頭來回震盪)" [0, 0.7, 1.8, 2.45, 2.35, 1.75, 1.65, 2.15, 1.70, 1.50, 1.85, 1.45, 1.75]
    line "PD (不震盪但 4s 風來後掉到1.65m)" [0, 0.6, 1.5, 1.92, 2.00, 2.00, 2.00, 2.00, 1.72, 1.65, 1.65, 1.65, 1.65]
    line "PID 完整版 (I項爬起來把風頂回 2.0m)" [0, 0.6, 1.55, 1.98, 2.02, 2.00, 2.00, 2.00, 1.82, 1.89, 1.96, 1.99, 2.00]
```

| 曲線成分 | 它看什麼資料？ | 物理性格（圖上特徵） | 專案對應程式碼 |
| :--- | :--- | :--- | :--- |
| **$P$（比例）** | 現在差目標多遠（$e$） | **彈簧**：離越遠拉越用力；太大會衝過頭上下晃 | [`mission_planner.py#L963`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L963)、[`ac_attitude_control.hpp#L113`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L113) |
| **$D$（微分）** | 現在移動/轉動有多快（$-\dot{y}$） | **避震器/煞車**：只踩「目前速度」的反方向，讓曲線平順貼近目標；經 **PT1 低通濾波**避免被震動雜訊騙 | [`mission_planner.py#L936-L947`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L936-L947)、[`ac_attitude_control.hpp#L135-L142`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L135-L142) |
| **$I$（積分）** | 誤差累積多久（$\int e\,dt$） | **記帳本**：風吹偏時 $P$ 頂到平衡就停住（留下穩態誤差），$I$ 每一拍慢慢存錢補油門，直到誤差真正歸零 | [`mission_planner.py#L958-L961`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L958-L961)、[`ac_attitude_control.hpp#L117-L123`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L117-L123) |

---

## 二、各代數代表什麼？要放什麼資料進去？（一秒全鏈路實機數字接力）

不要只看符號！下面這張圖直接用 **翔大 H7V1 180mm 試驗機**（全重 `0.22 kg`，懸停總推力 `2.16 N`，單顆最大 `3.0 N`，`4S 16.0V`）在 **「距離目標還有 $+1.00\text{ m}$、目前前進速度 $+0.20\text{ m/s}$」** 那一瞬間，把真實數字一路算到 **4 顆馬達的 PWM 與轉速**：

```mermaid
flowchart LR
    S0["EKF3 /odom<br/>x=0m, tgt=1.0m<br/>vx=+0.20 m/s"] -->|"① 位置 P (kp=1.0)"| S1["目標速度 v_des<br/>1.0 × 1.00 = 1.00 m/s"]
    S1 -->|"② 速度 PID (kp=1.4, I_wind=+0.15)"| S2["期望加速度 a_des<br/>1.4×(1.0-0.2)+0.15 = 1.27 m/s²"]
    S2 -->|"③ 牛頓傾角 atan2(a, 9.81)"| S3["目標俯仰角 θ_tgt<br/>atan2(1.27, 9.81) = 0.129 rad (7.4°)"]
    S3 -->|"④ sqrt_ctrl (p=5.5, αmax=25)"| S4["目標角速度 q_tgt<br/>5.5 × 0.129 = 0.71 rad/s (40.7°/s)"]
    S4 -->|"⑤ 內環 Rate P (kp=0.38, q=0)"| S5["俯仰力矩 τ_pitch<br/>0.38 × 0.71 = 0.270"]
    S5 -->|"⑥ Quad-X 混控 + 電壓補償"| S6["前左/前右 M0,M3: 0.27N (~1090 µs)<br/>後左/後右 M1,M2: 0.81N (~1270 µs)"]
```

### 2.1 全系統代數字典表（符號、程式變數名、要丟進去的資料與單位）

| 數學符號 | 程式碼變數名 | 物理意義（一句話） | 要放什麼實際資料進去（單位） | 常見正常範圍 |
| :--- | :--- | :--- | :--- | :--- |
| $\Delta x, \Delta y, \Delta z$ | `err_pos_x`, `err_z` | 離目標還差幾公尺 | `/odom` 座標與目標差（$\text{m}$） | $-5.0 \sim +5.0\text{ m}$ |
| $v_{\text{des}}, v$ | `vx_desired_world`, `current_vx` | 想飛多快 vs 現在飛多快 | 世界/機體線速度（$\text{m/s}$） | $-1.2 \sim +1.2\text{ m/s}$ |
| $a_{\text{des}}$ | `a_des_world_x`, `a_des_body_x` | 要不要猛衝/煞車的加減速度 | 速度 PID 算出的加速度（$\text{m/s}^2$） | $-2.0 \sim +2.0\text{ m/s}^2$ |
| $\phi, \theta, \psi$ | `target_roll_`, `current_pitch_` | 飛機左右歪 (Roll)、前後點頭 (Pitch)、機頭朝向 (Yaw) | 四元數轉尤拉角（$\text{rad}$，1 rad $\approx 57.3^\circ$） | Roll/Pitch $\pm 12^\circ$（$\pm 0.209\text{ rad}$） |
| $p, q, r$ / $\omega$ | `target_roll_rate`, `current_pitch_rate_` | 機身正在翻滾旋轉有多快 | `BMI270` 陀螺儀角速度（$\text{rad/s}$） | $-4.0 \sim +4.0\text{ rad/s}$ |
| $\tau_\phi, \tau_\theta, \tau_\psi$ | `tau_roll`, `tau_pitch`, `tau_yaw` | 要分配給左右/前後/對角馬達的差動力矩 | 內環 `AC_PID` 輸出（歸一力矩量綱） | Roll/Pitch $\pm 1.5$、Yaw $\pm 0.8$ |
| $T_{\text{tot}}, T_i$ | `target_thrust_`, `out.thrust_newtons[i]` | 總升力與單顆馬達升力 | 垂直 PID + 傾角除 $\cos\theta\cos\phi$（$\text{N}$） | 180mm 總重 $2.16\text{ N}$；單顆 $0.04 \sim 3.0\text{ N}$ |
| `u_norm` | `thrust_norm` | 換算電調與電池電壓後的百分比油門 | `compute_normalized_thrust()` 輸出（無因次） | $0.0 \sim 1.0$（懸停約 $0.45$） |
| **PWM / RPM** | `motor_pwms`, `esc_rpms` | 實際送進馬達電調的脈衝寬度與旋翼轉速 | `SERVO_OUTPUT_RAW` / `ESC_TELEMETRY`（$\mu\text{s}$ / RPM） | PWM `1000` (停) $\sim$ `2000 µs` (全速)；RPM 與 $\sqrt{T}$ 成正比 |

> **關鍵觀念：速度 $\to$ 加速度 $\to$ 角度 $\to$ 角速度 $\to$ 力矩 $\to$ 推力/PWM/RPM 的物理接力**
> - **位置/速度**是「想去哪裡」，但四軸螺旋槳只會往機背方向噴氣，所以必須先把**水平加速度**用 $\theta = \text{atan2}(a_x, g)$ 變成**機身歪幾度**；
> - **角度誤差**不能直接硬給馬達，要先過 `sqrt_controller` 決定**要多快歪過去（角速度）**；
> - **角速度誤差**交給高頻陀螺儀 `AC_PID` 算出**前後/左右力矩差 $\tau$**，最後由 `AP_MotorsMatrix` 加到基礎懸停油門上，變成 4 顆馬達不同的 **PWM 與轉速**（例如前推時後馬達 `M1, M2` 轉快、前馬達 `M0, M3` 轉慢）。

---

## 三、五大情境「腦中模擬劇本」（感測器怎麼跳 $\to$ 哪條公式出手 $\to$ 哪行程式動）

當你在腦中想「如果飛機突然遇到某種狀況會怎樣？」，直接套用這 5 套因果鏈：

| 真實情境 | ① 先跳動的感測器 | ② 腦中畫面（發生什麼事） | ③ 立刻出手的公式與效果 | ④ 專案對應程式位置 |
| :--- | :--- | :--- | :--- | :--- |
| **1. 突發右側強風吹偏** | `BMI270` 陀螺儀先測到側傾角速度 $p$；接著 `EKF3` `/odom` 顯示 $v_x$ 飄走 | 飛機先被吹歪並往側邊漂移 | 內環 `AC_PID` $P+D$ 在 5ms 內頂住歪斜；外環速度 $P$ 拉回目標，接著積分項 $I_{vx}$ 慢慢墊高傾角「頂風停住」（換航點還保留 **85%** 積分防瞬間掉高漂移） | [`ac_attitude_control.hpp#L94-L148`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L94-L148)<br/>[`mission_planner.py#L860-L861`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L860-L861) |
| **2. 起飛脫離地面效應掉高** | `BMP280` 氣壓計 + `BMI270` 垂直加速顯示 $z > 0.40\text{ m}$ 後微幅掉高 | 離開地面氣墊後同樣油門不夠撐起機身 | 規定 $z > 0.40\text{ m}$ 且準穩態才開啟 `HoverThrustLearner` 一階濾波學習真實 $F_{\text{hover}}$；垂直 PID $k_{p,z} e_z - k_{d,z} v_z$ 補回油門 | [`ac_attitude_control.hpp#L325-L341`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L325-L341)<br/>[`mission_planner.py#L1015-L1027`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L1015-L1027) |
| **3. 目標瞬間跳遠 (Step)** | 感測器還沒動（$v=0, q=0$），只有目標位置突然跳大 | 若照課本寫 $\frac{d(r-y)}{dt}$，微分會瞬間爆表像鐵鎚砸馬達 | ① 起飛軌跡切斜坡 $z_{\text{ref}} \mathrel{+}= 1.2 \Delta t$<br/>② **D-on-M** 只對實測速度/角速度取負微分，階躍當下 $D=0$ 零抽搐<br/>③ 姿態變化斜坡每步最多 $0.8^\circ$ | [`mission_planner.py#L752`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L752), [`#L936-L937`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L936-L937), [`#L986`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L986) |
| **4. 螺旋槳 150Hz 高頻震動** | `BMI270` 原始角速度上下劇烈鋸齒震盪 | 未濾波的微分會放大高頻噪聲讓電調發燙尖叫 | **PT1 一階低通濾波**（速度環 `10 Hz`、角速度 D 項 `20~25 Hz`）像海綿吃掉高頻鋸齒，只放過真實機身運動 | [`ac_attitude_control.hpp#L138-L142`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L138-L142)<br/>[`mission_planner.py#L944-L947`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L944-L947) |
| **5. 電池掉壓 / 里程計斷線** | 板載分壓 ADC (`SYS_STATUS`) 電壓掉至 $<13.6\text{ V}$；或 `/odom` 超時 $>1.0\text{ s}$ | 電壓變低同 PWM 升力掉；或上位機失明 | ① 電壓補償 $u_{\text{norm}} \times \text{clamp}(V_{\text{nom}}/V_{\text{bat}}, 0.85, 1.25)$ 自動補油門，低於 `3.40V/cell` 強制 `RTL`<br/>② `/odom` 超時切入 `EMERGENCY`（$0.9 \times F_{\text{hover}}$ 水平緩降後上鎖） | [`ardupilot_mavlink_bridge.py#L664-L666`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L664-L666), [`#L1025-L1046`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L1025-L1046)<br/>[`mission_planner.py#L712-L741`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L712-L741) |

---

## 四、不需要死算數學題！改用這 3 步視覺化練習

算手寫微分方程很難建立飛控直覺；請改成 **「調滑桿 $\to$ 預測曲線 $\to$ 對照程式」**：

1. **15 分鐘建立 P / I / D 肌肉記憶**：打開線上 2D 風擾無人機模擬器 [`PID Drone Control Simulator`](https://pid-drone-control.vercel.app/)，依序點 `No Control → P-Only → PD → PID Tuned`，親眼看 **「D 怎麼消震盪、I 怎麼在風裡慢慢頂回零誤差」**。
2. **10 分鐘看懂階躍與方波反應**：打開 [`CompuTools PID Step-Response`](https://www.compu-tools.com/pid/)，拖動 $K_p, K_i, K_d$ 觀察上升時間與超調（Overshoot）怎麼在直角坐標上此消彼長。
3. **15 分鐘對照真實開源飛控架構**：
   - [`PX4 Cascaded Controller Diagrams`](https://docs.px4.io/main/en/flight_stack/controller_diagrams.html)：用一張方塊圖看清外環 50Hz 到內環 1kHz 怎麼接棒。
   - [`ArduPilot Copter Attitude Control`](https://ardupilot.org/dev/docs/apmcopter-programming-attitude-control-2.html)：對照官方的 `sqrt_controller` 曲線圖。
   - [`ArduPilot EKF2/EKF3 Sensor Fusion`](https://ardupilot.org/dev/docs/ekf2-estimation-system.html)：看 Innovation 曲線理解「陀螺儀快但會飄、氣壓計/GPS 慢但能抓回準心」。
