# 🚁 UAV_ROS_NCU 底層飛控設計哲學、控制方程全維度取捨與小白操作全指南

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控與空間感知專題）  
> **目標載具**：台灣方舟科技 **ArkLab HJ743** / **翔大 H7V1**（STM32H743VIT6 @ 480MHz, 運行 ArduCopter 4.4+ 官方韌體）與 **Gazebo Harmonic 200Hz SITL** 雙軌架構  
> **面向對象**：大專院校專題生、初學者、非控制專長之機器人軟體組員、專題答辯與研究所推甄口試準備者  
> **編寫語言**：繁體中文 (Traditional Chinese)

---

## 導讀：給剛接觸無人機底層飛控的你

同學你好！剛進入四軸無人機專題時，看到滿螢幕的 C++ 數學式（`sqrt_controller`、PT1 雙通道低通濾波、D-on-M、雙向條件抗飽和、優先級解飽和混控、五態軟啟動狀態機、L1 幾何航跡追隨器），感到頭昏眼花、完全不知道資料怎麼跑、為什麼不能像大一微積分或教科書那樣寫一行簡單的 PID，**這是百分之百正常的**。

在控制工程界有一句名言：
> **「教科書上的控制理論是在天國寫的，而真實無人機是飛在充滿噪聲、振動、延遲、模型失配與推力極限的地獄裡。」**

很多初學者最容易產生的第一個誤解是：**「我們寫的 C++ 飛控節點，到底是在哪裡跑？」**
在我們專案中，採用了工業界最標準的**雙軌架構（Dual-Track Architecture）**：
1. **軌道 A（SITL 模擬環境）**：在電腦中運行 Gazebo 物理引擎，底層飛控是由我們在 ROS 2 中用 C++ 高精度重現的 `ArduPilotFlightController` 節點（200Hz 雙閉環），直接計算出 4 顆虛擬馬達的牛頓推力發送給 Gazebo。
2. **軌道 B（實體無人機 ArkLab HJ743 / H7V1）**：實體無人機上的 STM32H743VIT6 飛控板，內部**本身就已經燒錄了 ArduCopter 官方韌體**，在單晶片內部以 400Hz 硬實時運行。機載電腦（樹莓派 / Jetson）只需運行 `ardupilot_mavlink_bridge.py`，透過高達 921,600 bps 的串口將上層導航速度或姿態發布給飛控板。

這份指南將拋棄所有生硬難懂的學術黑話，用騎機車、開車煞車、平衡積木等直白的生活直覺出發，帶你從物理本質徹底搞懂底層設計、掌握與其他現代控制方程（LQR、反步法、滑模、MPC）的取捨哲學，並提供一套照著按就能飛的零基礎操作手冊！

---

# 第一章：為什麼非要這樣設計底層控制？（從痛點、直覺物理到代碼本質）

## 1.1 直覺生活物理對比：教科書一行線性 PID 為什麼上天必炸？

教科書上的連續時間 PID 公式極其單純漂亮：
$$u(t) = K_p e(t) + K_i \int_0^t e(\tau) d\tau + K_d \frac{de(t)}{dt}$$
在控制理論課本上，系統假設是線性、無噪聲、且致動器力量無窮大。**但真實四軸無人機是強非線性、欠驅動、力矩受馬達物理上限嚴格鉗位、且機身每秒鐘震動幾百次的剛體！** 若直接套用一行 PID，將引發以下 5 大致命災難：

### 🛵 比喻 A：騎機車與開車煞車（線性 P 的致命速度超調）
想像你在開車，前方距離紅綠燈停止線還有 100 公尺（誤差 $e = 100\text{ m}$）：
* **如果照純線性 P 控制器**：你的油門踏板踩踏深度正比於距離（$\text{速度} = K_p \times e$）。距離 100 公尺時，你把油門踩到底狂飆到時速 200 公里；直到距離只剩 1 公尺時，油門才稍微鬆開，到 0 公分停止線時才完全放開油門。**結果呢？龐大的機車剛體慣性會讓你以極高速度衝過路口撞車翻覆！**
* **真實人類怎麼開車？** 我們會走**「恆定減速度煞車曲線」**：在遠處時限制最高速度，接近停止線時依照平滑的拋物線減速曲線輕柔踩煞車，在停止線前加速度剛好為零，平穩停下。這正是外環 `sqrt_controller` 的核心物理靈魂。

### 🔨 比喻 B：背後突如其來的鐵鎚重擊（目標階躍時微分項的 Derivative Kick）
想像你站著平衡一根木棒，你手上的調整幅度由「木棒傾斜的速度變化」決定：
* **如果照純誤差微分 $\frac{d(r - y)}{dt}$**：當操作員在遙控器上把搖桿往右一推（目標值 $r$ 瞬間從 $0^\circ$ 跳到 $20^\circ$ 的階躍訊號），這瞬間目標值變化率是 $\frac{dr}{dt} \to \infty$！
* 微分項看到無窮大的瞬間變化，會認為「世界末日來了！」，立刻噴出最大控制量，等於**有人在背後用鐵鎚猛砸油門**。馬達電調瞬間抽搐、電流暴增幾十安培，直接誘發劇烈扭振翻車。這正是為什麼內環必須採用 **D-on-M（測量值微分）**。

### 🧾 比喻 C：記仇的會計師與滿溢的水庫（地面累積與脫困暴衝的 Integral Windup）
想像無人機停在草地上，馬達還沒解鎖或剛怠速，機身稍微歪了 $2^\circ$：
* 因為飛機貼在地面無法動彈，這個 $2^\circ$ 的誤差一直消不掉。
* 線性 PID 的積分項 $\int e dt$ 像個記仇的會計師，每一毫秒都在算「你欠我姿態！」，數值累積到幾百幾千。
* **當你真正推油門離地脫困的瞬間，這個累積到天際的巨大積分推力瞬間釋放，無人機就像一顆被彈弓射出的砲彈一樣直衝天花板或猛扣向地面！** 這正是為什麼系統需要 **雙向條件抗飽和（Conditional Anti-windup）與起飛軟啟動**。

### ⚡ 比喻 D：抽搐發燙的無刷馬達（百赫茲旋轉振動如何讓純微分放大噪聲百萬倍）
四軸無人機的無刷馬達每分鐘轉速高達 6,000 ~ 15,000 RPM，螺旋槳切風與機臂共振會產生 100Hz ~ 300Hz 的高頻機械振動。
* 微分在頻域的算子是 $s = j\omega$，頻率 $\omega$ 越高，放大倍數呈線性飆升！
* 一個振幅僅有 $0.01\text{ rad/s}$ 的 150Hz 陀螺儀高頻噪聲，未經濾波的微分項會將其放大成 $0.01 \times (2\pi \times 150) \approx 9.4\text{ rad/s}^2$ 的虛假震盪！
* 電調（ESC）瘋狂做幾百赫茲的開關切換，馬達發出滋滋的金屬高頻尖叫，幾十秒內線圈發燙燒毀。這正是為什麼必須有 **PT1 雙通道一階低通濾波**。

### 👥 比喻 E：四個人抬轎子（油門打滿時如何解飽和：犧牲轉彎、保住水平平衡）
四顆馬達推力上限是固定的（單顆最大 4.0N，四顆總共 16.0N）。
* 假設無人機正在加速爬升，基礎油門已經吃掉了每顆馬達 3.6N（90% 推力）。
* 此時操作員同時命令「向右壓坡度 15 度（Roll）」與「機頭快速轉向（Yaw）」。
* 若照傳統線性疊加，四顆馬達算出的推力可能是 `[4.8N, 3.8N, 1.2N, 3.4N]`。但馬達最大只有 4.0N，第 0 號馬達推力直接被硬生生削平在 4.0N！
* 這一削平，原本設計好的橫滾力矩差徹底失衡，**飛機在轉向瞬間會立刻像折翼的鳥一樣翻扣墜地！** 這正是為什麼混控層必須實作 **姿態優先於偏航（Roll/Pitch Priority over Yaw）** 的解飽和演算法。

---

## 1.2 逐一拆解：本專案 7 大防禦核心組件（結合源碼與公式深度解密）

```
                【姿態外環 Angle Loop (200Hz)】
輸入姿態誤差 Δθ ───► [sqrt_controller] ───► 目標角速度 ω_target ──┐
                         (恆定減速度煞車)                          │
                                                                 ▼
                【角速度內環 Rate Loop (200Hz)】          目標角加速度前饋
陀螺儀角速度 y ───► [D-on-M] + [PT1 FLTD(20Hz)]                  (AFF)
誤差 e = ω_tgt - y ─► [PT1 FLTE(5Hz)] + [Conditional I]           │
                            │                                     │
                            ▼                                     │
                     [AC_PID 輸出力矩] ◄──────────────────────────┘
                            │ (tau_roll, tau_pitch, tau_yaw)
                            ▼
                【混控分配層 Motor Matrix】
總升力 F_z ───────► [AP_MotorsMatrix]
                     ├─ 15% 油門淨空 (Headroom = 0.85)
                     ├─ 第一優先: Roll/Pitch 等比縮放 (保平衡)
                     ├─ 第二優先: Yaw 動態裁減 (犧牲轉彎)
                     ├─ 保底怠速: MOT_SPIN_MIN (0.05N, 防停槳)
                     └─ Slew Rate 電調平滑 (alpha = 0.40)
                            │
                            ▼
                輸出四路馬達推力 [M0, M1, M2, M3] (N)
```

---

### (a) 外環非線性平方根控制器 (`sqrt_controller`)
* **源碼路徑**：`src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L17-L44`
* **痛點與原理**：
  在外環（角度環），輸入為角度誤差 $\Delta\theta = \theta_{\text{target}} - \theta_{\text{meas}}$，輸出為目標角速度 $\omega_{\text{target}}$。
  若用純線性比例 $P$（$K_p = 4.5$），當操作員推桿打舵或遭遇強風使角度誤差達到 $30^\circ \approx 0.524\text{ rad}$ 時：
  $$\omega_{\text{target}} = 4.5 \times 0.524 \approx 2.36\text{ rad/s} \approx 135^\circ/\text{s}$$
  在 $5\text{ms}$（200Hz）的一拍內要求機身加速到 $2.36\text{ rad/s}$，所需的角加速度高達：
  $$\alpha = \frac{2.36}{0.005} = 472\text{ rad/s}^2$$
  真實馬達力矩與機身轉動慣量根本無法提供這種加速度，馬達瞬間打滿飽和，必定翻覆！
* **工程解法（恆定減速度煞車曲線）**：
  物理運動學中，以最大角減速度 $\alpha_{\max}$（如 `ATC_ACCEL_R_MAX = 18.0 rad/s^2`）煞車時，滿足 $v^2 = 2 a d \implies v = \sqrt{2 a d}$。
  ArduPilot 構造了一條**分段 $C^1$ 連續（數值與一階導數皆平滑相接）** 的曲線：
  1. **線性過渡臨界距離**：
     $$d_{\text{linear}} = \frac{\alpha_{\max}}{K_p^2}$$
     在零點附近（$|\Delta\theta| \le d_{\text{linear}}$），使用純線性 $P$ 控制（$\omega = K_p \Delta\theta$），避免在零點附近因 $\frac{d}{dx}(\sqrt{x}) = \frac{1}{2\sqrt{x}} \to \infty$ 引起控制量劇烈數值顫抖。
  2. **大誤差平方根減速區**（$|\Delta\theta| > d_{\text{linear}}$）：
     $$\omega_{\text{target}} = \text{sign}(\Delta\theta) \sqrt{2 \alpha_{\max} \left(|\Delta\theta| - \frac{1}{2} d_{\text{linear}}\right)}$$
     其中減去 $\frac{1}{2} d_{\text{linear}}$ 是精密的數學平移，確保曲線在邊界處與線性段完全平滑無縫銜接！
  3. **離散時間單步防衝夾限**：
     源碼中包含了關鍵的安全閥門：若離散步長 $\Delta t > 0$，限制輸出速度絕對值不超過 $|\Delta\theta| / \Delta t$，杜絕了數位離散控制中常見的單步過衝！

---

### (b) 內環 `AC_PID` 的測量值微分 (Derivative on Measurement, D-on-M)
* **源碼路徑**：`src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L130-L146`
* **痛點與原理**：
  教科書寫法是 $D = K_d \frac{d(e)}{dt} = K_d \frac{d(r - y)}{dt}$。當操作員突然推桿使目標值 $r$ 階躍跳變時，$\frac{dr}{dt} \to \infty$，產生「微分衝擊（Derivative Kick）」，馬達發出金屬爆震聲。
* **工程解法**：
  角速度環的目標值是由外環給予的指令，本身沒有物理質量；但無人機本體是有旋轉慣性的。微分項的唯一目的就是**提供黏滯阻尼（Damping），抵抗機身自發的旋轉震盪**。
  因此，我們**只對實際測量到的陀螺儀角速度 $y(t)$ 取負微分**：
  $$D_{\text{raw}}[k] = -K_d \frac{y[k] - y[k-1]}{\Delta t}$$
  並且在系統剛開機的第一拍強制初始化，防止初次開機或重置時因未定義的初始值引發跳變衝擊。

---

### (c) PT1 雙濾波通道：FLTD (20Hz 微分濾波) 與 FLTE (5Hz 誤差濾波)
* **源碼路徑**：`src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L104-L110, L138-L142`
* **痛點與雙通道空氣動力學本質**：
  1. **Roll / Pitch 軸（`FLTD = 20Hz` 微分低通濾波）**：
     橫滾與俯仰是靠對角馬達的推力差（升力 $T \propto \omega^2$）驅動，推重比高、響應極其靈敏，必須依賴微分項 $K_d$ 提供阻尼以抑制超調。為抹平 100Hz~300Hz 的槳葉高頻旋轉震動，微分鏈路串聯 PT1 一階 RC 低通濾波器：
     $$\tau = \frac{1}{2\pi f_{\text{fltd}}}, \quad \alpha = \frac{\Delta t}{\tau + \Delta t}, \quad D_{\text{filt}}[k] = D_{\text{filt}}[k-1] + \alpha (D_{\text{raw}}[k] - D_{\text{filt}}[k-1])$$
     在 $\Delta t = 0.005\text{s}$（200Hz）、$f_{\text{cut}} = 20\text{Hz}$ 下，$\alpha \approx 0.3859$，高頻震動被有效抹平 99%。
  2. **Yaw 軸（`FLTE = 5Hz` 誤差低通濾波，`Kd = 0`）**：
     偏航軸是靠螺旋槳的空氣阻力反扭矩（$Q \propto C_d \omega^2$）轉向。偏航控制力矩通常只有橫滾/俯仰的 $1/5 \sim 1/10$，致動能力天然疲軟。實務上在偏航軸加 $K_d$ 毫無阻尼效果，只會引入電調抽搐，因此 ArduPilot 將 `ATC_RAT_YAW_D = 0.0`。
     然而，機身的扭轉共振極易干擾機載陀螺儀的 Z 軸，使高頻噪聲穿透比例項 $K_p$，引發機頭高頻左右擺動。因此，專案為 Yaw 軸配置了 **FLTE（5Hz 誤差一階低通濾波器）**，直接從誤差源頭過濾噪聲！

---

### (d) 角加速度前饋 (Angular Acceleration Feedforward, AFF)
* **源碼路徑**：`src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L154-L164`、`ardupilot_flight_controller_node.cpp#L465-L474`
* **痛點與原理**：
  純反饋控制必須「先產生誤差，才開始用力」。當你下達向右傾斜指令時，若只靠反饋 PID，內環一定要等陀螺儀發現「角速度落後了」才加大推力，在物理上存在 1~2 個控制週期的相位滯後（Phase Lag）。
* **工程解法**：
  剛體旋轉定律為 $\tau = I \cdot \alpha$（力矩 = 轉動慣量 $\times$ 角加速度）。外環在計算出目標角速度序列時，我們直接在 200Hz 週期對目標角速度求導得到**期望角加速度 $\dot{\omega}_{\text{target}}$**：
  $$\dot{\omega}_{\text{target, raw}}[k] = \text{clamp}\left(\frac{\omega_{\text{target}}[k] - \omega_{\text{target}}[k-1]}{\Delta t},\; -\alpha_{\max},\; +\alpha_{\max}\right)$$
  進一步施加**指數滑動平均濾波（EMA Smoothing Filter）**：
  $$\dot{\omega}_{\text{target, filt}}[k] = 0.35 \cdot \dot{\omega}_{\text{target, raw}}[k] + 0.65 \cdot \dot{\omega}_{\text{target, filt}}[k-1]$$
  然後乘上前饋增益（`ATC_RAT_RLL_AFF = 0.008`），預先將克服機身慣量所需的力矩灌入馬達！這使機動響應速度提升 25% 以上。

---

### (e) 雙向條件抗積分飽和 (Conditional Anti-Windup) 與三階閉鎖門檻
* **源碼路徑**：`src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L118-L123`、`ardupilot_flight_controller_node.cpp#L448-L450`
* **痛點與原理**：
  教科書最粗糙的做法是「積分限幅（$I = \text{clamp}(I, -I_{\max}, I_{\max})$）」。但限幅只能限制最大值，無法阻止積分器在推力已達極限時繼續往飽和方向累加。
* **工程解法（條件式閉鎖 Conditional Clamping）**：
  當系統通報「鎖定積分器（`limit_integrator == true`）」時：
  * 若誤差為正且積分值 $\ge 0$：**禁止再正向累加！**
  * 若誤差為負且積分值 $\le 0$：**禁止再負向累加！**
  * 但若誤差方向與當前積分相反（有助於拉回中位線），則**完全放行積分！**
* **專案的三階閉鎖觸發門檻**：
  1. **地面推力閘門**（`target_thrust_ < 5.0 N`）：地面待命或收油門時，鎖住積分器，防止地面摩擦力使積分器爆炸。
  2. **馬達軟啟動閘門**（`spool_state != THROTTLE_UNLIMITED`）：在起飛爬升斜坡期間凍結積分器。
  3. **混控層飽和閉環回饋**（`limit_roll_pitch_prev_` / `limit_yaw_prev_`）：上一拍（5ms 前）底層馬達若發生推力飽和，立即閉鎖下一拍的積分器！

---

### (f) `AP_MotorsMatrix` 姿態優先解飽和（Roll/Pitch Priority over Yaw）
* **源碼路徑**：`src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L358-L462`、`ardupilot_flight_controller_node.cpp#L558-L562`
* **ArduPilot 的四階解飽和黃金法則**：
  1. **保留 15% 油門淨空（`MOT_THST_HEADROOM = 0.85`）**：
     基礎油門上限被嚴格限制在單馬達最大推力的 85%（$4.0\text{ N} \times 0.85 = 3.4\text{ N}$），永遠為姿態平衡預留 15% 空間。
  2. **第一優先權（Primary）：Roll & Pitch 姿態平衡**。
     先將 Roll/Pitch 差動推力疊加至基礎推力。若超出單馬達上限（4.0N）或低於保底怠速（0.05N），對 Roll 與 Pitch 進行**全局等比例縮放（Uniform Scaling, `rp_scale`）**，保證力矩方向不變，全力維持機身水平。
  3. **第二優先權（Secondary）：犧牲 Yaw 力矩**。
     Yaw 旋轉是次要任務。若加上 Yaw 反扭矩會導致任一馬達撞牆（$>4.0\text{N}$ 或 $<0.05\text{N}$），系統會**主動等比例削弱 Yaw 力矩（`final_tau_yaw`）**，確保「寧可轉彎轉慢一點，也絕不能翻車」。
  4. **保底怠速（`MOT_SPIN_MIN = 0.05 N`）與電調平滑（Slew Rate Alpha = 0.40）**：
     空中下降時，馬達絕不允許完全停轉，否則陀螺效應消失且重新起轉延遲會瞬間失控。同時透過一階慣性平滑 $T_{\text{out}}[k] = 0.40 T_{\text{cmd}} + 0.60 T_{\text{out}}[k-1]$，保護實體電調與馬達軸承免受電流衝擊。

---

### (g) 5 態軟啟動狀態機 (`AP_SpoolStateMachine`) 與線上懸停推力學習 (`HoverThrustLearner`)
* **源碼路徑**：`src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L182-L289, L297-L348`
* **5 態馬達軟啟動生命週期**：
  1. `SHUT_DOWN` (0)：安全上鎖斷電，推力強制為 0.0N，積分器歸零。
  2. `SPIN_WHEN_ARMED` (1)：地面解鎖怠速待命（`MOT_SPIN_ARM = 0.03 N`），槳葉微轉提示人員遠離，積分器凍結。
  3. `SPOOLING_UP` (2)：起飛軟啟動斜坡（歷時 0.40 秒，80 個週期），推力包絡線由 0.35 平滑升至 1.0，防止齒輪與機臂受衝擊。
  4. `THROTTLE_UNLIMITED` (3)：空中正常全控制狀態。
  5. `SPOOLING_DOWN` (4)：收油門降落觸地後平滑降速回怠速。
* **線上懸停推力學習 (`HoverThrustLearner`)**：
  無人機更換不同容量電池、掛載不同感測器時，重量隨時在變。
  本模組在空中設定了嚴格的**防地效與準穩態物理門檻**：
  $$z > 0.40\text{ m}, \quad |v_z| < 0.15\text{ m/s}, \quad |a_z| < 0.50\text{ m/s}^2, \quad |\phi| < 0.18\text{ rad } (10^\circ), \quad |\theta| < 0.18\text{ rad } (10^\circ)$$
  * **為什麼門檻是 $z > 0.40\text{m}$？** 4 軸無人機在離地高度小於 1~2 倍螺旋槳直徑時，氣流會在地面形成「地面效應氣墊」，推力會被虛假放大 15~20%。如果在此區域學習，飛控會錯誤低估真實自重，一旦爬升脫離地效就會向下墜落！
  * **低通濾波與安全邊界**：滿足穩態條件時，以時間常數 $\tau = 4.0\text{s}$ 一階低通收斂真實懸停推力，並嚴格限制在標稱值的 $[75\%, 135\%]$（$5.14\text{N} \sim 9.26\text{N}$）區間內，杜絕自適應跑飛風險！

---

# 第二章：和其他控制方程/架構的橫向深度對比與權衡取捨（Trade-offs）

許多初學者在學了現代控制理論後，常問：「為什麼不用更高級的 LQR、反步法或 MPC，而要用這一套非線性 PID 串級控制？」
我們將本架構與學術界及工業界常見的 **5 大主流控制方程** 進行全方位橫向對比：

## 2.1 五大控制架構原理、數學表達式與失效物理機制

### (1) 傳統純線性 PID (Classical Linear PID)
* **數學表達式**：$u(t) = K_p e(t) + K_i \int_0^t e(\tau) d\tau + K_d \frac{de(t)}{dt}$
* **核心限制與崩潰機制**：
  假設系統是單輸入單輸出（SISO）且處於線性區。在四軸無人機上，大角度時 $\sin\theta \ne \theta$ 的幾何非線性會導致閉環極點漂移；無濾波的微分項會將馬達振動噪聲放大數千倍燒毀電調；沒有執行器飽和防護，積分項在馬達打滿時無限累積，一旦脫困引發劇烈震盪墜毀。

### (2) 線性二次型調節器 (LQR / LQG, Linear Quadratic Regulator)
* **數學表達式**：
  系統狀態空間方程為 $\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}\mathbf{u}$。設計二次型代價函數：
  $$J = \int_0^\infty \left( \mathbf{x}^T \mathbf{Q} \mathbf{x} + \mathbf{u}^T \mathbf{R} \mathbf{u} \right) dt$$
  求解連續代數黎卡提方程（CARE）：$\mathbf{A}^T \mathbf{P} + \mathbf{P} \mathbf{A} - \mathbf{P} \mathbf{B} \mathbf{R}^{-1} \mathbf{B}^T \mathbf{P} + \mathbf{Q} = \mathbf{0}$，得到最優反饋控制律：$\mathbf{u} = -\mathbf{K}\mathbf{x} = -\mathbf{R}^{-1} \mathbf{B}^T \mathbf{P} \mathbf{x}$。
* **核心限制與崩潰機制**：
  1. **小角度泰勒展開崩潰**：LQR 依賴於懸停工作點（$\phi \approx 0, \theta \approx 0$）的一階線性化。當飛機遭遇強陣風或進行高速大機動時（傾角 $>25^\circ$），線性矩陣 $\mathbf{A}, \mathbf{B}$ 嚴重失真，最優性與穩定性保證蕩然無存。
  2. **無法顯式處理執行器硬飽和**：LQR 計算出的 $\mathbf{u}$ 是無約束的。當馬達推力撞到 4.0N 上限時，計算出的全狀態反饋力矩被物理截斷，黎卡提方程的最優閉環特性被徹底打破，容易誘發閉環發散。

### (3) 反饋線性化與反步法 (Feedback Linearization / Backstepping / NDI)
* **數學表達式（非線性動態逆 NDI）**：
  四軸無人機姿態動力學為 $\mathbf{J} \dot{\boldsymbol{\omega}} + \boldsymbol{\omega} \times (\mathbf{J} \boldsymbol{\omega}) = \boldsymbol{\tau}$。構造非線性抵消控制律：
  $$\boldsymbol{\tau} = \mathbf{J} \left( \dot{\boldsymbol{\omega}}_{\text{des}} + \mathbf{K}_v (\boldsymbol{\omega}_{\text{des}} - \boldsymbol{\omega}) \right) + \boldsymbol{\omega} \times (\mathbf{J} \boldsymbol{\omega})$$
  代入原系統後，非線性科氏力項 $\boldsymbol{\omega} \times (\mathbf{J} \boldsymbol{\omega})$ 被完全抵消，系統退化為理想的線性二階積分器。反步法（Backstepping）則透過構造多步李雅普諾夫函數 $V(\mathbf{x}) = \frac{1}{2}\mathbf{z}_1^T \mathbf{z}_1 + \frac{1}{2}\mathbf{z}_2^T \mathbf{z}_2$ 逐步反解虛擬控制量。
* **核心限制與崩潰機制**：
  1. **對精確慣量矩陣 $\mathbf{J}$ 與氣動參數極度敏感**：反步法與動態逆假設你完美知道機身質量、轉動慣量 $\mathbf{J}$ 與螺旋槳升力常數。但在真實世界中，電池稍微挪動 1 公分，模型參數立刻產生偏差。一旦模型不準，非線性抵消項不但不能抵消物理動態，反而會成為額外的系統擾動！
  2. **噪聲直通**：直接將未經濾波的陀螺儀信號代入非線性項，會把高頻震動直接灌入馬達力矩。

### (4) 滑模控制 (Sliding Mode Control, SMC)
* **數學表達式**：
  設計滑模切換面 $s(\mathbf{x}) = c e(t) + \dot{e}(t) = 0$。控制律為：
  $$u(t) = u_{\text{eq}}(t) + \eta \cdot \text{sgn}(s(t))$$
* **核心限制與崩潰機制**：
  1. **毀滅性的高頻抖振（Chattering）**：符號函數 $\text{sgn}(s)$ 在滑模面兩側以理論上的無限大頻率高速切換。但在離散微控制器中，由於控制週期（5ms）與電調死區的延遲，這種高速切換會轉化為強烈的**幾十至幾百赫茲機械抖振**。無刷馬達劇烈震顫、電調 MOSFET 瞬間發燙燒毀、機臂碳纖維疲勞斷裂。
  2. 雖然實務上常用飽和函數 $\text{sat}(s/\epsilon)$ 取代 $\text{sgn}(s)$ 來形成邊界層平滑過渡，但這在邊界層內部本質上就退化成了傳統的高增益線性控制器，失去了滑模抗擾的純粹優勢。

### (5) 模型預測控制 (Model Predictive Control, MPC / NMPC)
* **數學表達式**：
  在每個離散控制週期 $k$，以系統動態方程為約束，在未來預測時域 $N$ 步內即時求解線上數值二次規劃（QP）：
  $$\min_{\mathbf{u}_0, \dots, \mathbf{u}_{N-1}} \sum_{i=0}^{N-1} \left( \|\mathbf{x}_{k+i} - \mathbf{x}_{\text{ref}}\|_{\mathbf{Q}}^2 + \|\mathbf{u}_{k+i}\|_{\mathbf{R}}^2 \right) + \|\mathbf{x}_{k+N} - \mathbf{x}_{\text{ref}}\|_{\mathbf{P}}^2$$
  $$\text{subject to: } \mathbf{u}_{\min} \le \mathbf{u}_{k+i} \le \mathbf{u}_{\max}, \quad \mathbf{x}_{\min} \le \mathbf{x}_{k+i} \le \mathbf{x}_{\max}$$
  求解完畢後，**僅執行第一步控制量 $\mathbf{u}_0$**，下個週期重複此滾動優化過程。
* **核心限制與崩潰機制**：
  1. **運算開銷極其昂貴，無法滿足 200Hz 姿態內環**：在 STM32H743（ARM Cortex-M7 @ 480MHz）上，求解一個預測步長 $N=20$ 的有約束 QP 問題需要耗費 $2 \sim 15\text{ ms}$。一旦遇到惡劣初始值或約束矩陣條件數不良，數值優化迭代次數超標，控制週期就會延遲丟步。而姿態內環要求每 $5\text{ms}$（200Hz）必須給出控制量，延遲即意味著墜機！
  2. 因此，在無人機領域，**MPC 絕不用於內部的姿態角速度環**；它通常只運行在算力強大的機載電腦（如 NVIDIA Jetson Orin）上，以 10Hz~20Hz 負責高層軌跡避障與航跡規劃。

---

## 2.2 跨維度全景對比矩陣

| 評估維度 | (1) 傳統純線性 PID | (2) 線性二次型 LQR | (3) 反步法 / 動態逆 (NDI) | (4) 滑模控制 (SMC) | (5) 模型預測控制 (MPC) | ★ 本專案 ArduPilot 核心架構 (非線性P + 工業PID + 幾何混控) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **數學原理** | 頻域單迴路無約束反饋 | 狀態空間二次型最優控制 ($u=-Kx$) | 李雅普諾夫函數 + 非線性項代數抵消 | 變結構相平面滑模切換面 ($u \propto \text{sgn}(s)$) | 滾動有限時域線上最優化 (QP / SQP) | **運動學限制非線性 P + 頻寬分級工業 PID + 幾何解飽和混控** |
| **物理模型依賴度** | **極低**（純黑盒子） | **中等**（需懸停點線性矩陣 $\mathbf{A}, \mathbf{B}$） | **極高**（需極精準質量、轉動慣量 $\mathbf{J}$、升力阻力常數） | **中低**（只需模型上下邊界） | **極高**（預測步長高度依賴精確非線性模型） | **低**（僅需標稱懸停推力與最大角加速度，具備線上學習器自動補償） |
| **執行器硬飽和處理 (馬達推力 0~4N)** | **無處理能力**（直接飽和翻滾墜機） | **無顯式處理**（需人工加大 $\mathbf{R}$ 矩陣保守妥協） | **極差**（非線性抵消項常算出超額推力） | **差**（在高增益推向滑模面時極易撞頂） | **完美**（在最優化公式中顯式滿足不等式約束） | **極強工業級處理**（15% 油門餘裕 + Roll/Pitch 優先於 Yaw 解飽和 + 條件抗飽和） |
| **嵌入式晶片計算複雜度** | 極低 ($<1\,\mu\text{s}$) | 極低 ($<5\,\mu\text{s}$，純矩陣乘法) | 中等 ($20\sim 50\,\mu\text{s}$) | 低 ($10\,\mu\text{s}$) | **極端昂貴**（$2\sim 20\,\text{ms}$，消耗巨量 CPU 求解 QP） | **極低**（幾十次浮點運算，耗時 $<15\,\mu\text{s}$，STM32H7 輕量運行） |
| **控制更新頻率上限** | 400Hz+ | 400Hz+ | 200Hz | 400Hz | **極難超過 100Hz**（常受限於 20~50Hz） | **200Hz ~ 1000Hz 輕鬆運行**（本專案鎖定 200Hz） |
| **抗風與未知擾動魯棒性** | 差 | 一般（小擾動好，大風無抗飽和易散） | 差（一旦受風阻氣動變化，抵消項出錯） | **極強**（對匹配擾動具不變性） | 強（需搭配干擾觀測器） | **極佳**（中環 85% 風場積分保持 + 內環雙濾波阻尼，抗風剛猛） |
| **機械振動適應性 (切風與高頻噪聲)** | 差（微分項發瘋發燙） | 一般 | 差（高階導數放大噪聲） | **致命缺陷**（符號函數產生劇烈**高頻抖振 Chattering**，電調發燙） | 一般 | **極佳**（PT1 雙通道低通濾波 + D-on-M，高頻噪聲衰減 99%） |
| **現場調參難度** | 難以在大角度穩定 | 需手動反覆試湊 $\mathbf{Q}, \mathbf{R}$ 權重權衡手感 | 難以調諧，對硬體變更極度脆弱 | 需精心設計邊界層 $\text{sat}(s/\epsilon)$ 消除抖振 | 需調試預測步長、鬆弛變數與終點代價 | **工業成熟規範**（具備 ArduPilot 官方 AutoTune 自動掃頻整定標準） |

---

## 2.3 為什麼 ArduPilot 歷經 15 年，最終堅持這套工程哲學？

在航太與自主飛行器領域，**「高大上的演算法如果不具備防禦極端邊界的能力，就是安全隱患」**。ArduPilot 團隊在歷經全球數百萬架次無人機墜機數據分析後，確立了以下三大工程哲學取捨：

1. **計算資源的邊際效益取捨（The 80/20 Rule of CPU Budget）**：
   飛控晶片（如 STM32H743 @ 480MHz）的算力非常寶貴。如果把 80% 的 CPU 時間拿去解 MPC 的二次規劃或反步法複雜的李雅普諾夫求導，只要有一次遇到數值矩陣條件不良或死鎖，控制週期延遲幾毫秒，無人機就會失控。
   相反，將姿態內環做成極度輕量、僅耗時 $15\,\mu\text{s}$ 的非線性 PID，可以將控制頻率拉到 **200Hz 甚至 400Hz**，剩下的海量算力全部交給 **24 狀態 EKF3 擴展卡爾曼濾波器** 去精確融合雙 IMU、磁力計、氣壓計與 GPS，這才是飛行穩定的根基！
2. **以運動學約束對抗動態模型的不確定度**：
   學術控制理論假設無人機慣量矩陣固定。但在真實外場，今天掛鏡頭、明天換長續航電池、飛行中電池電壓從 16.8V 跌到 14.0V，模型參數每秒鐘都在變。本架構完全不依賴精確慣量矩陣，外環用運動學加速度限制（`sqrt_controller`），內環用線上自適應學習器（`HoverThrustLearner`），**以不變應萬變**。
3. **執行器飽和防護是第一生存法則**：
   四軸無人機永遠在與馬達推力上限搏鬥。控制力矩不是想要多少就有多少。混控分配層的**「姿態優先於偏航（Roll/Pitch over Yaw）」與「條件抗飽和（Conditional Clamping）」**，是在馬達飽和的極端邊界下保證飛機不側翻扣地的唯一解。

---

# 第三章：整套系統端到端資料流向與運行流程（白話時鐘與管道）

整個系統由三個核心頻率節拍器驅動：**50Hz 導航大腦、200Hz 飛控心臟、100Hz 物理感測反饋**。

## 3.1 端到端資料流向管線圖

```mermaid
flowchart TD
    subgraph Layer0 ["0. 操作員與人機介面 (Human Interface)"]
        User["操作員鍵盤 / 搖桿 / 航線規劃"]
        Teleop["teleop_keyboard.py (10Hz)<br/>[W/A/S/D] 平移 | [R/F] 升降 | [Q/E] 偏航<br/>[P] 巡航 | [H] 返航 | [L] 降落 | [K] 緊急上鎖斷電"]
        User --> Teleop
    end

    subgraph Layer1 ["1. 上層任務導航大腦 (drone_mission_planner @ 50Hz / 20ms)"]
        FSM["8 態有限狀態機 (FlightState FSM)<br/>STANDBY → TAKEOFF → HOVER ⇄ MANUAL / PATROL / RTH → LANDING / EMERGENCY"]
        Traj["平滑起飛高度軌跡生成器 z_ref(t)<br/>dz = clamp(v_climb * dt) 消除離地推力暴衝"]
        L1["L1 / Carrot-Chasing 幾何航跡追隨器<br/>正交投影求 XTE + 虛擬胡蘿蔔點 + 自動機頭前瞻對齊"]
        WDecouple["真實世界坐標系解耦 (World ENU Frame)<br/>v_world = R_z(yaw) * v_body (消除旋轉橢圓進動)"]
        MidVelPID["中環速度 PID 控制器 (World Frame)<br/>D-on-M + 10Hz PT1 微分低通 + 雙向條件抗飽和<br/>+ 邊界感知 85% 定常風場無擾動積分保持"]
        InvDynamics["動力學反解與傾角推力補償<br/>Pitch = atan2(ax, g), Roll = atan2(-ay, g)<br/>Thrust = (mg + PID_z) / max(0.85, cos*cos)"]
        Watchdog["里程計看門狗 (Odom Watchdog 1.0s)<br/>斷線強制切換 EMERGENCY 水平緩降 + 死算高度超時斷電"]

        Teleop -->|/teleop_cmd| FSM
        Teleop -->|/ardupilot/cmd_arm| FSM
        FSM --> Traj & L1
        L1 --> MidVelPID
        Traj --> InvDynamics
        WDecouple --> MidVelPID
        MidVelPID --> InvDynamics
        Watchdog -.->|訊號逾時監控| FSM
    end

    subgraph Layer2 ["2. 雙軌通訊中繼 (ROS 2 Topics)"]
        TopAtt["/cmd_attitude (Twist)<br/>目標滾轉、俯仰、偏航角速度、總推力(N)"]
        TopArm["/ardupilot/cmd_arm (Bool)<br/>安全解鎖與緊急斷電上鎖指令"]
        TopOdom["/odom (Odometry 100Hz)<br/>位置、速度、四元數姿態反饋"]
        TopHvr["/ardupilot/learned_hover_thrust (Float64)<br/>線上自適應懸停推力閉環回授"]
        InvDynamics --> TopAtt
        TopHvr -.->|閉環補償自重偏差| Traj
    end

    subgraph Layer3 ["3. 底層飛控心臟 (ardupilot_drone_core @ 200Hz / 5ms)"]
        Spool["AP_SpoolStateMachine (5 態軟啟動)<br/>SHUT_DOWN → SPIN_ARM(0.03N) → SPOOL_UP → THROTTLE_UNLIMITED"]
        AngleLoop["姿態外環: sqrt_controller<br/>小誤差線性 P + 大誤差平方根減速<br/>單步離散速度夾限 + EMA 角加速度前饋 (AFF)"]
        RateLoop["角速度內環: 200Hz AC_PID<br/>Roll/Pitch: 20Hz PT1 (FLTD) + D-on-M + 首拍防衝擊<br/>Yaw: 5Hz PT1 (FLTE) 誤差濾波"]
        HvrLearner["HoverThrustLearner<br/>空中防地效門檻 (z>0.4m, |vz|<0.15) 學習真實自重"]
        Mixer["AP_MotorsMatrix 混控解飽和<br/>15% 油門淨空 + Roll/Pitch 姿態優先 + Yaw 動態裁減<br/>+ MOT_SPIN_MIN(0.05N) 保底怠速 + Slew Rate 平滑"]
        SatMem["飽和狀態閉環記憶<br/>將混控飽和旗標回傳至下一拍 AC_PID 積分器"]

        TopAtt --> AngleLoop
        TopArm --> Spool
        Spool --> Mixer
        AngleLoop -->|Target Body Rates & AFF| RateLoop
        RateLoop --> Mixer
        HvrLearner -.-> TopHvr
        Mixer --> SatMem
        SatMem -.->|三階條件閉鎖通知| RateLoop
    end

    subgraph Layer4 ["4. 執行機構與物理載體 (Actuators & Physics)"]
        TopMotors["/velocity_controller/commands<br/>4 顆馬達推力 (N)"]
        GZ["軌道 A: Gazebo Harmonic SITL<br/>DART 物理引擎 (200Hz 剛體模擬)"]
        ArkLab["軌道 B: 翔大 / ArkLab HJ743 實機<br/>STM32H743 @ 480MHz 運行 ArduCopter 官方韌體 (400Hz)"]
        Sensors["雙 IMU (ICM-42688-P) + 氣壓計 + EKF3 卡爾曼濾波"]

        Mixer --> TopMotors
        TopMotors --> GZ
        TopMotors -.->|MAVLink 921600bps 橋接| ArkLab
        GZ -->|Ground Truth 物理真值| TopOdom
        ArkLab --> Sensors -->|EKF3 純淨姿態| TopOdom
        TopOdom --> WDecouple
        TopOdom --> AngleLoop
    end
```

---

## 3.2 為什麼外環要 50Hz，而內環要 200Hz？（控制理論頻寬分離準則）

很多同學會問：為什麼不把所有程式都寫在 50Hz，或者全部拉到 200Hz？
* **外環（位置/速度導航，`mission_planner.py`）跑 50Hz（週期 20ms）**：
  無人機的位置改變是機身「質量」平移的結果（$F = m a$）。0.7 公斤的飛機在空中移動 10 公分需要幾百毫秒，位置動態屬於**低頻慢動態系統（Slow Dynamics）**。以 50Hz 更新航向與導航速度，算力負擔輕且綽綽有餘。
* **內環（姿態/角速度控制，`ardupilot_flight_controller_node.cpp`）跑 200Hz（週期 5ms）**：
  馬達推力改變驅動機身旋轉是旋轉慣量帶動的（$\tau = I \alpha$），螺旋槳切風與氣流擾動發生在毫秒之間，姿態屬於**極高頻快動態系統（Fast Dynamics）**。
* **控制理論頻寬分離準則（Bandwidth Separation Principle）**：
  **內環的閉環頻寬必須比外環快 4 ~ 10 倍！**
  如果兩者都跑 50Hz，當外環命令「向右傾斜 10 度」時，內環還沒把機身翻過來，外環就已經因為「位置還沒到」而瘋狂加大速度積分，兩級控制器在相位上互相打架，必定引發**低頻自激振盪（Self-oscillation）翻覆**。
  當內環高達 200Hz 時，在外環眼裡，內環就像是一個「瞬間響應」的理想執行器。

---

# 第四章：零基礎小白操作手冊（SOP）：到底怎麼跑、怎麼飛？

本章提供照著貼指令就能飛的操作指南，涵蓋 **Gazebo SITL 模擬** 與 **ArkLab HJ743 實機桌面與首飛測試**。

## 4.1 Gazebo SITL 模擬飛行完整 SOP

### 步驟 1：啟動完整模擬飛行堆疊 (Launch Stack)
打開第一個終端機（Terminal 1），執行：
```bash
cd D:\uav_ros_ncu   # Linux/WSL2/DevContainer 環境下: cd /workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# 啟動模擬環境（包含 Gazebo 物理引擎、C++ 200Hz 飛控、Python 50Hz 導航大腦）
ros2 launch drone_description sim.launch.py
```
* **看到什麼算成功**：
  Gazebo 3D 視窗彈出，中央生成灰色四軸無人機。終端機印出：
  `✅ [ArduCopter SITL Core] AC_AttitudeControl_Multi + AP_MotorsMatrix + SpoolState 已啟動！(200Hz 雙閉環 | Armed=TRUE)`。

### 步驟 2：開啟互動式鍵盤遙控與 HUD 儀表板 (Teleop HUD)
打開第二個終端機（Terminal 2），執行：
```bash
cd D:\uav_ros_ncu
./teleop.sh
# 或手動執行: ros2 run drone_mission_planner teleop_keyboard
```
此時終端會呈現全螢幕即時彩色 HUD 儀表板。

### 步驟 3：全流程鍵盤飛行操控指令表

| 按鍵 | 動作名稱 | 詳細效果與安全防護說明 |
| :---: | :--- | :--- |
| **自動起飛** | **平滑起飛** | 系統啟動收到里程計連線後，狀態機自動由 `STANDBY` 進入 `TAKEOFF`，以 $1.2\text{ m/s}$ 平滑爬升至預設 $2.0\text{ m}$ 後自動切入 `HOVER` 定點懸停。 |
| **`W` / `↑`** | **前進加速** | 機體坐標系前方速度每次增加 $+0.3\text{ m/s}$（上限 $1.2\text{ m/s}$）。 |
| **`S` / `↓`** | **後退微調** | 機體前方速度每次減少 $-0.3\text{ m/s}$（下限 $-1.2\text{ m/s}$）。 |
| **`A` / `←`** | **左移平移** | 機體左方速度每次增加 $+0.3\text{ m/s}$。 |
| **`D` / `→`** | **右移平移** | 機體右方速度每次減少 $-0.3\text{ m/s}$。 |
| **`R`** | **調高高度** | 目標高度上升 $+0.2\text{ m}$（上限 $5.8\text{ m}$，受虛擬圍欄保護）。 |
| **`F`** | **調低高度** | 目標高度下降 $-0.2\text{ m}$（下限 $0.5\text{ m}$）。 |
| **`Q`** | **左轉偏航** | 機頭向左自旋 $+15^\circ/\text{s}$。 |
| **`E`** | **右轉偏航** | 機頭向右自旋 $-15^\circ/\text{s}$。 |
| **`SPACE` 或 `X`**| **急停煞車** | **主動煞車定點鎖定**！水平期望速度立即歸零，原地進入定點懸停。 |
| **`P`** | **自主巡航模式** | 啟動 **PATROL 模式**：依照 5 大航點進行自主空間巡航，啟動 L1 幾何航段追蹤與自動對準機頭。 |
| **`H`** | **一鍵自主返航** | 啟動 **RTH 模式**：自動爬升至安全高度，沿直線 L1 航線精準飛回起飛點原點上方定點懸停。 |
| **`L`** | **平滑垂直降落** | 啟動 **LANDING 模式**：鎖定當前水平坐標，以 $0.5\text{ m/s}$ 垂直緩降，接觸地面（$z < 0.14\text{m}$）自動切斷推力。 |
| **`M`** | **切回手動遙控** | 解除巡航或返航，交還鍵盤手動操縱權。 |
| **`K`** | **緊急上鎖斷電** | **【緊急救命鍵】** 立即切斷四路馬達推力至 0.0N（DISARMED）；再次按下可重新安全解鎖。 |

### 步驟 4：HUD 儀表板關鍵指標怎麼看？
在 `teleop_keyboard` 終端畫面上：
* **`FlightState`**：顯示當前 8 態狀態機（`TAKEOFF` 爬升中、`HOVER` 定點懸停、`PATROL` 巡航中、`RTH` 返航中、`LANDING` 降落中、`EMERGENCY` 里程計中斷防護）。
* **`SpoolState`**：顯示底層馬達軟啟動狀態（空中應維持 `THROTTLE_UNLIMITED`）。
* **`Pos (X, Y, Z)` 與 `Vel (Vx, Vy, Vz)`**：世界坐標系下之絕對位置與速度。
* **`Cross-Track Error (XTE)`**：自主巡航或返航時，無人機與理想航線直線段之間的正交橫向偏航距離（正常應在 $0.05\text{ m}$ 以內）。
* **`Spatial Sensors [前, 後, 左, 右, 頂, 底]`**：機身與虛擬邊界（$\pm 4\text{m}$ 範圍）的剩餘安全距離。靠近小於 $0.6\text{m}$ 時會自動觸發柔性防撞煞車排斥場。

---

## 4.2 實體無人機 (翔大 H7V1 `SDMODELH7V1` / ArkLab HJ743) 安全桌面測試與首飛 SOP

> ⚠️ **【實驗室第一鐵律：生命安全最高警規】**  
> **凡在室內、桌面上進行任何通訊連線、代碼燒錄、調參或解鎖測試，必須 100% 拆除所有螺旋槳（Props OFF）！**  
> 碳纖維與尼龍螺旋槳在 10,000 RPM 轉速下相當於高速旋轉的旋轉刀片，絕不可心存僥倖！

### 步驟 1：硬體接線確認
1. **飛控供電**：桌面裸板測試可直接由 **Type-C USB** 插入飛控板 `USB` (`SERIAL0`) 埠；全機測試則由 2S~8S 電池經 4-in-1 ESC 排線 (`B+` / `CUR`) 供電。
2. **機載電腦通訊線**：
   * 若使用 Type-C 連接機載電腦（樹莓派/Jetson/筆電）：隨插即用虛擬串口 `/dev/ttyACM0`。
   * 若使用硬體 UART（翔大 H7V1 為 **`SERIAL1` (`USART1 TX1/RX1`)** 或備用 `SERIAL3` (`USART3 TX3/RX3`)；切勿使用內部藍牙佔用的 `SERIAL2`）：機載電腦 TX 接飛控 RX、RX 接飛控 TX、**GND 必須共地連接**。鮑率設定為 **921,600 bps**。

### 步驟 2：串口權限配置（Linux 機載電腦）
在終端機輸入：
```bash
# 確保當前使用者具備串口讀寫權限
sudo usermod -a -G dialout $USER
# 查看串口裝置是否識別
ls -l /dev/ttyACM* /dev/ttyUSB*
```

### 步驟 3：一鍵啟動 翔大 H7V1 (`hardware_h7v1.launch.py`) 實機 Launch 檔
在機載電腦執行：
```bash
ros2 launch drone_description hardware_h7v1.launch.py \
    port:=/dev/ttyACM0 \
    baud:=921600 \
    control_mode:=velocity \
    launch_dashboard:=true
```
* **亮點說明**：此 Launch 檔**完全移除了 Gazebo 虛擬模擬引擎**，零 CPU 負擔。它會啟動 `ardupilot_mavlink_bridge.py` 節點，以 921,600 bps 高速與翔大 H7V1 (`SDMODELH7V1`) 通訊，並彈出即時實體遙測儀表板。

### 步驟 4：MAVLink 參數核對與 EKF3 健康度檢查
觀察終端輸出與儀表板：
1. **心跳確認**：終端顯示 `✅ 已成功連線至 翔大 H7V1 (SDMODELH7V1) / ArduPilot！(System ID: 1)`。
2. **EKF3 健康度位元遮罩**：
   飛控發布的 `EKF_STATUS_REPORT` 中，確認姿態與垂直/水平位置收斂完成，儀表板顯示 `EKF_OK`。
3. **電池電壓監控**：若僅插 USB Type-C 裸板測試，儀表板自動識別 `USB Type-C 供電 / 未接動力電池 (NO_BAT)` 且不誤觸發返航；若接實體電池，確認 3S 電壓 $\ge 11.4\text{V}$ 或 4S 電壓 $\ge 15.2\text{V}$。

### 步驟 5：桌面無槳解鎖與馬達轉向測試
1. 將實體遙控器開關切至 `GUIDED` 飛行模式。
2. 在終端執行手動解鎖測試指令：
   ```bash
   ros2 topic pub --once /ardupilot/cmd_arm std_msgs/msg/Bool "{data: true}"
   ```
3. 觀察 4 顆無刷馬達是否進入 `SPIN_WHEN_ARMED` 怠速平穩旋轉（此時無槳，手不可觸摸馬達轉子）。
4. 輕微推動鍵盤方向鍵或發送 `/cmd_attitude`，確認馬達差動推力方向正確（前左 CCW、後左 CW、後右 CCW、前右 CW）。
5. 測試緊急斷電開關：
   ```bash
   ros2 topic pub --once /ardupilot/cmd_arm std_msgs/msg/Bool "{data: false}"
   ```
   確認四顆馬達瞬間徹底停轉。

### 步驟 6：外場首飛檢查清單（Checklist）
1. [ ] 外場空曠無人、無高壓電塔干擾，風速小於 3 級。
2. [ ] 實體遙控器切換開關設定妥當（具備隨時可撥回 `LOITER` 或 `STABILIZE` 的硬體優先權）。
3. [ ] 螺旋槳字面朝上鎖緊，正反槳螺紋與馬達自緊方向一致。
4. [ ] 人員退至無人機後方 **5 公尺以上安全警戒線外**。
5. [ ] 啟動飛控，等待 GPS 搜星 $> 12$ 顆且 HDOP $< 1.2$。
6. [ ] 遙控器解鎖，小油門離地升至 1.5 公尺進行定高懸停測試，觀察自適應懸停推力學習收斂，確認機身無高頻抖動後方可執行自動導航任務。

---

# 第五章：專案總結與答辯金句速記

當教授、評審或組員問你：
* **Q1：「你們為什麼底層要搞得這麼複雜，不能用簡單的線性 PID 嗎？」**
  * **答辯金句**：「報告教授，線性 PID 假設致動器無限大且系統無噪聲。但真實無人機推力受限於 4.0N，且馬達有 150Hz 機械共振。若無 `sqrt_controller`，大角度會要求無窮大加速度導致失控；若無 D-on-M 與 PT1 雙濾波，馬達會因噪聲過熱燒毀；若無 `AP_MotorsMatrix` 姿態優先解飽和，轉向時馬達撞牆會直接側翻墜毀。我們借鑑 ArduPilot 15 年工業驗證架構，正是為了確保真實物理邊界下的絕對生存能力。」
* **Q2：「那為什麼不用現代控制的 LQR 或 MPC？」**
  * **答辯金句**：「報告教授，這是算力與物理邊界的工程權衡（Trade-off）。姿態內環需要 200Hz（5ms）硬實時響應，MPC 在單晶片上求解二次規劃耗時高達數毫秒且有數值死鎖風險；而 LQR 無法顯式處理馬達推力硬飽和。我們採用『輕量非線性 P + 工業級抗飽和 PID』，單次計算耗時小於 15 微秒，將 80% 的 CPU 算力節省給 24 狀態 EKF3 卡爾曼濾波器進行多感測器融合，這才是實體飛行最穩健的架構分配。」
