# 模組二：四軸無人機非線性動力學篇 (Nonlinear Quadrotor Dynamics)

> 📌 **核心目標**：從牛頓第二運動定律與尤拉旋轉定律出發，推導四軸飛行器的 6 自由度非線性微分方程，揭示陀螺力矩項的物理本質，並徹底搞懂 `AP_MotorsMatrix` 姿態優先解飽和演算法。

---

## 第 5 講：牛頓-尤拉運動方程式 (Newton-Euler Formulation)

四軸無人機是一個具有 **6 個自由度 (6-DOF: 3 個位置平移 + 3 個姿態旋轉)**，但只有 **4 個獨立輸入控制量 (4 顆螺旋槳推力)** 的典型**欠驅動非線性系統 (Under-Actuated System)**。

```mermaid
flowchart LR
    Thrust["4 顆螺旋槳推力 [T0, T1, T2, T3]"]
    Mixer["混控分配矩陣 (Motor Mixer)"]
    Forces["合外力 F_total & 力矩 tau"]
    TransDyn["平移動力學 (Newton)<br/>m * p_ddot = R * F_z - m * g"]
    RotDyn["旋轉動力學 (Euler)<br/>I * w_dot + w x (I * w) = tau"]
    State["12 維全狀態量 [x, y, z, vx, vy, vz, q0..q3, p, q, r]"]

    Thrust --> Mixer
    Mixer --> Forces
    Forces --> TransDyn
    Forces --> RotDyn
    TransDyn --> State
    RotDyn --> State
```

---

### 5.1 平移動力學 (Translational Dynamics)
在世界慣性座標系 (World ENU Frame) 下，根據牛頓第二定律：
$$m \ddot{\vec{p}} = R_{B}^W \begin{bmatrix} 0 \\ 0 \\ T \end{bmatrix} - \begin{bmatrix} 0 \\ 0 \\ m g \end{bmatrix} - D \dot{\vec{p}}$$

其中：
- $m$：機身總質量（本專案設定為 $0.70\text{ kg}$）。
- $\vec{p} = [x, y, z]^T$：世界系下的無人機三維位置。
- $R_B^W$：從機體系到世界系的旋轉矩陣。
- $T = \sum_{i=0}^3 T_i$：四顆馬達產生的總升力大小（沿機體 $+Z$ 軸）。
- $g = 9.80665\text{ m/s}^2$：重力加速度。
- $D$：空氣阻力係數對角矩陣（低速懸停通常可忽略）。

#### 💡 欠驅動的物理本質：
注意看上面的方程式！總推力永遠只能朝著機體的**垂直方向**噴射。
無人機**沒有任何側面推進器**！那它要如何實現水平前後、左右平移？
唯一的辦法是**「歪頭（傾斜機身）」**：
透過旋轉矩陣 $R_B^W$，將垂直推力的一部分投影到水平面，產生水平加速度：
$$\ddot{x} \approx g \cdot \theta \quad (\text{Pitch }), \quad \ddot{y} \approx -g \cdot \phi \quad (\text{Roll })$$
這正是 [`mission_planner.py#L802`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L800-L807) 中，**為什麼要用加速度除以重力反解姿態角**的根本數學原理：
```python
raw_pitch = math.atan2(a_des_body_x, self.gravity)
raw_roll  = math.atan2(-a_des_body_y, self.gravity)
```

---

### 5.2 旋轉動力學 (Rotational Dynamics)
在機體座標系 (Body Frame) 下，根據尤拉旋轉運動定律：
$$I \dot{\vec{\omega}} + \vec{\omega} \times (I \vec{\omega}) + \vec{\tau}_{gyro} = \vec{\tau}$$

其中：
- $I = \text{diag}(I_{xx}, I_{yy}, I_{zz})$：主慣性軸張量矩陣。
- $\vec{\omega} = [p, q, r]^T$：機體三個軸的角速度（Roll Rate, Pitch Rate, Yaw Rate）。
- $\vec{\tau} = [\tau_\phi, \tau_\theta, \tau_\psi]^T$：螺旋槳產生的滾轉、俯仰、偏航總力矩。
- $\vec{\tau}_{gyro} = \sum_{i=1}^4 J_r (\vec{\omega} \times \vec{b}_z) (-1)^i \Omega_i$：螺旋槳高速旋轉產生的陀螺力矩項。

#### 為什麼高速旋轉時會出現交叉耦合？
注意項 $\vec{\omega} \times (I \vec{\omega})$！如果展開它：
$$\dot{p} = \frac{\tau_\phi}{I_{xx}} - \frac{I_{zz} - I_{yy}}{I_{xx}} q r$$
$$\dot{q} = \frac{\tau_\theta}{I_{yy}} - \frac{I_{xx} - I_{zz}}{I_{yy}} p r$$
$$\dot{r} = \frac{\tau_\psi}{I_{zz}} - \frac{I_{yy} - I_{xx}}{I_{zz}} p q$$
當無人機正在高速旋轉（例如偏航角速度 $r$ 很大時），俯仰角速度 $q$ 會直接透過非線性項耦合到滾轉軸 $\dot{p}$！如果不加以控制，無人機會在大轉彎時發生非預期的姿態側翻。

---

## 第 6 講：旋翼空氣動力學與混控解飽和 (AP_MotorsMatrix)

### 6.1 螺旋槳升力與反扭矩物理模型
螺旋槳在空氣中旋轉時：
1. **升力模型 (Thrust)**：與轉速平方成正比：
   $$T_i = C_T \cdot \omega_i^2$$
2. **反扭矩模型 (Drag Torque)**：由空氣阻力產生，方向與旋轉方向相反：
   $$Q_i = C_Q \cdot \omega_i^2$$

在標準 Quad-X 構型中，相鄰馬達旋轉方向相反（對角馬達同向），使得平穩懸停時反扭矩互相抵消：
- **rotor_0 (前左)**: CCW (逆時針)
- **rotor_1 (後左)**: CW (順時針)
- **rotor_2 (後右)**: CCW (逆時針)
- **rotor_3 (前右)**: CW (順時針)

---

### 6.2 混控映射矩陣 (Quad-X Mixer Matrix)
由 4 顆馬達推力求解總推力與三軸力矩的關係為：
$$\begin{bmatrix} T \\ \tau_\phi \\ \tau_\theta \\ \tau_\psi \end{bmatrix} = \begin{bmatrix} 1 & 1 & 1 & 1 \\ l/\sqrt{2} & l/\sqrt{2} & -l/\sqrt{2} & -l/\sqrt{2} \\ -l/\sqrt{2} & l/\sqrt{2} & l/\sqrt{2} & -l/\sqrt{2} \\ c & -c & c & -c \end{bmatrix} \begin{bmatrix} T_0 \\ T_1 \\ T_2 \\ T_3 \end{bmatrix}$$

其中 $l$ 為機臂長度，$c$ 為力矩升力比係數。

---

### 6.3 工業級靈魂：ArduPilot `AP_MotorsMatrix` 姿態優先解飽和演算法
這是專案原始碼中最高深、最精彩的部分！位於 `ac_attitude_control.hpp` 第 137~236 行。

#### 傳統樸素混控的致命盲點：
如果操作員同時推滿油門（推力滿載），又發出劇烈的打舵旋轉指令（Yaw），這時所需的馬達輸出會超過單顆馬達的最大推力上限 $T_{\max} = 4.0\text{ N}$！
若直接暴力截斷（Clamp），無人機的水平滾轉/俯仰力矩會瞬間變形，導致**直接在空中失控翻滾墜機**！

#### ArduPilot 的工業解法：動態優先級解飽和 (Priority Desaturation)
演算法分為三步執行：

```mermaid
graph TD
    In["輸入: 總推力 T, Roll力矩, Pitch力矩, Yaw力矩"]
    Step1["步驟 1: 保留 15% 油門餘裕 (Throttle Headroom)<br/>Base_Thrust = min(T/4, Max_Thrust * 0.85)"]
    Step2["步驟 2: 注入 Roll 與 Pitch 力矩<br/>若觸碰 0 或上限，整體等比例縮放 rp_scale<br/>(絕對保證機身水平姿態穩定)"]
    Step3["步驟 3: 偏航次要注入 (Yaw Priority Secondary)<br/>計算剩餘推力空間 room_up 與 room_down<br/>若空間不足，嚴格裁減 Yaw 力矩！"]
    Out["輸出: 4 顆馬達安全推力 [T0, T1, T2, T3]"]

    In --> Step1 --> Step2 --> Step3 --> Out
```

1. **第一優先權：留有餘裕 (Headroom)**
   - 基準推力最多只能佔最大推力的 85%，永遠保留 15% 的馬力作為隨時修正姿態的「救命餘裕」。
2. **第二優先權：姿態優先 (Roll/Pitch Priority)**
   - 優先保證機身不翻車。如果力矩過大，依比例均勻縮小 Roll 和 Pitch，絕對不破壞姿態平衡。
3. **第三優先權：偏航靠邊站 (Yaw Sacrifice)**
   - 在姿態力矩分配完畢後，只用剩餘的推力空間去滿足偏航需求。
   - **如果推力不夠轉向怎麼辦？ArduPilot 會毫不猶豫地「犧牲轉向速度」，強行壓低偏航力矩，換取無人機絕對不墜機！**

這就是為什麼真實世界的工業無人機能在狂風暴雨中猛打舵依然穩如泰山的終極秘密！

---

### 6.4 地面效應空氣動力學 (Ground Effect Aerodynamics) 與自適應門檻 ($z > 0.40\text{m}$ Gate)

無人機在緊貼地面飛行時，其受到的空氣動力學環境與開闊高空有著天壤之別。

#### 1. 旋翼地面效應的物理本質 (Ground Effect Aerodynamics)
當旋翼接近剛性地面時（通常在離地高度 $z < 2R \sim 4R$，其中 $R$ 為螺旋槳半徑，本專案旋翼半徑 $R \approx 0.10\text{m}$，對應臨界高度約 $0.40\text{m}$）：
- **下洗氣流受阻與誘導速度下降**：螺旋槳向下高速噴射的下洗氣流（Downwash Slipstream）撞擊不可穿透的地面，氣流被迫向四周放射狀散開，在旋翼下方形成高壓氣墊。
- **有效攻角增加與升力暴增**：地面邊界條件大幅抑制了旋翼平面的誘導速度（Induced Velocity $v_i$），進而減小了氣流相對葉片的誘導下洗角，使得螺旋槳翼型剖面的「有效攻角 $\alpha_{\text{eff}}$」顯著增大。
- **Cheeseman & Bennett 經典升力增益公式**：
  $$\frac{T_{\text{IGE}}}{T_{\text{OGE}}} = \frac{1}{1 - \left( \frac{R}{4z} \right)^2}$$
  其中 $T_{\text{IGE}}$ 為地面效應內升力（In Ground Effect），$T_{\text{OGE}}$ 為自由空域升力（Out of Ground Effect）。
  在 $z = 0.15\text{m}$ 時，螺旋槳僅需約 $80\% \sim 85\%$ 的自由空域轉速即可產生平衡自重的推力！

#### 2. 地面紊流與氣墊滾翻陷阱 (Ground Vortex Cushion & Dynamic Instabilities)
地面效應並不是免費的午餐。伴隨升力增加的，是極度混亂的渦流邊界層：
1. **環形地面渦（Ground Vortex）**：螺旋槳邊緣氣流在地面反彈後重新捲入旋翼吸力面，形成環狀回流渦，引發強烈的低頻氣流脈動與機身「踩在彈簧墊上」的無規則彈跳（Ground Bouncing）。
2. **不對稱氣墊側傾（Asymmetric Tip-over）**：若起飛時稍微歪斜，一側旋翼先進入地面效應產生更大升力，會瞬間放大側翻力矩，導致機身直接在地面打滾炸槳。

#### 3. 為什麼 `HoverThrustLearner` 必須嚴格設置 `z > 0.40m` 學習門檻？
專案原始碼中，自適應懸停推力學習器位於 [`ac_attitude_control.hpp#L324-L342`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L324-L342)：
```cpp
// 僅在空中準穩態懸停條件下更新估測值
if (z > 0.40 &&
    std::abs(vz) < 0.15 &&
    std::abs(az) < 0.50 &&
    std::abs(roll) < 0.18 &&
    std::abs(pitch) < 0.18)
{
    double alpha = dt / (tau_ + dt);
    double instant_hover_est = applied_vertical_thrust - (mass_est * az);
    ...
    learned_hover_ += alpha * (instant_hover_est - learned_hover_);
}
```

**若將 `z > 0.40` 條件移除，會引發什麼致命災難？**
- **模型污染連鎖反應 (Parameter Contamination Cascade)**：
  若在離地 $z = 0.20\text{m}$ 處允許學習器更新，學習器會發現「只要 $5.5\text{ N}$ 就能維持垂直平衡」，並誤以為整架無人機非常輕或螺旋槳效率奇高，因而將基準懸停推力 $T_{\text{hover}}$ 線上調低至 $5.5\text{ N}$。
- **脫離地效瞬間的斷崖式下墜 (Out-of-Ground-Effect Stall)**：
  當無人機隨後爬升超過 $0.40\text{m}$ 進入自由空域（OGE）時，地效氣墊瞬間消失，維持懸停重力所需的真實推力回到 $mg = 6.86\text{ N}$。但控制器此時仍採用污染後的 $5.5\text{ N}$ 基準，垂直前饋推力出現 $1.36\text{ N}$ 的巨大虧空！垂直 PID 積分器根本來不及補充，飛機會在空中瞬間失速下墜，猛烈砸回地面！
- **結論**：設定 `z > 0.40m`（超過 $4R$ 邊界層）是徹底隔離地面效應氣動干擾、保證自由空間推力學習絕對純淨的唯一可靠工程防線。

#### 4. `AP_SpoolStateMachine` 與地面保護防線的深層協同
- **軟啟動狀態機隔離**：在 [`ac_attitude_control.hpp#L238-L289`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L238-L289) 中，馬達經歷 `SHUT_DOWN -> SPIN_WHEN_ARMED -> SPOOLING_UP -> THROTTLE_UNLIMITED` 的平滑過渡，在地面怠速時嚴格限制在 `MOT_SPIN_MIN`（約 $0.03\text{N}$），消除地面大推力紊流起旋。
- **上層起飛接地死區保護**：[`mission_planner.py#L609-L633`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L609-L633) 實施 $z < 0.15\text{m}$ 地面保護：鎖定水平原點、傾角強行歸零、清空速度積分器，並透過平滑斜坡 $z_{\text{ref}}(t)$ 推進，徹底消除衝出地面效應時的姿態擾動與階躍震盪！

