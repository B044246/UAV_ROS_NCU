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
這正是 `mission_planner.py` 第 390~391 行中，**為什麼要用加速度除以重力反解姿態角**的根本數學原理：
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
