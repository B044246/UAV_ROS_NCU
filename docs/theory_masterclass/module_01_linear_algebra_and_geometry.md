# 模組一：空間幾何與線性代數直覺篇 (Linear Algebra & Spatial Geometry)

> 📌 **核心目標**：解構無人機在三維物理世界中的幾何旋轉本質，徹底搞懂向量空間、旋轉矩陣 $SO(3)$、四元數 (Quaternion) 與慣性特徵值對角化，消除對座標轉換的恐懼。

---

## 第 1 講：向量的本質、外積力矩與萬向節死鎖之殤

### 1.1 向量內積（投影）與外積（力矩）的物理實體感
在無人機控制中，我們無時無刻不在與向量打交道：
- **內積 (Dot Product, $\vec{a} \cdot \vec{b} = |\vec{a}| |\vec{b}| \cos\theta$)**：
  - **物理意義**：**「投影與有效做功」**。
  - 當無人機機身傾斜角度 $\theta$ 時，四顆螺旋槳產生的總推力向量 $\vec{T}$ 朝向機體天頂軸，它在地球垂直方向的有效升力分量，就是推力向量與重力反向單位向量的內積：
    $$F_{lift} = \vec{T} \cdot \vec{k}_{world} = T \cos\theta$$
  - 這正是 `mission_planner.py` 第 428 行中**「傾角推力補償 (Tilt Compensation)」**的數學由來：
    ```python
    tilt_factor = math.cos(self.cmd_pitch_smoothed) * math.cos(self.cmd_roll_smoothed)
    compensated_thrust = base_thrust / tilt_factor
    ```
- **外積 (Cross Product, $\vec{\tau} = \vec{r} \times \vec{F}$)**：
  - **物理意義**：**「旋轉力矩與槓桿效應」**。
  - 螺旋槳產生的推力 $\vec{F}$ 作用在機臂末端，機臂向量為 $\vec{r} = [x, y, z]^T$。根據右手定則，外積產生的向量 $\vec{\tau}$ 垂直於 $\vec{r}$ 與 $\vec{F}$ 所構成的平面，這個向量的大小就是力矩大小，方向就是機身旋轉軸！

---

### 1.2 歐拉角 (Euler Angles) 的幾何直覺與致命缺陷：萬向節死鎖 (Gimbal Lock)

日常生活中，我們用三個角度來描述飛機姿態：
- **Roll ($\phi$, 滾轉角)**：繞機頭前後軸旋轉。
- **Pitch ($\theta$, 俯仰角)**：繞機翼左右軸旋轉。
- **Yaw ($\psi$, 偏航角)**：繞垂直地面軸旋轉。

#### 什麼是萬向節死鎖？
當無人機以 **Pitch = +90°**（機頭垂直朝天）飛行時：
原本定義在水平面旋轉的 **Yaw 軸**，會恰好與旋轉機身的 **Roll 軸** 重合在同一條垂直線上！
此時，系統**瞬間失去了一個旋轉自由度**。在數學推導中，從歐拉角求姿態微分方程時，會出現分母為 $\cos\theta$：
$$\begin{bmatrix} \dot{\phi} \\ \dot{\theta} \\ \dot{\psi} \end{bmatrix} = \begin{bmatrix} 1 & \sin\phi \tan\theta & \cos\phi \tan\theta \\ 0 & \cos\phi & -\sin\phi \\ 0 & \sin\phi / \cos\theta & \cos\phi / \cos\theta \end{bmatrix} \begin{bmatrix} p \\ q \\ r \end{bmatrix}$$
當 $\theta \to \pm 90^\circ$ 時，$\tan\theta \to \infty$ 且 $\cos\theta \to 0$！
數值直接除以零（Division by Zero），引發**奇異點崩潰（Singularity）**！這就是為什麼在工業級飛控（PX4 / ArduPilot / ROS 2）中，內部運算**堅決禁止使用純歐拉角**的原因。

---

## 第 2 講：$SO(3)$ 旋轉矩陣與四大航太座標系轉換

### 2.1 特殊正交群 $SO(3)$ 的美麗幾何性質
一個旋轉矩陣 $R \in \mathbb{R}^{3 \times 3}$ 屬於特殊正交群 $SO(3)$，必須滿足兩條嚴苛定義：
1. **$R^T R = I$（正交性）**：矩陣的轉置就是它的逆矩陣 ($R^{-1} = R^T$)！這意味著求逆變換不需要耗費巨大算力高斯消去，只要轉置即可！
2. **$\det(R) = +1$（剛體手性保持）**：行列式為 $+1$ 保證了旋轉過程中**物體長度不變、角度不變、且不會發生鏡像反轉**。

---

### 2.2 座標系大混戰：ENU vs NED vs FRD
機器人開發中最容易讓人吐血的 Bug，90% 來自座標系弄反：

| 座標系名稱 | X 軸方向 | Y 軸方向 | Z 軸方向 | 使用者 |
| :--- | :--- | :--- | :--- | :--- |
| **ENU (世界系)** | 東方 (East) | 北方 (North) | 天空向上 (Up) | ROS 2 標準 (REP 103) |
| **NED (航空系)** | 北方 (North) | 東方 (East) | 地心向下 (Down) | ArduPilot / PX4 飛控內部 |
| **FRD (機體系)** | 機頭向前 (Forward) | 機身向右 (Right) | 機腹向下 (Down) | 飛控慣性量測單元 (IMU) |
| **FLU (機體系)** | 機頭向前 (Forward) | 機身向左 (Left) | 機頂向上 (Up) | ROS 2 機體標準 (`base_link`) |

#### 座標旋轉矩陣推導：
如果已知無人機航向角為 $\psi$（Yaw），從機體系速度 $[v_x^B, v_y^B]^T$ 轉為世界系速度 $[v_x^W, v_y^W]^T$ 的旋轉矩陣 $R_z(\psi)$ 為：
$$\begin{bmatrix} v_x^W \\ v_y^W \end{bmatrix} = \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} v_x^B \\ v_y^B \end{bmatrix}$$

這正是 [`mission_planner.py#L458`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L453-L460) 的真實代碼：
```python
raw_world_vx = raw_vx_body * cos_y - raw_vy_body * sin_y
raw_world_vy = raw_vx_body * sin_y + raw_vy_body * cos_y
```

---

## 第 3 講：四元數 (Quaternion) 的四維空間旋轉哲學

### 3.1 為什麼四元數能消滅萬向節死鎖？
四元數由愛爾蘭數學家哈密頓（Hamilton）在 1843 年發明。它不是在三維空間生硬地旋轉三次，而是**將三維旋轉看作四維超球面上的單次旋轉**！
一個單位四元數表示為：
$$q = [w, x, y, z]^T = [\cos(\theta / 2), \vec{u} \sin(\theta / 2)]^T$$
其中：
- $\vec{u} = [u_x, u_y, u_z]^T$ 是三維空間中的**任意旋轉軸單位向量**。
- $\theta$ 是繞該軸旋轉的**旋轉角度**。

因為任何旋轉都能被視為「繞某個軸旋轉一個角度（尤拉旋轉定理）」，所以四元數**完全不存在奇異點，絕不發生萬向節死鎖**！

---

### 3.2 四元數旋轉運算子與微分方程
將三維空間向量 $\vec{v}$ 透過四元數 $q$ 進行旋轉，採用三明治乘法公式：
$$v' = q \otimes v \otimes q^*$$
其中 $q^* = [w, -x, -y, -z]^T$ 為四元數共軛。

#### 飛控姿態更新核心：四元數微分方程
無人機陀螺儀（Gyroscope）量測到機體角速度向量 $\vec{\omega} = [p, q, r]^T$ 時，四元數的動態演化方程為：
$$\dot{q} = \frac{1}{2} q \otimes \begin{bmatrix} 0 \\ \vec{\omega} \end{bmatrix} = \frac{1}{2} \begin{bmatrix} -x & -y & -z \\ w & -z & y \\ z & w & -x \\ -y & x & w \end{bmatrix} \begin{bmatrix} p \\ q \\ r \end{bmatrix}$$
這行公式就是所有現代無人機飛控在 200Hz ~ 1000Hz 進行姿態積分時的核心！

---

### 3.3 傾斜-扭轉分解 (Tilt-Twist Separation: 推力向量與航向旋轉的幾何解耦)

在四軸無人機姿態控制中，直接使用李群 $SO(3)$ 上的「測地線四元數誤差 (Naive Geodesic Quaternion Error)」存在著隱蔽且致命的動力學缺陷。

#### 1. 樸素測地線四元數誤差的病態耦合 (The Pathology of Naive Quaternion Error)
設機體當前四元數為 $q$，期望姿態四元數為 $q_{\text{des}}$。傳統控制理論直接定義姿態誤差四元數為：
$$q_e = q^* \otimes q_{\text{des}} = [q_{e,w}, \vec{e}_{v}^T]^T$$
其對應的李代數旋轉向量誤差為 $\vec{\theta}_e = 2 \text{vec}(q_e) = 2 \vec{e}_v$。
若直接將此誤差饋入三軸 PID 控制器：
$$\vec{\tau} = K_p \vec{\theta}_e + K_d (\vec{\omega}_{\text{des}} - \vec{\omega})$$
**在多旋翼飛行器上會發生災難性後果！**
- **物理非對稱性**：四旋翼無人機的垂直推力向量 $\vec{T} = T \vec{z}_B$ 永遠綁定在機體 $Z$ 軸上。改變 Roll/Pitch 是「傾斜推力向量（Tilt）」，直接影響無人機在三維空間的水平加速度與垂直升力；而改變 Yaw 僅僅是「繞推力向量自轉（Twist）」，完全不改變空間合外力方向！
- **病態幾何現象**：當操作員下達一個急劇的 $180^\circ$ 偏航指令時，在 $SO(3)$ 超球面上的「最短路徑（Geodesic Path）」會誘使機身傾斜翻滾！因為三維空間中繞任意對角軸旋轉可能比單純純航向旋轉在測地線度量下「更短」，導致無人機在劇烈轉向時產生劇烈的非預期側傾（Spurious Tilt），垂直升力分量瞬間暴跌，造成掉高甚至失控炸機！

#### 2. Tilt-Twist 李代數嚴謹分解定理
為了解決此一病態現象，頂尖工業飛控（ArduPilot / PX4）採用 **Tilt-Twist 姿態幾何分解法**，將姿態流形 $SO(3)$ 解構為單位二維球面 $S^2$（推力向量傾斜流形）與一維圓周 $S^1$（航向旋轉群）：
$$q = q_{\text{tilt}} \otimes q_{\text{twist}}$$

- **步驟 1：萃取推力向量在世界慣性系的投影**  
  設世界垂直軸為 $\vec{e}_z = [0, 0, 1]^T$。當前機體天頂軸在世界系的向量為：
  $$\vec{v}_b = R(q) \vec{e}_z = \begin{bmatrix} 2(q_x q_z + q_w q_y) \\ 2(q_y q_z - q_w q_x) \\ q_w^2 - q_x^2 - q_y^2 + q_z^2 \end{bmatrix}$$
- **步驟 2：建構純傾斜四元數 $q_{\text{tilt}}$**  
  傾斜旋轉是將 $\vec{e}_z$ 旋轉至 $\vec{v}_b$ 的最短弧旋轉，其旋轉軸垂直於兩者平面 $\vec{u}_{\text{tilt}} = \frac{\vec{e}_z \times \vec{v}_b}{\|\vec{e}_z \times \vec{v}_b\|}$，旋轉角 $\cos\theta_{\text{tilt}} = \vec{e}_z \cdot \vec{v}_b$。利用半角公式封閉解為：
  $$q_{\text{tilt}} = \frac{1}{\sqrt{2(1 + \vec{e}_z \cdot \vec{v}_b)}} \begin{bmatrix} 1 + \vec{e}_z \cdot \vec{v}_b \\ -\vec{v}_{b,y} \\ \vec{v}_{b,x} \\ 0 \end{bmatrix}$$
- **步驟 3：反解純扭轉（航向）四元數 $q_{\text{twist}}$**  
  由群乘法性質，航向四元數嚴格約束於機體 $Z$ 軸：
  $$q_{\text{twist}} = q_{\text{tilt}}^* \otimes q = \begin{bmatrix} \cos(\psi / 2) \\ 0 \\ 0 \\ \sin(\psi / 2) \end{bmatrix}$$

#### 3. 兩階段控制與混控優先權防護 (Two-Stage Decoupled Control)
透過 Tilt-Twist 分解，控制迴圈被拆分為兩個幾何獨立的階段：
1. **第一階段（推力傾角主導）**：由外環位置/速度控制器計算出的期望加速度向量 $\vec{a}_{\text{des}}$，直接解析解算出推力傾斜向量 $\vec{z}_{B,\text{des}}$，完全不受當前航向誤差干擾。
2. **第二階段（航向平滑跟隨）**：航向角速度獨立運算，絕不倒灌至推力向量傾斜軸。

在專案代碼中：
- [`mission_planner.py#L793-L825`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L793-L825) 先將期望加速度透過機體航向投影解算出獨立的 `raw_pitch` 與 `raw_roll`，航向鎖定則由步驟 6 的 `target_yaw` 獨立閉環控制。
- [`ac_attitude_control.hpp#L137-L236`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp#L137-L236) 中的 `AP_MotorsMatrix` 動態混控，徹底實施「姿態優先於偏航（Roll/Pitch Priority over Yaw）」，在馬達推力達到上限時優先犧牲扭轉力矩（Twist），從物理上百分之百保障推力向量傾斜角（Tilt）與垂直升力的絕對穩定！

---

## 第 4 講：慣性矩陣 (Inertia Tensor) 與主慣性軸特徵值對角化

### 4.1 轉動慣量張量矩陣 $I_{3 \times 3}$
物體平移時的慣性是質量 $m$；物體旋轉時的慣性則是**轉動慣量張量矩陣 (Inertia Tensor)**：
$$I = \begin{bmatrix} I_{xx} & -I_{xy} & -I_{xz} \\ -I_{yx} & I_{yy} & -I_{yz} \\ -I_{zx} & -I_{zy} & I_{zz} \end{bmatrix}$$
- 對角線元素 $I_{xx}, I_{yy}, I_{zz}$ 代表繞各自軸旋轉的難易度。
- 非對角線元素（慣性積）$I_{xy}, I_{yz}$ 代表「旋轉時產生的離心交叉耦合」。例如：如果你繞 X 軸滾轉，非對角項會迫使機體同時產生繞 Y 軸的偏轉！

---

### 4.2 特徵值對角化 (Diagonalization) 的工程真諦
在我們的專案模型 `quadrotor.urdf.xacro` 第 18~22 行中：
```xml
<inertial>
    <mass value="${mass}"/>
    <inertia ixx="0.007" ixy="0.0" ixz="0.0"
             iyy="0.007" iyz="0.0"
             izz="0.013"/>
</inertial>
```
為什麼所有的非對角項 `ixy`, `ixz`, `iyz` 全部是 **0.0**？
這在線性代數上稱為**「矩陣對角化 (Diagonalization)」**：
透過特徵值分解：
$$I = V \Lambda V^{-1}$$
其中特徵向量矩陣 $V$ 就是無人機的**「主慣性軸 (Principal Axes of Inertia)」**。
因為四軸無人機的前後左右高度對稱，只要機體座標系的幾何中心與主慣性軸重合，**慣性積就全部歸零**！
這使得無人機的 Roll、Pitch、Yaw 動力學完全解耦，不會出現轉一個軸帶動另一個軸亂甩的混沌現象！
