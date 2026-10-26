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

這正是 `mission_planner.py` 第 195~201 行的真實代碼：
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
