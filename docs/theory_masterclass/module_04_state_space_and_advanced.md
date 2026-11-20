# 模組四：狀態空間與高階控制前瞻篇 (State-Space & Advanced Control)

> 📌 **核心目標**：掌握現代控制理論（狀態空間矩陣化）、解密擴展卡爾曼濾波 (EKF) 感測器姿態融合本質，並推導高階無人機 Minimum Snap 軌跡平滑演算法。

---

## 第 10 講：12 維狀態空間線性化方程 (State-Space Representation)

### 10.1 現代控制理論核心形式
古典控制理論（PID、傳遞函數）只能處理單輸入單輸出（SISO）系統；而無人機是一個具有高度耦合的多輸入多輸出（MIMO）系統。現代控制理論的核心武器是**狀態空間矩陣 (State-Space Formulation)**：
$$\dot{\vec{x}}(t) = A \vec{x}(t) + B \vec{u}(t)$$
$$\vec{y}(t) = C \vec{x}(t) + D \vec{u}(t)$$

其中：
- $\vec{x}(t)$：**系統狀態向量 (State Vector)**。
- $\vec{u}(t)$：**控制輸入向量 (Input Vector)**。
- $A$：**系統狀態矩陣 (System Matrix)**，決定無人機本體的固有物理動態演化。
- $B$：**輸入控制矩陣 (Control Matrix)**，決定推力與力矩如何推動狀態改變。

---

### 10.2 四軸無人機的 12 維狀態向量
無人機在三維物理世界中的完整狀態包含 12 個變數：
$$\vec{x} = [\underbrace{x, y, z}_{\text{三維位置}}, \underbrace{v_x, v_y, v_z}_{\text{三維速度}}, \underbrace{\phi, \theta, \psi}_{\text{姿態歐拉角}}, \underbrace{p, q, r}_{\text{三軸機體角速度}}]^T \in \mathbb{R}^{12}$$

控制輸入為 4 個量：
$$\vec{u} = [T, \tau_\phi, \tau_\theta, \tau_\psi]^T \in \mathbb{R}^4$$

---

### 10.3 懸停工作點附近的小偏差線性化 (Small-Angle Linearization)
在平穩懸停工作點（$\vec{x}_0 = \vec{0}, T_0 = mg$）附近，利用一階泰勒展開式（$\sin\theta \approx \theta, \cos\theta \approx 1$）：
1. **水平位置與速度動態**：
   $$\dot{x} = v_x, \quad \dot{v}_x = g \cdot \theta$$
   $$\dot{y} = v_y, \quad \dot{v}_y = -g \cdot \phi$$
2. **垂直升降動態**：
   $$\dot{z} = v_z, \quad \dot{v}_z = \frac{1}{m} \Delta T$$
3. **姿態旋轉動態**：
   $$\dot{\phi} = p, \quad \dot{p} = \frac{\tau_\phi}{I_{xx}}$$
   $$\dot{\theta} = q, \quad \dot{q} = \frac{\tau_\theta}{I_{yy}}$$
   $$\dot{\psi} = r, \quad \dot{r} = \frac{\tau_\psi}{I_{zz}}$$

這套漂亮的線性化系統矩陣，正是未來考完試後設計 **LQR (線性二次最佳調節器)** 或 **MPC (模型預測控制)** 的核心基石！

---

## 第 11 講：擴展卡爾曼濾波器 (EKF) 姿態融合的數學核心

在真實無人機（或物理模擬）中，我們如何知道無人機「現在到底是平的還是歪的」？

### 11.1 感測器的致命天性：互補的陰與陽
1. **三軸加速度計 (Accelerometer)**：
   - **優點**：量測地球重力向量 $\vec{g}$，**長期絕對準確，絕不飄移**！
   - **致命缺點**：極度敏感！螺旋槳切風與震動會產生巨大的高頻白噪聲。
2. **三軸陀螺儀 (Gyroscope)**：
   - **優點**：量測角速度 $[p, q, r]$，**短期幾毫秒內極其平滑、信噪比極高**！
   - **致命缺點**：微小的零偏（Bias）經過時間積分 $\int \omega dt$ 後，**角度會隨時間無止盡飄移發散**！

---

### 11.2 EKF 演算法的兩步神聖循環 (Predict & Update)

```mermaid
graph TD
    Start["初始狀態估計 x_hat[k-1], 協方差矩陣 P[k-1]"]
    
    subgraph Step1 ["第一步：預測步 (Prediction Step) - 陀螺儀高頻推進"]
        PredX["x_hat_minus = f(x_hat, u_gyro)"]
        PredP["P_minus = F * P * F^T + Q (不確定度擴大)"]
    end

    subgraph Step2 ["第二步：更新步 (Correction Step) - 加速度計/GPS修正"]
        Inno["創新量 y = z_meas - h(x_hat_minus)"]
        KGain["卡爾曼增益 K = P_minus * H^T * (H * P_minus * H^T + R)^-1"]
        UpdateX["最優狀態 x_hat = x_hat_minus + K * y"]
        UpdateP["P = (I - K * H) * P_minus (不確定度收斂)"]
    end

    Start --> Step1
    Step1 --> Step2
    Step2 -->|"進入下個時間步 [k+1]"| Start
```

- **狀態共變異數矩陣 $P$**：代表飛控對當前估計的「自信程度」。
- **過程雜訊協方差 $Q$**：代表物理模型的不確定度。
- **量測雜訊協方差 $R$**：代表感測器的雜訊強度。
- **卡爾曼增益 $K_k$**：就像天秤的砝碼。當震動大時，信任陀螺儀多一點；當時間久了，信任加速度計多一點。

在我們的專案中，`ardupilot_mavlink_bridge.py` 訂閱的正是 ArduPilot 內部 EKF3 解算完畢的極致純淨姿態！

---

### 11.3 ArduPilot EKF3 24 維誤差狀態卡爾曼濾波 (ES-EKF) 與健康度診斷

在航太與工業無人機領域，直接使用「全狀態卡爾曼濾波 (Total-State EKF)」會面臨四元數四維協方差奇異、非線性泰勒展開截斷誤差大等難題。ArduPilot 全面採用了現代機器人學中最頂尖的 **誤差狀態卡爾曼濾波 (Error-State Kalman Filter, ES-EKF)** 架構。

#### 1. 為什麼要使用 ES-EKF（間接卡爾曼濾波）？
ES-EKF 將無人機系統狀態拆解為兩部分：
$$\mathbf{x}_{\text{true}} = \hat{\mathbf{x}} \oplus \delta\mathbf{x}$$
1. **標稱名義狀態 (Nominal State, $\hat{\mathbf{x}}$)**：以 200Hz ~ 400Hz 的 IMU 高頻速率，直接將高動態非線性運動學微分方程積分推進。
2. **誤差狀態 (Error State, $\delta\mathbf{x}$)**：只代表「真實值與估計值之間的微小偏差」。由於誤差量始終在零點 $\mathbf{0}$ 附近波動，高階非線性項 $\mathcal{O}(\|\delta\mathbf{x}\|^2)$ 自然衰減為極小量，這使得一階線性化動態矩陣 $F$ 極其精準，且絕無奇異點！
3. **姿態四元數的最小化表示**：名義姿態使用 4 維單位四元數 $\hat{q}$ 描述，而姿態誤差則使用純三維旋轉向量 $\delta\boldsymbol{\theta} = [\delta\phi, \delta\theta, \delta\psi]^T \in \mathbb{R}^3$ 描述（$\delta q \approx [1, \frac{1}{2}\delta\boldsymbol{\theta}^T]^T$），徹底消除了四元數協方差矩陣降秩奇異的世紀難題！

#### 2. ArduPilot EKF3 24 維全狀態向量展開
ArduPilot 的 EKF3 核心維護著多達 24 個狀態變數，涵蓋從運動學到感測器微觀物理零偏的全方位估計：
$$\delta\mathbf{x} = \begin{bmatrix}
\delta\boldsymbol{\theta}_{3 \times 1} & \text{(1~3: 三軸姿態角度誤差 Roll, Pitch, Yaw)} \\
\delta\mathbf{v}_{3 \times 1} & \text{(4~6: 北東地 NED 三軸世界速度誤差 } v_N, v_E, v_D\text{)} \\
\delta\mathbf{p}_{3 \times 1} & \text{(7~9: 北東地 NED 三軸世界位置誤差 } p_N, p_E, p_D\text{)} \\
\delta\mathbf{b}_{g, 3 \times 1} & \text{(10~12: 三軸陀螺儀動態零偏誤差 Gyro Biases } b_{gx}, b_{gy}, b_{gz}\text{)} \\
\delta\mathbf{b}_{a, 3 \times 1} & \text{(13~15: 三軸加速度計動態零偏誤差 Accel Biases } b_{ax}, b_{ay}, b_{az}\text{)} \\
\delta\mathbf{m}_{E, 3 \times 1} & \text{(16~18: 地球磁場 NED 參考分量誤差 } B_N, B_E, B_D\text{)} \\
\delta\mathbf{m}_{B, 3 \times 1} & \text{(19~21: 機體殘餘軟鐵/硬鐵動態磁干擾偏差 } m_{Bx}, m_{By}, m_{Bz}\text{)} \\
\delta\mathbf{w}_{2 \times 1} & \text{(22~23: 二維水平常規風場速度 Wind Velocity } w_N, w_E\text{)} \\
\delta s_{\text{terrain}} & \text{(24: 地形跟隨對地高度/雷達測高縮放係數偏差)}
\end{bmatrix}^T \in \mathbb{R}^{24}$$

#### 3. 連續時間誤差動態傳播方程 (Continuous-Time Error Dynamics)
在兩次感測器更新之間，誤差協方差矩陣 $P$ 依照連續李代數動力學微分矩陣 $F_c$ 演化：
$$\dot{P} = F_c P + P F_c^T + Q_c$$
其中核心狀態轉移物理方程為：
1. **姿態誤差演化**：
   $$\dot{\delta\boldsymbol{\theta}} = -[\hat{\boldsymbol{\omega}}_\times] \delta\boldsymbol{\theta} - \delta\mathbf{b}_g - \mathbf{w}_g$$
2. **速度誤差演化（重力與加速度投影耦合）**：
   $$\dot{\delta\mathbf{v}} = -R(\hat{q}) [\hat{\mathbf{a}}_\times] \delta\boldsymbol{\theta} - R(\hat{q}) \delta\mathbf{b}_a - R(\hat{q}) \mathbf{w}_a$$
   注意項 $-R(\hat{q}) [\hat{\mathbf{a}}_\times] \delta\boldsymbol{\theta}$！當姿態估計存在微小傾斜 $\delta\boldsymbol{\theta}$ 時，螺旋槳推力與重力會瞬間投射出偽加速度，直接驅動速度誤差發散！EKF 就是透過這項交叉耦合，利用加速度計反向修正姿態零偏。
3. **位置誤差演化**：
   $$\dot{\delta\mathbf{p}} = \delta\mathbf{v}$$

#### 4. MAVLink `EKF_STATUS_REPORT` 診斷位元遮罩與安全閘門
在專案中，ROS 2 節點如何確保底層 EKF3 處於健康收斂狀態？
ArduPilot 透過 MAVLink 週期性發布 `#193 EKF_STATUS_REPORT`，其核心欄位 `flags` 定義了精密的診斷位元遮罩（Bitmask）：

| 位元值 (Hex / Dec) | 旗標名稱 | 意義說明 | 本專案安全要求 |
| :--- | :--- | :--- | :--- |
| **`0x01` (1)** | `EKF_ATTITUDE` | 姿態四元數與角速度估計已完全收斂 | **必須為 1 (True)** |
| **`0x02` (2)** | `EKF_VELOCITY_HORIZ` | 水平 (North/East) 速度估計有效 | 建議有效 |
| **`0x04` (4)** | `EKF_VELOCITY_VERT` | 垂直 (Down) 速度估計有效 | **垂直通道滿足其一** |
| **`0x08` (8)** | `EKF_POS_HORIZ_REL` | 水平相對原點位置估測有效 | 巡航輔助 |
| **`0x10` (16)** | `EKF_POS_HORIZ_ABS` | 水平絕對經緯度坐標估測有效 | GPS 定位輔助 |
| **`0x20` (32)** | `EKF_POS_VERT_ABS` | 垂直絕對高度估測有效 (氣壓/測距儀) | **垂直通道滿足其一** |
| **`0x80` (128)** | `EKF_CONST_POS_MODE` | 恆定位置模式 (所有外部導航丟失，已失效) | **嚴格禁止 (必須為 0)** |
| **`0x400` (1024)** | `EKF_UNINITIALIZED` | EKF 內部濾波器尚未初始化完成 | **嚴格禁止 (必須為 0)** |

專案在 [`ardupilot_mavlink_bridge.py#L196-L213`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L196-L213) 中嚴格封裝了診斷邏輯：
```python
@staticmethod
def evaluate_ekf_health(flags: int) -> bool:
    attitude_ok = bool(flags & 0x01)
    vert_ok = bool(flags & 0x20) or bool(flags & 0x04)
    const_pos_mode = bool(flags & 0x80)
    uninitialized = bool(flags & 0x400)
    return attitude_ok and vert_ok and (not const_pos_mode) and (not uninitialized)
```
只有在此函數傳回 `True` 時，ROS 2 網橋才會向 `/ardupilot/ekf_healthy` 發布 `True`，上層 `mission_planner.py` 才獲准執行自主起飛、巡航與返航，徹底扼殺帶病起飛與 EKF 發散墜機的風險！

---

## 第 12 講：Minimum Snap 軌跡平滑演算法

### 12.1 為什麼一般路徑點導航飛行會一頓一頓的？
在傳統導航中，直接給定航點 A、B、C，速度會是折線狀。
位置（Position）對時間連續微分的物理量依序為：
1. **一階微分**：速度 (Velocity, $\vec{v}$)
2. **二階微分**：加速度 (Acceleration, $\vec{a} = \dot{\vec{v}}$)
3. **三階微分**：加加速度 / 衝度 (Jerk, $\vec{j} = \ddot{\vec{v}}$)
4. **四階微分**：**加加加速度 (Snap, $\vec{s} = \vec{v}^{(3)}$)**

---

### 12.2 為什麼無人機必須最小化 Snap（而不是最小化加速度）？
根據我們在模組二推導的動力學：
$$\text{推力 } T \propto \text{加速度 } a$$
$$\text{姿態角 } \theta \propto \text{水平加速度 } a_x$$
$$\text{角速度 } \omega \propto \text{姿態角微分 } \dot{\theta} \propto \text{Jerk } j$$
$$\text{角加速度 } \alpha \propto \text{力矩 } \tau \propto \text{馬達電壓輸入 } u \propto \text{Snap } s$$

**這是一個震撼的結論！**
**四軸無人機馬達轉速的即時變化率，直接正比於軌跡的「四階微分 Snap」！**
如果一條軌跡的 Snap 不連續或無限大，馬達必須瞬間加速到無窮大，這會造成機身劇烈抖動、電壓暴跌、機架震顫。

#### 最佳化問題求解：
頂尖無人機軌跡規劃（如 MIT、UPenn、ETH Zurich）一律採用最小化 Snap 泛函：
$$\min_{c_i} \int_0^T \|\vec{p}^{(4)}(t)\|^2 dt$$
將路徑表示為 7 次多項式（7th-order Polynomial）：
$$p(t) = c_0 + c_1 t + c_2 t^2 + c_3 t^3 + c_4 t^4 + c_5 t^5 + c_6 t^6 + c_7 t^7$$
透過二次規劃（QP, Quadratic Programming）求解係數 $c_i$，就能生成像老鷹滑翔一樣、姿態過渡無比順暢的特斯拉式優雅軌跡！
