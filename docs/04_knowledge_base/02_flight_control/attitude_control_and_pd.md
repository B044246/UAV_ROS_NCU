# 🧭 姿態解算與內環 PD 控制數學模型 (`attitude_control_and_pd.md`)

> **所屬模組**：模組二 — 飛控演算法與控制理論 (`docs/04_knowledge_base/02_flight_control/`)  
> **程式碼錨點**：[`native_flight_controller.cpp#L65-L72`](../../../src/native_drone_core/src/native_flight_controller.cpp#L65-L72) | [`native_flight_controller.cpp#L105-L144`](../../../src/native_drone_core/src/native_flight_controller.cpp#L105-L144)  
> **理論延伸**：進階 ArduPilot 200Hz `sqrt_controller` + `AC_PID` 串級架構見 [`module_03_control_theory_and_pid.md`](../../theory_masterclass/module_03_control_theory_and_pid.md) 與 [`boost_full_stack_manual.md`](../../01_manuals/boost_full_stack_manual.md)

---

## 1. 四元數轉尤拉角（Quaternion $\to$ Z-Y-X Euler Angles）與奇異點防護

ROS 2 `/odom`（`nav_msgs/msg/Odometry`）使用單位四元數 $q = [w, x, y, z]^T$（滿足 $w^2 + x^2 + y^2 + z^2 = 1$）表示機體姿態，以徹底避免旋轉運算時的萬向節死鎖（Gimbal Lock）。

在內環控制器 [`native_flight_controller.cpp#L105-L123`](../../../src/native_drone_core/src/native_flight_controller.cpp#L105-L123) 中，為計算 Roll ($\phi$)、Pitch ($\theta$)、Yaw ($\psi$) 誤差，將四元數反解為 Z-Y-X 內旋尤拉角：

$$\phi = \text{atan2}\!\left(2(wx + yz),\; 1 - 2(x^2 + y^2)\right)$$

$$\theta = \begin{cases} \text{copysign}\!\left(\frac{\pi}{2},\; \sin\theta\right), & |\sin\theta| \ge 1.0 \\ \arcsin\big(2(wy - zx)\big), & |\sin\theta| < 1.0 \end{cases}$$

$$\psi = \text{atan2}\!\left(2(wz + xy),\; 1 - 2(y^2 + z^2)\right)$$

### 工程防護細節（奇異點與浮點數誤差處理）
- 由於數值積分或四元數歸一化誤差，`sinp = 2.0 * (q.w * q.y - q.z * q.x)` 在俯仰角接近 $\pm 90^\circ$ 時可能微幅超出 $[-1.0, 1.0]$（例如 `1.0000001`）。
- 若直接傳入 `std::asin(sinp)` 將產生 **`NaN`**，進而瞬間污染四顆馬達的推力指令。
- 程式碼透過 `(std::abs(sinp) >= 1.0) ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp)` 安全夾限，徹底杜絕 `NaN` 崩潰。

---

## 2. 100Hz 內環姿態 PD 控制律

在 [`native_flight_controller.cpp#L137-L143`](../../../src/native_drone_core/src/native_flight_controller.cpp#L137-L143) 中，Roll 與 Pitch 採用**角度比例 + 測量角速度阻尼（P-on-Error, D-on-Measurement）**架構，而 Yaw 採角速度比例追蹤：

$$e_\phi = \phi_{\text{target}} - \phi_{\text{curr}}, \qquad e_\theta = \theta_{\text{target}} - \theta_{\text{curr}}$$

$$\tau_\phi = \text{clamp}\!\left(K_{p,\phi}\, e_\phi - K_{d,\phi}\, \tilde{p},\; -1.5,\; 1.5\right)$$

$$\tau_\theta = \text{clamp}\!\left(K_{p,\theta}\, e_\theta - K_{d,\theta}\, \tilde{q},\; -1.5,\; 1.5\right)$$

$$\tau_\psi = \text{clamp}\!\left(K_{p,\dot{\psi}}\, (\dot{\psi}_{\text{target}} - \tilde{r}),\; -0.8,\; 0.8\right)$$

其中 $\tilde{p}, \tilde{q}, \tilde{r}$ 為經過一階低通濾波的機體角速度（詳見 [`filtering_and_motor_mixer.md`](./filtering_and_motor_mixer.md)）。

### 為何使用 $-K_d \dot{\theta}$ 而非 $K_d \dot{e}_\theta$？
當上層 `mission_planner` 突然下達新的目標傾角 $\theta_{\text{target}}$ 時，目標階躍會使 $\dot{e}_\theta = \dot{\theta}_{\text{target}} - \dot{\theta}$ 瞬間爆出極大的脈衝（**微分衝擊 Derivative Kick**）。直接對實際測量角速度取負阻尼 $-K_d \tilde{q}$，既能提供完全相同的物理阻尼效果，又能在指令切換時保持馬達力矩平滑。

---

## 3. 參數增益矩陣與機型對照

[`native_flight_controller.cpp#L65-L71`](../../../src/native_drone_core/src/native_flight_controller.cpp#L65-L71) 專為 **0.70 kg 基準四軸** 校正的內環常數如下：

| 參數變數 | 預設值 | 物理意義與工程角色 |
| :--- | :---: | :--- |
| `kp_roll_` / `kp_pitch_` | `2.2` | 姿態剛度（Stiffness）：決定傾角回正速度與自然頻率 $\omega_n = \sqrt{K_p / I}$ |
| `kd_roll_` / `kd_pitch_` | `0.22` | 阻尼係數（Damping）：決定阻尼比 $\zeta = \frac{K_d}{2\sqrt{K_p I}}$，抑制過衝振盪 |
| `kp_yaw_rate_` | `0.8` | 偏航角速度追蹤增益（因螺旋槳反扭矩權威遠小於升力力矩，輸出夾限在 $\pm 0.8$） |
| `mot_spin_min_` | `0.05` | 最小怠速推力下限（N），確保空中任何姿態下馬達不致完全停轉失控 |

> [!NOTE]
> **雙飛控架構對照**：
> - `native_drone_core` (`native_flight_controller.cpp`) 為 **100Hz 教學與基準對照組**（純單環 PD + 解飽和混控）。
> - `ardupilot_drone_core` (`ac_attitude_control.hpp`) 為 **200Hz 主力工業級飛控**，將角度環升級為非線性 `sqrt_controller`，角速度內環升級為含 20Hz PT1 濾波、前饋（AFF）與條件抗飽和的 `AC_PID`。

---

## 🔗 延伸閱讀
- 下一篇：[`filtering_and_motor_mixer.md`](./filtering_and_motor_mixer.md) — PT1 濾波器離散化推導與姿態優先解飽和混控矩陣。
- 理論深造：[`module_01_linear_algebra_and_geometry.md`](../../theory_masterclass/module_01_linear_algebra_and_geometry.md)
