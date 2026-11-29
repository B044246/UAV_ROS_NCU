# 🌍 世界坐標系解耦、中環速度 PID 與姿態反解 (`world_frame_decoupling.md`)

> **所屬模組**：模組二 — 飛控演算法與控制理論 (`docs/04_knowledge_base/02_flight_control/`)  
> **程式碼錨點**：[`mission_planner.py#L634-L664`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L634-L664) | [`mission_planner.py#L1003-L1135`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L1003-L1135)  
> **理論延伸**：[`module_01_linear_algebra_and_geometry.md#第-2-講`](../../theory_masterclass/module_01_linear_algebra_and_geometry.md) | [`AGENTS.md`](../../../AGENTS.md#二-專案核心架構與控制階層規範-flight-control-architecture)

---

## 1. 為什麼偏航旋轉會引起「橢圓進動與交叉耦合」？

依照 ROS **REP 103** 規範：
- **世界坐標系（World Frame）**：採用 **ENU**（$+X$ 東、$+Y$ 北、$+Z$ 天）。
- **機體坐標系（Body Frame, `base_link`）**：採用 **FLU**（$+X$ 機頭前、$+Y$ 機身左、$+Z$ 機頂上）。

Gazebo 的 `gz-sim-odometry-publisher-system` 與實體飛控橋接器 `ardupilot_mavlink_bridge.py` 發布的 `/odom` 具有關鍵特性：
- `pose.pose.position` 是 **World ENU** 座標；
- 但 `twist.twist.linear` 則是 **Body FLU (`base_link`)** 座標系下的線速度！

如果直接拿機體速度與世界座標位置誤差計算速度 PID，當無人機偏航角 $\psi \ne 0^\circ$（例如機頭轉了 $90^\circ$）時，X 與 Y 軸控制量會互相錯位，產生嚴重的 **90 度交叉耦合與發散橢圓軌跡（馬桶漩渦效應）**。

---

## 2. 雙向 $R_z(\psi)$ 旋轉解耦閉環

`mission_planner.py` 在輸入端與輸出端嚴格執行**成對的平面旋轉變換**：

### (A) 輸入端：機體速度 $\to$ 世界 ENU 速度（[`mission_planner.py#L654-L662`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L654-L662)）
$$\begin{bmatrix} v_x^W \\ v_y^W \end{bmatrix} = R_z(+\psi) \begin{bmatrix} v_x^B \\ v_y^B \end{bmatrix} = \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} v_x^B \\ v_y^B \end{bmatrix}$$

### (B) 輸出端：期望世界加速度 $\to$ 期望機體加速度（[`mission_planner.py#L1064-L1066`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L1064-L1066)）
$$\begin{bmatrix} a_{\text{des},x}^B \\ a_{\text{des},y}^B \end{bmatrix} = R_z(-\psi) \begin{bmatrix} a_{\text{des},x}^W \\ a_{\text{des},y}^W \end{bmatrix} = \begin{bmatrix} \cos\psi & \sin\psi \\ -\sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} a_{\text{des},x}^W \\ a_{\text{des},y}^W \end{bmatrix}$$

### (C) 動力學反解目標傾角與傾角推力補償（[`mission_planner.py#L1071-L1133`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L1071-L1133)）
1. **反解 Pitch 與 Roll**（最大傾角夾限 $\pm 12^\circ$，且經每步最大 $0.8^\circ$ 的 Slew Rate Limiter 平滑）：
   $$\theta_{\text{raw}} = \text{atan2}\!\left(a_{\text{des},x}^B,\; g\right), \qquad \phi_{\text{raw}} = \text{atan2}\!\left(-a_{\text{des},y}^B,\; g\right)$$
2. **傾角推力餘弦補償（防止前飛掉高）**：
   當機身傾斜時，垂直升力分量會縮減為 $T \cos\phi \cos\theta$。因此必須除以傾角因子（並設安全下限 `0.85` 防止大傾角推力暴衝）：
   $$T_{\text{comp}} = \frac{T_{\text{base}}}{\max\!\left(0.85,\; \cos\phi_{\text{cmd}} \cos\theta_{\text{cmd}}\right)}$$

---

## 3. 中環速度 PID 的三大工業級防禦機制

檢視 [`mission_planner.py#L1003-L1059`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L1003-L1059)（50Hz, $\Delta t = 0.02\text{s}$）：

1. **測量值微分（Derivative on Measurement, D-on-M）**：
   `raw_d_vx = -(self.current_vx - self.prev_vx) / self.dt`
   避免鍵盤突然打舵或航點瞬間切換時，期望速度階躍造成的微分衝擊。
2. **10Hz PT1 微分低通濾波**：
   以截止頻率 `vel_fltd_hz = 10.0` Hz 計算 $\alpha_v = \frac{\Delta t}{RC + \Delta t}$ 濾波微分項，消除速度噪聲。
3. **雙向條件抗積分飽和（Conditional Anti-Windup）與風場觀測器**：
   - 當預期加速度 $|a_{\text{pre}}| \ge a_{\max}$（`2.0 m/s²`）且誤差與飽和方向同號時（`err * a_pre > 0`），立刻凍結積分器累加。
   - 速度積分項 `integral_vx` / `integral_vy` 同時充當**定常側風干擾觀測器**，並在切換航點或懸停時保留 `wind_integral_retention = 85%`（詳見 [`flight_state_machine.md`](../03_mission_navigation/flight_state_machine.md)）。

---

## 🔗 延伸閱讀
- 上一篇：[`filtering_and_motor_mixer.md`](./filtering_and_motor_mixer.md)
- 進入模組三：[`flight_state_machine.md`](../03_mission_navigation/flight_state_machine.md) — 8 態有限狀態機與平滑起飛軌跡。
