# 🛰️ L1 幾何航段導引、3D 空間圍籬與看門狗保護 (`guidance_and_failsafe.md`)

> **所屬模組**：模組三 — 任務規劃與自主導航 (`docs/04_knowledge_base/03_mission_navigation/`)  
> **程式碼錨點**：[`mission_planner.py#L286-L346`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L286-L346) | [`mission_planner.py#L715-L791`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L715-L791) | [`mission_planner.py#L957-L966`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L957-L966)  
> **理論延伸**：[`module_03_control_theory_and_pid.md#94`](../../theory_masterclass/module_03_control_theory_and_pid.md)

---

## 1. L1 / Carrot-Chasing 非線性航段軌跡追蹤

若只做簡單的「點對點 P 控制」（直接朝終點 $B$ 飛），在側風干擾下無人機會飛出明顯的弧線漂移，偏離預設直線走廊。

[`compute_l1_carrot_velocity()`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L286-L346) 實作了航太級 **L1 / 追胡蘿蔔（Carrot-Chasing）幾何導引律**：

### 演算法四步驟
給定航段起點 $A = (x_A, y_A)$、終點 $B = (x_B, y_B)$ 與當前位置 $P = (x, y)$：

1. **航段單位方向向量與正交投影**：
   $$\hat{u} = \frac{B - A}{\|B - A\|}, \qquad s_{\text{proj}} = \text{clamp}\!\left((P - A) \cdot \hat{u},\; 0,\; \|B - A\|\right)$$
2. **橫向偏航距誤差（Cross-Track Error, XTE）**：
   $$\text{XTE} = \left|(x - x_A)(-u_y) + (y - y_A)(u_x)\right|$$
3. **自適應動態前瞻距離（Adaptive Lookahead）**：
   當偏離航線較遠（$\text{XTE}$ 較大）時，自動縮短前瞻距離以更積極拉回航線：
   $$L_{\text{eff}} = \max\!\left(0.30,\; L_{\text{base}} - 0.5 \cdot \min(\text{XTE},\; L_{\text{base}})\right)$$
   其中預設 `l1_lookahead_dist = 0.90 m`。
4. **虛擬胡蘿蔔目標點 $P_{\text{carrot}}$ 與牽引速度**：
   $$P_{\text{carrot}} = A + \min\!\left(\|B - A\|,\; s_{\text{proj}} + L_{\text{eff}}\right)\hat{u}$$
   以接近終點自動減速的速率 $v_{\text{des}} = \min(v_{\max},\; K_{p,\text{pos}} \cdot d_{\text{to\_end}})$ 沿 $P_{\text{carrot}} - P$ 方向輸出世界系期望速度 $(v_x^W, v_y^W)$，並透過 `/drone/nav_metrics` 即時廣播 `XTE` 與剩餘距離供儀表板繪圖。

---

## 2. 6 方位空間感知與 3D 柔性地理圍籬（Software Spatial Geofence）

為防止室內或模擬場地撞牆，[`mission_planner.py#L168-L176`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L168-L176) 與 [`update_spatial_perception()`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L715-L728) 建構了軟體 3D 邊界盒（預設 $X, Y \in [-4.0, +4.0]\text{m}$，$Z \in [0.35, 6.0]\text{m}$，可動態透過 `fence_radius`、`fence_alt_max` 熱更新）：

- **即時 6 方位測距**：每 20ms 計算 `[d_front, d_back, d_left, d_right, d_top, d_bottom]` 並發布至 `/drone/spatial_sensors`。
- **邊界柔性排斥煞車（Soft Braking）**（[`mission_planner.py#L957-L966`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L957-L966)）：
  在手動模式（`MANUAL`）下，當無人機距離任意邊界小於緩衝區 `safety_margin = 0.6 m` 且指令仍朝牆面推進時，依線性比例衰減外推速度：
  $$v_{\text{cmd}} \leftarrow v_{\text{cmd}} \cdot \frac{d_{\text{wall}}}{0.6}$$
  確保機體平滑減速停在虛擬牆前，同時仍允許操作員往反方向脫離邊界。
- **航點安全夾限**：所有來自外部 GCS（`/drone/goto_pose`、`/drone/patrol_waypoints`）的目標座標皆自動向內縮減 $0.3\text{m}$ 夾限，杜絕誤點圍欄外座標。

---

## 3. 雙重看門狗失效保護（Odom Watchdog & EKF3 Failsafe）

在 [`control_loop()`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L755-L791) 的步驟 0，每次迴圈都會執行最高優先級的健康度檢查：

| 觸發條件 | 預設門檻 | 保護動作 |
| :--- | :---: | :--- |
| **里程計逾時** (`elapsed_since_odom`) | `odom_timeout_sec = 1.0s` | 立即切換至 `EMERGENCY` |
| **飛控 EKF3 失靈** (`/ardupilot/ekf_healthy == False`) | 即時事件觸發 | 立即切換至 `EMERGENCY` |

### 斷線後如何避免「高度凍結導致永遠不降落」？
當 `/odom` 徹底中斷時，`self.current_z` 會凍結在斷線前的最後高度。若直接拿 `current_z` 判斷是否觸地，無人機將永遠維持推力。
因此本專案使用**開環時間外推估算剩餘高度**：
$$\hat{z}_{\text{rem}}(t) = \max\!\left(0.0,\; z_{\text{last}} - v_{\text{descend}} \cdot \Delta t_{\text{emerg}}\right)$$
只要 $\hat{z}_{\text{rem}} > 0.15\text{m}$ 且未超過 `emergency_max_descent_sec = 5.0s`，就維持機身水平並以 `0.90 * hover_thrust` 緩降；一旦估算觸地或超時，立刻將推力歸零並向 `/ardupilot/cmd_arm` 發送 `False` 強制上鎖斷電！

---

## 🔗 延伸閱讀
- 上一篇：[`flight_state_machine.md`](./flight_state_machine.md)
- 進入模組四：[`wsl2_gpu_acceleration_guide.md`](../04_simulation_and_env/wsl2_gpu_acceleration_guide.md) — WSL2 + Docker 雙顯卡硬體加速與 Gazebo 渲染 SOP。
