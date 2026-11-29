# 🔄 工業級 8 態飛行有限狀態機與平滑起飛軌跡 (`flight_state_machine.md`)

> **所屬模組**：模組三 — 任務規劃與自主導航 (`docs/04_knowledge_base/03_mission_navigation/`)  
> **程式碼錨點**：[`mission_planner.py#L13-L23`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L13-L23) | [`mission_planner.py#L429-L502`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L429-L502) | [`mission_planner.py#L797-L865`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L797-L865)  
> **手冊對照**：[`boost_full_stack_manual.md`](../../01_manuals/boost_full_stack_manual.md)

---

## 1. 為什麼要用有限狀態機（FSM）取代散落的布林旗標？

早期導航程式常使用多個獨立布林旗標（如 `is_taking_off`、`is_landing`、`patrol_mode`、`rth_mode`），這會導致 $2^N$ 種狀態組合爆炸，容易出現「同時處於起飛與返航」的非法狀態。

[`FlightState`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L13-L22) 透過嚴格的單一列舉型別管理全機 8 種互斥狀態，並即時發布至 `/drone/flight_state`：

```mermaid
stateDiagram-v2
    [*] --> STANDBY
    STANDBY --> TAKEOFF : 收到 /odom 且 EKF 健康且已解鎖
    TAKEOFF --> HOVER : |z - target_z| < 0.15m 且 |vz| < 0.25m/s
    HOVER --> MANUAL : 收到鍵盤/遙控速度 > 0.05 m/s
    HOVER --> PATROL : 收到 PATROL 信標 (angular.y > 0.5)
    HOVER --> RTH : 收到 RTH 信標 (angular.y > 1.5)
    HOVER --> LANDING : 收到 LANDING 信標 (angular.y < -1.5)

    MANUAL --> HOVER : 鬆手急停
    PATROL --> HOVER : 中止巡航
    RTH --> HOVER : 抵達 Home 或中止
    LANDING --> TAKEOFF : 觸地後重新打舵 / GCS 起飛

    TAKEOFF --> EMERGENCY : /odom 逾時 (>1.0s) 或 EKF3 異常
    HOVER --> EMERGENCY : /odom 逾時 (>1.0s) 或 EKF3 異常
    MANUAL --> EMERGENCY : /odom 逾時 (>1.0s) 或 EKF3 異常
    PATROL --> EMERGENCY : /odom 逾時 (>1.0s) 或 EKF3 異常
    RTH --> EMERGENCY : /odom 逾時 (>1.0s) 或 EKF3 異常
    EMERGENCY --> HOVER : /odom 與 EKF3 恢復健康 (z >= 0.20m)
    EMERGENCY --> TAKEOFF : /odom 與 EKF3 恢復健康 (z < 0.20m)
```

### 8 大狀態職責定義

| 狀態 | 英文代號 | 核心行為與安全機制 |
| :---: | :--- | :--- |
| 0 | `STANDBY` | 地面待命，等待 `/odom` 連線、EKF3 收斂健康與解鎖 |
| 1 | `TAKEOFF` | 執行平滑斜坡高度參考軌跡 `z_ref(t)` 升空，並於 $z < 0.15\text{m}$ 鎖死水平傾角防翻車 |
| 2 | `HOVER` | 3D 定點定高懸停 + 航向角主動閉環鎖定（消除慢性偏航漂移） |
| 3 | `MANUAL` | 接收 `/teleop_cmd` 機體速度向量，經世界系旋轉與圍籬柔性煞車機動飛行 |
| 4 | `PATROL` | 結合 L1 航段導引沿 `patrol_waypoints` 自主巡航（支援 Mission Planner `PLAN` 上傳） |
| 5 | `RTH` | 一鍵自主返航至起飛原點 `(home_x, home_y, max(home_z, 2.0))` |
| 6 | `LANDING` | 鎖定當前水平座標，以 `landing_descend_rate`（0.5 m/s）垂直緩降，觸地（$z < 0.14\text{m}$）斷電歸零 |
| 7 | `EMERGENCY` | 看門狗逾時或 EKF3 失靈保護：機身回平（Roll=Pitch=0）、以 90% 懸停推力緩降，估算觸地或逾 5 秒強制上鎖斷電 |

---

## 2. 狀態切換的無擾動積分轉移（Bumpless Transfer）

在 [`transition_to()`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L429-L501) 中，本專案採用了比傳統「切換即歸零」更聰明的**邊界感知風場積分保持機制**：
- **若切換至 `EMERGENCY`**：立即清空水平速度積分器（`integral_vx = integral_vy = 0`），避免異常狀態下殘留傾角。
- **若切換至 `HOVER` / `RTH` / `PATROL` / `LANDING`**：
  - 預設保留 `wind_integral_retention = 85%` 的速度積分項，使機體在側風環境下切換航點或急停懸停時不會瞬間被風吹偏。
  - 若機體正好位於地理圍籬緩衝區（`safety_margin = 0.6m`）內，則依距離邊界比例 `boundary_scale = min_horiz_dist / safety_margin` 衰減暫態排斥積分，避免反彈過衝。

---

## 3. 平滑起飛高度軌跡生成器與地面防翻車保護

### 為什麼不能直接把 `target_z = 2.0m` 餵給高度 PID？
當無人機還在地面（$z = 0\text{m}$）時，若直接給予 $2.0\text{m}$ 階躍目標，巨大的高度誤差 $e_z = 2.0\text{m}$ 會瞬間讓高度 PID 推力打滿暴衝，產生劇烈高度過衝甚至翻機。

### 本專案的兩道防線（[`mission_planner.py#L800-L865`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L800-L865)）
1. **連續斜坡軌跡 `z_ref(t)`**：
   $$z_{\text{ref}}[k] = \min\!\left(z_{\text{target}},\; z_{\text{ref}}[k-1] + v_{\text{climb}} \cdot \Delta t\right)$$
   以 `takeoff_climb_rate = 1.2 m/s` 線性推進參考高度，徹底消除起飛階躍衝擊。
2. **地面防翻車保護（$z < 0.15\text{m}$ Gate）**：
   - 在離地高度低於 $0.15\text{m}$ 時，強制鎖定水平原點、清空水平積分器，並將目標 Roll / Pitch / YawRate 全部歸零（`angular.x = angular.y = angular.z = 0.0`），徹底杜絕起落架摩擦地面導致的「起飛側翻」。

---

## 🔗 延伸閱讀
- 下一篇：[`guidance_and_failsafe.md`](./guidance_and_failsafe.md) — L1 航段追蹤、3D 地理圍籬與里程計看門狗。
