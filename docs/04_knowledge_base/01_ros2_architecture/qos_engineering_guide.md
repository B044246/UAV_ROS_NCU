# 🎛️ 無人機 QoS (Quality of Service) 工程調優指南 (`qos_engineering_guide.md`)

> **所屬模組**：模組一 — ROS 2 通訊底層與系統架構 (`docs/04_knowledge_base/01_ros2_architecture/`)  
> **適用環境**：ROS 2 **Jazzy Jalisco** (`D:\uav_ros_ncu`)  
> **程式碼錨點**：[`native_flight_controller.cpp#L17-L38`](../../../src/native_drone_core/src/native_flight_controller.cpp#L17-L38) | [`mission_planner.py#L70-L87`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L70-L87)

---

## 1. 為什麼預設的 `depth=10` 不足以應付真實無人機？

檢視專案目前的發布與訂閱寫法（例如 [`native_flight_controller.cpp#L25-L26`](../../../src/native_drone_core/src/native_flight_controller.cpp#L25-L26) 與 [`mission_planner.py#L71-L82`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L71-L82)）：
```cpp
odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10, std::bind(&NativeFlightController::odom_callback, this, _1));
```
僅傳入整數 `10` 時，ROS 2 會套用預設設定檔：**`KeepLast(10) + RELIABLE + VOLATILE`**。
在單機本機模擬中這通常能順利運作；但一旦進入**實機 Wi-Fi 傳輸、高頻 LiDAR/相機掛載或高負載運算**，就必須依據訊號特性精準調優四大核心 QoS 策略。

---

## 2. 四大核心 QoS 策略與無人機場景對照

| QoS 策略 | 核心選項 | 物理與通訊意義 | 無人機實務對應 |
| :--- | :--- | :--- | :--- |
| **Reliability**<br/>(可靠性) | `RELIABLE`<br/>`BEST_EFFORT` | `RELIABLE` 透過 RTPS NACK/Heartbeat 保證重傳；<br/>`BEST_EFFORT` 掉包直接放棄，零阻塞 | **解鎖/上鎖** (`/ardupilot/cmd_arm`)、航點上傳 $\to$ `RELIABLE`<br/>**高頻里程計/IMU/相機** (`/odom`, `/imu/data`, `/camera/image_raw`) $\to$ `BEST_EFFORT` |
| **Durability**<br/>(持久性) | `VOLATILE`<br/>`TRANSIENT_LOCAL` | `VOLATILE` 不保留歷史；<br/>`TRANSIENT_LOCAL` 為「遲到訂閱者」自動補發最新快取 | **即時姿態/馬達指令** $\to$ `VOLATILE`<br/>**靜態 TF (`/tf_static`)、URDF (`/robot_description`)、圍籬邊界與當前上鎖狀態** $\to$ `TRANSIENT_LOCAL` |
| **History & Depth**<br/>(歷史佇列) | `KEEP_LAST(N)`<br/>`KEEP_ALL` | 控制接收端緩衝佇列最多保留幾筆未處理樣本 | **飛控內環感測器** 建議 `KEEP_LAST(1)` 杜絕緩衝膨脹；<br/>**離散事件指令** 建議 `KEEP_LAST(10)` |
| **Deadline / Liveliness**<br/>(截止時間/活性) | 自訂週期（如 `50ms`） | 若超過指定時間未收到新訊息或心跳，立刻觸發異常回呼 | 作為底層 **硬即時 Watchdog**，輔助現有 `mission_planner.py` 的 1.0 秒軟體看門狗 |

---

## 3. 防緩衝膨脹（Anti-Buffer Bloat）：為何內環 `Depth=1` 至關重要？

假設飛控內環某次計算短暫忙碌，而 `/odom` 訂閱佇列設為 `Depth=10`。當 CPU 恢復空閒時，佇列中已堆積了過去 $100\text{ms}$ 內的 10 筆舊里程計。若控制器依序消化這 10 筆過期資料，將產生嚴重的**相位延遲（Phase Delay）**，直接破壞閉環穩定度。

將高頻感測器訂閱改為 **`KeepLast(1)`**，可確保每次回呼讀到的**永遠是當下最新的一幀狀態**，自動覆寫無用的歷史殘留。

---

## 4. ⚠️ 經典踩坑：QoS 相容性相剋矩陣（Rx/Tx Compatibility）

DDS 遵循 **Request vs. Offered** 法則：**訂閱方（Subscriber）要求的品質不能高於發布方（Publisher）所提供的品質**，否則兩端會**靜默斷聯**（`ros2 topic list` 看得到，但回呼永遠不觸發！）。

### Reliability 相容性矩陣

| Publisher (Offered) \ Subscriber (Requested) | `BEST_EFFORT` | `RELIABLE` |
| :--- | :---: | :---: |
| **`BEST_EFFORT`** (如真實光達/深度相機) | ✅ 相容 | ❌ **不相容（靜默無資料！）** |
| **`RELIABLE`** | ✅ 相容 | ✅ 相容 |

### Durability 相容性矩陣

| Publisher (Offered) \ Subscriber (Requested) | `VOLATILE` | `TRANSIENT_LOCAL` |
| :--- | :---: | :---: |
| **`VOLATILE`** | ✅ 相容 | ❌ **不相容（靜默無資料！）** |
| **`TRANSIENT_LOCAL`** | ✅ 相容 | ✅ 相容 |

> [!TIP]
> **一秒診斷 QoS 不相容的 CLI 指令**：
> ```bash
> ros2 topic info /odom --verbose
> ```
> 檢查輸出中 Publisher 與 Subscriber 的 `Reliability` 與 `Durability` 是否相容。若要臨時用終端機監看 `SensorDataQoS` 話題，請加上：
> ```bash
> ros2 topic echo /scan --qos-profile sensor_data
> ```

---

## 5. 工業級無人機 QoS 實戰程式碼樣板

### C++ (`rclcpp`) — 高頻姿態感測器訂閱樣板
```cpp
// 適用於 100Hz/200Hz /odom 或 /imu/data（對接實機 SensorDataQoS 時零風險）
rclcpp::QoS sensor_qos(rclcpp::KeepLast(1));
sensor_qos.best_effort();
sensor_qos.durability_volatile();

odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", sensor_qos,
    std::bind(&NativeFlightController::odom_callback, this, std::placeholders::_1));
```

### Python (`rclpy`) — 關鍵安全指令發布樣板
```python
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

# 適用於 /ardupilot/cmd_arm 或地理圍籬狀態（保證到達 + 遲到節點可讀最新狀態）
safety_cmd_qos = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
self.arm_pub = self.create_publisher(Bool, '/ardupilot/cmd_arm', safety_cmd_qos)
```

---

## 🔗 延伸閱讀
- 端到端系統總覽：[`ros2_foundations_and_project_architecture.md`](../../01_manuals/ros2_foundations_and_project_architecture.md)
- 進入模組二：[`attitude_control_and_pd.md`](../02_flight_control/attitude_control_and_pd.md) — 拆解收到 `/odom` 後的四元數解算與內環 PD 控制。
