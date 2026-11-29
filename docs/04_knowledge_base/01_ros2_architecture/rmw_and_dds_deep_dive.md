# 🌐 RMW 抽象層與 DDS 深度解剖 (`rmw_and_dds_deep_dive.md`)

> **所屬模組**：模組一 — ROS 2 通訊底層與系統架構 (`docs/04_knowledge_base/01_ros2_architecture/`)  
> **適用環境**：ROS 2 **Jazzy Jalisco** (`rmw_fastrtps_cpp` 預設)  
> **交叉索引**：搭配 [`ros2_foundations_and_project_architecture.md`](../../01_manuals/ros2_foundations_and_project_architecture.md#module-4qos-quality-of-service-與-dds-探索-ros_domain_id) 閱讀

---

## 1. RMW (ROS Middleware Interface)：避免廠商鎖定的純 C 介面

ROS 2 選擇以工業標準 **DDS (Data Distribution Service)** 作為底層通訊骨幹，但為了避免生態系被單一商業或開源廠商綁死（Vendor Lock-in），ROS 2 在 `rcl` 與底層通訊引擎之間設計了 **RMW 抽象層**。

RMW 定義了一套標準純 C API（`rmw/rmw.h`），包含 `rmw_init()`、`rmw_create_node()`、`rmw_create_publisher()`、`rmw_publish()`、`rmw_take()` 等。任何中間件只要實作這組介面，就能在不修改一行無人機 C++/Python 程式碼的前提下自由替換。

```mermaid
flowchart TB
    Rcl["rcl (ROS Client Core — C99)"]
    Rmw["RMW Interface (rmw/rmw.h 標準 C 介面)"]
    Fast["rmw_fastrtps_cpp<br/>(eProsima Fast DDS — Jazzy 預設)"]
    Cyclone["rmw_cyclonedds_cpp<br/>(Eclipse Cyclone DDS)"]
    Zenoh["rmw_zenoh_cpp<br/>(Eclipse Zenoh — 新一代邊緣/弱網協定)"]

    Rcl --> Rmw
    Rmw --> Fast
    Rmw --> Cyclone
    Rmw --> Zenoh
```

### 三大主流 RMW 實作評比

| RMW 實作 | 定位與狀態 | 核心優勢 | 潛在注意事項 |
| :--- | :--- | :--- | :--- |
| **`rmw_fastrtps_cpp`** | ROS 2 Jazzy 官方預設 | 功能最齊全、支援共享記憶體 (SHM)、DDS-Security 與高度可客製化 XML | 預設 XML 調優門檻較高；Wi-Fi 弱網環境下群播探索偶有抖動 |
| **`rmw_cyclonedds_cpp`** | Tier-1 社群口碑首選 | 程式碼精簡、記憶體佔用低、動態發現穩定，廣受多機集群採用 | 需額外 `apt install ros-jazzy-rmw-cyclonedds-cpp` |
| **`rmw_zenoh_cpp`** | 新世代輕量化通訊引擎 | 徹底消除 DDS 群播探索風暴，極度適合跨子網、多無人機 Wi-Fi 與雲端互連 | 透過 Zenoh Router 轉發，適合多機/弱網情境 |

### 免重新編譯動態切換 RMW
```bash
# 安裝 Cyclone DDS (以 ROS 2 Jazzy 為例)
sudo apt update && sudo apt install -y ros-jazzy-rmw-cyclonedds-cpp

# 動態切換底層中間件（無需重新 colcon build）
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run native_drone_core flight_controller_node

# 驗證目前生效的 RMW 引擎
ros2 doctor --report | grep middleware
```

---

## 2. DDS 核心哲學：以資料為中心與全域資料空間 (GDS)

與 ROS 1 的中央 `roscore`（Master-Slave 架構）不同，DDS 由國際物件管理組織（OMG）制定，核心哲學為 **Data-Centricity（以資料為中心）**：

- **全域資料空間（Global Data Space, GDS）**：所有節點共處於同一邏輯資料空間。發布者只需將強型別（IDL / CDR 序列化）的資料寫入 GDS；訂閱者只需宣告想讀取哪個 Topic 與型別，彼此完全不需硬編碼對方的 IP 或 Port。
- **去中心化（No Single Point of Failure）**：系統中不存在單點 Master。即使 `telemetry_dashboard` 或 `teleop_keyboard` 異常崩潰，飛控內環與導航節點之間的通訊依然完全不受影響。

---

## 3. RTPS 兩階段動態發現協議（Dynamic Discovery）

沒有 `roscore` 時，節點是如何自動找到彼此的？DDS 透過底層 **RTPS (Real-Time Publish-Subscribe)** 協定執行兩階段探索：

1. **SPDP（Simple Participant Discovery Protocol，參與者發現）**：
   - 新節點啟動後，週期性向知名 UDP 群播位址（如 `239.255.0.1`）的探索埠發送心跳宣告（Participant Announce）。
   - 同網段內的其他節點收到後互相記錄彼此的 IP 與 Unicast 埠。
2. **SEDP（Simple Endpoint Discovery Protocol，端點媒合）**：
   - 確認彼此存活後，雙方改以點對點 Unicast 交換所擁有的 Publisher / Subscriber 清單（包含 Topic 名稱、訊息型態、QoS 設定）。
   - 若 Topic 名稱、型態一致且 **QoS 相容**，即自動建立資料傳輸通道。

---

## 4. `ROS_DOMAIN_ID` 網段隔離與連接埠數學公式

在實驗室多人共用同一台 Wi-Fi 路由器時，若所有人都使用預設 `ROS_DOMAIN_ID=0`，SPDP 群播會讓隔壁組的 `/cmd_attitude` 直接控制你的無人機！

DDS 依據以下標準 RTPS 公式，將 `DOMAIN_ID`（建議範圍 `0 ~ 101`）映射至互不重疊的作業系統 UDP 連接埠：

$$\text{Discovery Multicast Port} = 7400 + 250 \times \text{DOMAIN\_ID} + 0$$
$$\text{Discovery Unicast Port} = 7400 + 250 \times \text{DOMAIN\_ID} + 10 + 2 \times \text{Participant\_ID}$$
$$\text{User Data Unicast Port} = 7400 + 250 \times \text{DOMAIN\_ID} + 11 + 2 \times \text{Participant\_ID}$$

### 實務隔離指令（ROS 2 Jazzy）
```bash
# 方式一：設定組別專屬 Domain ID（跨機協作且與他組隔離）
export ROS_DOMAIN_ID=13

# 方式二：純單機模擬，徹底禁止對外網發送 UDP 群播（Jazzy 推薦語法）
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

---

## 🔗 延伸閱讀
- 上一篇：[`transport_protocols_tcp_udp.md`](./transport_protocols_tcp_udp.md)
- 下一篇：[`qos_engineering_guide.md`](./qos_engineering_guide.md) — 掌握 Reliability、Durability、Depth 與避免話題「靜默斷聯」的相容性矩陣。
