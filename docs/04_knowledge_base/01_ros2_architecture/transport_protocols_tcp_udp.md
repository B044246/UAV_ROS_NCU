# ⚡ 傳輸層協定之爭：TCP vs. UDP 與共享記憶體 (`transport_protocols_tcp_udp.md`)

> **所屬模組**：模組一 — ROS 2 通訊底層與系統架構 (`docs/04_knowledge_base/01_ros2_architecture/`)  
> **適用環境**：ROS 2 **Jazzy Jalisco** + Gazebo Harmonic (`D:\uav_ros_ncu`)  
> **程式碼錨點**：[`sim.launch.py#L47-L65`](../../../src/drone_description/launch/sim.launch.py#L47-L65) (`/odom` 與馬達推力高頻串流)

---

## 1. 核心命題：為什麼即時飛控反而怕「可靠」的 TCP？

初學網路程式設計時，我們常認為「TCP 保證資料不漏接、順序不亂，一定比 UDP 好」。
但在 **100Hz / 200Hz 四軸無人機即時閉環控制** 中，這是一個可能導致墜機的危險迷思：

> **即時控制系統黃金法則**：
> **「過期的姿態數據不是慢一點的資料，而是有毒的垃圾（Late data is garbage data）。」**

### TCP 與 UDP 的傳輸本質對比

| 比較項目 | TCP (Transmission Control Protocol) | UDP (User Datagram Protocol) |
| :--- | :--- | :--- |
| **連線建立** | 面向連線（三次交握 3-Way Handshake） | 無連線（直接送出資料報 Datagram） |
| **封包標頭開銷** | 20 ~ 60 Bytes | 僅 **8 Bytes** |
| **可靠性與重傳** | 強制 ACK 確認、超時重傳、滑動視窗 | 不重傳、無確認（可靠性交由上層 RTPS/QoS 彈性決定） |
| **順序保證** | 嚴格循序遞送（依 Sequence Number 排隊） | 不保證順序 |
| **壅塞控制** | 遇到掉包會主動降速（慢啟動 / 壅塞避免） | 無壅塞控制，以發布者頻率穩定輸出 |

---

## 2. 機器人學的惡夢：隊頭阻塞（Head-of-Line Blocking, HoL）

假設 Gazebo 模擬器（或實機飛控）正以 **100Hz（週期 $T = 10\text{ms}$）** 透過 `/odom` 發布無人機姿態角給 [`native_flight_controller.cpp`](../../../src/native_drone_core/src/native_flight_controller.cpp)：

```mermaid
sequenceDiagram
    participant Tx as 感測器 / Gazebo (100Hz)
    participant Net as 無線網路 / Socket Buffer
    participant Rx as C++ 飛控內環

    Note over Tx,Rx: ❌ 情境 A：使用 TCP (發生 HoL 隊頭阻塞)
    Tx->>Rx: Frame #1 (t=0ms) ✅ 正常抵達
    Tx--xNet: Frame #2 (t=10ms) ❌ 空中掉包！
    Tx->>Net: Frame #3 (t=20ms) ⏸️ 抵達但被 OS 扣留排隊
    Tx->>Net: Frame #4 (t=30ms) ⏸️ 抵達但被 OS 扣留排隊
    Note over Rx: 飛控盲飛 30ms~60ms，等待 Frame #2 重傳！
    Tx->>Rx: 重傳 Frame #2 + 瞬間傾倒 #3, #4 (t=50ms) 💥 過期數據湧入導致 D-term 暴衝翻機

    Note over Tx,Rx: ✅ 情境 B：使用 UDP + Best-Effort (DDS 預設感測器流)
    Tx->>Rx: Frame #1 (t=0ms) ✅ 正常抵達
    Tx--xNet: Frame #2 (t=10ms) ❌ 掉包即丟棄
    Tx->>Rx: Frame #3 (t=20ms) ✅ 立刻取得最新姿態，控制迴圈平穩收斂
```

### 控制學延遲數學對比
設網路往返延遲為 $RTT$，重傳逾時為 $T_{\text{RTO}}$：
$$T_{\text{delay, UDP}} \approx \frac{RTT}{2} \quad \text{vs.} \quad T_{\text{delay, TCP (on drop)}} \ge T_{\text{RTO}} + RTT$$

在控制系統頻域分析中，純時間延遲 $\tau$ 會在頻率 $\omega$ 處引入額外的**相位落後（Phase Lag）**：
$$\Delta \phi(\omega) = -\omega \cdot \tau \text{ (rad)}$$

當 TCP 因掉包引入 $\tau = 50\text{ms}$ 延遲時，在系統穿越頻率 $\omega_c = 15\text{ rad/s}$ 處，相位裕度會瞬間被吃掉 $\Delta \phi = 15 \times 0.05 = 0.75\text{ rad} \approx 43^\circ$，直接把原本穩定的四軸推入自激振盪甚至翻覆！

---

## 3. 本機零拷貝主力：Shared Memory (SHM) 共享記憶體

在我們的單機 WSL2 / Docker 模擬環境中，Gazebo、`ros_gz_bridge`、`ardupilot_flight_controller` 與 `mission_planner` 全數運行在同一台 Linux 核心上。

ROS 2 的底層 DDS（Fast-DDS / Cyclone-DDS）會自動偵測發布者與訂閱者是否位於**同一主機**：
1. **同主機跨進程**：優先啟用 **Shared Memory (SHM)**（透過 Linux `/dev/shm` 記憶體映射），延遲可壓低至**數十微秒等級**，不經過網路卡與 TCP/IP 協定棧。
   - 這也是為什麼 [`.devcontainer/devcontainer.json`](../../../.devcontainer/devcontainer.json#L18-L19) 中必須開啟 `--ipc=host` 與 `--net=host`，確保容器內各進程能共享 `/dev/shm` 與主機網路堆疊。
2. **跨主機（機載電腦 $\leftrightarrow$ 地面站 Wi-Fi）**：自動切換為 **UDP Unicast / Multicast**。
3. **何時才考慮 TCP？**：僅在跨公網（WAN）穿透防火牆、雲端日誌/地圖大檔案回傳，或完全不支援 UDP 多播的嚴格企業網段時，才會透過 DDS TCP Transport 或 Zenoh Router 轉發。

---

## 🔗 延伸閱讀
- 上一篇：[`client_libraries_and_executors.md`](./client_libraries_and_executors.md)
- 下一篇：[`rmw_and_dds_deep_dive.md`](./rmw_and_dds_deep_dive.md) — 了解 DDS 如何在 UDP 之上實現去中心化探索與彈性可靠傳輸。
