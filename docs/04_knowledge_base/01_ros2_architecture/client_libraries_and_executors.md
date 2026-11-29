# 🧱 Client Libraries 與 Executor 執行緒調度架構 (`client_libraries_and_executors.md`)

> **所屬模組**：模組一 — ROS 2 通訊底層與系統架構 (`docs/04_knowledge_base/01_ros2_architecture/`)  
> **適用環境**：ROS 2 **Jazzy Jalisco** + Gazebo Harmonic (`D:\uav_ros_ncu`)  
> **交叉索引**：搭配 [`ros2_foundations_and_project_architecture.md`](../../01_manuals/ros2_foundations_and_project_architecture.md#module-2computation-graphnode--executor--timer--spin) 閱讀  
> **程式碼錨點**：[`native_flight_controller.cpp#L13-L45`](../../../src/native_drone_core/src/native_flight_controller.cpp#L13-L45) | [`mission_planner.py#L44-L87`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L44-L87)

---

## 1. 為什麼 ROS 2 採用純 C 核心 `rcl` 的分層哲學？

在 ROS 1 時代，`roscpp`（C++）與 `rospy`（Python）是兩套完全獨立從頭撰寫的函式庫。這種設計造成嚴重的**跨語言行為分歧**：例如參數快取機制、名稱重映射、時間同步與執行緒行為在兩種語言中存在細微差異，且每支援一種新語言（Rust、C#、Java）就必須重寫整個通訊協定棧。

ROS 2 徹底重構為**三層抽象架構**：

```mermaid
flowchart TB
    subgraph App["應用層 (UAV_ROS_NCU)"]
        PyNode["mission_planner.py<br/>(Python 50Hz 外環導航)"]
        CppNode["native_flight_controller.cpp /<br/>ardupilot_flight_controller_node.cpp<br/>(C++ 100Hz/200Hz 內環飛控)"]
    end

    subgraph ClientLib["語言綁定層 (Client Libraries)"]
        Rclpy["rclpy<br/>(Python C-API / GIL 管理)"]
        Rclcpp["rclcpp<br/>(C++17 / RAII / 智慧指標)"]
    end

    Rcl["rcl (ROS Client Library — 純 C99 核心)<br/>節點生命週期 / Timer / Clock / Parameter / Graph Guard"]
    Rmw["rmw (ROS Middleware Interface — 純 C 抽象層)<br/>Fast-DDS / Cyclone-DDS / Zenoh"]

    PyNode --> Rclpy
    CppNode --> Rclcpp
    Rclpy --> Rcl
    Rclcpp --> Rcl
    Rcl --> Rmw
```

### `rcl` 純 C 核心帶來的三大工程優勢
1. **行為 100% 一致性**：節點命名解析、時鐘切換（`use_sim_time`）、參數宣告與回呼邏輯集中於 `rcl`，消除語言間的隱性 Bug。
2. **極低的新語言移植成本**：任何支援 C-FFI 的語言（如 `rclrs` Rust、`rclnodejs` TypeScript）僅需封裝 `rcl` 函式即可享有完整的 ROS 2 生態能力。
3. **明確的記憶體邊界**：`rcl` 以標準 C Allocator 介面管理記憶體，使 C++ 端得以進一步導入自訂靜態配置器以滿足硬即時（Hard Real-Time）需求。

---

## 2. `rclcpp` vs. `rclpy`：為何無人機必須 C++ 與 Python 混用？

本專案將控制任務明確切分為 **C++ 內環** 與 **Python 外環**，這不是個人偏好，而是由作業系統排程與語言執行期特性決定的架構必然：

| 比較維度 | `rclcpp` (C++17) | `rclpy` (Python 3) |
| :--- | :--- | :--- |
| **本專案節點** | `native_flight_controller` (100Hz)<br/>`ardupilot_flight_controller` (200Hz) | `mission_planner` (50Hz)<br/>`ardupilot_mavlink_bridge`、`teleop_keyboard` |
| **記憶體管理** | RAII + `std::shared_ptr` / `std::unique_ptr`，控制迴圈內可達 **Zero Dynamic Allocation** | 引用計數 + 週期性垃圾回收（GC Pause），可能產生數毫秒不可預期抖動 |
| **並發瓶頸** | 原生 OS 執行緒（`std::thread`），無全域鎖 | 受限於 **Python GIL (Global Interpreter Lock)**，CPU 密集運算無法真正多核平行 |
| **時間確定性** | **極高**（Jitter 通常 $< 0.5\text{ms}$），適合高頻率角速度閉環 | **中等**（適合 10Hz~50Hz 任務狀態機、航點運算與橋接） |
| **開發與迭代速度** | 需 `colcon build` 重新編譯 CMake | 搭配 `--symlink-install` 修改即生效，調參與狀態機重構極快 |

### 專案原始碼對照
- **C++ 100Hz 內環定時器**（[`native_flight_controller.cpp#L40-L43`](../../../src/native_drone_core/src/native_flight_controller.cpp#L40-L43)）：
  ```cpp
  // 設定 100Hz 的內環控制頻率 (10ms)
  timer_ = this->create_wall_timer(
      std::chrono::milliseconds(10),
      std::bind(&NativeFlightController::control_loop, this));
  ```
- **Python 50Hz 外環任務排程**（[`mission_planner.py#L225-L227`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py#L225-L227)）：
  ```python
  # 控制主迴圈 (50Hz 定時器，週期 dt = 0.02s)
  self.dt = 0.02
  self.timer = self.create_timer(self.dt, self.control_loop)
  ```

---

## 3. Executor（執行器）與 Callback Groups 調度機制

在 ROS 2 中，`Node` 本身**不持有任何執行緒**，它只是註冊 Publisher、Subscriber、Timer、Service 的容器。真正從底層 `rcl_wait()` 撈取就緒事件並派發執行回呼函式的核心引擎稱為 **Executor**。

### 3.1 `SingleThreadedExecutor` vs. `MultiThreadedExecutor`
- **`SingleThreadedExecutor`（`rclcpp::spin(node)` / `rclpy.spin(node)` 預設值）**：
  - 單一執行緒依序輪詢所有 Timer 與 Subscription 回呼。
  - **優點**：完全不需要 `std::mutex` 鎖保護成員變數（如 `current_roll_`、`target_thrust_`），零競爭條件（Race Condition）。
  - **風險**：**任何單一回呼阻塞都會拖垮整個節點！** 例如在回呼內呼叫同步 `time.sleep()` 或 `spin_until_future_complete()` 會直接造成死鎖或飛控掉幀。
- **`MultiThreadedExecutor` + `CallbackGroup`**：
  - `MutuallyExclusiveCallbackGroup`：同組內的回呼仍嚴格互斥（同一時間最多一個在跑）。
  - `ReentrantCallbackGroup`：允許同組回呼在多執行緒中同時併發執行（需自行加鎖保護共享狀態）。

> [!TIP]
> **實戰鐵律（對應 `sim_mavlink_gcs_bridge.py`）**：
> 在單執行緒回呼內發送 ROS 2 Service 請求時，**嚴禁**呼叫 `rclpy.spin_until_future_complete()`（會導致 Executor 自我卡死）。必須使用非同步 `client.call_async(req)` 搭配 `future.add_done_callback(...)`。

---

## 4. 零拷貝傳輸與進程內通訊（Intra-Process Communication）

在 C++ (`rclcpp`) 中，若兩個高頻節點（例如感測器估測與飛控內環）被編譯為 **Composable Nodes** 並載入同一個進程容器（`component_container`）：
1. 發布端使用 `std::unique_ptr<MsgT>` 呼叫 `pub->publish(std::move(msg))`。
2. 系統直接傳遞記憶體指標所有權，**完全跳過 CDR 序列化、反序列化與網路堆疊拷貝**。
3. 針對跨進程但同主機的高頻傳輸，ROS 2 亦支援 **`rclcpp::LoanedMessage`**，直接向底層 DDS 共享記憶體池借用緩衝區（Zero-Copy Shared Memory）。

---

## 🔗 延伸閱讀
- 下一篇：[`transport_protocols_tcp_udp.md`](./transport_protocols_tcp_udp.md) — 深入探討 TCP 隊頭阻塞與無人機 UDP/SHM 傳輸取捨。
- 進階實戰：[`rmw_and_dds_deep_dive.md`](./rmw_and_dds_deep_dive.md) — RMW 抽象層與 DDS 探索機制。
