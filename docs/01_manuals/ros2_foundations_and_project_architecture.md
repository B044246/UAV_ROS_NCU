# 🧭 ROS 2 Jazzy 核心基礎與 `UAV_ROS_NCU` 系統架構全書 (`ros2_foundations_and_project_architecture.md`)

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控與空間感知專題）  
> **ROS 2 發行版**：ROS 2 **Jazzy Jalisco**（Ubuntu 24.04）+ **Gazebo Harmonic**  
> **目標實機**：台灣翔大模型 **`SDMODEL H7V1`**（`SDMODELH7V1` / STM32H743 @ 480MHz）  
> **文件定位**：專為**「重新打穩 ROS 2 基礎」**打造的單一權威實戰教材。全篇所有觀念（Workspace、Executor、Topic/Service/Action/Parameter、QoS、Launch、`ros_gz_bridge`、TF2/URDF、座標標準與 CLI 除錯）皆 **100% 對齊本專案 `src/` 實際程式碼**，不講空泛假設，並誠實標註程式碼現行實作邊界與已知地雷。

---

## 目錄
- [Module 0：現有 ROS 2 筆記地圖與重整導覽](#module-0現有-ros-2-筆記地圖與重整導覽)
- [Module 1：Workspace、Colcon 編譯與 Underlay / Overlay 機制](#module-1workspacecolcon-編譯與-underlay--overlay-機制)
- [Module 2：Computation Graph（Node / Executor / Timer / Spin）](#module-2computation-graphnode--executor--timer--spin)
- [Module 3：四大通訊機制（Topic / Service / Action / Parameter）與完整節點圖譜](#module-3四大通訊機制topic--service--action--parameter與完整節點圖譜)
- [Module 4：QoS (Quality of Service) 與 DDS 探索 (`ROS_DOMAIN_ID`)](#module-4qos-quality-of-service-與-dds-探索-ros_domain_id)
- [Module 5：Launch 系統 (`*.launch.py`) 與 `ros_gz_bridge`](#module-5launch-系統-launchpy-與-ros_gz_bridge)
- [Module 6：TF2、URDF / Xacro 與座標系標準（REP 103 / REP 105 / REP 145）](#module-6tf2urdf--xacro-與座標系標準rep-103--rep-105--rep-145)
- [Module 7：實戰 ROS 2 CLI 除錯手冊與已知程式碼提醒](#module-7實戰-ros-2-cli-除錯手冊與已知程式碼提醒)

---

## Module 0：現有 ROS 2 筆記地圖與重整導覽

過去專案中與 ROS 2 相關的說明散落在操作手冊、問答簡報、Docker 排錯與演算法日誌中。依據 [`AGENTS.md`](file:///D:/uav_ros_ncu/AGENTS.md) 的 **Docs-as-Code** 單一事實來源規範，我們已將 `docs/` 整理為明確分工的結構，避免重複與矛盾：

```text
docs/
├── 00_index.md                                  ── 全專案總索引與理論/代碼對照表 (單一入口)
├── README.md                                    ── 導向 00_index.md 的精簡入口指標
├── 01_manuals/                                  ── 實戰操作、硬體接線與架構手冊
│   ├── ros2_foundations_and_project_architecture.md  ★ [本文件] ROS 2 基礎原理與全系統架構主手冊
│   ├── h7v1_and_system_operation_guide.md       ── H7V1 裸板 Type-C 測試與 Gazebo 操作 SOP
│   ├── mission_planner_sim_and_hardware_guide.md── Windows Mission Planner (GCS) UDP 14550 聯調
│   ├── boost_full_stack_manual.md               ── 200Hz/50Hz 控制演算法、FSM、L1 與數學推導
│   ├── xiangda_h7v1_handbook.md                 ── SDMODEL H7V1 腳位、UART、BATT_* 硬體專冊
│   ├── arklab_hj743_handbook.md                 ── 備用 ArkLab HJ743 飛控與整改手冊
│   ├── uav_hardware_component_selection_guide.md── 無人機零組件選型、動力匹配與防炸機 SOP
│   ├── inventor_cad_inspection_guide.md         ── 180mm 試驗機 CAD 檢驗手冊
│   └── alan_x150_cad_guide.md                   ── ALAN X150 拓寬機架 CAD 工程手冊
├── 02_meeting_and_qa/                           ── 教授報告、組員答辯、控制直覺與考前速查
├── 03_troubleshooting/                          ── Docker / WSL2 系統故障排查
├── 04_knowledge_base/                           ── 專題核心知識庫（Client Libs/TCP-UDP/RMW/DDS/QoS、飛控、導航、GPU 加速、16 章教材地圖）
├── theory_masterclass/                          ── 旋轉矩陣/四元數/動力學/PID/EKF 數學講堂
└── autodev_logs/                                ── 每日自動巡檢歷史日誌
```

### 建議重建基礎的閱讀順序
1. **先讀本文件（Module 1 ~ 7）**：徹底打通 ROS 2 Jazzy 底層機制（Workspace 覆疊、Executor 事件迴圈、Topic/Service/Action/Parameter、QoS、Launch/Bridge、TF2/REP 103）。
2. **再跑操作手冊**：依序閱讀 [`h7v1_and_system_operation_guide.md`](./h7v1_and_system_operation_guide.md) 與 [`mission_planner_sim_and_hardware_guide.md`](./mission_planner_sim_and_hardware_guide.md)，親手在終端機用 Module 7 的 CLI 工具觀察每個 Topic 與 Parameter 的即時變化。
3. **最後深入控制與數學**：搭配 [`boost_full_stack_manual.md`](./boost_full_stack_manual.md) 與 [`docs/theory_masterclass/`](../theory_masterclass/00_curriculum_overview.md) 理解 4 階串級控制與 EKF3。

---

## Module 1：Workspace、Colcon 編譯與 Underlay / Overlay 機制

### 1.1 ROS 2 Workspace 的四個資料夾
一個標準 ROS 2 Workspace（如本專案 `/mnt/d/uav_ros_ncu` 或容器內的 `/workspace`）由四個核心目錄組成：

| 目錄 | 職責 | 是否納入 Git 版控 |
| :--- | :--- | :--- |
| **`src/`** | 存放你寫的 ROS 2 Packages（C++、Python、URDF、Launch、YAML） | ✅ **是** |
| **`build/`** | CMake / Python `setuptools` 編譯期間產生的中間檔（`.o`、`Makefile` 等） | ❌ 否 |
| **`install/`** | 編譯完成後「安裝」出來的成品目錄，內含可執行檔、函式庫、`share/` 資源與 **`setup.bash`** | ❌ 否 |
| **`log/`** | `colcon build` 的編譯紀錄檔 | ❌ 否 |

> 💡 **為什麼預設腳本改用 `~/.uav_ros_install/`？**  
> 在 Windows + WSL2 / Docker 環境中，直接把 `build/`、`install/` 寫在 `/mnt/d/`（NTFS 跨系統掛載）會導致 CMake I/O 極慢與符號連結權限問題。因此專案在 Linux 原生檔案系統提供隔離編譯路徑：
> ```bash
> colcon --log-base ~/.uav_ros_log build \
>   --build-base ~/.uav_ros_build \
>   --install-base ~/.uav_ros_install \
>   --packages-select ardupilot_drone_core native_drone_core drone_mission_planner drone_description
> ```

---

### 1.2 Underlay 與 Overlay 機制（以及 ⚠️ 雙重 Overlay 陷阱）

ROS 2 使用環境變數（尤其是 `AMENT_PREFIX_PATH`、`PYTHONPATH`、`LD_LIBRARY_PATH`、`PATH`）來尋找套件。這套層層疊加的機制稱為 **Underlay（底層）** 與 **Overlay（覆疊層）**：

```text
[Underlay 底層]  /opt/ros/jazzy/setup.bash        (官方 ROS 2 Jazzy 系統套件)
       ▲
       │  覆疊 (Overlay)：同名稱套件會優先使用上層，新套件會被加入搜尋路徑
       │
[Overlay 覆疊層] ~/.uav_ros_install/setup.bash    (你編譯的自訂無人機套件)
```

> [!CAUTION]
> **⚠️ 嚴重陷阱：雙重 Overlay 與陳舊的 `D:\uav_ros_ncu\install\`！**
> 1. 專案根目錄目前殘留一份建置於 **`2026-10-28`** 的陳舊 [`install/setup.bash`](file:///D:/uav_ros_ncu/install/setup.bash)。如果你修改了 `src/` 卻忘記重新編譯，或載入了錯誤的 `setup.bash`，系統就會偷偷跑起 10 月份的舊版程式！
> 2. **環境載入差異（請特別留意）**：
>    - 根目錄腳本（[`run_flight_test.sh`](file:///D:/uav_ros_ncu/run_flight_test.sh)、[`teleop.sh`](file:///D:/uav_ros_ncu/teleop.sh)、[`show_telemetry.sh`](file:///D:/uav_ros_ncu/show_telemetry.sh)）**優先** `source ~/.uav_ros_install/setup.bash`，找不到才退回專案內 `install/setup.bash`。
>    - 反之，[`.devcontainer/Dockerfile`](file:///D:/uav_ros_ncu/.devcontainer/Dockerfile#L14-L15) 寫入 `/root/.bashrc` 的是 `source /workspace/install/setup.bash`！
> 3. **雙重 Overlay 污染**：若你在已經 `source` 過 `~/.uav_ros_install/setup.bash` 的同一個終端機又執行 `colcon build` 並再次 `source install/setup.bash`，會把兩個不同位置（或新舊兩版）的同名套件疊進同一個 `AMENT_PREFIX_PATH`，造成 **C++ 節點吃到舊的 Launch 檔或 Python 套件載入錯版**！
>
> **✅ 黃金檢查指令（開新終端機或編譯前必查）**：
> ```bash
> echo $AMENT_PREFIX_PATH
> ros2 pkg prefix ardupilot_drone_core   # 確認到底是指向 ~/.uav_ros_install 還是 /workspace/install
> ```
> 若不確定環境是否被污染，請**重開一個乾淨的終端機**，只執行一次 `source /opt/ros/jazzy/setup.bash` + `source <你唯一要用的 install>/setup.bash`。

---

### 1.3 `--symlink-install` 的真正作用與限制
編譯時加上 `colcon build --symlink-install`：
- **原理**：對於 Python 模組、`.launch.py`、`.yaml`、`.urdf.xacro`，`install/` 內放的不是「複製檔」，而是指向 `src/` 原始檔的**軟連結 (Symbolic Link)**。修改 Launch、YAML 或 Xacro 後**免重新 `colcon build`** 立即生效！
- **三大限制**：
  1. **C++ 程式碼（`.cpp` / `.hpp`）**：仍必須重新執行 `colcon build` 編譯二進位檔。
  2. **新增/刪除檔案或修改 `setup.py` `entry_points`**：仍需重新 `colcon build`，讓 `ament_index` 與 `install/lib/<pkg>/` 建立新的啟動腳本。
  3. **Windows NTFS 掛載相容性**：在 WSL2 `/mnt/d/` 底下有時 symlink 權限受限，建議放在 `~/.uav_ros_install` 或在純 Linux 檔案系統使用 `--symlink-install`。

---

### 1.4 `ament_cmake` vs `ament_python` 與專案 6 大 Package 盤點

ROS 2 主要有兩種建置系統（`<build_type>` 寫在各套件的 `package.xml` `<export>` 中）：

| Package 名稱 | Build Type | 核心檔案與安裝機制 | 當前狀態與角色說明 |
| :--- | :--- | :--- | :--- |
| **`ardupilot_drone_core`** | `ament_cmake` | [`CMakeLists.txt`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/CMakeLists.txt) 用 `add_executable` 編譯 `ardupilot_flight_controller_node`（節點名 `ardupilot_flight_controller`），並用 `install(PROGRAMS ...)` 安裝兩個 `.py` 腳本至 `lib/ardupilot_drone_core/`，用 `install(DIRECTORY config ...)` 安裝 YAML/param | **主力底層飛控核心**：200Hz C++ 內環 + 雙 MAVLink 橋接腳本 |
| **`native_drone_core`** | `ament_cmake` | [`CMakeLists.txt`](file:///D:/uav_ros_ncu/src/native_drone_core/CMakeLists.txt) 編譯 `flight_controller_node`（節點名 `native_flight_controller`）至 `lib/native_drone_core/` | **原生對照組飛控**：100Hz 純 PD + 解飽和混控 |
| **`drone_description`** | `ament_cmake` | [`CMakeLists.txt`](file:///D:/uav_ros_ncu/src/drone_description/CMakeLists.txt) 純安裝資源資料夾 `launch urdf config worlds` 至 `share/drone_description/` | **模擬模型與 Launch 中樞**：URDF/Xacro、SDF 與 3 個 `.launch.py` |
| **`drone_dashboard`** | `ament_cmake` | [`CMakeLists.txt`](file:///D:/uav_ros_ncu/src/drone_dashboard/CMakeLists.txt) 宣告了 `qt_gui_cpp`、`rqt_gui_cpp`，但無任何 `add_executable` / `add_library` | ⚠️ **空殼佔位套件**：`src/` 目錄為空，目前不會產出任何 RQt 外掛或執行檔 |
| **`simulink_drone_core`** | `ament_cmake` | 內含 **`COLCON_IGNORE`** 空標記檔；[`CMakeLists.txt`](file:///D:/uav_ros_ncu/src/simulink_drone_core/CMakeLists.txt) 定義 `simulink_node`（節點名 `simulink_wrapper_node`） | ⏸️ **已被 Colcon 忽略**：只要目錄內有 `COLCON_IGNORE`，`colcon build` 就會完全跳過它 |
| **`drone_mission_planner`** | `ament_python` | [`setup.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/setup.py) 的 `entry_points['console_scripts']` 註冊 4 支執行檔；[`setup.cfg`](file:///D:/uav_ros_ncu/src/drone_mission_planner/setup.cfg) 設定 `script_dir=$base/lib/drone_mission_planner` | **上層導航與人機介面套件**：`mission_planner`、`motor_bridge`、`telemetry_dashboard`、`teleop_keyboard` |

> 💡 **為什麼 `ament_python` 套件一定要有 `setup.cfg`？**  
> Python `setuptools` 預設會把 `console_scripts` 安裝到 `install/bin/`，但 ROS 2 的 `ros2 run <pkg> <exe>` 與 Launch `Node(package=..., executable=...)` 會去 `install/lib/<pkg>/` 找執行檔！所以 [`setup.cfg`](file:///D:/uav_ros_ncu/src/drone_mission_planner/setup.cfg) 必須明確指定 `script_dir=$base/lib/drone_mission_planner` 與 `install_scripts=$base/lib/drone_mission_planner`。

---

## Module 2：Computation Graph（Node / Executor / Timer / Spin）

在 ROS 2 中，整個機器人軟體是由一群獨立進程（或元件）組成的 **Computation Graph（計算圖）**。

### 2.1 Node（節點）：`rclcpp::Node` vs `rclpy.node.Node`
每個獨立功能的程式就是一個 **Node**：
- **C++ (`rclcpp::Node`)**：如 [`ArduPilotFlightController`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L37-L39) 繼承 `rclcpp::Node`，節點名稱為 `"ardupilot_flight_controller"`。
- **Python (`rclpy.node.Node`)**：如 [`MissionPlanner`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L25-L45) 繼承 `Node`，節點名稱為 `'mission_planner'`。

Node 本身**沒有執行緒迴圈**，它只是用來向 ROS 2 註冊 Publisher、Subscriber、Timer、Service、Parameter 的容器。

### 2.2 Timer（定時器）與實碼頻率一覽
控制迴圈必須以固定頻率執行，專案中各節點建立定時器的方式如下：

| 節點 | 程式位置 | API 與週期 | 控制頻率 | 任務職責 |
| :--- | :--- | :--- | :--- | :--- |
| `ardupilot_flight_controller` | [`ardupilot_flight_controller_node.cpp#L125-L126`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L125-L126) | `create_wall_timer(5ms)` | **200 Hz** | `sqrt_controller` + `AC_PID` + `AP_MotorsMatrix` |
| `native_flight_controller` | [`native_flight_controller.cpp#L41-L42`](file:///D:/uav_ros_ncu/src/native_drone_core/src/native_flight_controller.cpp#L41-L42) | `create_wall_timer(10ms)` | **100 Hz** | 原生 PD 姿態內環 + 混控 |
| `simulink_wrapper_node` *(已忽略)* | [`simulink_wrapper.cpp#L13-L15`](file:///D:/uav_ros_ncu/src/simulink_drone_core/src/simulink_wrapper.cpp#L13-L15) | `create_wall_timer(10ms)` | **100 Hz** | 單步推進 Simulink 模型 |
| `mission_planner` | [`mission_planner.py#L218-L219`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L218-L219) | `create_timer(0.02)` | **50 Hz** | 8-態 FSM + L1 航跡導引 + 速度 PID |
| `ardupilot_mavlink_bridge` | [`ardupilot_mavlink_bridge.py#L254,L257`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L254) | `create_timer(0.02)` / `(1.0)` | **50 Hz** / **1 Hz** | 輪詢串口 MAVLink 封包 / 斷線看門狗 |
| `sim_mavlink_gcs_bridge` | [`sim_mavlink_gcs_bridge.py#L233`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py#L233) | `create_timer(0.05)` | **20 Hz** | 收發 UDP 14550 封包與分批推流參數 |
| `teleop_keyboard` | [`teleop_keyboard.py#L113,L115`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/teleop_keyboard.py#L113) | `create_timer(0.1)` / `(1.0)` | **10 Hz** / **1 Hz** | 非阻塞讀鍵盤 + 刷 HUD / 統計 Odom 頻率 |
| `telemetry_dashboard` | [`telemetry_dashboard.py#L151-L152`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/telemetry_dashboard.py#L151-L152) | `create_timer(0.1)` / `(1.0)` | **10 Hz** / **1 Hz** | 刷新終端機儀表板 / 統計 Odom 頻率 |

### 2.3 `spin` vs `spin_once` 與單執行緒 Executor 阻塞原理

- **`rclcpp::spin(node)` / `rclpy.spin(node)`**：建立預設的 **Single-Threaded Executor（單執行緒執行器）**，進入無限迴圈，不斷把「到時的 Timer」與「收到新訊息的 Subscription Callback」排進單一執行緒中**依序執行**。所有正式飛行節點皆使用 `spin`。
- **`rclpy.spin_once(node, timeout_sec=0.2)`**：只處理一輪待決事件就返回，常用於有自己 `while` 計時迴圈的驗證腳本（如 [`verify_flight.py#L44`](file:///D:/uav_ros_ncu/verify_flight.py#L44)、[`verify_patrol.py#L52`](file:///D:/uav_ros_ncu/verify_patrol.py#L52)、[`verify_rth.py#L47`](file:///D:/uav_ros_ncu/verify_rth.py#L47)）。

```text
SingleThreadedExecutor 單執行緒排程：
──[odom_callback]──[timer: control_loop]──[⚠️ 若某 callback 呼叫 time.sleep(0.3)]──> 期間所有 Timer & Topic 全部凍結！
```

> [!WARNING]
> **實碼案例：為什麼不能在 Callback 裡寫 `time.sleep()` 或阻塞 `recv()`？**
> - 在 [`ardupilot_mavlink_bridge.py#L627,L634`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L627-L634) 的 `arm_and_takeoff()` 中，當 `auto_arm_and_takeoff:=true` 首次連線成功時，會在 `poll_mavlink_telemetry` 內連續呼叫 `time.sleep(0.1)` 與 `time.sleep(0.3)`。在這 **0.4 秒**內，整個 Node 的 SingleThreadedExecutor 完全被卡住，`cmd_vel_callback`、UDP GCS 轉發與看門狗皆無法執行！
> - 相對地，正確的非阻塞寫法可參考同專案的兩個範例：
>   1. [`teleop_keyboard.py#L230`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/teleop_keyboard.py#L230) 使用 `select.select([self.fd], [], [], 0.0)` 零超時檢查鍵盤，絕不阻塞 `10Hz` HUD 刷新。
>   2. [`sim_mavlink_gcs_bridge.py#L333`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py#L333) 使用 `gcs_sock.setblocking(False)`，且參數同步使用非同步 `call_async()` + `add_done_callback()`（[#L463-L464](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py#L463-L464)），避免在回呼內死等 Service 回覆導致 Executor 死結。

### 2.4 `use_sim_time` 與 `/clock`：理論機制 vs 本專案現行實況

* **理論上的 ROS 2 模擬時鐘機制**：
  當 Gazebo 啟動時，[`sim.launch.py#L76`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py#L76) 已將 Gazebo 的模擬時鐘橋接至 ROS 2 `/clock` (`rosgraph_msgs/msg/Clock`)。若各節點設定參數 **`use_sim_time: true`**、C++ 改用 Clock-aware 的 `rclcpp::create_timer`（⚠️ `create_wall_timer` 硬綁系統牆鐘 `steady_clock`，即使開了 `use_sim_time` 也不會跟隨 `/clock`；Python `rclpy` 的 `create_timer` 則預設跟隨 `self.get_clock()`），並搭配動態量測 `dt = (now - prev_time)`：即使電腦沒開 GPU 加速導致 Gazebo RTF（Real-Time Factor）掉到 `0.2x`，控制迴圈也會等比例放慢，不會積分過衝。
* **本專案目前實際程式碼現況（請務必分清！）**：
  1. 檢視 [`sim.launch.py`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py) 所有 `Node(...)`：**目前並未傳入 `use_sim_time: True`**。
  2. [`ardupilot_flight_controller_node.cpp#L125,L136`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L125-L136) 使用的是系統牆鐘 **`create_wall_timer(5ms)`** 與固定步長 **`dt_ = 0.005`**（`native_flight_controller.cpp#L41` 亦同為 `create_wall_timer(10ms)`）。
  3. [`mission_planner.py#L218-L219`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L218-L219) 使用固定 **`self.dt = 0.02`**，且看門狗計時使用牆鐘 `time.monotonic()`（`#L602,L712`）。
  4. [`ardupilot_flight_controller_node.cpp#L360`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L360) 計算垂直加速度 `current_az_` 時寫死了假設 `/odom` 固定 `0.02s` 進來一次：`(raw_vz - prev_vz_) / 0.02`。
  * **結論**：只要本機 Gazebo RTF 維持在 `~1.0`（實時），現行系統飛行完全正常；但若未來在低階電腦無 GPU 環境（RTF < 0.5）長時飛行，**沒有 `use_sim_time` 與動態 `dt`** 會造成模擬時間與控制積分步長脫鉤。

---

## Module 3：四大通訊機制（Topic / Service / Action / Parameter）與完整節點圖譜

### 3.1 全系統 ROS 2 Computation Graph 節點總圖

下圖涵蓋本專案 **`src/` 所有 9 支執行檔**（含 Gazebo 模擬軌、H7V1 實機軌、已忽略的 Simulink 節點與空殼套件）：

```mermaid
flowchart TB
    subgraph SimEnv["Gazebo 模擬環境 (sim.launch.py)"]
        GZ["Gazebo Harmonic<br/>180mm URDF + IMU + FPV Camera + Thrusters"]
        BRIDGE["ros_gz_bridge/parameter_bridge<br/>(/clock, /odom, /imu/data, /camera/*, cmd_thrust)"]
        RSP["robot_state_publisher<br/>(/robot_description, /tf_static)"]
        MB["motor_bridge<br/>(drone_mission_planner)"]
        GCS_SIM["sim_mavlink_gcs_bridge.py<br/>(ardupilot_drone_core, 20Hz)"]
        GZ <--> BRIDGE
    end

    subgraph Controllers["底層姿態飛控二選一 (flight_stack:=ardupilot | native)"]
        AC_FC["ardupilot_flight_controller<br/>(ardupilot_drone_core, 200Hz C++)"]
        NAT_FC["native_flight_controller<br/>(native_drone_core, 100Hz C++)"]
    end

    subgraph Upper["上層導航與人機互動 (drone_mission_planner)"]
        MP["mission_planner<br/>(50Hz 8-態 FSM + L1 導引)"]
        TK["teleop_keyboard<br/>(10Hz 鍵盤遙控 HUD)"]
        TD["telemetry_dashboard<br/>(10Hz 遙測儀表板)"]
    end

    subgraph RealHW["實機飛控環境 (hardware_h7v1 / hj743.launch.py)"]
        H7V1["SDMODEL H7V1 / ArkLab HJ743<br/>(STM32H743 @ 921600 bps)"]
        MAV_BR["ardupilot_mavlink_bridge.py<br/>(ardupilot_drone_core, 50Hz)"]
        H7V1 <-->|"MAVLink 2 Serial"| MAV_BR
    end

    subgraph OtherPkgs["特殊 / 未啟用套件"]
        SIMULINK["simulink_wrapper_node<br/>(simulink_drone_core - COLCON_IGNORE 已忽略)<br/>僅發布 /drone/odom"]
        DASH_GUI["drone_dashboard<br/>(空殼套件 - src/ 無程式碼)"]
    end

    %% 核心 Topic 流向
    BRIDGE -->|"/odom, /imu/data, /camera/*, /clock"| MP & AC_FC & NAT_FC & TD & TK & GCS_SIM
    MAV_BR -->|"/odom, /imu/data, /imu/data_raw, /battery_state,<br/>/flight_mode, /ardupilot/*"| MP & TD & TK
    MAV_BR <-->|"UDP 14550"| MP_GCS["Windows Mission Planner / QGC"]
    GCS_SIM <-->|"UDP 14550"| MP_GCS

    TK -->|"/teleop_cmd, /ardupilot/cmd_arm"| MP & MAV_BR
    GCS_SIM -->|"/drone/goto_pose, /drone/patrol_waypoints,<br/>/teleop_cmd, /ardupilot/cmd_arm"| MP & AC_FC
    GCS_SIM -.->|"Service: Get/SetParameters"| AC_FC & MP

    MP -->|"/cmd_attitude"| AC_FC & NAT_FC & MAV_BR & TD & TK
    MP -->|"/cmd_vel"| MAV_BR & TD & TK
    MP -->|"/drone/flight_state, /drone/nav_metrics, /drone/spatial_sensors"| TD & TK & GCS_SIM

    AC_FC & NAT_FC -->|"/velocity_controller/commands"| MB & TD & TK & GCS_SIM
    AC_FC -->|"/ardupilot/learned_hover_thrust, /ardupilot/spool_state, ..."| MP & TD & TK
    MB -->|"/quadrotor/cmd_thrust_rotor_0..3"| BRIDGE
```

---

### 3.2 Topic（話題）：非同步單向資料流（Pub / Sub）

* **特性**：多對多（Many-to-Many）、非同步、持續串流。Publisher 只管丟出資料，不等待也不管誰接收；最適合高頻感測器數據與控制指令（50Hz ~ 200Hz）。
* **專案全體 Topic 完整清單**（已逐一核對原始碼）：

| Topic 名稱 | 訊息型別 (Message Type) | 發布者 (Publisher) | 訂閱者 (Subscriber) | 頻率 / 物理意義與單位 |
| :--- | :--- | :--- | :--- | :--- |
| **`/odom`** | `nav_msgs/msg/Odometry` | Gazebo Bridge (從 `/model/quadrotor/odometry` remap) 或 `ardupilot_mavlink_bridge` | `ardupilot_flight_controller`, `native_flight_controller`, `mission_planner`, `sim_mavlink_gcs_bridge`, `teleop_keyboard`, `telemetry_dashboard` | 50~100Hz；Pose 在 `odom` (World ENU, m)，Twist 在 `base_link` (Body FLU, m/s, rad/s) |
| **`/ardupilot/sitl_odom`** | `nav_msgs/msg/Odometry` | `ardupilot_mavlink_bridge` | 除錯監控用 | 與 `/odom` 同步之鏡像里程計 |
| **`/mavros/local_position/odom`** | `nav_msgs/msg/Odometry` | `ardupilot_flight_controller` | MAVROS 相容節點 | 轉發 `/odom` 供相容介面讀取 |
| **`/vision_odom`** *(可參數化)* | `nav_msgs/msg/Odometry` | 外部室內 VIO / SLAM 節點 | `ardupilot_mavlink_bridge` | 注入 H7V1 EKF3 (`VISION_POSITION_ESTIMATE` / `VISION_SPEED_ESTIMATE`) |
| **`/cmd_attitude`** | `geometry_msgs/msg/Twist` | `mission_planner` | `ardupilot_flight_controller`, `native_flight_controller`, `ardupilot_mavlink_bridge`, `teleop_keyboard`, `telemetry_dashboard` | 50Hz；`linear.z`=總推力(N), `angular.x/y`=Roll/Pitch(rad), `angular.z`=YawRate(rad/s) |
| **`/mavros/setpoint_raw/target_attitude`** | `geometry_msgs/msg/Twist` | 外部 MAVROS 相容指令源 | `ardupilot_flight_controller` | 與 `/cmd_attitude` 共用 `cmd_callback` |
| **`/cmd_vel`** | `geometry_msgs/msg/Twist` | `mission_planner` | `ardupilot_mavlink_bridge`, `teleop_keyboard`, `telemetry_dashboard` | 50Hz；World ENU 速度 `(vx, vy, vz)` m/s 與 `angular.z` YawRate (rad/s) |
| **`/teleop_cmd`** | `geometry_msgs/msg/Twist` | `teleop_keyboard`, `sim_mavlink_gcs_bridge` | `mission_planner`, `ardupilot_mavlink_bridge`, `telemetry_dashboard` | `linear.x/y`=機體速度, `linear.z`=目標高度(m), `angular.y`=模式信標(2=RTH,1=PATROL,-2=LAND), `angular.z`=YawRate |
| **`/velocity_controller/commands`** | `std_msgs/msg/Float64MultiArray` | `ardupilot_flight_controller`, `native_flight_controller` | `motor_bridge`, `sim_mavlink_gcs_bridge`, `teleop_keyboard`, `telemetry_dashboard` | 200Hz/100Hz；4 軸馬達目標推力 `[m0, m1, m2, m3]` (N) |
| **`/quadrotor/cmd_thrust_rotor_0..3`** | `std_msgs/msg/Float64` | `motor_bridge` | Gazebo `parameter_bridge` (`]gz.msgs.Double`) | 將 4 維陣列拆為 4 個單軸牛頓推力給 Gazebo Thruster |
| **`/ardupilot/cmd_arm`** | `std_msgs/msg/Bool` | `mission_planner`, `teleop_keyboard`, `sim_mavlink_gcs_bridge` | `ardupilot_flight_controller`, `native_flight_controller`, `ardupilot_mavlink_bridge` | `true`=解鎖 (`ARM`), `false`=緊急上鎖斷電 (`DISARM`) |
| **`/ardupilot/cmd_mode`** | `std_msgs/msg/String` | 外部指令 / CLI | `ardupilot_mavlink_bridge` | 切換實機模式：`'GUIDED'`, `'RTL'`, `'LAND'`, `'LOITER'`, `'STABILIZE'` |
| **`/ardupilot/armed_state`** | `std_msgs/msg/Bool` | `ardupilot_flight_controller`, `native_flight_controller`, `ardupilot_mavlink_bridge` | `mission_planner`, `sim_mavlink_gcs_bridge`, `teleop_keyboard`, `telemetry_dashboard` | 當前馬達解鎖狀態 |
| **`/ardupilot/spool_state`** | `std_msgs/msg/String` | `ardupilot_flight_controller`, `native_flight_controller`, `ardupilot_mavlink_bridge` | `teleop_keyboard`, `telemetry_dashboard` | `SHUT_DOWN`, `SPIN_WHEN_ARMED`, `SPOOLING_UP`, `THROTTLE_UNLIMITED`, `SPOOLING_DOWN` |
| **`/ardupilot/ekf_healthy`** | `std_msgs/msg/Bool` | `ardupilot_mavlink_bridge` | `mission_planner`, `teleop_keyboard`, `telemetry_dashboard` | 實機 EKF3 位元遮罩健康度旗標 |
| **`/ardupilot/learned_hover_thrust`** | `std_msgs/msg/Float64` | `ardupilot_flight_controller` | `mission_planner`, `ardupilot_mavlink_bridge`, `teleop_keyboard`, `telemetry_dashboard` | 線上自適應學習懸停推力 (N) |
| **`/ardupilot/saturation_flags`** | `std_msgs/msg/Float64MultiArray` | `ardupilot_flight_controller`, `native_flight_controller` | `telemetry_dashboard` | 9 維診斷向量 `[limit_rp, limit_yaw, limit_thr, armed, r_I, p_I, y_I, spool_id, hover_est]` |
| **`/ardupilot/target_body_rates`** | `geometry_msgs/msg/Vector3` | `ardupilot_flight_controller` | 除錯監控用 | 外環 `sqrt_controller` 輸出之目標角速度 `(p, q, r)` (rad/s) |
| **`/ardupilot/attitude`** | `geometry_msgs/msg/Vector3Stamped` | `ardupilot_mavlink_bridge` | `telemetry_dashboard` | 實機三軸歐拉角 `(roll, pitch, yaw)` (度) |
| **`/ardupilot/pose`** | `geometry_msgs/msg/PoseStamped` | `ardupilot_mavlink_bridge` | 除錯/RViz | 實機 ENU 位姿 (`frame_id='odom'`) |
| **`/ardupilot/motor_outputs`** | `std_msgs/msg/Float64MultiArray` | `ardupilot_mavlink_bridge` | `telemetry_dashboard` | 實機 M1~M4 PWM (`1000~2000 µs`) |
| **`/ardupilot/esc_telemetry`** | `std_msgs/msg/Float64MultiArray` | `ardupilot_mavlink_bridge` | 除錯監控用 | 實機 DShot / ESC 回傳 4 顆馬達真實 RPM |
| **`/ardupilot/status`** | `std_msgs/msg/String` | `ardupilot_mavlink_bridge` | `telemetry_dashboard` | 連線/模式/EKF/GPS/電池摘要字串 |
| **`/ardupilot/rangefinder`** | `std_msgs/msg/Float64` | `ardupilot_mavlink_bridge` | 除錯監控用 | 實機下視測距儀高度 (m) |
| **`/ardupilot/optical_flow`** | `geometry_msgs/msg/Twist` | `ardupilot_mavlink_bridge` | 除錯監控用 | 實機光流速與品質 |
| **`/flight_mode`** | `std_msgs/msg/String` | `ardupilot_mavlink_bridge` | `telemetry_dashboard` | ArduCopter 當前模式名稱 |
| **`/battery_state`** | `sensor_msgs/msg/BatteryState` | `ardupilot_mavlink_bridge` | `telemetry_dashboard` | 實機電壓(V)、電流(A)、電量比例 |
| **`/imu/data`** | `sensor_msgs/msg/Imu` | Gazebo Bridge (100Hz) 或 `ardupilot_mavlink_bridge` (50Hz) | `telemetry_dashboard` | 含**融合後四元數姿態**、角速度、線加速度 |
| **`/imu/data_raw`** | `sensor_msgs/msg/Imu` | `ardupilot_mavlink_bridge` | 除錯/SLAM | 僅含原始角速度與線加速度（`orientation_covariance[0] = -1.0`） |
| **`/camera/image_raw`** | `sensor_msgs/msg/Image` | Gazebo Bridge | `rqt_image_view` / 視覺節點 | 640x480 @ 30fps RGB FPV 影像 |
| **`/camera/camera_info`** | `sensor_msgs/msg/CameraInfo` | Gazebo Bridge | 影像校準/VIO | 相機內參矩陣 |
| **`/drone/flight_state`** | `std_msgs/msg/String` | `mission_planner` | `sim_mavlink_gcs_bridge`, `teleop_keyboard`, `telemetry_dashboard` | 8-態 FSM 狀態字串 (`STANDBY`..`EMERGENCY`) |
| **`/drone/spatial_sensors`** | `std_msgs/msg/Float64MultiArray` | `mission_planner` | `teleop_keyboard`, `telemetry_dashboard` | 軟體虛擬圍欄 6 向距離 `[F, B, L, R, Top, Bottom]` (m) |
| **`/drone/nav_metrics`** | `std_msgs/msg/Float64MultiArray` | `mission_planner` | `sim_mavlink_gcs_bridge`, `teleop_keyboard`, `telemetry_dashboard` | `[wp_idx, dist, XTE, wind_ax, wind_ay, z_ref]` |
| **`/drone/goto_pose`** | `geometry_msgs/msg/PoseStamped` | `sim_mavlink_gcs_bridge` | `mission_planner` | GCS 地圖 `Fly To Here` / `Takeoff` ENU 目標點 |
| **`/drone/patrol_waypoints`** | `std_msgs/msg/Float64MultiArray` | `sim_mavlink_gcs_bridge` | `mission_planner` | GCS `Write WPs` 上傳的扁平航點 `[x0, y0, z0, ...]` |
| **`/clock`** | `rosgraph_msgs/msg/Clock` | Gazebo Bridge | ROS 2 時鐘系統 | 模擬時間（目前節點未開啟 `use_sim_time`） |
| **`/drone/odom`** *(已忽略)* | `nav_msgs/msg/Odometry` | `simulink_wrapper_node` | 無 | 僅存在於被 `COLCON_IGNORE` 的 Simulink 套件 |

---

### 3.3 Service（服務）：一問一答（Request / Response）

* **特性**：一對一（多 Client 對單 Server）、具明確回傳結果的短時間請求（如讀寫參數、觸發一次性切換）。
* **專案實況**：本專案 **`src/` 中沒有任何自訂 `.srv` 定義檔**。
* **實戰程式碼範例**：雖然沒寫自訂 Service，但 **每個 ROS 2 Node 在建立時都會自動內建 `/<node_name>/get_parameters` 與 `/<node_name>/set_parameters` 等系統服務**！[`sim_mavlink_gcs_bridge.py#L199-L207`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py#L199-L207) 即建立三個 Service Client，讓 Windows Mission Planner 讀寫參數時能即時同步 C++ 飛控與 Python 導航節點：
  - `rcl_interfaces/srv/GetParameters` 呼叫 `/ardupilot_flight_controller/get_parameters`
  - `rcl_interfaces/srv/SetParameters` 呼叫 `/ardupilot_flight_controller/set_parameters`
  - `rcl_interfaces/srv/SetParameters` 呼叫 `/mission_planner/set_parameters`
  * **重要技巧**：在 Callback 或 Timer 內呼叫 Service **不可用 `rclpy.spin_until_future_complete()`**（會死鎖），必須像 `#L463-L464` 一樣使用 `call_async(req)` + `fut.add_done_callback(...)`。

---

### 3.4 Action（動作）：長任務目標、進度回饋與中途中斷（Goal / Feedback / Cancel）

* **特性**：專為「執行數秒到數分鐘、需要即時進度回報、且可被中途取消（Preempt/Cancel）」的任務設計（例如 Nav2 的 `NavigateToPose`）。底層由 3 個 Service（送目標、取消、取結果）+ 2 個 Topic（連續 Feedback、狀態）組成。
* **專案現況與設計取捨**：本專案目前**沒有實作 ROS 2 Action**，而是採用 **「8-態 FSM + Topics」** 完成長任務導航：
  - 任務觸發：`/drone/goto_pose`（單點導引）、`/drone/patrol_waypoints`（多點巡航）、`/teleop_cmd`（`angular.y` 模式切換）。
  - 進度回饋：`/drone/flight_state`（狀態）+ `/drone/nav_metrics`（航點編號、距離、XTE）。
  - 優點：無需額外建置 `rosidl` action interface 套件，50Hz 控制迴圈切換零延遲；缺點：沒有原生的 Goal UUID 追蹤、無法對單一航點請求回傳標準化的 `SUCCEEDED / CANCELED / ABORTED` Action Result。

---

### 3.5 Parameter（參數）與 YAML / `.param` 檔案全清點

ROS 2 每個 Node 都能用 `declare_parameter()` 宣告設定值、用 `get_parameter()` 讀取、並用 `add_on_set_parameters_callback()` 支援飛行中免重啟線上熱更新（Dynamic Reconfigure）。

#### YAML 結構規範
ROS 2 參數 YAML 檔的頂層 Key **必須完全匹配節點名稱**，第二層固定為 `ros__parameters`：
```yaml
ardupilot_flight_controller:   # 必須與 Node("ardupilot_flight_controller") 一致
  ros__parameters:
    MOT_THST_HOVER: 2.16       # double
    MOT_HOVER_LEARN: true      # bool
```

#### 專案四大節點參數總表（已逐行統計驗證）

1. **`ardupilot_flight_controller`（33 個參數，支援動態重設）** — [`ardupilot_flight_controller_node.cpp#L41-L77`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L41-L77)
   - **外環角度/角加速度限制 (6)**：`ATC_ANG_RLL_P` (`4.5`), `ATC_ANG_PIT_P` (`4.5`), `ATC_ANG_YAW_P` (`4.5`), `ATC_ACCEL_R_MAX` (`18.0`), `ATC_ACCEL_P_MAX` (`18.0`), `ATC_ACCEL_Y_MAX` (`6.0`)
   - **Roll 內環角速度 PID + AFF (6)**：`ATC_RAT_RLL_P` (`0.45`), `I` (`0.15`), `D` (`0.015`), `IMAX` (`0.40`), `FLTD` (`20.0`), `AFF` (`0.008`)
   - **Pitch 內環角速度 PID + AFF (6)**：`ATC_RAT_PIT_P` (`0.45`), `I` (`0.15`), `D` (`0.015`), `IMAX` (`0.40`), `FLTD` (`20.0`), `AFF` (`0.008`)
   - **Yaw 內環角速度 PID + FLTE (5)**：`ATC_RAT_YAW_P` (`0.65`), `I` (`0.08`), `D` (`0.00`), `IMAX` (`0.25`), `FLTE` (`5.0`)
   - **混控 / Spool / 懸停學習 (10)**：`MOT_THST_HOVER` (`6.86`), `MOT_HOVER_LEARN` (`true`), `MOT_MAX_THRUST` (`4.0`), `MOT_YAW_HEADROOM` (`0.25`), `MOT_THST_HEADROOM` (`0.85`), `MOT_SPIN_MIN` (`0.05`), `MOT_SPIN_ARM` (`0.03`), `MOT_SPOOL_TIME` (`0.40`), `MOT_SLEW_ALPHA` (`0.40`), `AUTO_ARM_ON_START` (`true`)
   - **兩份 YAML 對照**：
     - [`arducopter_180_micro_params.yaml`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/arducopter_180_micro_params.yaml)（`sim.launch.py` **預設載入**）：針對 **180mm / 0.22kg** 試驗機（`MOT_THST_HOVER=2.16`, `MOT_MAX_THRUST=3.0`, `ATC_ANG_RLL/PIT_P=5.5`, `ATC_ACCEL_R/P_MAX=25.0`, `MOT_SPIN_MIN=0.04`, `MOT_SPIN_ARM=0.02`, `MOT_SPOOL_TIME=0.35`, `MOT_SLEW_ALPHA=0.45`）。
     - [`arducopter_params.yaml`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/arducopter_params.yaml)：對應早期的 **0.70kg** 較大機型參數（`MOT_THST_HOVER=6.86`, `MOT_MAX_THRUST=4.0`）。

2. **`mission_planner`（15 個參數，支援動態重設）** — [`mission_planner.py#L48-L62`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L48-L62)
   - `takeoff_altitude` (`2.0`), `takeoff_climb_rate` (`1.2`), `landing_descend_rate` (`0.5`), `odom_timeout_sec` (`1.0`), `emergency_max_descent_sec` (`5.0`), `control_mode` (`'dual'`), `auto_yaw_lookahead` (`True`), `l1_lookahead_dist` (`0.90`), `wind_integral_retention` (`0.85`), `mass` (`0.22`), `min_thrust` (`0.6`), `max_thrust` (`8.0`), `require_ekf_healthy` (`False`), `fence_radius` (`4.0`), `fence_alt_max` (`6.0`)。

3. **`ardupilot_mavlink_bridge`（29 個參數，部分支援動態重設）** — [`ardupilot_mavlink_bridge.py#L83-L114`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L83-L114)
   - **連線/辨識 (4)**：`port` (`'/dev/ttyACM0'`), `baud` (`921600`), `fcu_url` (`''`), `board_name` (`'翔大 H7V1 (SDMODELH7V1)'`)
   - **Topic 映射 (5)**：`odom_topic` (`'/odom'`), `vision_odom_topic` (`'/vision_odom'`), `enable_vision_odom` (`True`), `imu_topic` (`'/imu/data'`), `imu_raw_topic` (`'/imu/data_raw'`)
   - **起飛與串流率 (7)**：`takeoff_altitude` (`2.0`), `auto_arm_and_takeoff` (`False`), `stream_rate_attitude` (`50`), `stream_rate_position` (`50`), `stream_rate_extra` (`10`), `stream_rate_raw_sensors` (`50`), `stream_rate_rc_channels` (`20`)
   - **GCS/控制/EKF (4)**：`enable_gcs_forward` (`True`), `gcs_url` (`'127.0.0.1:14550'`), `control_mode` (`'velocity'`), `ekf_require_horiz` (`False`)
   - **推力標定與電池保護 (9)**：`hover_thrust_n` (`6.86`), `hover_thrust_ratio` (`0.45`), `max_total_thrust_n` (`16.0`), `battery_comp_enabled` (`True`), `battery_cells` (`4`), `nominal_voltage` (`16.0`), `battery_warn_voltage` (`14.2`), `battery_crit_voltage` (`13.6`), `auto_rtl_on_critical_battery` (`True`) *(註：`hardware_h7v1.launch.py` 會覆寫為 3S 180mm 規格 `hover_thrust_n=2.16`, `battery_cells=3` 等)*。

4. **`sim_mavlink_gcs_bridge`（11 個參數）** — [`sim_mavlink_gcs_bridge.py#L105-L115`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py#L105-L115)
   - `enable_gcs_forward` (`True`), `gcs_url` (`'127.0.0.1:14550'`), `listen_port` (`0`), `sysid` (`1`), `compid` (`1`), `home_lat` (`24.9678`), `home_lon` (`121.1953`), `home_alt_m` (`140.0`), `battery_cells` (`3`), `nominal_hover_thrust` (`2.16`), `max_motor_thrust` (`3.0`)。
   - 另 `teleop_keyboard` 與 `telemetry_dashboard` 各有 **2 個參數**：`board_name`、`nominal_hover_thrust`。

> 📌 **別搞混的非 ROS 2 檔案**：
> - [`h7v1_serial_params.param`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/h7v1_serial_params.param) 與 [`hj743_serial_params.param`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/hj743_serial_params.param) 是 **ArduPilot 飛控板韌體用的 `.param` 檔**（透過 Mission Planner 燒入 STM32H743 Flash），**不是** ROS 2 節點參數檔。
> - [`src/drone_description/config/controllers.yaml`](file:///D:/uav_ros_ncu/src/drone_description/config/controllers.yaml) 是早期預留的 `ros2_control` 設定檔，目前 **完全沒有** 被 `sim.launch.py` 或 URDF 使用。

---

## Module 4：QoS (Quality of Service) 與 DDS 探索 (`ROS_DOMAIN_ID`)

### 4.1 DDS 探索與 `ROS_DOMAIN_ID`
ROS 2 底層不使用 ROS 1 的 `roscore` 中央伺服器，而是透過 **DDS（Data Distribution Service，Jazzy 預設 FastDDS）** 的 UDP 多播（Multicast）自動探索同網段內的節點：
- **`ROS_DOMAIN_ID`**（預設 `0`，建議範圍 `0 ~ 101`）：同一實驗室有多組同學在同一 Wi-Fi 下測試時，務必設定不同的 `export ROS_DOMAIN_ID=<你的組別>`，否則大家的 `/odom` 與 `/cmd_attitude` 會互相串台！
- **Jazzy 專屬探索範圍控制**：若想把節點完全限制在本機不對外網廣播，可設定：
  ```bash
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # 僅本機通訊 (取代舊版 ROS_LOCALHOST_ONLY=1)
  ```

### 4.2 三大核心 QoS 策略與「看得到卻收不到」經典陷阱

| QoS 策略 | 常用選項 | 意義 |
| :--- | :--- | :--- |
| **`Reliability`**（可靠度） | `RELIABLE` vs `BEST_EFFORT` | `RELIABLE` 掉封包會重傳（適合控制指令）；`BEST_EFFORT` 寧可丟包也不重傳卡頓（適合高頻影像/光達） |
| **`Durability`**（持久性） | `VOLATILE` vs `TRANSIENT_LOCAL` | `TRANSIENT_LOCAL` 會保留最後一筆資料給晚加入的訂閱者（如 `robot_state_publisher` 發布 `/robot_description`） |
| **`History`**（歷史佇列） | `KEEP_LAST(depth)` vs `KEEP_ALL` | 只保留最新 `depth` 筆等待處理 |

#### 本專案現行實作 vs 實機感測器對接陷阱
- **現行程式碼**：在本專案中，所有節點呼叫 `create_publisher(..., 10)` 與 `create_subscription(..., 10)` 都只傳入整數 `10`，代表預設使用 **`KeepLast(10) + RELIABLE + VOLATILE`**。
- **⚠️ 致命相容性規則（Rx/Tx Request vs Offered）**：
  - Publisher 提供 `RELIABLE`，Subscriber 要求 `BEST_EFFORT` $\rightarrow$ ✅ **相容**
  - Publisher 提供 **`BEST_EFFORT`**，Subscriber 要求 **`RELIABLE`** $\rightarrow$ ❌ **不相容！靜默斷聯！**
- **實戰案例**：當你未來在實機掛上真光達（LiDAR）或深度相機時，驅動節點通常以 **`SensorDataQoS` (`BEST_EFFORT` + `VOLATILE`)** 發布 `/scan` 或 `/camera/image_raw`。此時：
  1. `ros2 topic list` **看得到**該 Topic；
  2. 但直接跑 `ros2 topic echo /scan` 或自己寫的 `create_subscription(..., 10)` 會**完全印不出半行資料**！
  - **解法**：使用 `ros2 topic info /scan -v` 檢查兩端 QoS，並於訂閱時指定 `rclpy.qos.qos_profile_sensor_data`（或 CLI 加上 `--qos-profile sensor_data --qos-reliability best_effort`）。

> 💡 **底層通訊深度進階閱讀**：想進一步了解純 C `rcl`、TCP 隊頭阻塞推導、RMW 切換（Fast-DDS / Cyclone-DDS / Zenoh）、RTPS SPDP/SEDP 探索與 `Depth=1` 防緩衝膨脹，請見 **[`docs/04_knowledge_base/01_ros2_architecture/`](../04_knowledge_base/01_ros2_architecture/client_libraries_and_executors.md)** 四篇專題文檔。

---

## Module 5：Launch 系統 (`*.launch.py`) 與 `ros_gz_bridge`

### 5.1 Python Launch 檔核心元件解析
ROS 2 用 Python 撰寫 Launch 檔，同時啟動多個節點並注入參數：

| 語法元件 | 在專案中的實際用途 |
| :--- | :--- |
| **`DeclareLaunchArgument`** | 宣告 CLI 可傳入的參數（如 `headless:=true`、`mass:=0.22`） |
| **`LaunchConfiguration('...')`** | 在執行期取出使用者傳入的參數值 |
| **`IfCondition(...)`** | 條件式啟閉節點（如 `condition=IfCondition(LaunchConfiguration('launch_dashboard'))`） |
| **`OpaqueFunction(function=launch_setup)`** | 延後到執行期才取得 `LaunchConfiguration` 的實際字串（用來做 `xacro.process_file` 或 `if flight_stack == 'native':` 分支，詳見 [`sim.launch.py#L11-L186,L316`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py#L11-L186)） |
| **`remappings`** | 重新命名 Topic（如 `('/model/quadrotor/odometry', '/odom')`） |
| **`parameters=[yaml_path, {...}]`** | 參數覆寫順序：**後者蓋過前者**！`sim.launch.py#L107-L113` 先載入 `arducopter_180_micro_params.yaml`，再用 inline dict 覆寫 `MOT_THST_HOVER` 與 `MOT_MAX_THRUST` |

### 5.2 Launch 實碼關鍵提醒（3 個真實專案細節）

1. **`ParameterValue` 浮點數型別陷阱**（[`sim.launch.py#L109-L112`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py#L109-L112)）：
   `sim.launch.py` 直接將 `'MOT_THST_HOVER': LaunchConfiguration('hover_thrust')` 塞進 `parameters` 字典，沒有包上 `ParameterValue(..., value_type=float)`。`launch_ros` 會把純字串交給 YAML 解析器自動猜型別——如果執行指令輸入 `hover_thrust:=2.16` 沒問題；但若輸入沒有小數點的整數 `hover_thrust:=2`，YAML 會解析成 **`int`**，導致 C++ `as_double()` 拋出 **`ParameterTypeException`**！正確工程寫法應為 `ParameterValue(LaunchConfiguration('hover_thrust'), value_type=float)`。
2. **`drone_description/package.xml` 缺少 `<exec_depend>`**：
   檢視 [`src/drone_description/package.xml`](file:///D:/uav_ros_ncu/src/drone_description/package.xml)，只列了 `ament_cmake` 與 lint 工具，未宣告 `robot_state_publisher`、`ros_gz_sim`、`ros_gz_bridge`、`xacro`、`ardupilot_drone_core`、`drone_mission_planner` 的執行期相依性（若在全新容器用 `rosdep install` 不會自動補裝這些執行期套件）。
3. **`hardware_h7v1.launch.py` 的 `xterm` 依賴與對比**：
   - [`hardware_h7v1.launch.py#L226`](file:///D:/uav_ros_ncu/src/drone_description/launch/hardware_h7v1.launch.py#L226)（及 `hardware_hj743.launch.py#L132`）對 `teleop_keyboard` 設定了 `prefix='xterm -e'`，但 [`.devcontainer/Dockerfile`](file:///D:/uav_ros_ncu/.devcontainer/Dockerfile) **並未安裝 `xterm`**！因此在容器內執行 `launch_teleop:=true` 會報找不到 `xterm`，請保持 `launch_teleop:=false` 並改在第二個終端執行 `./teleop.sh`。
   - **兩大啟動檔比較**：`sim.launch.py` 啟動 Gazebo + `robot_state_publisher` + `parameter_bridge` + 200Hz C++ 飛控 + `motor_bridge` + `sim_mavlink_gcs_bridge` + `mission_planner`；`hardware_h7v1.launch.py` 則完全不開 Gazebo 與 C++ 飛控，改由 `ardupilot_mavlink_bridge.py` 直連實體飛控板。

### 5.3 `ros_gz_bridge/parameter_bridge` 與模擬物理引擎說明

在 [`sim.launch.py#L67-L85`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py#L67-L85)，跨界橋接器的標準語法為：
```text
<Topic名稱>@<ROS2_訊息型別><方向符號><Gazebo_訊息型別>
```
- **`]`**（ROS 2 $\rightarrow$ Gazebo 單向）：`/quadrotor/cmd_thrust_rotor_0@std_msgs/msg/Float64]gz.msgs.Double`
- **`[`**（Gazebo $\rightarrow$ ROS 2 單向）：`/model/quadrotor/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry`、`/clock`、`/imu/data`、`/camera/image_raw`、`/camera/camera_info`
- **`@`**（雙向橋接）：可雙向同步，但容易造成迴圈重發（Echo Loop），故本專案嚴格使用單向 `[` 與 `]`。

* **為什麼需要 `motor_bridge.py`？**  
  因為 C++ 控制器一次算出 4 顆馬達推力並打包發送至 `/velocity_controller/commands`（`Float64MultiArray`），而 Gazebo 的 `gz-sim-thruster-system` 每個螺旋槳外掛只聽各自獨立的純量 `gz.msgs.Double` Topic（`/quadrotor/cmd_thrust_rotor_0..3`），所以 [`motor_bridge.py`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/motor_bridge.py) 擔任「一對四分流器」。
* **`empty.sdf` vs 未使用的 `drone_world.sdf`**：  
  [`sim.launch.py#L42`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py#L42) 啟動 Gazebo 內建的 `empty.sdf`（預設使用 **DART** 物理引擎）；而專案內雖然還有一份 [`src/drone_description/worlds/drone_world.sdf`](file:///D:/uav_ros_ncu/src/drone_description/worlds/drone_world.sdf)（設定 250Hz **ODE** 物理引擎），但目前並未被任何 Launch 檔載入。

---

## Module 6：TF2、URDF / Xacro 與座標系標準（REP 103 / REP 105 / REP 145）

### 6.1 URDF / Xacro 模型與 TF 樹結構
專案使用參數化 Xacro 巨集 [`quadrotor.urdf.xacro`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro)（並被 [`quadrotor_micro_180.urdf.xacro`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor_micro_180.urdf.xacro) 引入），支援透過 `sim.launch.py` 參數覆寫質量、軸距、槳半徑。

由 [`robot_state_publisher`](file:///D:/uav_ros_ncu/src/drone_description/launch/sim.launch.py#L50-L55) 解析出來的運動學 Link/Joint 樹如下：

```mermaid
flowchart TD
    ODOM["odom (世界原點參考系)<br/>⚠️ 目前無動態 TF broadcaster 發布 odom -> base_link"]
    BASE["base_link (機體質心, FLU)"]
    FC["fc_board_link<br/>(3x3cm H7V1 飛控板)"]
    CAM["camera_link<br/>(前視 FPV, 仰角 15° = -0.2618 rad)"]
    R0["rotor_0_link (前左 FL, CCW)"]
    R1["rotor_1_link (後左 RL, CW)"]
    R2["rotor_2_link (後右 RR, CCW)"]
    R3["rotor_3_link (前右 FR, CW)"]

    ODOM -.->|"僅透過 /odom Topic 傳遞<br/>(尚未廣播至 /tf)"| BASE
    BASE -->|"fixed (fc_board_joint)"| FC
    BASE -->|"fixed (camera_joint)"| CAM
    BASE -.->|"revolute ±10000 rad<br/>⚠️ 無 /joint_states 發布者"| R0 & R1 & R2 & R3
```

> [!NOTE]
> **實碼 TF2 缺口提醒（在 RViz2 開啟模型時會遇到）**：
> 1. **`robot_state_publisher` 只把 `fixed` 關節（`fc_board_link`、`camera_link`）發布到 `/tf_static`**。4 顆馬達關節 (`rotor_0..3_joint`) 在 URDF 中是 **`revolute`**（限位 `[-10000, 10000]` rad），需要有 `/joint_states` Topic 才會計算並發布到 `/tf`。因專案目前沒有 `joint_state_publisher` 或 Gazebo joint state bridge，RViz2 會顯示 4 個馬達 link 缺少 TF。
> 2. **目前沒有任何節點把 `/odom` 轉換並廣播成 `odom -> base_link` 的動態 `/tf` 變換**。若在 RViz2 將 Fixed Frame 設為 `odom`，無人機模型不會跟著 `/odom` 移動（要設為 `base_link` 或自行補一個 15 行的 `tf2_ros::TransformBroadcaster` 節點）。

---

### 6.2 航空與機器人三大座標標準（REP 103 / REP 105 / REP 145）

這是無人機整合最容易出錯的核心觀念：

#### 1. **REP 103（ROS 2 座標軸方向） vs ArduPilot 航太座標**

| 座標系 | ROS 2 標準 (REP 103) | ArduPilot / MAVLink 標準 | 專案轉換公式（[`ardupilot_mavlink_bridge.py#L318-L326,L935-L970`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L318-L326)） |
| :--- | :--- | :--- | :--- |
| **世界座標 (World)** | **ENU**：+X 東、+Y 北、+Z 天 | **NED**：+X 北、+Y 東、+Z 地 | $x_{\text{ENU}} = y_E,\; y_{\text{ENU}} = x_N,\; z_{\text{ENU}} = -z_D$<br/>$\psi_{\text{ENU}} = \frac{\pi}{2} - \psi_{\text{NED}}$ |
| **機體座標 (Body)** | **FLU**：+X 前、+Y 左、+Z 上 | **FRD**：+X 前、+Y 右、+Z 下 | $\phi_{\text{FLU}} = \phi_{\text{FRD}},\; \theta_{\text{FLU}} = -\theta_{\text{FRD}},\; \dot{\psi}_{\text{FLU}} = -\dot{\psi}_{\text{FRD}}$ |

#### 2. **REP 105（`odom` vs `base_link` 速度分離規範）**
在標準 `nav_msgs/msg/Odometry` 訊息中，**位置與速度位於不同座標系**！
- `header.frame_id = 'odom'`：表示 `pose.pose`（位置與姿態四元數）是在 **World ENU** 下描述。
- `child_frame_id = 'base_link'`：表示 `twist.twist`（線速度與角速度）是在 **Body FLU 機體系** 下描述！
- **為什麼這點至關重要？**  
  Gazebo 輸出的 `/odom` 速度預設就在機體系；因此 [`ardupilot_mavlink_bridge.py#L329-L340`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L329-L340) 把 H7V1 回傳的世界速度經 $R_z(-\psi)$ 轉回機體 FLU 才發布到 `/odom`，讓上層 [`mission_planner.py#L615-L623`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L615-L623) 無論在模擬還是實機，都能統一以 $R_z(+\psi)$ 轉回世界 ENU，絕不發生二次旋轉錯誤。

#### 3. **REP 145（IMU 感測器約定）**
- 依據 ROS REP 145，若一顆原始 IMU 尚未經過姿態融合濾波，必須將 `orientation_covariance[0]` 設為 **`-1.0`**，告知下游訂閱者「請忽略 `orientation` 四元數欄位」。
- 本專案實機橋接器的 [`publish_imu_raw()`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py#L1084-L1098) 在 **`/imu/data_raw`** 嚴格遵守 REP 145 設定 `orientation_covariance[0] = -1.0`；只有 **`/imu/data`** 才帶有融合後的有效四元數。

---

## Module 7：實戰 ROS 2 CLI 除錯手冊與已知程式碼提醒

### 7.1 ROS 2 CLI 除錯指令速查（全部對應本專案真實名稱）

```bash
# 1. Node 診斷
ros2 node list
ros2 node info /ardupilot_flight_controller   # 查看該節點所有 Sub / Pub / Service / Action

# 2. Topic 監控、QoS 診斷與手動注入測試
ros2 topic list -t                            # 列出所有話題與其型別
ros2 topic info -v /odom                      # 檢查發布/訂閱數量與各自 QoS 設定 (極關鍵!)
ros2 topic hz /odom                           # 量測 /odom 實際發布頻率 (Hz)
ros2 topic bw /camera/image_raw               # 量測相機影像佔用的網路頻寬
ros2 topic echo /drone/flight_state           # 即時印出 FSM 狀態
ros2 topic echo /ardupilot/spool_state --once # 只印一筆就退出

# 緊急上鎖 / 解鎖手動指令 (測試用)
ros2 topic pub --once /ardupilot/cmd_arm std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /ardupilot/cmd_arm std_msgs/msg/Bool "{data: true}"

# 3. Service 查詢與手動呼叫 (內建參數服務)
ros2 service list -t
ros2 service type /ardupilot_flight_controller/get_parameters
ros2 service call /ardupilot_flight_controller/get_parameters \
  rcl_interfaces/srv/GetParameters "{names: ['MOT_THST_HOVER', 'ATC_RAT_RLL_P']}"

# 4. Parameter 查詢、熱更新與匯出
ros2 param list /mission_planner
ros2 param get /mission_planner fence_radius
ros2 param set /mission_planner fence_radius 5.0
ros2 param set /ardupilot_flight_controller ATC_RAT_RLL_P 0.42
ros2 param dump /ardupilot_flight_controller   # 匯出目前所有執行中參數成 YAML 格式

# 5. Interface 欄位結構查詢 & 系統健檢
ros2 interface show nav_msgs/msg/Odometry
ros2 interface show rcl_interfaces/srv/SetParameters
ros2 doctor --report                          # 檢查網路、QoS、套件版本是否有警告

# 6. 視覺化除錯 GUI 工具 (需確認 DISPLAY X11 正常)
ros2 run rqt_graph rqt_graph                  # 繪製即時 Node-Topic 計算圖
ros2 run rqt_plot rqt_plot /odom/pose/pose/position/z /drone/nav_metrics/data[5]
ros2 run rqt_image_view rqt_image_view        # 查看 /camera/image_raw FPV 畫面
ros2 run rviz2 rviz2                          # 檢視 URDF / TF / PoseStamped
```

---

### 7.2 `[實碼現況提醒]`：除錯時你必須知道的三個程式碼既有行為

閱讀與除錯本專案時，請將這三個經源碼逐行確認的行為記在心裡，避免誤判問題來源：

> [!IMPORTANT]
> **`[實碼現況提醒]`**
> 1. **180mm 機型下 `ardupilot_flight_controller` 內環積分器 (`I-term`) 預設處於鎖定狀態**：
>    在 [`ardupilot_flight_controller_node.cpp#L448`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L448) 中，地面防風積分的門檻寫死為 `bool limit_integrator = (target_thrust_ < 5.0) || ...;`。早期 0.70kg 機型懸停推力為 `6.86 N`（`> 5.0 N`）會正常解鎖積分；但切換為 180mm / 0.22kg 試驗機後，懸停總推力僅 **`2.16 N`**（恆小於 `5.0 N`），導致飛行中 `limit_integrator` 永遠為 `true`，內環 Roll/Pitch/Yaw 積分器會維持在 `0.0`（目前靠 P+D+AFF 與上層 `mission_planner` 速度積分器支撐懸停）。
> 2. **`native_flight_controller` 硬編碼 `6.86` 與 0.70kg 增益**：
>    若切換 `flight_stack:=native`，[`native_flight_controller.cpp#L160,L231`](file:///D:/uav_ros_ncu/src/native_drone_core/src/native_flight_controller.cpp#L160) 在 `/ardupilot/saturation_flags` 第 9 欄（索引 `[8]`）寫死回傳 `6.86`，且不讀取 YAML 參數，僅供對照組測試使用。
> 3. **C++ 節點垂直加速度微分假設 `/odom` 為固定 `0.02s`**：
>    [`ardupilot_flight_controller_node.cpp#L360`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp#L360) 計算 `current_az_` 時寫死 `/ 0.02`，並以系統牆鐘 200Hz/50Hz Timer 運作（未啟用 `use_sim_time`）。若模擬器幀率大幅下降，建議優先檢查 Gazebo RTF 是否偏離 `1.0`。
