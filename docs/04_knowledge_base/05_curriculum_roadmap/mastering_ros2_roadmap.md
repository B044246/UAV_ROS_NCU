# 🗺️ 《Mastering ROS 2 (4th Ed)》16 章與無人機專案實務對照總表 (`mastering_ros2_roadmap.md`)

> **所屬模組**：模組五 — 教材進度地圖 (`docs/04_knowledge_base/05_curriculum_roadmap/`)  
> **對標教材**：*Mastering ROS 2 for Robotics Programming (Fourth Edition, 2025/2026)*  
> **對標專案**：`UAV_ROS_NCU` (`D:\uav_ros_ncu`) — ROS 2 Jazzy + Gazebo Harmonic + SDMODEL H7V1 雙軌無人機系統

---

## 1. 全書 16 章學習進度與專案實作對齊表

本表將教材全書 16 章與你專案中現有套件（`native_drone_core`、`ardupilot_drone_core`、`drone_mission_planner`、`drone_description`、`drone_dashboard`）逐一對齊，標註「已完成實作」與「後續進階延伸方向」。

| 章節 | 教材核心主題 | 本專案現有實作與文檔錨點 | 學習狀態 / 下一步實作目標 |
| :---: | :--- | :--- | :--- |
| **Ch. 1** | ROS 2 架構、DDS、RMW、Client Libraries 與 QoS | [`01_ros2_architecture/`](../01_ros2_architecture/client_libraries_and_executors.md)<br/>[`ros2_foundations_and_project_architecture.md`](../../01_manuals/ros2_foundations_and_project_architecture.md) | ✅ **已完成理論沉澱**（Client Libs / TCP-UDP / RMW / DDS / QoS） |
| **Ch. 2** | Workspace、Colcon、Packages、Nodes 與 Topics | `src/` 6 大套件、[`Module 1-3`](../../01_manuals/ros2_foundations_and_project_architecture.md#module-1workspacecolcon-編譯與-underlay--overlay-機制) | ✅ 已掌握，下一步練習獨立 `drone_interfaces` 自訂 `.msg` |
| **Ch. 3** | Services、Actions、Parameters 與 Lifecycle Nodes | 內建 `GetParameters`/`SetParameters` Service + 88 個節點參數（[`mission_planner.py`](../../../src/drone_mission_planner/drone_mission_planner/mission_planner.py)） | 🔄 **下一講重點**：將 C++ 飛控升級為 **Lifecycle Node**（Unconfigured $\to$ Inactive $\to$ Active）與自訂 Action |
| **Ch. 4** | Launch 系統、YAML 參數檔與工具鏈 | [`sim.launch.py`](../../../src/drone_description/launch/sim.launch.py)、`hardware_h7v1.launch.py`、`arducopter_180_micro_params.yaml` | ✅ 已實戰應用（含 `OpaqueFunction` 與 `ParameterValue` 提醒） |
| **Ch. 5** | URDF / Xacro 機器人建模與 TF2 座標變換 | [`quadrotor.urdf.xacro`](../../../src/drone_description/urdf/quadrotor.urdf.xacro)、`robot_state_publisher`、[`world_frame_decoupling.md`](../02_flight_control/world_frame_decoupling.md) | ✅ 已建立 0.70kg / 0.22kg 四軸模型與 ENU/FLU 解耦 |
| **Ch. 6** | Gazebo Harmonic 物理模擬與 `ros_gz_bridge` | [`sim.launch.py#L47-L65`](../../../src/drone_description/launch/sim.launch.py#L47-L65)、[`wsl2_gpu_acceleration_guide.md`](../04_simulation_and_env/wsl2_gpu_acceleration_guide.md) | ✅ 已打通推力、里程計、IMU、FPV 相機橋接與 RTX 4050 加速 |
| **Ch. 7** | 感測器整合（IMU、LiDAR、Camera）與資料處理 | `/imu/data`、`/camera/image_raw`、[`alan_x150_sim_mounting_guide.md`](../../01_manuals/alan_x150_sim_mounting_guide.md) | 🔄 後續結合 `SensorDataQoS` 掛載實體光達 / 下視光流 ToF |
| **Ch. 8** | `ros2_control` 硬體抽象與控制器框架 | `src/drone_description/config/controllers.yaml`（保留範本），專案採自研 C++ 200Hz 串級控制器 | 📌 理解 `ros2_control` 與飛控 MAVLink/直驅架構之差異 |
| **Ch. 9** | SLAM 與定位（`slam_toolbox`、EKF 融合） | ArduPilot EKF3 24 維 ES-EKF（[`module_04_state_space_and_advanced.md`](../../theory_masterclass/module_04_state_space_and_advanced.md)） | ⏳ 規劃：整合室內 VIO (`/vision_odom`) 注入 EKF3 |
| **Ch. 10** | Nav2 自主導航堆疊與路徑規劃 | 專案自研 **L1 幾何導引 + 8 態 FSM + 3D 圍籬**（[`03_mission_navigation/`](../03_mission_navigation/flight_state_machine.md)） | ⏳ 規劃：對比 2D Nav2 與 3D 無人機路徑規劃（A* / Minimum Snap） |
| **Ch. 11** | 行為樹（Behavior Trees）與任務編排 | 目前以 Python 8 態 FSM 實作（`FlightState`） | ⏳ 規劃：了解何時從 FSM 演進至 BehaviorTree.CPP |
| **Ch. 12** | MoveIt 2 機械臂運動規劃 | （地面機械臂專章，非四軸核心） | 📌 概念速覽（或用於未來空中機械臂延伸） |
| **Ch. 13** | 視覺處理（OpenCV / `cv_bridge`）與 AI 感知 | 模擬器已開啟 640×480 @ 30fps `/camera/image_raw` | ⏳ 規劃：以 `cv_bridge` 實作 ArUco 視覺精準降落 |
| **Ch. 14** | 嵌入式與微控制器整合（micro-ROS / MAVLink） | [`ardupilot_mavlink_bridge.py`](../../../src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py) + SDMODEL H7V1 (STM32H743) | ✅ 已打通 Type-C 921600 MAVLink 與數位孿生 |
| **Ch. 15** | 多機系統、DDS 安全（SROS 2）與效能最佳化 | [`rmw_and_dds_deep_dive.md`](../01_ros2_architecture/rmw_and_dds_deep_dive.md)（`ROS_DOMAIN_ID`、Cyclone/Zenoh） | ⏳ 規劃：多無人機 Namespace 隔離與 Composable Nodes 零拷貝 |
| **Ch. 16** | 自訂 RQt 外掛與人機介面開發（Qt / `rqt_gui`） | [`src/drone_dashboard/`](../../../src/drone_dashboard/)（已有 `dashboard.ui` 與 `plugin.xml` 骨架） | ⏳ 規劃：將 `drone_dashboard` 骨架實作為完整飛行儀表板外掛 |

---

## 2. 推薦學習與實作節奏

1. **第一階段（已完成）**：吃透 Ch. 1–2 底層通訊架構（[`01_ros2_architecture/`](../01_ros2_architecture/client_libraries_and_executors.md)），並對齊專案現有的飛控（[`02_flight_control/`](../02_flight_control/attitude_control_and_pd.md)）與導航實碼（[`03_mission_navigation/`](../03_mission_navigation/flight_state_machine.md)）。
2. **第二階段（即將進行）**：深入 Ch. 3 — 建立獨立介面套件 `drone_interfaces`（自訂 `.msg` / `.srv` / `.action`），並練習將飛控節點改造為 ROS 2 **Lifecycle Node**。
3. **第三階段（進階應用）**：進入 Ch. 13（視覺 ArUco 降落）、Ch. 15（多機通訊與 Zenoh）與 Ch. 16（補完 `drone_dashboard` RQt 外掛）。
