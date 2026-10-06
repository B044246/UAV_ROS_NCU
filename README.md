# UAV ROS NCU - 四軸無人機 ROS 2 & Gazebo 物理模擬系統

本專案為中央大學無人機專題之四軸飛行器（Quadrotor）模擬與自主控制系統。系統架構基於 **ROS 2 Jazzy Jalisco** 與 **Gazebo Sim 8 (Harmonic)**，結合原生 C++ 姿態內環控制器與 Python 自主任務導航外環，實現端到端的無人機起飛、懸停與姿態控制模擬。

---

## 系統架構圖 (System Architecture)

```mermaid
graph TD
    subgraph 高層任務導航層 (Python)
        MP[drone_mission_planner<br/>mission_planner] -->|/cmd_attitude<br/>(總推力, 目標 Roll/Pitch/Yaw)| FC
    end

    subgraph 底層飛控內環 (C++ 100Hz)
        FC[native_drone_core<br/>flight_controller_node] -->|/velocity_controller/commands<br/>(4 顆馬達推力陣列)| MB
    end

    subgraph 物理驅動橋接層
        MB[drone_mission_planner<br/>motor_bridge] -->|/quadrotor/cmd_thrust_rotor_0..3| PB[ros_gz_bridge<br/>parameter_bridge]
    end

    subgraph Gazebo 物理模擬環境 (Gazebo Harmonic + DART)
        PB -->|gz.msgs.Double| TH[gz-sim-thruster-system<br/>4 軸獨立推進器]
        TH --> QUAD[四軸無人機模型<br/>X 配置, 1.2 kg]
        QUAD --> ODOM_PUB[gz-sim-odometry-publisher-system]
    end

    ODOM_PUB -->|/model/quadrotor/odometry| PB
    PB -->|/odom| FC
    PB -->|/odom| MP
```

---

## 核心套件說明 (Package Overview)

| 套件名稱 | 語言 | 描述 |
| :--- | :--- | :--- |
| **`drone_description`** | Xacro / Python | 定義四軸無人機 URDF 物理模型、4 軸螺旋槳 Revolute 轉軸、Gazebo Thruster 外掛與 Odometry 反饋，並提供主模擬啟動腳本 `sim.launch.py`。 |
| **`native_drone_core`** | C++ (rclcpp) | 運行於 100Hz 的原生姿態穩定控制器，接收目標姿態與 `/odom` 反饋，執行 PD 姿態修正混控矩陣，精準解算 4 顆馬達獨立推力。 |
| **`drone_mission_planner`** | Python | 包含導航大腦 `mission_planner`（閉環高度 PID 爬升與 2.0m 定高懸停）及 `motor_bridge`（將馬達陣列橋接至 Gazebo 獨立頻道）。 |
| **`drone_dashboard`** | Python / Qt | 提供無人機飛行狀態監控介面。 |

---

## 關鍵技術修復與改良 (Key Engineering Improvements)

1. **DART 物理引擎連續旋轉關節相容性**：
   - Gazebo Harmonic 搭配 DART 時，URDF 中的 `continuous` 關節若無上下限會被物理引擎強制視為固定關節（Fixed Joint）。本專案全面升級為 `revolute` 關節並配置適當行程極限，使螺旋槳得以真實旋轉並產生動態升力。
2. **馬達混控矩陣符號修正 (Motor Mixer Fix)**：
   - 依據 ROS REP 103 右手坐標系（+X 前、+Y 左、+Z 上），嚴格校正俯仰（Pitch）與滾轉（Roll）力矩的正負反饋方向，消除正反饋翻滾失控問題。
3. **推進器物理單位直連 (Direct Thrust Interface)**：
   - 修正誤用平方根轉角速度的邏輯，直接以牛頓（Newtons）推力訊號發布至 `gz-sim-thruster-system`，確保精準克服 11.77 N 機體重力。
4. **閉環垂直定高懸停控制器**：
   - 於任務層整合高度與垂直速度微分反饋，實現平穩起飛並於 2.0 公尺處零超調精確懸停（穩定誤差 < 2mm，姿態誤差 0.0°）。

---

## 快速開始 (Quick Start)

### 1. 環境需求 (Prerequisites)
- **VS Code Dev Container (推薦)**：適用於 Windows 10/11 (WSL2 + Docker Desktop) 或 Linux。提供開箱即用的 ROS 2 Jazzy 與 Gazebo 環境，配置一致、免去環境污染，極適合多人協作開發。
- **原生 Linux 環境**：Ubuntu 24.04、ROS 2 Jazzy、Gazebo Sim 8 (Harmonic)、`ros-jazzy-ros-gz` 與 `ros-jazzy-xacro`。

### 2. 雙顯卡筆電硬體加速設定 (NVIDIA GPU Acceleration)
若使用含有獨立顯卡（如 NVIDIA RTX 4050/3060 等）的 Windows 筆電，Windows 預設常將 WSLg / X11 模擬畫面派給省電內顯或 CPU 軟體渲染，導致 Gazebo 畫面幀率偏低。請依照下列步驟切換為獨顯渲染：

1. **設定 Windows 圖形偏好**：
   - 按 `Win + I` 開啟 Windows **「設定」** $\rightarrow$ **「系統」** $\rightarrow$ **「顯示器」** $\rightarrow$ **「圖形」**（或直接搜尋「圖形設定」）。
   - 在「新增應用程式」點擊 **「瀏覽」**，手動加入 WSL 相關核心程序：
     - `C:\Windows\System32\wsl.exe`
     - `C:\Program Files\WSL\wslhost.exe`（若存在）
   - 點選新增的項目 $\rightarrow$ 點擊 **「選項」** $\rightarrow$ 勾選 **「高效能 (High Performance)」**（指定您的 NVIDIA 獨顯）並點擊儲存。
2. **重啟 WSL 生效**：
   - 在 Windows PowerShell 執行：
     ```powershell
     wsl --shutdown
     ```
   - 重新以 VS Code 打開專案容器（Reopen in Container）。
3. **驗證 GPU 渲染狀態**：
   - 在容器或 Linux 終端中執行：
     ```bash
     glxinfo -B
     ```
   - 若 `OpenGL renderer string` 顯示 `D3D12 (NVIDIA GeForce ...)`，即代表 Gazebo 3D 物理視窗已成功由 NVIDIA 獨立顯卡進行硬體加速渲染。

### 3. 編譯工作區 (Build)
```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

### 4. 執行飛行模擬 (Run Simulation)

#### 無人機自主起飛與定高懸停 (GUI 模式)
```bash
ros2 launch drone_description sim.launch.py launch_mission:=true
```

#### 無人機自主起飛與定高懸停 (Headless 伺服器模式)
適合無顯示器環境或 CI/CD 自動化測試：
```bash
ros2 launch drone_description sim.launch.py headless:=true launch_mission:=true
```

### 5. 執行自動化飛行驗證腳本 (Automated Flight Test)
工作區已內建自動化飛行測試與高度監測工具：
```bash
bash run_flight_test.sh
```
測試將自動拉起完整模擬堆疊，監聽 10 秒即時飛行狀態，輸出起飛高度增益並自動完成驗證退出。

### 6. 即時飛行遙測儀表板 (Live HUD Telemetry Dashboard)
在模擬進行時，可隨時在終端機中開啟即時 HUD 監控面板，即時查看各馬達推力、轉速 (RPM)、定高進度條與姿態儀：
```bash
bash show_telemetry.sh
# 或是直接透過 ROS 2 啟動:
ros2 run drone_mission_planner telemetry_dashboard
```

### 7. 互動式鍵盤遙控 + 即時 HUD 儀表板 (Interactive Teleop & HUD)
開啟終端機執行遙控節點，即可在同一個視窗同時監控即時馬達推力、姿態、頻率與高度，並透過鍵盤即時手動操控無人機：
```bash
bash teleop.sh
# 或直接透過 ROS 2 啟動:
ros2 run drone_mission_planner teleop_keyboard
```
**操控指南 (按一下即調整目標參數，免按 Enter！)**：
- `W` / `S` 或 `↑` / `↓`：前進 / 後退 (每次按鍵微調目標 Pitch ±2.5°)
- `A` / `D` 或 `←` / `→`：左移 / 右移 (每次按鍵微調目標 Roll ±2.5°)
- `R` / `F`：調高 / 調低目標高度 (每次按鍵微調高度 ±0.2m)
- `Q` / `E`：左轉偏航 / 右轉偏航 (每次按鍵微調偏航率 ±15°/s)
- `Space` (空白鍵) 或 `X`：煞車！姿態角與偏航立即歸零回正，定高懸停
- `Ctrl + C`：退出程式

---

## 授權條款 (License)
Apache-2.0 License
