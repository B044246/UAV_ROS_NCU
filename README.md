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

### 1. 環境需求與軟體安裝 (Prerequisites)
- **VS Code** 與 **Dev Containers** 擴充套件 (`ms-vscode-remote.remote-containers`)
- **Docker Desktop** (建議啟用 WSL 2 backend)
- **VcXsrv / XLaunch (Windows X11 視窗伺服器)**：
  - 用於將 Docker 容器內的 Gazebo 3D 模擬畫面投影至 Windows 桌面。
  - 下載安裝：[VcXsrv Windows X Server (SourceForge)](https://sourceforge.net/projects/vcxsrv/)

---

### 2. Windows XLaunch 關鍵設定步驟 (解決沒畫面的關鍵！)
每次啟動專案前，請務必先在 Windows 中開啟 **XLaunch** 並依照下列步驟配置：

1. **Display settings**：
   - 建議選擇 **`One window without titlebar`**（全視窗無標題列，最穩定且不閃爍）或 `Multiple windows`。
   - **Display number**：請填寫 **`0`**。
2. **Client startup**：
   - 選擇 **`Start no client`** $\rightarrow$ 下一步。
3. **Extra settings (最重要步驟，否則會黑屏或連線拒絕！)**：
   - 勾選 **`Clipboard`**
   - 勾選 **`Primary Selection`**
   - 勾選 **`Native opengl`**（若畫面黑屏或殘影可嘗試取消勾選）
   - ⭐ **務必勾選 `Disable access control`**（取消存取控制，允許 Docker 容器連線）。
4. **完成並允許防火牆**：
   - 點擊「完成」。若 Windows Defender 防火牆跳出通知，**務必勾選「私人網路」與「公用網路」允許通過**。
   *(可點擊「Save configuration」儲存捷徑，下次雙擊即可一鍵啟動)*

---

### 3. 開啟專案容器並編譯 (Open in Container & Build)

1. 用 VS Code 開啟本專案資料夾。
2. 按 `F1` 鍵（或點擊左下角綠色 `><` 按鈕），選擇 **`Dev Containers: Reopen in Container`**。
3. 容器啟動後，VS Code 會自動載入開發環境並綁定顯示頻道 (`DISPLAY=host.docker.internal:0.0`)。
4. 在容器終端機中編譯工作區：
   ```bash
   cd /workspace
   colcon build
   source install/setup.bash
   ```

> 💡 **顯示排錯小技巧**：
> 若啟動模擬時出現 `could not connect to display`，請在容器終端機輸入：
> ```bash
> export DISPLAY=host.docker.internal:0.0
> ```
> 即可手動指定連接至 Windows XLaunch。

---

### 4. 執行模擬與現在的操作方式 (How to Run & Control)

專案已完全整合**自動起飛懸停**與**互動式 HUD 鍵盤微調遙控**。請開啟兩個終端機：

#### 終端機 1：啟動物理模擬 (Gazebo 3D 視窗)
```bash
ros2 launch drone_description sim.launch.py
```
- Gazebo 視窗將出現在 XLaunch 畫面上。
- 無人機會自動解鎖、平穩起飛，並在 **2.0 公尺** 高度穩定懸停待命！

#### 終端機 2：啟動即時遙測 HUD 儀表板與鍵盤遙控
```bash
bash teleop.sh
```
*(或執行 `ros2 run drone_mission_planner teleop_keyboard`)*
- 終端機 2 會即時刷新 HUD 面板（顯示各軸馬達推力、RPM 轉速、總推力與 TWR、姿態角、即時高度與進度條）。
- **免按 Enter！按一下即刻微調目標參數！**

---

### 5. 最新鍵盤操控指令一覽 (Interactive Teleop Controls)

控制採用**步進累加式 (Latching Step Control)**，按一下即可調整一個檔位，鬆開後目標持續維持，並避開筆電鍵盤衝突：

| 操作動作 | 按鍵 | 效果說明 (按一下即調整，免 Enter) |
| :--- | :--- | :--- |
| **前後平移 (Pitch)** | **`W`** 或 **`↑`**（前進）<br>**`S`** 或 **`↓`**（後退） | 每次按鍵微調目標俯仰角 **±2.5°**（可連續按累積加速，上限 ±12°） |
| **左右平移 (Roll)** | **`A`** 或 **`←`**（左移）<br>**`D`** 或 **`→`**（右移） | 每次按鍵微調目標滾轉角 **±2.5°**（可連續按累積加速，上限 ±12°） |
| **高度升降 (Altitude)** | **`R`**（上升）<br>**`F`**（下降） | 每次按鍵微調目標高度 **±0.2 公尺**（如 2.0m $\rightarrow$ 2.2m $\rightarrow$ 2.4m） |
| **轉向偏航 (Yaw)** | **`Q`**（左轉逆時針）<br>**`E`**（右轉順時針） | 每次按鍵微調偏航角速度 **±15°/s**（真實物理力偶旋轉，上限 60°/s） |
| **一鍵煞車回正** | **`Space (空白鍵)`** 或 **`X`** | **煞車！** 俯仰、滾轉與偏航立即歸零回正，保持當前高度定高懸停 |
| **退出遙控** | **`Ctrl + C`** | 安全恢復終端機原始設定並關閉 |

---

### 6. 自動化飛行驗證與獨立 HUD 監控 (Tools)

- **自動化飛行驗證 (Headless 快速測試)**：
  ```bash
  bash run_flight_test.sh
  ```
- **獨立即時遙測儀表板 (僅監看數值)**：
  ```bash
  bash show_telemetry.sh
  ```

---

## 授權條款 (License)
Apache-2.0 License
