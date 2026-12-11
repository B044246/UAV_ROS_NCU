# 🛸 SDMODEL H7V1 單板實測與全棧自動化驗證報告 (`2026-12-01`)

> **受測硬體**：台灣翔大模型 **`SDMODEL H7V1`**（`SDMODELH7V1`，官方原版 `ArduCopter V4.7.1`，`COM3 @ 115200 bps`）  
> **軟體環境**：Windows + WSL2 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic

---

## 一、 實體 `SDMODEL H7V1` (`COM3`) 單板自動化體檢實測數據

執行指令：
```powershell
python scripts\test_h7v1_bench_suite.py --port COM3 --baud 115200 --synth-mode both
```

### 1. 板載感測器基準量測 (`[1/4]`, 3.5 秒採樣)
| 感測器項目 | 實測數值 | 狀態 |
| :--- | :--- | :--- |
| **IMU / 姿態取樣率** | `IMU = 50.1 Hz` (`dt std = 24.52 ms`), `ATTITUDE = 50.1 Hz` | PASS |
| **BMI270 加速度計** | `Mean = (-0.303, +1.221, -9.881) m/s²`, `\|g\| = 9.961 m/s²`, `RMS std = (0.0080, 0.0078, 0.0103)` | PASS |
| **BMI270 陀螺儀** | `Bias = (+0.0042, +0.0014, -0.0007) rad/s`, `std = (0.0026, 0.0047, 0.0018)` | PASS |
| **BMP280 氣壓計** | `Mean = 1004.49 hPa`, `std = 0.0113 hPa` (70 samples) | PASS |

### 2. 無槳 `RC_CHANNELS_OVERRIDE` 與 `FRAME_TYPE=12` (BetaFlight-X) 混控極性實測 (`[2/4]`)
飛控參數：`FRAME_TYPE = 12.0`、`ARMING_SKIPCHK = -1.0`

| 測試項目 | M1..M4 輸出 (µs) | 相對基準變化量 `delta` (µs) | 驗證結果 |
| :--- | :--- | :--- | :--- |
| **Idle (`Thr=1000`)** | `[1000.0, 1000.0, 1000.0, 1000.0]` | — | PASS |
| **Throttle Up (`1320`)** | `[1321.3, 1315.8, 1449.2, 1445.5]` | — | PASS |
| **Roll Right (`Ch1=1680`)** | `[1164.0, 1150.0, 1568.3, 1562.7]` | `[-128.9, -134.1, +97.0, +96.7]`（左軸 M3/M4 升、右軸 M1/M2 降） | PASS |
| **Pitch Fwd (`Ch2=1320`)** | `[1357.4, 1150.0, 1560.1, 1462.7]` | `[+120.6, -72.5, +53.4, -36.8]`（後軸 M1/M3 升、前軸 M2/M4 降） | PASS |
| **Yaw CW (`Ch4=1680`)** | `[1150.0, 1346.7, 1587.8, 1436.9]` | `[-24.0, +152.3, +62.2, -86.5]`（CCW 槳 M2/M3 加速、CW 槳 M1/M4 減速） | PASS |

測試完成後已自動釋放 `RC_CHANNELS_OVERRIDE` 並強制安全上鎖 (`DISARMED`)。

### 3. 板載 128MB DataFlash 與合成定位注入 (`[3/4]` & `[4/4]`)
- **DataFlash 黑盒子 (`[3/4]`)**：`LOG_BACKEND_TYPE = 1.0`，讀出 `6` 筆日誌索引（PASS）。
- **合成定位注入 (`[4/4]`)**：以 10Hz 連續 2.5 秒注入 `VISION_POSITION_ESTIMATE` / `GPS_INPUT` / `DISTANCE_SENSOR`，最新回報 `EKF_STATUS_REPORT = 0x00a7`（PASS）。

---

## 二、 ROS 2 編譯與全棧自動化回歸驗證 (`2026-12-01` 最新執行)

1. **WSL2 `colcon build`**：
   ```bash
   colcon --log-base ~/.uav_ros_log build --build-base ~/.uav_ros_build --install-base ~/.uav_ros_install --packages-select ardupilot_drone_core drone_description drone_mission_planner
   ```
   - 結果：`ardupilot_drone_core` (0.57s)、`drone_mission_planner` (2.23s)、`drone_description` (3.24s) 合計 **3 packages finished [4.07s]**。
2. **`verify_h7v1_features.py` (Windows & WSL2)**：**7/7 PASS**（AST 語法、URDF XML、FRD/FLU 座標數學、PWM 推力、MAVLink 橋接、裸板/實飛參數檔、`GazeboH7V1Twin` PWM 升力/合成感測/`teleop_keyboard` 虛擬 RC 與 RViz2 配置）。
3. **`verify_boost_stack.py` (WSL2 ROS 2 Jazzy)**：**ALL ROUND 1 & ROUND 2 BOOST STACK VERIFICATION TESTS PASSED**（含 C++ `ac_attitude_control.hpp` `sqrt_controller` / `AC_PID` / `AP_MotorsMatrix`、8-態 FSM + L1 航跡追隨、200Hz C++ 節點閉環與 URDF 慣性矩陣檢查）。
4. **腳本語法檢查**：Windows PowerShell `launch_h7v1_live_suite.ps1` AST 通過；WSL2 `bash -n scripts/run_h7v1_twin_wsl.sh` 與 `scripts/run_telemetry_hud_wsl.sh` 通過。
