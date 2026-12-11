# 👨‍🏫 教授專題進度彙報：翔大 SDMODEL H7V1 實機測試與感測器狀態報告

> **彙報對象**：專題指導教授  
> **彙報日期**：2026 年 12 月  
> **受測硬體**：台灣翔大模型 **`SDMODEL H7V1`**（STM32H743 @ 480MHz，維持官方原版 `ArduCopter V4.7.1` 韌體）  
> **依據報告**：[`2026-12-01_h7v1_bench_and_full_stack_report.md`](../autodev_logs/2026-12-01_h7v1_bench_and_full_stack_report.md)

---

## 一、 30 秒進度摘要（口頭報告開場）

> 「教授好，目前 **翔大 `SDMODEL H7V1` 實體飛控板** 已正式完成上電連線與單板台架測試。在維持官方原版 `ArduCopter V4.7.1` 韌體的前提下，我們已驗證板載 **BMI270 六軸 IMU** 與 **BMP280 氣壓計** 皆以 **50.1 Hz** 穩定輸出且靜止噪聲極低；同時透過電腦注入虛擬遙控 (`RC_CHANNELS_OVERRIDE`) 與合成定位，在無槳無電調的狀態下完成 **BetaFlight-X (`FRAME_TYPE=12`) 四軸混控極性實測**、**128MB DataFlash 黑盒子讀取**、**Gazebo 3D 數位孿生＋RViz2 同步升空**，以及 **ROS 2 全棧自動化回歸測試全數通過**。」

---

## 二、 H7V1 實體板載感測器與硬體狀態總表

| 感測器 / 模組 | 晶片 / 介面 | 實測取樣率 / 狀態 | 關鍵實測數據 | 評估結論 |
| :--- | :--- | :--- | :--- | :--- |
| **六軸慣性測量 (IMU)** | 板載 `BMI270` (SPI) | **`50.1 Hz`** (`dt std = 24.52 ms`) | 加速度均值 `(-0.303, +1.221, -9.881) m/s²`、重力範數 `\|g\| = 9.961 m/s²`、RMS 噪聲 `(0.0080, 0.0078, 0.0103)` | **正常**（訊號穩定、低噪聲） |
| **陀螺儀零偏 (Gyro)** | 板載 `BMI270` | **`50.1 Hz`** | 靜止零偏 `(+0.0042, +0.0014, -0.0007) rad/s`、`std = (0.0026, 0.0047, 0.0018)` | **正常** |
| **姿態解算 (ATTITUDE)** | H7V1 EKF3 融合輸出 | **`50.1 Hz`** | 與 Gazebo 3D 模型、RViz2 (`/tf`)、Mission Planner (UDP 14550) 四方即時同步 | **正常** |
| **氣壓計 (Barometer)** | 板載 `BMP280` | 69~70 samples / 3.5s | 氣壓均值 `1004.49 hPa`、`std = 0.0113 hPa` | **正常**（高度基準穩定） |
| **板載黑盒子 (DataFlash)** | `128MB` Flash (`LOG_BACKEND_TYPE=1.0`) | 可正常讀取 | 實測讀出 `6` 筆日誌索引 | **正常** |
| **外接定位 / 感測 (待裝機)** | 無內建磁羅盤與 GPS | 桌測以合成定位驗證 | 透過 ROS 2 以 `10 Hz` 注入 `VISION_POSITION_ESTIMATE` / `GPS_INPUT` / `DISTANCE_SENSOR`，EKF 回報 `0x00a7` | **通訊與座標轉換就緒**（實飛需加裝外接 GPS+羅盤 或 光流+ToF） |

---

## 三、 四軸混控極性實測（無槳安全性驗證）

在未接電調與馬達的情況下，透過 `test_h7v1_bench_suite.py` 對實機發送 `RC_CHANNELS_OVERRIDE`（`STABILIZE` 模式），直接讀取 H7V1 輸出的 `SERVO_OUTPUT_RAW` (M1～M4 PWM)，確認 **`FRAME_TYPE=12` (BetaFlight-X)** 混控邏輯完全正確：

- **Idle (`Thr=1000`)**：`[1000.0, 1000.0, 1000.0, 1000.0] µs`
- **Throttle Up (`1320`)**：`[1321.3, 1315.8, 1449.2, 1445.5] µs`（四軸同步爬升）
- **Roll Right (`Ch1=1680`)**：左軸 `M3/M4` 上升（`+97.0, +96.7 µs`）、右軸 `M1/M2` 下降（`-128.9, -134.1 µs`）
- **Pitch Forward (`Ch2=1320`)**：後軸 `M1/M3` 上升（`+120.6, +53.4 µs`）、前軸 `M2/M4` 下降（`-72.5, -36.8 µs`）
- **Yaw CW (`Ch4=1680`)**：CCW 槳 `M2/M3` 加速（`+152.3, +62.2 µs`）、CW 槳 `M1/M4` 減速（`-24.0, -86.5 µs`）
- 測試結束自動釋放通道並強制上鎖 (`DISARMED`)。

---

## 四、 軟體系統整合與自動化驗證結果

1. **單板半物理模擬閉環 (`launch_h7v1_live_suite.ps1`)**：
   - 完成 **Windows `COM3` 總機分流**（同時供 WSL2 ROS 2 `/dev/ttyACM0` 與 Mission Planner `UDP 14550` 雙向連線）。
   - 完成 **單鍵虛擬 RC 遙控器 HUD (`teleop_keyboard`)**、**實機 PWM 驅動 Gazebo 3D 升空 (`-PwmLiftSim`)** 與 **RViz2 `/tf` 同步視覺化 (`-Rviz`)**。
2. **全棧回歸測試全數通過**：
   - `colcon build` (`ardupilot_drone_core`, `drone_description`, `drone_mission_planner`)：**3 packages finished [4.07s]**。
   - `verify_h7v1_features.py` (Windows & WSL2)：**7/7 PASS**。
   - `verify_boost_stack.py` (WSL2 ROS 2 Jazzy)：**ALL ROUND 1 & ROUND 2 TESTS PASSED**（含 200Hz C++ 飛控、`sqrt_controller`、8-態 FSM + L1 航跡追隨與 URDF 慣性矩陣）。

---

## 五、 下一步工作規劃（裝機前準備）

1. 完成 **6 面加速度計校準**（透過 Mission Planner 直連 `COM3`）。
2. 確認自主測試場域定位感測器配置（室外：**GPS + I2C 羅盤**；室內：**光流 + ToF 測距**）。
3. 焊接 4-in-1 電調與馬達後，**嚴禁使用桌測參數檔 (`h7v1_bareboard_bench.param`)**，全面切換為已建立之實飛安全參數檔（`h7v1_alan_x150_4s_outdoor_gps.param` 或 `h7v1_alan_x150_4s_indoor_flow_vio.param`，啟用 `ARMING_CHECK=1`、`MOT_PWM_TYPE=6` DShot600 與失控保護）。

---

## 六、 補充知識：量測方法、參數選取原因、數位孿生資料流與教授必問 Q&A

### 1. 這些數據是怎麼測的？為什麼取這些值？
- **感測器基準 (`[1/4]`)**：透過 `MAV_CMD_SET_MESSAGE_INTERVAL` 向 H7V1 請求 `50 Hz` (`20000 µs`) 的 `RAW_IMU`、`ATTITUDE` 與 `SCALED_PRESSURE`，連續採樣 **3.5 秒** 計算平均值與 RMS 標準差，並檢查重力範數 $|g| \in [8.5, 11.0]\text{ m/s}^2$。
- **混控極性 (`[2/4]`) 與 PWM 取值原因**：
  - `1000 µs`：油門最低怠速（馬達停轉）。
  - `1500 µs`：Roll / Pitch / Yaw 搖桿中立點。
  - `1320 µs`（油門）：高於 ArduPilot `MOT_SPIN_ARM` 怠速門檻，讓 `AP_MotorsMatrix` 正式進入四軸差速混控區間，同時遠低於 `2000 µs` 飽和上限。
  - `1680 / 1320 µs`（`1500 ± 180 µs`）：足以產生明確可辨識的四軸差速（`delta > 20 µs`），又不會讓單軸打滿飽和。
  - **為何比較 `delta`（相對變化量）**：裸板靜置桌面不會真的飛起，解鎖後微小的桌面傾角會讓 PID 積分項 (`I-term`) 累積；因此在每個軸測試前先取一次 `[1500, 1500, 1320, 1500]` 基準再算 `delta`，即可消除桌面傾斜與積分殘留。
- **物理參數 (`0.244 kg` / `2.393 N` / `16.8 N`)**：對應 **ALAN X150 4S** 實機規格（懸停重力 $0.244 \times 9.80665 = 2.393\text{ N}$，4 顆馬達最大總推力 $4 \times 4.2 = 16.8\text{ N}$）。

### 2. 數位孿生接了哪些資訊？（雙向資料流）
| 方向 | 傳輸內容 | 對應 MAVLink 封包 / ROS 2 話題 |
| :--- | :--- | :--- |
| **H7V1 $\rightarrow$ 電腦** | 姿態、IMU、4 軸 PWM、解鎖與模式、EKF 健康度、電量 | `ATTITUDE` (`/ardupilot/pose`)、`RAW_IMU` (`/imu/data_raw`)、`SERVO_OUTPUT_RAW` (`/ardupilot/motor_outputs`)、`HEARTBEAT` (`/ardupilot/armed_state`)、`EKF_STATUS_REPORT` |
| **電腦 $\rightarrow$ H7V1** | 虛擬遙控桿、合成室內 VIO、合成室外 GPS、下視測距 | `RC_CHANNELS_OVERRIDE` (`/ardupilot/rc_override`)、`VISION_POSITION_ESTIMATE` (`/vision_odom`)、`GPS_INPUT` (`/sim_sensor/gps_fix`)、`DISTANCE_SENSOR` (`/sim_sensor/rangefinder`) |
| **電腦內部視覺化** | 3D 機身位姿、座標轉換與遙測顯示 | Gazebo `/world/empty/set_pose`、RViz2 `/tf` (`odom -> base_link`)、`/ardupilot/twin_odom` |

### 3. 教授還可能問哪些問題？該如何回答？
- **Q1：沒接馬達與螺旋槳，怎麼證明混控是真的由飛控算出來的，而不是電腦自己畫的？**
  - **答**：我們維持官方原版 `ArduCopter V4.7.1` 韌體，電腦只送虛擬遙控桿 `RC_CHANNELS_OVERRIDE`；所有 `STABILIZE` PID 與 `FRAME_TYPE=12` 混控都在 H7V1 的 STM32H743 晶片上真實運算，再透過 `SERVO_OUTPUT_RAW` 回傳給電腦驗證。
- **Q2：為什麼 `Yaw CW`（右偏航）是 M2 與 M3 加速，而不是 M1 與 M4？**
  - **答**：本專案使用 `FRAME_TYPE=12`（**BetaFlight-X Props-In**）。依 ArduPilot `AP_MotorsMatrix.cpp` 定義，M2（前右）與 M3（後左）為 CCW 槳（`yaw_factor = +1`），M1（後右）與 M4（前左）為 CW 槳（`yaw_factor = -1`），因此右偏航時加速 M2/M3 完全符合物理反扭力定律。
- **Q3：這套數位孿生跟官方 SITL 模擬有什麼差別？**
  - **答**：官方 SITL 是純軟體模擬；我們實作的是**半物理數位孿生**，保留真實 H7V1 晶片與真實 BMI270/BMP280，只由電腦補上缺少的馬達推力升空積分與合成定位，藉此提前驗證串口通訊、ROS 2 `ENU` $\leftrightarrow$ ArduPilot `NED` 座標轉換與 EKF3 狀態。
- **Q4：桌測關掉了 `ARMING_CHECK=0` 與 `FS_THR_ENABLE=0`，未來裝機實飛會不會有安全風險？**
  - **答**：不會。`h7v1_bareboard_bench.param` 僅供無槳單板桌測；專案已另建實飛專用參數檔（`h7v1_alan_x150_4s_outdoor_gps.param` 與 `indoor_flow_vio.param`），裝機前會恢復 `ARMING_CHECK=1`、`MOT_PWM_TYPE=6` (DShot600) 與完整失控保護。

### 4. 板子測試完後，您該知道與帶走的關鍵資訊
1. **硬體健康度已確認**：板載 BMI270（50.1 Hz、低噪聲）、BMP280 氣壓計與 128MB DataFlash 皆正常，代表這張 H7V1 主板硬體本身沒有瑕疵。
2. **四軸混控與接線對應已確認**：`FRAME_TYPE=12` (BetaFlight-X) 的 M1–M4 輸出極性完全正確，未來焊接 4-in-1 電調與裝槳時只要依 BetaFlight-X 定義安裝即可，不會因混控反接翻機。
3. **跨平台通訊與座標系已打通**：Windows `COM3`、WSL2 ROS 2 (`/dev/ttyACM0`) 與 Mission Planner (`UDP 14550`) 三方雙向共存正常，且 ROS 2 `ENU` $\leftrightarrow$ ArduPilot `NED` 座標轉換就緒。
4. **目前板子的限制（裝機前必做）**：
   - 板子目前仍是**桌測參數 (`h7v1_bareboard_bench.param`)**，已關閉安全檢查，**絕對不能直接裝槳起飛**。
   - 裝機實飛前必做三件事：**① 6 面加速度計校準**、**② 加裝外接定位（室外 GPS+羅盤 或 室內光流+ToF）**、**③ 改載入實飛安全參數檔**。
