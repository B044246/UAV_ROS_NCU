# 🔌 台灣翔大模型 SDMODEL H7V1 飛控板硬體規格、接線與實機驗證手冊 (`xiangda_h7v1_handbook.md`)

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控與空間感知專題）  
> **目標硬體**：**台灣翔大模型 `SDMODEL H7V1`**（ArduPilot 官方韌體目標：`SDMODELH7V1`，硬體架構繼承自 `KakuteH7v2`）  
> **專案內文件路徑**：[`docs/01_manuals/xiangda_h7v1_handbook.md`](file:///D:/uav_ros_ncu/docs/01_manuals/xiangda_h7v1_handbook.md)  
> **對應參數與啟動檔**：[`src/ardupilot_drone_core/config/h7v1_serial_params.param`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/h7v1_serial_params.param) | [`src/drone_description/launch/hardware_h7v1.launch.py`](file:///D:/uav_ros_ncu/src/drone_description/launch/hardware_h7v1.launch.py)

---

## 目錄
1. [官方硬體規格對照表 (`SDMODELH7V1` vs `ArkLab HJ743`)](#1-官方硬體規格對照表-sdmodelh7v1-vs-arklab-hj743)
2. [串口 (`SERIAL0` ~ `SERIAL7`) 與外設腳位完整映射表](#2-串口-serial0--serial7-與外設腳位完整映射表)
3. [電源、電池電壓/電流監控與馬達排線 (`FRAME_TYPE`) 規範](#3-電源電池電壓電流監控與馬達排線-frame_type-規範)
4. [階段一 SOP：目前手邊僅有「H7V1 裸板本體」之桌面 Type-C 單板驗證](#4-階段一-sop目前手邊僅有h7v1-裸板本體之桌面-type-c-單板驗證)
5. [階段二 SOP：外接周邊（接收機、四合一電調、GPS/光流、機載電腦）擴充指南](#5-階段二-sop外接周邊接收機四合一電調gps光流機載電腦擴充指南)
6. [本次 `/boost` 針對 H7V1 裝備之軟體全棧修正與升級摘要](#6-本次-boost-針對-h7v1-裝備之軟體全棧修正與升級摘要)
7. [180mm 試驗微型無人機實機參數規格與模擬對接](#7-180mm-試驗微型無人機實機參數規格與模擬對接)

---

## 1. 官方硬體規格對照表 (`SDMODELH7V1` vs `ArkLab HJ743`)

根據 ArduPilot 官方硬體定義檔（`libraries/AP_HAL_ChibiOS/hwdef/SDMODELH7V1/hwdef.dat` 與官方 `README.md`），**翔大 `SDMODEL H7V1`** 與 `ArkLab HJ743` 雖然同為 STM32H743 處理器，但在**感測器配置、黑盒子儲存媒體、串口映射與電池偵測腳位**上有關鍵差異，絕不可混用：

| 規格項目 | 台灣翔大模型 `SDMODEL H7V1` (`SDMODELH7V1`) | 台灣方舟科技 `ArkLab HJ743` | 實機配置注意事項 |
| :--- | :--- | :--- | :--- |
| **ArduPilot 官方韌體目標** | **`SDMODELH7V1`** (繼承自 `KakuteH7v2`) | `ARKV6X` / `fmuv6x` 相容目標 | 燒錄韌體時請務必選擇 **`SDMODELH7V1`** |
| **微控制器 (MCU)** | **STM32H743** (32-bit ARM Cortex-M7 @ 480MHz, 2MB Flash, 1MB RAM) | STM32H743VIT6 @ 480MHz | 內環 400Hz PID + EKF3 運算效能充裕 |
| **慣性測量單元 (IMU)** | **單顆 `BMI270`** (`SPI4`, 無內建磁羅盤) | 雙 IMU (ICM42688-P + BMI088) | H7V1 僅單顆 IMU，`INS_ENABLE_MASK` 使用預設單 IMU 即可 |
| **氣壓計 (Barometer)** | **`BMP280`** (`I2C1`, 位址 `0x76`) | MS5611 / ICP-20100 | 高度估測主力；外接磁羅盤共用 `I2C1 (SDA/SCL)` |
| **板載黑盒子 (DataFlash)** | **板載 128MB W25Nxx NAND Flash** (`littlefs`，**無 SD 卡槽**) | MicroSD 卡槽 | H7V1 必須設定 **`LOG_BACKEND_TYPE = 1` (File)** |
| **OSD 晶片** | 板載 **AT7456E** (類比 OSD) + `SERIAL1` 支援高清 OSD | 板載 AT7456E | 若 `SERIAL1` 給 ROS 2 機載電腦用，高清 OSD 可改走 `SERIAL3` |
| **供電輸入與 BEC** | **2S ~ 8S LiPo**；**5V BEC (最大 1.5A)**、**9V VTX BEC (最大 1.5A，`RELAY2` GPIO 81)** | 5V 穩定供電 | 树莓派 / Jetson 嚴禁直接吃飛控板 5V BEC (1.5A 不足)，須獨立 BEC 供電 |
| **電池電壓/電流腳位** | 內建 `B+` 分壓偵測 (`BATT_VOLT_PIN = 10`, `BATT_CURR_PIN = 11`, **`BATT_VOLT_MULT = 10.1`**) | 外接電源模組 | H7V1 無內建電流分流電阻，電流需由 4-in-1 ESC 的 `CUR` 線接入 |
| **PWM / 馬達輸出** | **M1 ~ M8** (皆支援 DShot / Bi-dir DShot)，**PWM 9 為 WS2812 LED** | M1 ~ M8 | 四軸接 M1~M4，預設 `HAL_FRAME_TYPE_DEFAULT = 12` (BetaFlight X) |

---

## 2. 串口 (`SERIAL0` ~ `SERIAL7`) 與外設腳位完整映射表

`SDMODELH7V1` 在 ArduPilot 中定義的串口順序為 `OTG1 USART1 USART2 USART3 UART4 EMPTY USART6 UART7`。**特別注意：`SERIAL2` (USART2) 在板內連接藍牙 BLE 模組，外部無焊盤可用！**

| ArduPilot 參數 | STM32 硬體埠 | 板載焊盤標示 | 官方預設用途 | 本專案 (`h7v1_serial_params.param`) 設定 | 鮑率 (`_BAUD`) | 說明與接線提示 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`SERIAL0`** | `OTG1` | **USB Type-C** | MAVLink2 (2) | **MAVLink2 (`2`)** | `115` (115200) | 桌面調參、燒錄韌體，或機載電腦直接透過 Type-C 連接 (`/dev/ttyACM0`) |
| **`SERIAL1`** | `USART1` | **`TX1` / `RX1`** | DJI HD OSD (33) | **MAVLink2 (`2`)** | **`921` (921600)** | **機載電腦 (Companion Computer) 首選高速硬體 UART**（TX1 接電腦 RX、RX1 接電腦 TX、共地 GND） |
| **`SERIAL2`** | `USART2` | *(板內 BT-LE)* | 內部藍牙 | *(不修改，保持內部)* | - | ⚠️ **ArduPilot 官方標註外部不可用，切勿將外設配給 SERIAL2** |
| **`SERIAL3`** | `USART3` | **`TX3` / `RX3`** | SmartAudio (37) | **MAVLink2 (`2`)** | **`921` (921600)** | **備用高速 MAVLink2 通道**（若 `SERIAL1` 保留給高清圖傳時使用） |
| **`SERIAL4`** | `UART4` | **`TX4` / `RX4`** | GPS (`5`) | **GPS (`5`)** | `115` (115200) | 外接 GPS 模組（TX4 接 GPS RX、RX4 接 GPS TX）；外接羅盤接 `SDA/SCL` (`I2C1`) |
| **`SERIAL5`** | `EMPTY` | 無 | 無 | 無 | - | 空槽位 |
| **`SERIAL6`** | `USART6` | **`RX6` / `TX6`** | RCIN (`23`) | **RCIN (`23`)** | `115` | 遙控器接收機（支援 ELRS / CRSF / SBUS） |
| **`SERIAL7`** | `UART7` | **`RX7`** (僅單向接收) | ESC Telemetry (`16`) | **ESC Telemetry (`16`)** | `115` | 四合一電調 (4-in-1 ESC) 轉速/電流/溫度回傳線 (`TLM` $\to$ `RX7`) |

---

## 3. 電源、電池電壓/電流監控與馬達排線 (`FRAME_TYPE`) 規範

### 3.1 電池電壓與電流監控參數 (`BATT_*`)
`SDMODELH7V1` 板載分壓電阻直連 `B+` 焊盤，將電池正極焊接至 `B+`（或透過 4-in-1 ESC 排線供電）後，寫入 [`h7v1_serial_params.param`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/h7v1_serial_params.param) 即自動配置：
```text
BATT_MONITOR,4        # 同時監控電壓與電流
BATT_VOLT_PIN,10      # 官方指定電壓 ADC 腳位 10
BATT_CURR_PIN,11      # 官方指定電流 ADC 腳位 11 (接 4-in-1 ESC 的 CUR 腳)
BATT_VOLT_MULT,10.1   # 官方標準分壓倍率 (可用三用電錶量測實機電壓微調)
```
* **ROS 2 多電芯支援 (`2S ~ 8S`)**：
  `ardupilot_mavlink_bridge.py` 支援 `battery_cells` 參數（預設 `4` 代表 4S LiPo：標稱 `16.0V`、警告 `14.2V`、危急返航 `13.6V`）。若改用 `3S` 或 `6S` 電池，只需在啟動時指定 `battery_cells:=3` 或 `battery_cells:=6`，系統即自動依 `4.0V / 3.55V / 3.4V per cell` 縮放壓降補償與低電壓返航門檻。

### 3.2 馬達轉向與機架型態 (`FRAME_CLASS = 1`, `FRAME_TYPE = 12` vs `1`)
* `SDMODELH7V1` 韌體預設將 `FRAME_TYPE` 設為 **`12` (BetaFlight X)**，直接相容市面上絕大多數穿越機 4-in-1 ESC 排線順序：
  * **M1**：右後 (Rear Right, CCW 逆時針)
  * **M2**：右前 (Front Right, CW 順時針)
  * **M3**：左後 (Rear Left, CW 順時針)
  * **M4**：左前 (Front Left, CCW 逆時針)
* 若您希望採用傳統 ArduPilot Quad-X 馬達順序（M1 右前 CCW、M2 左後 CCW、M3 左前 CW、M4 右後 CW），請在 Mission Planner 中將 `FRAME_TYPE` 改為 `1` 並在「Motor Test」中逐一確認馬達位置與轉向。

---

## 4. 階段一 SOP：目前手邊僅有「H7V1 裸板本體」之桌面 Type-C 單板驗證

當您手邊**只有翔大 H7V1 飛控板本體**（尚未接上電調、馬達、電池或 GPS）時，即可透過一條 **USB Type-C 傳輸線**完成完整的韌體燒錄、參數寫入與 ROS 2 雙向 MAVLink 姿態/HUD 聯調：

### 步驟 1：燒錄 `SDMODELH7V1` 官方 ArduCopter 韌體與匯入參數
1. 使用具資料傳輸功能的 **USB Type-C 線**將 H7V1 連接至 Windows 電腦。
2. 開啟 **Mission Planner** $\rightarrow$ 點選上方 **[安裝韌體 (Install Firmware)]** $\rightarrow$ 搜尋選擇 **`SDMODELH7V1` (ArduCopter 4.5+)** 進行燒錄。
3. 燒錄完成後連線至飛控板，進入 **[配置/調試 (CONFIG)] $\rightarrow$ [全部參數表 (Full Parameter List)]**。
4. 點選右側 **[載入檔案 (Load from file)]**，選擇本專案的 [`src/ardupilot_drone_core/config/h7v1_serial_params.param`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/config/h7v1_serial_params.param)，點選 **[寫入參數 (Write Params)]** 後拔插 USB 重啟飛控板。
5. 在桌面水平靜置 H7V1，執行 **[初始設定] $\rightarrow$ [必要硬體] $\rightarrow$ [加速度計校準 (Accel Calibration)]** 完成六面校準。

### 步驟 2：將 H7V1 USB 串口透傳至 WSL2 / Docker 容器
1. 在 Windows 以**系統管理員身分**開啟 PowerShell，執行專案內建透傳腳本：
   ```powershell
   powershell -ExecutionPolicy Bypass -File scripts\setup_h7v1_serial.ps1
   ```
2. 進入 WSL2 (`Ubuntu-24.04`) 或 Dev Container（`.devcontainer/devcontainer.json` 已配置 `--privileged` 與 `-v /dev:/dev` 支援熱插拔），確認 `/dev/ttyACM0` 存在並開放權限：
   ```bash
   bash scripts/setup_h7v1_serial.sh
   ls -l /dev/ttyACM*
   ```

### 步驟 3：啟動 H7V1 實機通訊橋接與 HUD 儀表板（裸板無電池模式）
在 WSL2 / 容器終端機執行：
```bash
source /opt/ros/jazzy/setup.bash
source ~/.uav_ros_install/setup.bash

# 啟動 H7V1 實機橋接與即時 HUD 儀表板 (桌面無槳安全模式，auto_arm_and_takeoff 預設為 false)
ros2 launch drone_description hardware_h7v1.launch.py port:=/dev/ttyACM0 baud:=921600
```

### 步驟 4：裸板 4 項桌面驗收指標
1. **心跳與板卡識別**：終端機印出 `✅ 已成功連線至 翔大 H7V1 (SDMODELH7V1) / ArduPilot！(System ID: 1, Component ID: 1)`。
2. **BMI270 姿態同向測試**：手持 H7V1 裸板：
   - **機頭朝下俯仰** $\rightarrow$ HUD 的 `Pitch` 顯示負值（或依 FLU 定義變化）、水平儀同步擺動。
   - **機身向左傾斜** $\rightarrow$ HUD 的 `Roll` 同步變化。
   - **水平旋轉機頭** $\rightarrow$ HUD 的 `Yaw` 連續平滑變化（且透過修正後的四元數公式，複合傾斜時無耦合扭曲）。
3. **無電池 USB 供電保護驗證**：因為僅插 Type-C 未接電池，飛控回報 `SYS_STATUS.voltage_battery = 65535 (UINT16_MAX)` 或 `0V`，`ardupilot_mavlink_bridge` 會自動識別為 `present=False`（未接電池/USB 供電），**不會誤觸發低電壓自動返航 (`CRITICAL_RTL`)**。
4. **EKF3 健康度安全閘門驗證**：執行 `ros2 topic echo /ardupilot/ekf_healthy`。在無 GPS 的室內裸板狀態下，若尚未注入視覺定位 (`/vision_odom`)，切 `GUIDED` 模式時 `ekf_healthy` 會如實反映水平定位未就緒，且 `mission_planner` 的 `require_ekf_healthy` 閘門會阻止誤起飛。

---

## 5. 階段二 SOP：外接周邊（接收機、四合一電調、GPS/光流、機載電腦）擴充指南

當您後續購入機架、馬達、電調與感測器時，請依以下順序擴充：

1. **四合一電調 (4-in-1 ESC) 與電源**：
   - 使用 8-pin SH1.0 排線連接 H7V1 與 4-in-1 ESC（對應 `B+`、`GND`、`CUR`、`RX7 (TLM)`、`M1~M4`）。
   - **首次上電必用防煙器 (Smoke Stopper)**，且**嚴禁安裝螺旋槳**！
2. **ELRS / CRSF 遙控接收機**：
   - 接收機 `TX` 接飛控 `RX6`、接收機 `RX` 接飛控 `TX6`、`5V` 接 `5V`、`GND` 接 `GND`（`SERIAL6_PROTOCOL = 23` 已預設配好）。
3. **室外 GPS + 磁羅盤模組**：
   - GPS 的 `TX/RX` 接飛控 `RX4/TX4`（`SERIAL4_PROTOCOL = 5`）；羅盤的 `SDA/SCL` 接飛控 `SDA/SCL` (`I2C1`)。
4. **室內無 GPS 視覺 / LiDAR 里程計 (`VISION_POSITION_ESTIMATE`) 或光流定點**：
   - 若在室內使用 Realsense VIO / Fast-LIO2 等外部定位，只需將 `nav_msgs/Odometry` 發布至 `/vision_odom`（或透過 `vision_odom_topic` 參數指定），`ardupilot_mavlink_bridge.py` 會自動將 ENU 位姿與速度轉換為 NED 並以 `VISION_POSITION_ESTIMATE` + `VISION_SPEED_ESTIMATE` 注入 H7V1 的 EKF3（需在飛控設定 `VISO_TYPE = 1`、`EK3_SRC1_POSXY = 6`、`EK3_SRC1_VELXY = 6`、`EK3_SRC1_POSZ = 6` 或 `2`）。
   - 若在 H7V1 上安裝下視距離感測器 (`DISTANCE_SENSOR`) 與光流模組 (`OPTICAL_FLOW`)，橋接器亦已自動解析並發布至 `/ardupilot/rangefinder` 與 `/ardupilot/optical_flow`。
5. **機載電腦 (Raspberry Pi 5 / Jetson Orin Nano) 實機飛行啟動**：
   - 機載電腦透過獨立 5V/5A BEC 供電，UART 接飛控 `TX1/RX1/GND`。
   - 依據實際起飛總重（例如 `1.20 kg`）與電池串數（例如 `4S`）啟動：
     ```bash
     ros2 launch drone_description hardware_h7v1.launch.py \
       port:=/dev/ttyAMA0 baud:=921600 \
       mass:=1.20 hover_thrust_n:=11.77 max_thrust:=28.0 max_total_thrust_n:=34.0 \
       battery_cells:=4 control_mode:=velocity launch_mission:=true
     ```

---

## 6. 本次 `/boost` 針對 H7V1 裝備之軟體全棧修正與升級摘要

1. **修正 `euler_to_quaternion` 四元數公式 Bug**：修正 [`ardupilot_mavlink_bridge.py`](file:///D:/uav_ros_ncu/src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py) 中 `z` 分量誤寫為 `cr * cp * sy - sr * cp * cy` 的數學錯誤，恢復正交單位四元數 `cr * cp * sy - sr * sp * cy`。
2. **修正 `/odom` 機體系速度二次旋轉 Bug**：將 `LOCAL_POSITION_NED` 轉換出的世界系 ENU 速度透過 $R_z(-\psi)$ 轉入 `base_link` 機體 FLU 座標系後再填入 `/odom`，消除 `mission_planner.py` 二次旋轉 $R_z(+\psi)$ 造成的 $2\psi$ 速度方向錯誤。
3. **過濾 `SYS_STATUS` `UINT16_MAX (65535)` 無效電壓與支援 2S~8S 動態電芯**：避免 Type-C 單板調試或未配置電流計時產生 `65.535V` 假讀數，並支援 `configure_battery_cells(2~8)`。
4. **強化 EKF3 水平健康度診斷與 `MissionPlanner` 起飛安全閘門**：`ekf_healthy` 預設為 `False`，在 `GUIDED` / `LOITER` / `RTL` 模式下強制檢查水平速度/位置健康位元；`MissionPlanner` 訂閱 `/ardupilot/ekf_healthy`，防止未收斂盲飛並在飛行中 EKF 失效時觸發 `EMERGENCY` 緩降。
5. **解除 `0.70 kg` / `11.0 N` 模擬器硬編碼限制**：`MissionPlanner` 與 `hardware_h7v1.launch.py` 全面參數化 `mass`、`min_thrust`、`max_thrust`、`hover_thrust_n`、`max_total_thrust_n`，完整支援 1.1~1.5kg 級別 H7V1 實機四軸。
6. **新增室內無 GPS 導航 (`VISION_POSITION_ESTIMATE`) 與光流/測距儀介面**：支援訂閱 `/vision_odom` 自動轉發 MAVLink 視覺位姿與速度，並發布 `/ardupilot/rangefinder` 與 `/ardupilot/optical_flow`。
7. **修復實機模式 HUD 推力與推重比顯示斷鏈**：`telemetry_dashboard.py` 在無 Gazebo `/velocity_controller/commands` 時自動根據 `/cmd_attitude` 與 `/ardupilot/learned_hover_thrust` 合成有效推力與 TWR，並動態顯示 `翔大 H7V1 (SDMODELH7V1)` 板卡名稱。

---

## 7. 180mm 試驗微型無人機實機參數規格與模擬對接

本專案實機試驗機體採微型 180mm Quad-X 構型，實體幾何尺寸與質量數據測量如下：

### 7.1 實機物理量測數據對照表
| 項目 | 實測數值 | SI 單位 (m / kg) | URDF / 程式碼對應變數 | 說明 |
| :--- | :--- | :--- | :--- | :--- |
| **空機重量 (不含電池)** | **132 克** | `0.132 kg` | `dry_mass` | 碳纖機架、4 顆無刷馬達、4-in-1 ESC、H7V1 飛控與 FPV 鏡頭總重 |
| **起飛全重 (AUW)** | **約 220 克** | `0.220 kg` | `total_mass` / `mass` | 搭配 3S/4S ~650-850mAh 電池 (~88g) 之待飛總質量 |
| **機身邊長** | **13 cm** | `0.130 m` | `frame_side` | 前後 / 左右馬達軸心間距 ($2x_m \approx 0.127 \sim 0.13\text{m}$) |
| **對角馬達軸距** | **18 cm** | `0.180 m` | `wheelbase_diag` | 對角馬達軸心距離；中心半徑 $r = 0.09\text{m}$，馬達座標 $(\pm 0.0636, \pm 0.0636)\text{m}$ |
| **對角含葉片外廓** | **24 cm** | `0.240 m` | `prop_diag_span` | 包含葉片旋轉外徑時之對角整體包絡跨度 |
| **葉片半徑** | **3.8 cm** | `0.038 m` | `prop_radius` | 7.6 cm / 3.0 吋三葉槳 (如 Gemfan 3016 / EMAX 3 吋槳) |
| **飛控板邊長** | **3 cm** | `0.030 m` | `fc_board_size` | 標準 30x30mm 堆疊 (翔大 H7V1 / Kakute H7) |
| **中央機身寬度** | **4.5 cm** | `0.045 m` | `fuselage_width` | 中央航電與電池堆疊碰撞箱寬度 (半徑 3.18cm，距旋翼內緣 5.2cm 具 2.02cm 淨間隙) |
| **標稱懸停推力** | **約 2.16 N** | `2.16 N` | `hover_thrust_n` | $F_{\text{hover}} = mg = 0.22\text{kg} \times 9.807\text{m/s}^2 \approx 2.16\text{N}$ |
| **轉動慣量 $I_{xx}, I_{yy}$** | **$3.14 \times 10^{-4}$** | $\text{kg}\cdot\text{m}^2$ | `ixx`, `iyy` | 剛體矩形長寬高 $0.13 \times 0.13 \times 0.03\text{m}$ 之主軸轉動慣量 |
| **轉動慣量 $I_{zz}$** | **$5.97 \times 10^{-4}$** | $\text{kg}\cdot\text{m}^2$ | `izz` | 偏航主軸轉動慣量，無非對角交叉耦合 ($I_{xy}=I_{xz}=I_{yz}=0$) |

### 7.2 模型參數化與未來機型無縫切換機制
模型檔案 [`src/drone_description/urdf/quadrotor.urdf.xacro`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor.urdf.xacro) 全面採用 `<xacro:arg>` 動態參數化設計，並提供專用預設封裝 [`quadrotor_micro_180.urdf.xacro`](file:///D:/uav_ros_ncu/src/drone_description/urdf/quadrotor_micro_180.urdf.xacro)。未來若製作不同尺寸（如 5 吋、7 吋或重載無人機），只需於 Launch 檔案透過 `model:=<model_name>` 切換模型，或傳入幾何參數覆寫，無需重新修改 URDF 關節階層與控制器：
```bash
# 啟動 180mm 試驗機模擬 (預設載入 132g 空重、18cm 軸距、3 吋槳、2.16N 懸停推力)
ros2 launch drone_description sim.launch.py

# 亦可顯式指定專屬預設微型四軸模型
ros2 launch drone_description sim.launch.py model:=quadrotor_micro_180

# 若日後切換至其他自訂機型 (例如 220mm 機架、280g 空重、4.5N 懸停推力)
ros2 launch drone_description sim.launch.py \
  wheelbase_diag:=0.22 dry_mass:=0.28 mass:=0.45 hover_thrust:=4.41

# 實機飛控啟動 (翔大 H7V1 連線)
ros2 launch drone_description hardware_h7v1.launch.py \
  mass:=0.22 hover_thrust_n:=2.16 min_thrust:=0.6 max_thrust:=8.0 max_total_thrust_n:=10.0
```
