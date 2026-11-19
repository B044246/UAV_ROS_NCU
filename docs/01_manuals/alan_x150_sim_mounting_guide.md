# 🛸 實機裝備裝載至電腦模擬器完整操作指南 (`alan_x150_sim_mounting_guide.md`)

> **專案名稱**：`UAV_ROS_NCU`（國立中央大學無人機自主飛控與空間感知專題）  
> **適用情境**：將手邊／採購清單中的實體硬體規格（機架 CAD、馬達、4S 電池、3 吋槳、H7V1 感測器與可選周邊）**1:1 對應裝載至電腦 Gazebo Harmonic 模擬器**中進行物理飛行驗證。  
> **關鍵觀念區分**：
> - **Gazebo SITL 電腦模擬**（[`sim.launch.py`](../../src/drone_description/launch/sim.launch.py)）：在電腦物理引擎中建立對應重量的剛體、CAD 外觀、虛擬感測器與動力學，供演算法／Mission Planner 測試。
> - **H7V1 實機硬體連線**（[`hardware_h7v1.launch.py`](../../src/drone_description/launch/hardware_h7v1.launch.py)）：實體機飛行或桌面單板測試時，感測器改由飛控板真實晶片採樣。

---

## 1. 實體硬體與電腦模擬對照總表 (Hardware-to-Simulation Mapping)

下表完整對應您的實機零件規格如何在本專案的 Gazebo 模擬堆疊中裝載與參數化：

| 實體裝備（依您的硬體清單） | 實機規格與物理數值 | 電腦模擬中如何裝載與對應 | 對應檔案／參數位置 |
| :--- | :--- | :--- | :--- |
| **1. 客製碳纖機架**<br>(`cad_models/`) | **SDMODEL ALAN X150 V5**<br>150mm True-X 軸距、4mm 底板、拓寬 40mm 航電艙、斜置頂板 (`-13.3°`) | 載入 Inventor 1:1 匯出之 **`alan_x150_h7v1_assembly.glb`**（含碳纖架、紅鋁柱、H7V1 疊層、馬達、三葉槳、FPV 鏡頭），並將物理碰撞箱與馬達座標切換為 `wheelbase_diag=0.150m` (`±53.03mm`) | [`src/drone_description/meshes/alan_x150_h7v1_assembly.glb`](../../src/drone_description/meshes/alan_x150_h7v1_assembly.glb)<br>[`quadrotor_alan_x150.urdf.xacro`](../../src/drone_description/urdf/quadrotor_alan_x150.urdf.xacro) (`use_cad_mesh:=true`) |
| **2. 飛控板 & 電源板**<br>(**SDMODEL H7V1 + H7V1/H7V2 PDB**) | • **H7V1 飛控**：STM32H743 @ 480MHz、**BMI270 IMU**、**BMP280 氣壓計**、AT7456E OSD、ESP32-C3 藍牙 (UART2)、6× UART、9× PWM、2–8S、BEC 5V/2A & 9V/3A<br>• **專用電源板 (PDB)**：2–6S LiPo、最大 120A、FR4 1.6mm TG150 4 層 3OZ、30.5×30.5mm | • 模擬 **100Hz IMU** (`/imu/data`)<br>• 模擬 **50Hz 氣壓計** (`/baro/pressure`, `gz-sim-air-pressure-system`)<br>• 底層 200Hz C++ ArduCopter 串級控制核心 | [`quadrotor.urdf.xacro`](../../src/drone_description/urdf/quadrotor.urdf.xacro) (`imu_sensor`, `baro_sensor`)<br>[`ardupilot_flight_controller_node.cpp`](../../src/ardupilot_drone_core/src/ardupilot_flight_controller_node.cpp) |
| **3. 四合一電調**<br>(**SEQURE E70 G2 70A AM32**) | 30.5×30.5mm (Φ4/M3)、45.5×42.5×6mm、17.5g、2–8S LiPo/LiHV、持續 70A / 峰值 150A、AM32 (16–128kHz)、DShot600/300/150 | 模擬為 `AP_SpoolStateMachine` 5 態軟啟動 (`MOT_SPOOL_TIME=0.35s`) 與轉子一階平滑斜率 (`MOT_SLEW_ALPHA=0.45`)；Ground Station 顯示 `MOT_PWM_TYPE=6` | [`arducopter_alan_x150_4s_params.yaml`](../../src/ardupilot_drone_core/config/arducopter_alan_x150_4s_params.yaml) |
| **4. 無刷馬達**<br>(**4× GEPRC SPEEDX2 1404 3850KV**) | 9N12P、定子 1404、外徑 Φ18.2×13.8mm、10.5g/顆 (共 42g)、最大 160W / 峰值 10A / 相間電阻 0.33Ω、額定 4S (14.8V) | 4 組 `gz-sim-thruster-system` 推進器掛載於 `(±0.05303, ±0.05303)`；單顆推力上限調校為 `MOT_MAX_THRUST=4.2N`（4 顆共 16.8N 級推力，MissionPlanner 限幅 `14.0N`） | [`arducopter_alan_x150_4s_params.yaml`](../../src/ardupilot_drone_core/config/arducopter_alan_x150_4s_params.yaml)<br>[`sim.launch.py`](../../src/drone_description/launch/sim.launch.py) |
| **5. 螺旋槳**<br>(**4× Gemfan Hurricane 3020-3**) | 3 吋三葉 PC 槳、直徑 76.5mm (半徑 `0.03825m`)、螺距 2in、單顆 1.3g (共 5.2g)、中心厚 5.5mm | CAD 內含正反三葉槳幾何，URDF 設 `prop_radius=0.03825m`、`prop_mass=0.0013kg`，並以 `axis_xyz` 微偏傾角產生對稱反扭矩 | [`quadrotor_alan_x150.urdf.xacro`](../../src/drone_description/urdf/quadrotor_alan_x150.urdf.xacro) |
| **6. 鋰電池**<br>(**GEPRC Storm2.0 4S 850 150C**) | 4S 850mAh 150C、約 99g (`0.099kg`)、尺寸 `60×30×30mm`、4S 電壓 (14.8V 標稱 / 16.8V 滿電) | • 頂板斜置掛載 `0.060×0.030×0.030m` 電池方塊 (`battery_top_mount=true`)<br>• 全機重量 `0.145 + 0.099 = 0.244 kg`，標稱懸停推力 `2.393 N`<br>• `sim_mavlink_gcs_bridge` 設 `battery_cells:=4`，Mission Planner 顯示真實 4S 電壓 (`~15.8V`) | [`sim.launch.py`](../../src/drone_description/launch/sim.launch.py) (`profile:=alan_x150_4s`) |
| **7. 遙控接收機**<br>(**RadioMaster XR2 Nano 2.4GHz ELRS**) | 2.4GHz ExpressLRS Nano 接收機 (CRSF) | 在電腦模擬中以鍵盤遙控 (`/teleop_cmd` via `teleop.sh`) 與 Windows Mission Planner (`UDP 14550`) 取代無線電鏈路；重量已計入 `dry_mass=0.145kg` | [`teleop_keyboard.py`](../../src/drone_mission_planner/drone_mission_planner/teleop_keyboard.py)<br>[`sim_mavlink_gcs_bridge.py`](../../src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py) |
| **8. 可選／未來擴充周邊**<br>(FPV 鏡頭 / GPS+羅盤 / 光流測距) | 15° 仰角 FPV 鏡頭、外接 GNSS+Compass、下視 ToF/光流 | 透過 Launch 參數開關即時掛載：<br>• `enable_fpv_camera:=true` (`/camera/image_raw`)<br>• `enable_gps:=true` (`/gps/fix`)<br>• `enable_magnetometer:=true` (`/mag/data`)<br>• `enable_rangefinder:=true` (`/rangefinder/scan`) | [`quadrotor.urdf.xacro`](../../src/drone_description/urdf/quadrotor.urdf.xacro)<br>[`drone_world.sdf`](../../src/drone_description/worlds/drone_world.sdf) |

---

## 2. 一鍵啟動「您的實機裝備組合」模擬 (`profile:=alan_x150_4s`)

在 WSL2 (`Ubuntu-24.04`) 中完成編譯後，只需加上 **`profile:=alan_x150_4s`** 即可完整載入 **ALAN X150 V5 CAD 機架 + H7V1/PDB + SEQURE E70 G2 + GEPRC SPEEDX2 1404 3850KV + Storm2.0 4S 850mAh + Gemfan 3020-3 + 氣壓計 + FPV 鏡頭**：

```bash
# 1. 載入環境與編譯工作區
source /opt/ros/jazzy/setup.bash
cd /mnt/d/uav_ros_ncu
colcon --log-base ~/.uav_ros_log build \
  --build-base ~/.uav_ros_build \
  --install-base ~/.uav_ros_install \
  --packages-select ardupilot_drone_core drone_description drone_mission_planner
source ~/.uav_ros_install/setup.bash

# 2. 啟動您的實機配置模擬（含 Gazebo 3D CAD 外觀、4S 電壓、BMP280 氣壓計、FPV 鏡頭、Mission Planner UDP 14550）
ros2 launch drone_description sim.launch.py profile:=alan_x150_4s launch_dashboard:=true
```

> 💡 **若想保留舊版 180mm (220g / 3S) 基準模型對照**：直接不加 `profile` 參數（預設 `profile:=180_micro`）執行 `ros2 launch drone_description sim.launch.py` 即可。

---

## 3. 如何加裝／卸載可選設備（外接 GPS、磁羅盤、下視測距、微調電池重量）

您可以直接透過 Launch 參數在電腦中「裝上」或「拆下」任何模組，無需修改程式碼：

```bash
# 情境 A：模擬加裝「外接 GPS + 磁羅盤 + 下視 ToF 測距儀」（自動切換含中央大學經緯度的 drone_world.sdf）
ros2 launch drone_description sim.launch.py \
  profile:=alan_x150_4s \
  enable_gps:=true \
  enable_magnetometer:=true \
  enable_rangefinder:=true

# 情境 B：模擬「不掛 FPV 鏡頭」以減輕算力（僅保留 IMU 與氣壓計）
ros2 launch drone_description sim.launch.py \
  profile:=alan_x150_4s \
  enable_fpv_camera:=false

# 情境 C：換裝不同重量電池（會自動同步總重與懸停推力，例如換 132g 電池 -> 自動更新為 0.277 kg / 2.716 N）
ros2 launch drone_description sim.launch.py \
  profile:=alan_x150_4s \
  battery_mass:=0.132

# 情境 D：若以 model:=quadrotor_alan_x150 啟動，系統亦會自動推斷 alan_x150_4s 配置
ros2 launch drone_description sim.launch.py model:=quadrotor_alan_x150
```

---

## 4. 驗證裝備與感測器數據是否已正確裝載

在另一個 WSL2 終端機中執行以下指令，確認各個模擬裝備的 ROS 2 話題正常輸出：

```bash
source /opt/ros/jazzy/setup.bash
source ~/.uav_ros_install/setup.bash

# 1. 查看 100Hz BMI270 模擬 IMU
ros2 topic echo /imu/data --once

# 2. 查看 50Hz BMP280 模擬氣壓計 (~101325 Pa，隨高度升高下降)
ros2 topic echo /baro/pressure --once

# 3. 查看線上自適應懸停推力學習器（對 0.244 kg 實機應收斂於 ~2.39 N）
ros2 topic echo /ardupilot/learned_hover_thrust --once

# 4. 即時觀看 640x480 @ 30fps 第一人稱 FPV 鏡頭畫面
ros2 run rqt_image_view rqt_image_view /camera/image_raw

# 5. 若有開啟 GPS / 磁羅盤 / 下視測距，可分別檢查：
ros2 topic echo /gps/fix --once
ros2 topic echo /mag/data --once
ros2 topic echo /rangefinder/scan --once
```

---

## 5. 與其他工具配合使用

1. **鍵盤遙控起降與巡航**：在另一終端機執行 `./teleop.sh`，使用 `W/A/S/D`、`[P]` 自主巡航、`[H]` 返航、`[L]` 降落、`[K]` 緊急上鎖。
2. **Windows Mission Planner 地面站聯調**：開啟 Windows 版 Mission Planner，右上角選 **`UDP`** $\rightarrow$ **`Connect`** $\rightarrow$ 輸入 **`14550`**，即可看到 **4S 電池電壓（~15.8V）**、中央大學地圖與即時姿態，並進行 `Fly To Here` 與 `PLAN` 航點測試。
3. **切換回實體 SDMODEL H7V1 飛控板**：實機上電接線測試時，請改用 [`docs/01_manuals/xiangda_h7v1_handbook.md`](./xiangda_h7v1_handbook.md) 與 `ros2 launch drone_description hardware_h7v1.launch.py battery_cells:=4 nominal_voltage:=16.0 battery_warn_voltage:=14.2 battery_crit_voltage:=13.6 mass:=0.244 hover_thrust_n:=2.393 max_total_thrust_n:=16.8 ...`。
