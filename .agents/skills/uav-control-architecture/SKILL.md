---
name: uav-control-architecture
description: >-
  Complete reference and tuning workflow for the UAV ROS 2 & Gazebo 4-stage cascaded
  flight control system, ArduPilot AC_AttitudeControl_Multi (sqrt_controller + 200Hz AC_PID),
  AP_MotorsMatrix priority desaturation, XiangDa H7V1 physical MAVLink integration,
  and oral defense engineering principles.
---

# 四軸無人機 4 階串級控制方程、ArduPilot 核心邏輯與 H7V1 實機對接指南

本技能定義 `UAV_ROS_NCU` 專案之完整控制數學模型、ArduPilot (`ArduCopter`) 核心工程技巧、翔大 H7V1 實機通訊、口試問答解析與調參工作流。

---

## 一、 全系統 4 階串級控制架構圖

```mermaid
flowchart LR
    subgraph Stage1["第 1 階：世界座標位置/速度環 (50Hz)"]
        P["位置誤差 (x_ref - x)"] -->|Kp_pos| V_des["期望世界速度 v_des,W"]
        V_des -->|速度 PID| A_W["期望世界加速度 a_des,W"]
    end

    subgraph Stage2["第 2 階：動力學反解與傾角補償 (50Hz)"]
        A_W -->|"R_z(-ψ) 轉機體系"| A_B["機體加速度 a_des,B"]
        A_B -->|"atan2(a_B, g)"| Att_des["目標姿態角 (φ_des, θ_des)"]
        Z_PID["高度 PID"] -->|"除以 cos(φ)cos(θ)"| T_tot["補償總推力 T_total"]
    end

    subgraph Stage3["第 3 階：ArduPilot 角度外環 (200Hz)"]
        Att_des -->|"sqrt_controller"| Rate_des["目標機體角速度 (p_des, q_des, r_des)"]
    end

    subgraph Stage4["第 4 階：ArduPilot 角速度內環與混控 (200Hz)"]
        Rate_des -->|"AC_PID (PT1 20Hz + Anti-Windup)"| Tau["三軸力矩 (τ_φ, τ_θ, τ_ψ)"]
        Tau -->|"AP_MotorsMatrix 姿態優先混控"| Motors["4 軸馬達推力 F_0..3 (N)"]
        T_tot --> Motors
    end
```

---

## 二、 各階控制方程與物理推導

### 第 1 階：世界座標系解耦與位置/速度控制 (`mission_planner.py`)

1. **機體速度轉世界 ENU 座標系 (`odom_callback`)**：
   Gazebo `/odom` 的位置定義在世界系，但線速度 `(vx, vy)` 定義在機體系 (`base_link`)。必須先透過偏航角 $\psi$ 旋轉矩陣 $R_z(+\psi)$ 轉為世界系速度 $(v_{x,W}, v_{y,W})$：
   $$
   \begin{bmatrix} v_{x,W} \\ v_{y,W} \end{bmatrix} =
   \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix}
   \begin{bmatrix} v_{x,B} \\ v_{y,B} \end{bmatrix}
   $$
2. **外環位置 P 控制 $\to$ 中環速度 PID 控制**：
   $$
   \mathbf{v}_{\text{des}, W} = \text{clamp}\big(K_{p,\text{pos}} (\mathbf{p}_{\text{ref}} - \mathbf{p}),\; -v_{\max},\; v_{\max}\big)
   $$
   $$
   \mathbf{a}_{\text{des}, W} = K_{p,v} \mathbf{e}_v + K_{i,v} \text{clamp}\!\left(\int \mathbf{e}_v\,dt,\; -I_{\max},\; I_{\max}\right) + K_{d,v} \frac{d\mathbf{e}_v}{dt}, \quad \mathbf{e}_v = \mathbf{v}_{\text{des}, W} - \mathbf{v}_W
   $$

---

### 第 2 階：機體加速度投影、姿態反解與傾角推力補償 (`mission_planner.py`)

1. **世界期望加速度投影回機體頭向 ($R_z(-\psi)$)**：
   $$
   \begin{bmatrix} a_{x,B} \\ a_{y,B} \end{bmatrix} =
   \begin{bmatrix} \cos\psi & \sin\psi \\ -\sin\psi & \cos\psi \end{bmatrix}
   \begin{bmatrix} a_{x,W} \\ a_{y,W} \end{bmatrix}
   $$
2. **重力分量反解目標俯仰角 ($\theta_{\text{des}}$) 與滾轉角 ($\phi_{\text{des}}$)**：
   $$
   \theta_{\text{des}} = \text{clamp}\!\left(\arctan\!\left(\frac{a_{x,B}}{g}\right),\; -\theta_{\max},\; \theta_{\max}\right), \quad
   \phi_{\text{des}} = \text{clamp}\!\left(\arctan\!\left(\frac{-a_{y,B}}{g}\right),\; -\phi_{\max},\; \phi_{\max}\right)
   $$
3. **垂直高度 PID 與傾角餘弦補償 (`Tilt Compensation`)**：
   $$
   T_{\text{total}} = \frac{m g + K_{p,z}(z_{\text{ref}} - z) + K_{i,z}\int (z_{\text{ref}} - z)\,dt - K_{d,z} v_{z,W}}{\max\big(0.85,\; \cos\phi_{\text{cmd}}\cos\theta_{\text{cmd}}\big)}
   $$

---

### 第 3 階：ArduPilot 外環平方根比例控制器 (`ac_attitude_control.hpp`)

定義線性轉折半徑 $d_{\text{lin}} = \frac{\alpha_{\max}}{K_{p,\text{ang}}^2}$（其中 $\alpha_{\max}$ 為 `ATC_ACCEL_R/P_MAX`）：
$$
\omega_{\text{des}}(e_\theta) =
\begin{cases}
K_{p,\text{ang}} \, e_\theta & \text{若 } |e_\theta| \le d_{\text{lin}} \\[8pt]
\text{sign}(e_\theta)\sqrt{2\,\alpha_{\max}\!\left(|e_\theta| - \dfrac{1}{2}d_{\text{lin}}\right)} & \text{若 } |e_\theta| > d_{\text{lin}}
\end{cases}
$$

---

### 第 4 階：ArduPilot 內環 200Hz 角速度 PID 與姿態優先混控 (`ac_attitude_control.hpp`)

1. **內環角速度 `AC_PID`（測量值微分 + PT1 低通濾波 + 條件抗飽和）**：
   $$
   \tau = K_p (\omega_{\text{des}} - \omega_{\text{meas}}) + I + K_d D_{\text{filt}}
   $$
   - **測量值負微分**：$D_{\text{raw}} = -\frac{\omega_{\text{meas}}[k] - \omega_{\text{meas}}[k-1]}{\Delta t}$
   - **PT1 一階低通濾波（截止頻率 $f_c = \text{FLTD}$）**：
     $$
     RC = \frac{1}{2\pi f_c}, \quad \alpha = \frac{\Delta t}{RC + \Delta t}, \quad D_{\text{filt}}[k] = D_{\text{filt}}[k-1] + \alpha\big(D_{\text{raw}} - D_{\text{filt}}[k-1]\big)
     $$
2. **`AP_MotorsMatrix` 三階段優先級解飽和混控 (`output_armed_stabilizing`)**：
   - **階段 1（保留 15% 姿態裕度）**：$T_{\text{base}} = \min\!\left(\frac{T_{\text{total}}}{4},\; 0.85 F_{\max}\right)$
   - **階段 2（優先滿足 Roll & Pitch）**：
     $$
     F_i^{\text{rp}} = T_{\text{base}} + \gamma_{rp} \big(s_{\phi,i}\tau_\phi + s_{\theta,i}\tau_\theta\big), \quad \gamma_{rp} \in (0, 1]
     $$
   - **階段 3（於剩餘空間裁切 Yaw，並保障最低空中怠速 $F_{\min} = 0.05\text{N}$）**：
     $$
     F_i = \text{clamp}\!\left(F_i^{\text{rp}} + s_{\psi,i}\tilde{\tau}_\psi,\; 0.0,\; F_{\max}\right)
     $$

---

## 三、 翔大 H7V1 實機通訊與雙向座標映射

1. **實體通訊與協定**：
   - 介面：Type-C USB 或 TELEM1 (UART)，鮑率固定為 **921,600 bps**，協定為 **MAVLink v2**。
   - 上位機主動推流請求：50Hz 姿態 (`EXTRA1`)、50Hz 位置 (`POSITION`)、10Hz 電池狀態 (`EXTENDED_STATUS`)。
2. **座標變換 (ENU vs NED)**：
   - $X_{\text{ENU}} = Y_{\text{NED}}$, $Y_{\text{ENU}} = X_{\text{NED}}$, $Z_{\text{ENU}} = -Z_{\text{NED}}$
   - 姿態角：$\phi_{\text{NED}} = \phi_{\text{ENU}}$, $\theta_{\text{NED}} = -\theta_{\text{ENU}}$, $\psi_{\text{NED}} = -\psi_{\text{ENU}} + \frac{\pi}{2}$
   - 全鏈路採用四元數運算，杜絕萬向節死鎖。

---

## 四、 專題口試 8 大攻防問答精選 (Oral Defense Q&A)

1. **問：為何速度要先用 $R_z(+\psi)$ 轉世界座標算 PID，再用 $R_z(-\psi)$ 轉回機體座標算姿態角？**
   - **答**：慣性定位與軌跡誤差必須在固定不動的世界系積分，否則機身旋轉時速度積分方向會偏移產生 90° 橢圓進動；但馬達與推力軸固定在機體上，最後必須根據當前機頭朝向 $\psi$ 投影回機身前後左右，才能解算出正確的低頭（Pitch）與側傾（Roll）。
2. **問：為何要拆成雙閉環，且外環使用 `sqrt_controller`？**
   - **答**：力矩直接控制的是角加速度（$\tau = J\dot{\omega}$），內環 200Hz 直接閉環控制角速度可瞬間壓制陣風與動態擾動；外環 `sqrt_controller` 遵循運動學等減速度公式 $\omega = \sqrt{2\alpha_{\max}|\Delta\theta|}$，在大角度階躍時限制最大角加速度，使機身平滑回正、零超調。
3. **問：為何 `AC_PID` 的 D 項只對測量值取微分，且低空未起飛時鎖住 I 項？**
   - **答**：對測量值負微分（Derivative on Measurement）可避免階躍指令時產生 $\frac{d\omega_{\text{des}}}{dt} \to \infty$ 的微分衝擊；離地前鎖定積分器（Land Detector I-term Lock）可防止機身受地面約束無法傾轉時累積積分飽和，避免離地瞬間翻覆。
4. **問：為何 `AP_MotorsMatrix` 姿態優先於偏航，且保底推力設為 `0.05 N`？**
   - **答**：Yaw 依賴反扭矩產生，力矩效率遠低於具備長力臂的 Roll/Pitch；若同步縮放，劇烈轉向會耗盡馬達裕度導致水平翻滾。保底 `0.05 N` 則是維持螺旋槳怠速旋轉，防止空中停轉鎖死。
5. **問：上位機與下位機 MAVLink 921,600 bps 頻寬會不會成為控制瓶頸？**
   - **答**：不會。400Hz 的極高頻姿態內環在飛控板內部硬即時閉環，上位機僅以 50Hz 發布導航目標並接收姿態，每秒通訊資料量僅約 5~6 KB/s，實體總線負載率低於 7%，完全滿足奈奎斯特採樣定理。
6. **問：Gazebo 模擬的偏航 (Yaw) 是怎麼產生的？**
   - **答**：Gazebo 推進器外掛預設無空氣阻力反扭矩模型，本專案在 URDF 中將 4 組旋翼關節引入了 **0.05° 切向傾角 (Canted Thrusters)**，透過對角線馬達加速產生的水平分力偶力矩，真實產生物理偏航力矩。
7. **問：實機在室內無 GPS 時如何實現自主懸停？**
   - **答**：飛控板 EKF3 支援多種定位源，後續規劃在飛控板下方接入光流模組 (Optical Flow) 與雷射定高儀 (LiDAR)，或由機載電腦運行視覺里程計 (VIO) 透過 MAVLink 回灌里程計給 EKF3。
8. **問：實機測試時如何確保安全？萬一上位機當機怎麼辦？**
   - **答**：具備三重安全機制：(1) 地面台架嚴格遵守 Props-OFF（不裝槳）測試；(2) MAVLink 橋接內建 1Hz 心跳看門狗，斷線 3 秒自動停止導航輸出；(3) 實體遙控器具備最高優先權 (RC Override)，飛手撥動開關可在 10ms 內切回手動或觸發緊急上鎖切斷動力。
