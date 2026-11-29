# 🎚️ 訊號濾波、馬達混控矩陣與姿態優先解飽和 (`filtering_and_motor_mixer.md`)

> **所屬模組**：模組二 — 飛控演算法與控制理論 (`docs/04_knowledge_base/02_flight_control/`)  
> **程式碼錨點**：[`native_flight_controller.cpp#L73-L77`](../../../src/native_drone_core/src/native_flight_controller.cpp#L73-L77) | [`native_flight_controller.cpp#L125-L129`](../../../src/native_drone_core/src/native_flight_controller.cpp#L125-L129) | [`native_flight_controller.cpp#L169-L248`](../../../src/native_drone_core/src/native_flight_controller.cpp#L169-L248)  
> **理論延伸**：[`module_02_quadrotor_dynamics.md#63`](../../theory_masterclass/module_02_quadrotor_dynamics.md)

---

## 1. 一階低通濾波器（PT1 Filter）離散化原理

在真實飛控（IMU 陀螺儀受機架馬達高頻震動影響）與物理模擬（數值離散雜訊）中，角速度訊號不可直接餵入微分阻尼項，否則會放大高頻噪聲引發「馬達高頻尖叫與自激抖動」。

專案採用經典的一階指數移動平均（PT1 Low-Pass Filter）：

$$y[k] = \alpha\, x[k] + (1 - \alpha)\, y[k-1]$$

其中平滑係數 $\alpha$ 與取樣週期 $\Delta t$、截止頻率 $f_c$（Hz）的對應關係為：

$$\tau = \frac{1}{2\pi f_c}, \qquad \alpha = \frac{\Delta t}{\tau + \Delta t}$$

### 專案中的兩處關鍵應用
1. **角速度阻尼濾波**（[`native_flight_controller.cpp#L125-L129`](../../../src/native_drone_core/src/native_flight_controller.cpp#L125-L129)）：
   - 設定 `alpha = 0.35`（在 100Hz 取樣下對應 $f_c \approx 8.6\text{ Hz}$），濾除高頻數值雜訊以保護 PD 阻尼項。
2. **馬達輸出動態平滑 / ESC 慣性模擬**（[`native_flight_controller.cpp#L234-L239`](../../../src/native_drone_core/src/native_flight_controller.cpp#L234-L239)）：
   - 設定 `motor_filter_alpha = 0.35` 對四顆馬達輸出 `m0..m3` 進行一階濾波，模擬真實無刷電調（ESC）與螺旋槳轉動慣量，消除轉速階躍抽搐。

---

## 2. X-配置四軸馬達混控矩陣（Quad-X Mixer Matrix）

對於標準 X 型四軸配置，每顆馬達的期望推力 $m_i$ 由總基礎推力 $T_{\text{base}} = T_{\text{target}} / 4$ 與三軸控制力矩 $[\tau_\phi, \tau_\theta, \tau_\psi]^T$ 線性疊加而成：

$$\begin{bmatrix} m_0 \\ m_1 \\ m_2 \\ m_3 \end{bmatrix} = \begin{bmatrix} 1 & +1 & -1 & +1 \\ 1 & +1 & +1 & -1 \\ 1 & -1 & +1 & +1 \\ 1 & -1 & -1 & -1 \end{bmatrix} \begin{bmatrix} T_{\text{base}} \\ \tau_\phi \\ \tau_\theta \\ \tau_\psi \end{bmatrix}$$

對照程式碼 [`native_flight_controller.cpp#L173-L200`](../../../src/native_drone_core/src/native_flight_controller.cpp#L173-L200)：
- **Roll/Pitch 差分項** `rp_diff`：`[+tau_roll - tau_pitch, +tau_roll + tau_pitch, -tau_roll + tau_pitch, -tau_roll - tau_pitch]`
- **Yaw 反扭矩符號** `yaw_sign`：`[+1.0, -1.0, +1.0, -1.0]`（對角線馬達同向旋轉）

---

## 3. 工業級關鍵：姿態優先動態解飽和演算法（Roll/Pitch Priority over Yaw）

### 為什麼不能直接對 `m0..m3` 做粗暴的 `std::clamp`？
假設最大單軸推力為 $4.0\text{ N}$，在急升時基礎推力已達 $3.8\text{ N}$。此時若同時要求大 Yaw 力矩與 Roll 修正，直接 `clamp` 會導致某側馬達撞上 $4.0\text{ N}$ 天花板，**原本對稱的力矩平衡被徹底破壞**，機身會瞬間失控側翻！

### 本專案實作的三階段解飽和流程（[`native_flight_controller.cpp#L169-L224`](../../../src/native_drone_core/src/native_flight_controller.cpp#L169-L224)）

```mermaid
flowchart LR
    S1["階段 1：推力餘裕保留<br/>base_thrust <= 0.85 * max_thrust<br/>保留 15% 姿態控制空間"] --> S2["階段 2：Roll/Pitch 等比例縮放<br/>計算 rp_scale ∈ [0, 1]<br/>確保四軸皆位於 [mot_spin_min, max_thrust]"]
    S2 --> S3["階段 3：Yaw 剩餘空間裁剪<br/>掃描四軸剩餘上下裕度<br/>yaw_allowed 僅使用剩餘餘裕，絕不擠壓 Roll/Pitch"]
```

1. **預留 15% 推力餘裕（Headroom）**：
   將 `base_thrust` 上限鎖在 `0.85 * max_single_motor_thrust`，保證即使全油門爬升也永遠保有挽救姿態的控制裕度。
2. **Roll/Pitch 等比例壓縮 (`rp_scale`)**：
   若 `base_thrust + min_rp < mot_spin_min_` 或 `base_thrust + max_rp > max_single_motor_thrust`，對所有軸同比例縮放 `rp_diff`，**保持合成力矩方向不偏斜**。
3. **犧牲 Yaw 保全機身水平**：
   掃描分配完 Roll/Pitch 後四軸剩餘的 `room_up` 與 `room_down`，將 `tau_yaw` 限縮至 `yaw_allowed`（並透過 `/ardupilot/saturation_flags` 回報 `limit_rp` 與 `limit_yaw` 旗標供上層與儀表板監控）。

---

## 🔗 延伸閱讀
- 上一篇：[`attitude_control_and_pd.md`](./attitude_control_and_pd.md)
- 下一篇：[`world_frame_decoupling.md`](./world_frame_decoupling.md) — 機體系與世界系速度解耦、D-on-M 中環速度 PID 與傾角推力補償。
