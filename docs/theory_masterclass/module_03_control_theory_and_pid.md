# 模組三：古典與工業級控制理論核心篇 (Classical & Industrial Control Theory)

> 📌 **核心目標**：搞懂頻域傳遞函數、二階阻尼振盪，揭開工業級 PID「教科書沒有寫的防禦演算法」（微分衝擊消除、PT1 一階低通濾波、雙向條件抗積分飽和），並精通 ArduPilot 平方根非線性減速控制器。

---

## 第 7 講：傳遞函數、頻域響應與串級雙閉環架構

### 7.1 二階系統阻尼比與振盪響應
在古典控制理論中，無人機的姿態旋轉（由馬達力矩推動剛體轉動慣量）本質上是一個**質量-彈簧-阻尼二階系統**。其拉普拉斯域（$s$-domain）標準傳遞函數為：
$$G(s) = \frac{\omega_n^2}{s^2 + 2 \zeta \omega_n s + \omega_n^2}$$

其中：
- $\omega_n$：系統自然無阻尼振盪頻率 (Natural Frequency)。
- $\zeta$（Zeta）：**阻尼比 (Damping Ratio)**，它決定了無人機飛行時的姿態手感：
  1. **欠阻尼 ($\zeta < 1.0$)**：系統響應極快，但機身會來回晃動（Overshoot 超調），過小會導致劇烈高頻抖動。
  2. **臨界阻尼 ($\zeta = 1.0$)**：無人機能以最快速度回到水平，**完全零超調、不晃動**（工業調參的黃金目標！）。
  3. **過阻尼 ($\zeta > 1.0$)**：動作遲鈍、反應沉重，像在蜂蜜中飛行。

---

### 7.2 為什麼姿態內環要 200Hz，而位置外環只要 50Hz？（串級雙閉環的頻寬分級）
在我們專案的架構中：
- `ardupilot_flight_controller_node.cpp`：定時器設置為 **200Hz (5ms)**。
- `mission_planner.py`：定時器設置為 **50Hz (20ms)**。

```mermaid
graph LR
    subgraph OuterLoop ["外環位置/速度控制器 (50Hz)"]
        TargetPos["目標位置 (X, Y, Z)"] --> PosPID["位置 P 控制器"]
        PosPID --> VelPID["速度 PID 控制器"]
        VelPID --> TargetAtt["目標姿態角 (Roll, Pitch, YawRate)"]
    end

    subgraph InnerLoop ["內環姿態/角速度飛控 (200Hz - 快 4~5 倍)"]
        TargetAtt --> SqrtCtrl["平方根比例外環 (Angle Loop)"]
        SqrtCtrl --> RatePID["角速度內環 (AC_PID 200Hz)"]
        RatePID --> MotorMix["馬達推力分配 (AP_MotorsMatrix)"]
    end

    MotorMix --> Physics["Gazebo 四軸飛行器物理剛體"]
    Physics -.->|"高頻傳感反饋"| RatePID
    Physics -.->|"中頻位置反饋"| OuterLoop
```

#### 控制理論頻寬分離準則 (Bandwidth Separation)：
在串級控制（Cascaded Control）中，**內環的速度必須比外環快 4 ~ 10 倍**！
- 如果內環很慢（例如兩者都 50Hz），當外環下達「機身向右傾斜 10 度」的指令時，內環還沒把機身翻過來，外環就已經因為沒看到位置改變而持續加大積分，這會導致**兩級控制器打架，引發發散式低頻自激振盪**！
- 200Hz 的內環能夠在 5ms 內瞬間撫平氣流擾動與馬達轉速波動，在外環看來，內環就像是一個「瞬間響應」的理想執行器。

---

## 第 8 講：工業級 PID 的工程數學與防禦性演算法

教科書上的連續 PID 公式非常單純：
$$u(t) = K_p e(t) + K_i \int_0^t e(\tau) d\tau + K_d \frac{de(t)}{dt}$$
**但如果直接把這行公式寫進微控制器，無人機 100% 會直接摔機！**
工業級 PID 之所以穩定，靠的是以下三道極致的工程數學防線：

---

### 防線 1：測量值微分 (Derivative on Measurement) 消除目標階躍衝擊 (Derivative Kick)
- **問題**：若對誤差 $e(t) = r(t) - y(t)$ 取微分，當使用者突然猛推鍵盤前進鍵時，目標值 $r(t)$ 發生階躍，$\frac{dr}{dt} \to \infty$！微分項會瞬間輸出一個巨大的電壓衝擊，馬達會發出劇烈的金屬撞擊爆音。
- **解法**：因為目標值是由人類給定的階躍信號，真正的機身轉動速率只需對**測量值 $y(t)$（陀螺儀數值）取負微分**：
  $$\frac{de(t)}{dt} = \frac{d(r - y)}{dt} \approx -\frac{dy(t)}{dt}$$
- 這正是 `ac_attitude_control.hpp` 第 102 行的數學實踐：
  ```cpp
  double raw_deriv = -(measured_rate - prev_measurement_) / dt;
  ```

---

### 防線 2：PT1 一階低通濾波器 (PT1 Filter) 降噪
- **問題**：真實無人機的機身有螺旋槳切風與馬達軸承帶來的高頻微振動（100Hz ~ 300Hz）。微分算子在頻域是 $s = j\omega$，頻率越高放大倍數越大！未經濾波的微分項會將高頻噪音放大上千倍，讓電調發燙燒毀。
- **解法**：在微分項後方串接一個 PT1 一階 RC 低通濾波器：
  $$\tau \frac{dy_f}{dt} + y_f = x(t), \quad \tau = \frac{1}{2\pi f_{\text{cut}}}$$
  以離散時間歐拉積分展開後：
  $$y_f[k] = y_f[k-1] + \alpha \cdot \Big( x[k] - y_f[k-1] \Big), \quad \alpha = \frac{\Delta t}{\tau + \Delta t}$$
- 這正是 `ac_attitude_control.hpp` 第 106~108 行的完美程式碼：
  ```cpp
  double rc = 1.0 / (2.0 * M_PI * std::max(1.0, fltd_hz_));
  double alpha = dt / (rc + dt);
  derivative_filtered_ += alpha * (raw_deriv - derivative_filtered_);
  ```

---

### 防線 3：條件性抗積分飽和 (Conditional Integration Clamping)
- **問題**：當無人機在地面怠速、或被卡在桌底時，機身無法運動，誤差持續存在，積分項 $\int e dt$ 會無止盡瘋狂累積到天際。一旦脫困，累積的巨大積分推力會讓無人機像砲彈一樣失控砸向天花板！
- **解法**：當輸出已經飽和，或馬達推力處於地面安全閾值時，**雙向阻斷積分器的繼續累積**！
- 參見 `ac_attitude_control.hpp` 第 84~89 行：
  ```cpp
  bool block_pos = limit_integrator && (error > 0.0) && (integrator_ > 0.0);
  bool block_neg = limit_integrator && (error < 0.0) && (integrator_ < 0.0);
  if (!block_pos && !block_neg) {
      integrator_ += ki_ * error * dt;
      integrator_ = std::clamp(integrator_, -imax_, imax_);
  }
  ```

---

## 第 9 講：非線性平方根控制器 (Square-Root Controller)

### 9.1 線性 P 控制器的致命缺陷
傳統外環如果只用簡單的 $K_p \cdot e$：
若期望無人機向右傾斜 45 度（$\Delta\theta = 0.785\text{ rad}$），以 $K_p = 4.5$ 計算：
$$\text{Target Rate} = 4.5 \times 0.785 \approx 3.53\text{ rad/s} \approx 202^\circ/\text{s}$$
這個目標角速度大到不可思議！會要求無人機在 0.1 秒內產生超過物理極限的角加速度，導致姿態劇烈超調甚至翻滾！

---

### 9.2 恆定加速度煞車曲線 (Constant Acceleration Braking)
想像你在開車，前方距離障礙物 $d$，如果車輛以最大煞車減速度 $a_{\max}$ 減速，其速度曲線為：
$$v^2 = 2 a_{\max} d \implies v(d) = \sqrt{2 a_{\max} d}$$
這條曲線在距離大時**增速平緩**，在接近目標時**平滑煞停**！

---

### 9.3 ArduPilot `sqrt_controller` 分段光滑過渡
ArduPilot 的數學大師設計了完美的連續曲線：
1. **小誤差線性區 ($e \le d_{\text{linear}}$)**：表現為傳統線性 P 控制器（避免在零點附近因斜率無限大而抖動）。
2. **大誤差平方根區 ($e > d_{\text{linear}}$)**：無縫切換為 $\sqrt{2 a_{\max} (e - \frac{1}{2} d_{\text{linear}})}$，強制遵守最大角加速度物理約束！

```mermaid
xychart-beta
    title "ArduPilot sqrt_controller 目標角速度曲線 (線性區 vs 平方根減速區)"
    x-axis "姿態誤差 Angle Error (rad)" [0.0, 0.1, 0.2, 0.4, 0.6, 0.8, 1.0]
    y-axis "目標角速度 Target Rate (rad/s)" 0 --> 4
    line [0.0, 0.45, 0.90, 1.45, 1.95, 2.38, 2.76]
```

這套函數完整實作於 `ac_attitude_control.hpp` 第 17~44 行。它保證了無人機無論面對多麼劇烈的打舵指令，都能以優雅、絲滑、不翻覆的姿態極速收斂！

---

### 9.4 外環幾何導引律：L1 航段追蹤與自適應 Carrot-Chasing 演算法

在傳統無人機導航中，直接將下一個航點坐標餵給位置 PID 控制器（Point-to-Point Navigation），會導致飛行軌跡在航點之間形成嚴重切角、在橫風干擾下大幅橫向漂移、以及到達轉彎處時速度驟降後猛然起步的「頓挫感」。

為此，本專案在上層控制器實作了航太級 **L1 非線性導引律 (L1 Guidance Logic)** 與 **自適應胡蘿蔔航跡追蹤 (Adaptive Carrot-Chasing Algorithm)**。

```mermaid
graph LR
    subgraph PathSeg ["航段 AB 與幾何投影"]
        A["起點 A (seg_start)"] --- Pproj["正交投影點 P_proj"]
        Pproj --- Pcarrot["虛擬胡蘿蔔點 P_carrot"]
        Pcarrot --- B["終點 B (target_wp)"]
    end
    
    Drone["無人機當前位置 P"] -.->|"正交垂線 (XTE 橫偏誤差)"| Pproj
    Drone ==>|"前瞻導引速度向量 v_des"| Pcarrot
```

#### 1. 航段幾何特徵與正交投影
給定當前巡航航段之起點 $A = [x_A, y_A]^T$ 與目標終點 $B = [x_B, y_B]^T$：
- 航段向量：$\vec{AB} = B - A = [\Delta x_{AB}, \Delta y_{AB}]^T$，航段長度 $L_{AB} = \|\vec{AB}\|$。
- 航向單位切向量：$\hat{u} = \frac{\vec{AB}}{L_{AB}} = [u_x, u_y]^T$。
- 航向單位法向量（左側為正）：$\hat{n} = [-u_y, u_x]^T$。

設無人機當前水平位置為 $P = [x, y]^T$，相對起點之位移向量為 $\vec{AP} = P - A$：
1. **沿線投影長度**：
   $$s_{\text{proj}} = \text{clamp}\left( \vec{AP} \cdot \hat{u}, \ 0, \ L_{AB} \right) = \text{clamp}\left( (x - x_A)u_x + (y - y_A)u_y, \ 0, \ L_{AB} \right)$$
2. **正交投影點坐標**：
   $$P_{\text{proj}} = A + s_{\text{proj}} \hat{u}$$
3. **橫向偏航距誤差 (Cross-Track Error, XTE)**：
   $$\text{XTE} = |\vec{AP} \cdot \hat{n}| = |-(x - x_A)u_y + (y - y_A)u_x|$$
   XTE 直觀反映了無人機偏離預定直線航線的絕對物理側移距離（米）。

#### 2. 自適應前瞻距離 (Adaptive Lookahead Distance)
在經典 L1 導引中，前瞻距離 $L$ 決定了橫向誤差收斂的阻尼特性：
- 前瞻距離過大：航線貼合遲鈍，過彎時橫向超調大。
- 前瞻距離過小：容易在航線兩側蛇行擺盪（Cross-track Hunting）。

專案在 [`mission_planner.py#L268`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L268) 中設計了**動態自適應前瞻距離**：
$$L_{\text{lookahead}} = \max\Big( L_{\min}, \ L_0 - k_{\text{adapt}} \cdot \min(\text{XTE}, L_0) \Big)$$
- 標稱前瞻距離 $L_0 = 0.90\text{ m}$，最小安全下限 $L_{\min} = 0.30\text{ m}$，$k_{\text{adapt}} = 0.5$。
- **物理特性**：
  - 當無人機受到強側風吹離航線（$\text{XTE}$ 增大）時，前瞻距離自動急劇縮短至 $0.30\text{m}$，使虛擬牽引點迅速拉回航線，表現為強橫向修正力矩；
  - 當無人機精準貼合航線（$\text{XTE} \to 0$）時，前瞻距離舒展恢復至 $0.90\text{m}$，消除微小波動，巡航飛行如絲般平滑！

#### 3. 虛擬胡蘿蔔航點 (Carrot Point) 與世界系目標速度合成
在正交投影點前方沿航向推進動態前瞻距離，取得虛擬「胡蘿蔔點」$P_{\text{carrot}}$：
$$s_{\text{carrot}} = \min(L_{AB}, \ s_{\text{proj}} + L_{\text{lookahead}})$$
$$P_{\text{carrot}} = A + s_{\text{carrot}} \hat{u}$$

由此計算導引牽引向量與期望巡航速度：
$$\vec{e}_{\text{carrot}} = P_{\text{carrot}} - P$$
設距終點直線距離為 $d_{\text{end}} = \|B - P\|$，期望巡航地速為：
$$v_{\text{des}} = \min\big( v_{\max}, \ K_{p,\text{pos}} \cdot d_{\text{end}} \big)$$
最終合成為平滑的世界系目標速度：
$$\vec{v}_{\text{des}}^W = v_{\text{des}} \frac{\vec{e}_{\text{carrot}}}{\|\vec{e}_{\text{carrot}}\|}$$

#### 4. 自動航向對準 (Auto-Yaw Lookahead)
傳統無人機在橫向移動時機頭始終固定朝向北方（Crab Flight 側滑），迎風阻力大且航拍相機無法朝向運動方向。
專案在 [`mission_planner.py#L658-L665`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L658-L665) 及 [`#L693-L698`](file:///D:/uav_ros_ncu/src/drone_mission_planner/drone_mission_planner/mission_planner.py#L693-L698) 實作了 **Auto-Yaw Lookahead**：
- 當距目標航點距離大於 $0.45\text{m}$ 且前向速度大於 $0.05\text{m/s}$ 時，即時計算牽引速度向量的方位角：
  $$\psi_{\text{target}} = \text{atan2}(v_{\text{des},y}^W, \ v_{\text{des},x}^W)$$
- 無人機機頭會以優雅流暢的姿態自動旋轉，永遠正對著航跡前進方向飛行；當抵達航點或返航降落時，平滑解耦回正，實現完美的自動化航行表現！

