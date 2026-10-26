# 🚁 四軸無人機控制方程式與線性代數：大師理論全書 (Curriculum Overview)

> 👨‍🏫 **導師寄語**：
> 「機器人學（Robotics）與飛行控制（Flight Control）不是枯燥的符號遊戲，而是將物理空間的優美對稱性、微積分的動態演化、以及線性代數的旋轉映射，在電腦微秒級時間內綻放為一架平穩懸停的無人機。」
>
> 本套全書為中央大學無人機專案（`uav_ros_ncu`）量身編撰。跳脫傳統大學教科書生硬死記公式的弊端，堅持**「物理幾何直覺第一、嚴謹數學推導第二、專案原始碼對照第三」**。無論您何時考完試打開這套講義，它都將如同頂尖航太工程大師在旁親切指導，引領您建立極其深厚的軟硬體控制底蘊。

---

## 🗺️ 學習地圖與四大核心模組總覽

```mermaid
graph TD
    subgraph M1 ["模組一：空間幾何與線性代數直覺篇"]
        L1["第 1 講：向量投影、外積力矩與萬向節死鎖之殤"]
        L2["第 2 講：SO(3) 旋轉矩陣與 ENU/NED/FRD 座標系轉換"]
        L3["第 3 講：四元數 (Quaternion) 的四維空間旋轉哲學"]
        L4["第 4 講：慣性矩陣 (Inertia Tensor) 與主慣性軸特徵值對角化"]
    end

    subgraph M2 ["模組二：四軸無人機非線性剛體動力學"]
        L5["第 5 講：牛頓-尤拉運動方程式 (Newton-Euler Equations)"]
        L6["第 6 講：旋翼升力模型、反扭矩與 AP_MotorsMatrix 混控解飽和"]
    end

    subgraph M3 ["模組三：古典與工業級控制理論核心"]
        L7["第 7 講：傳遞函數、s 域頻域響應與二階振盪阻尼比"]
        L8["第 8 講：工業級 PID 防禦機制：PT1 微分低通濾波與 Anti-Windup 抗飽和"]
        L9["第 9 講：非線性平方根控制器 (sqrt_controller) 恆定加速度煞車曲線"]
    end

    subgraph M4 ["模組四：狀態空間與高階控制前瞻"]
        L10["第 10 講：12 狀態空間線性化方程 (State-Space: xdot = Ax + Bu)"]
        L11["第 11 講：擴展卡爾曼濾波 (EKF) 姿態融合預測與更新步方程"]
        L12["第 12 講：Minimum Snap 多項式連續航向軌跡平滑演算法"]
    end

    M1 --> M2
    M2 --> M3
    M3 --> M4
```

---

## 📚 各模組詳細章節手冊連結

1. 📖 **[模組一：空間幾何與線性代數直覺篇](file:///D:/uav_ros_ncu/docs/theory_masterclass/module_01_linear_algebra_and_geometry.md)**
   - *涵蓋：第 1~4 講（向量空間、旋轉群 $SO(3)$、四元數代數與微分方程、特徵值對角化）*
   - *代碼對照：`mission_planner.py` 座標解耦、`quadrotor.urdf.xacro` 慣性矩陣*

2. 📖 **[模組二：四軸無人機非線性動力學篇](file:///D:/uav_ros_ncu/docs/theory_masterclass/module_02_quadrotor_dynamics.md)**
   - *涵蓋：第 5~6 講（牛頓-尤拉剛體動力學方程、陀螺力矩項、馬達混控矩陣與姿態優先解飽和演算法）*
   - *代碼對照：`ac_attitude_control.hpp` 中的 `AP_MotorsMatrix` 演算法*

3. 📖 **[模組三：古典與工業級控制理論核心篇](file:///D:/uav_ros_ncu/docs/theory_masterclass/module_03_control_theory_and_pid.md)**
   - *涵蓋：第 7~9 講（二階動態阻尼、PT1 微分低通濾波、抗積分飽和 Clamping、平方根比例控制器）*
   - *代碼對照：`ac_attitude_control.hpp` 中的 `AC_PID` 與 `sqrt_controller`*

4. 📖 **[模組四：狀態空間與高階控制前瞻篇](file:///D:/uav_ros_ncu/docs/theory_masterclass/module_04_state_space_and_advanced.md)**
   - *涵蓋：第 10~12 講（無人機 12 維狀態空間矩陣、EKF 卡爾曼濾波、Minimum Snap 平滑軌跡）*
   - *代碼對照：`ardupilot_mavlink_bridge.py` EKF3 航向融合*

---

## 💡 如何使用本套教材？
- **期中考期間**：只需安心讀書，每天看 1 分鐘代碼日報。
- **考完試後**：挑選您最感興趣的章節，一邊對照推導，一邊打開 VS Code 檢視程式碼，您會驚喜發現：原本天書一般的數學公式，在代碼裡竟然就是那幾行優美的演算法！
