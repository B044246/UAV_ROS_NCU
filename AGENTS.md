# 🛸 UAV_ROS_NCU Agent 協作準則與精實工作規範 (AGENTS.md)

本文件為所有在此專案工作之 AI 代理（Agents）的最高行為準則與協同規範。本規範旨在消除無謂的流程官僚化，確保知識結構清晰化（Docs-as-Code），並規範四軸無人機控制架構的工程實踐。

---

## 一、 精實原則與防官僚覆寫規範 (Lean Principles & Anti-Bureaucracy Override)

所有進入本專案之 Agent 必須嚴格遵守以下精實原則：

1. **嚴禁生成官僚學習提案 (No Bureaucratic Proposals)**：
   - 嚴格禁止在工作區中建立 `learning_proposal.md`、審批草案或在 `.agents/skills/` 內建立冗餘的專案技能（Workspace Skills）。
   - 專案相關之理論推導、飛控數學模型、實機對接流程、答辯問答與操作 SOP **一律直接歸檔於 `docs/` 文件庫**，而非隱匿於 Agent Skill 或暫存快取中。
   - 不要要求使用者為例行程式碼實作、檔案清理或文檔整理進行繁複的預審流程。接收到指令後直接採取行動、執行驗證並彙報成果。

2. **Docs-as-Code 知識歸檔規範 (Strict Documentation Architecture)**：
   若需記錄、整理或更新任何架構理論、硬體接線或常見問題，必須依循既有之 `docs/` 分類存放，並同步維護 [`docs/00_index.md`](docs/00_index.md)：
   - **實作與硬體手冊** ➡️ `docs/01_manuals/`（如 ArkLab HJ743 接線、MAVLink 參數檔設定、全棧優化操作手冊）。
   - **答辯會議與速查** ➡️ `docs/02_meeting_and_qa/`（如教授報告重點、口試問答解析、考前速查表、參考論文與源碼映射）。
   - **環境配置與故障排查** ➡️ `docs/03_troubleshooting/`（如 Docker/WSL2 死結與系統故障排查）。
   - **專題核心知識庫與教材地圖** ➡️ `docs/04_knowledge_base/`（五大主題模組：ROS 2 底層通訊與 QoS、飛控數學與混控、8 態 FSM 與 L1 導航、WSL2 雙顯卡加速 SOP、《Mastering ROS 2》16 章對照表）。
   - **控制理論與物理推導** ➡️ `docs/theory_masterclass/`（如四元數旋轉、動力學方程、非線性 `sqrt_controller` 與 PID 濾波）。
   - **自動研發巡檢日誌** ➡️ `docs/autodev_logs/`（每日巡檢日誌，格式依據現有日期命名）。

---

## 二、 專案核心架構與控制階層規範 (Flight Control Architecture)

本專案採虛擬物理模擬（Gazebo Harmonic 200Hz SITL）與實體飛控對接（台灣方舟科技 ArkLab HJ743 / STM32H743 @ 480MHz）雙軌體系。修改控制演算法時必須遵循 **4 階串級控制架構**：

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

### 關鍵程式碼實作對應：
- **第 1 階 & 第 2 階**：[`src/drone_mission_planner/drone_mission_planner/mission_planner.py`](src/drone_mission_planner/drone_mission_planner/mission_planner.py)
  - 嚴格遵守 ROS REP 103 座標系規範：世界座標為 ENU（東-北-天），機體坐標為 Forward-Left-Up (+X 前、+Y 左、+Z 上）。
  - Gazebo `/odom` 線速度在機體系，轉世界系速度需乘 $R_z(+\psi)$；期望加速度轉機體需乘 $R_z(-\psi)$。
  - 高度推力計算必須涵蓋重力補償 $mg$、垂直 PID 輸出與傾角餘弦除法補償 $\frac{1}{\cos\phi\cos\theta}$（安全下限保護值為 0.85）。
- **第 3 階 & 第 4 階**：[`src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp`](src/ardupilot_drone_core/include/ardupilot_drone_core/ac_attitude_control.hpp)
  - 外環角誤差平滑轉換採用 ArduPilot 原生 `sqrt_controller`，依轉折半徑 $d_{\text{lin}} = \frac{\alpha_{\max}}{K_{p,\text{ang}}^2}$ 進行線性與平方根減速切換。
  - 內環 200Hz 角速度控制器採用 `AC_PID`，內含目標值/測量值前饋、微分低通濾波（PT1 20Hz）以及姿態優先飽和抗纏卷（Anti-Windup）。
- **下位機實機通訊**：[`src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py`](src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py)
  - 台灣翔大模型 `SDMODEL H7V1`（官方韌體目標 `SDMODELH7V1`）與方舟 `ArkLab HJ743` 飛控板串口通訊鮑率預設為 `921600`，實體連線透過 `/dev/ttyACM0`（USB Type-C `SERIAL0`）或 `SERIAL1` (`USART1 TX1/RX1`)。
  - 注意：`SDMODELH7V1` 的 `/odom` 輸出速度已透過 $R_z(-\psi)$ 轉換至 `base_link` 機體 FLU 座標系，與 Gazebo `/odom` 完全一致，確保 `mission_planner.py` 不會二次旋轉速度向量。

---

## 三、 代碼驗證與品質要求 (Verification & Quality Standards)

在提交任何修改前，Agent 必須進行實際驗證，禁止臆測：

1. **語法與 AST 檢驗**：
   - 確保所有修改過的 Python 檔案與 Launch 檔案通過 AST 語法檢查：
     ```powershell
     python -m py_compile <path-to-file>
     ```
2. **自動化驗證腳本執行**：
   - 涉及控制器與導航邏輯時，需執行相應之驗證腳本：
     ```bash
     python3 verify_boost_stack.py
     python3 verify_flight.py
     python3 verify_patrol.py
     python3 verify_rth.py
     ```
3. **保持既有功能與未暫存變更**：
   - 嚴禁未經確認使用 `git reset --hard` 或 `git clean -fd` 清除使用者正在編輯的未暫存檔案。
   - 保持 Git 提交記錄乾淨、聚焦，使用規範化提交訊息（Conventional Commits，如 `feat:`, `fix:`, `chore:`, `docs:`）。

---

## 四、 總結：Agent 承諾

> 「直接實作、代碼驗證、文檔歸檔於 `docs/`、拒絕官僚形式主義。」
