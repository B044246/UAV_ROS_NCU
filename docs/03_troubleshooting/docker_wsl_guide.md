# 📘 【系統故障總結】Docker Desktop 無限轉圈與 Windows WSL 核心服務鎖死故障複盤

> **問題現象**：Docker Desktop 啟動時長達數天卡在「Starting the Docker Engine...」，左下角持續顯示橘黃色 `Engine starting`，終端機執行 `wsl --status`、`wsl --shutdown` 完全無回應（卡死），且誤以為是 Docker 改版收費問題。

---

## 🔬 一、 故障根本原因（Root Cause Analysis）

1. **破除收費迷思**：
   - Docker Desktop 介面顯示的 `Upgrade plan` 僅為標準常駐廣告。
   - 只要視窗左上角帶有 **`PERSONAL`** 標籤，個人學習、學術專案與小型開發皆為 **100% 永久免費**。

2. **核心病因：WSL2 核心虛擬化服務死結（Deadlock）**：
   - 日誌檢測顯示：Docker 後端通訊持續回報 `context deadline exceeded`，且在背景**連續等待虛擬機長達 49 小時 22 分鐘**。
   - Windows 系統內殘留了 **超過 30 個孤立的 `wsl.exe` 背景行程**。
   - 由於 Windows 進入休眠/待機（Modern Standby）、網路介面切換或容器異常退出，導致 Linux VM 的 vGPU/DirectX 通道與 Windows `WslService` 通訊中斷並進入死鎖狀態。
   - 此時任何 `wsl` 指令皆因無法取得 IPC 鎖而無效掛起（Hang 住）。

---

## 🛠️ 二、 應急解決方法（由輕到重的 3 階處理流）

### 階層 1：標準優雅重設（一般卡死時適用）
開啟一般 PowerShell：
```powershell
# 嘗試讓所有虛擬機平穩關機
wsl --shutdown
```
*若指令超過 5 秒未返回，代表已嚴重鎖死，請直接跳至階層 2。*

---

### 階層 2：管理員強制擊殺所有行程（免重開機）
以 **「系統管理員身分 (Run as Administrator)」** 開啟 PowerShell：
```powershell
# 1. 強制終止所有殘留的 WSL 與 Docker 行程樹
taskkill /F /IM "wsl.exe" /T
taskkill /F /IM "wslservice.exe" /T
taskkill /F /IM "Docker Desktop.exe" /T
taskkill /F /IM "com.docker.backend.exe" /T

# 2. 重新啟動 WSL 核心服務
net start WslService

# 3. 驗證是否復原
wsl --status
```
*若 `wsl --status` 在 1 秒內輸出資訊，即可重新打開 Docker Desktop。*

---

### 階層 3：最乾淨的大絕招 —— 系統「重新啟動」
若管理員指令依然被作業系統底層核心鎖定：
- 點選 Windows 開始 $\to$ 電源 $\to$ **「重新啟動 (Restart)」**。
- ⚠️ **切勿點「關機 (Shut down)」**：
  Windows 預設開啟「快速啟動 (Fast Startup)」，點關機會將已死結的內存鏡像寫入硬碟，開機後依然處於卡死狀態；唯有點選**「重新啟動」**才會徹底重置 Hyper-V 與核心驅動。

---

## 🛡️ 三、 日常預防機制（Preventative Best Practices）

1. **關閉筆電或休眠前的小習慣**：
   - 準備蓋上筆電或休眠前，先在 VS Code 終端機按 `Ctrl + C` 結束模擬，並在 Docker Desktop 點選 **Quit Docker Desktop**。
   - 筆電休眠喚醒時，虛擬 GPU (vGPU) 最容易與 Windows 驅動失聯。
2. **清理無用容器與快取**：
   - 定期在容器終端機執行清理，避免虛擬磁碟膨脹引發逾時：
     ```bash
     docker system prune -f
     ```
3. **建立 `.wslconfig` 限制資源上限（防止記憶體被吃乾抹淨）**：
   在 Windows 使用者目錄（`C:\Users\<你的帳號>\.wslconfig`）加入限制，避免 Docker/WSL 把整台電腦的 RAM 耗盡導致系統凍結：
   ```ini
   [wsl2]
   memory=8GB     # 限制 WSL 最大使用 8GB 記憶體
   processors=6   # 限制 WSL 最大使用 6 個核心
   swap=4GB
   ```

---

## 🔗 四、 GPU 渲染加速與 ROS 2 執行期排錯交叉索引

- **ASUS TUF 雙顯卡（Intel + NVIDIA RTX 4050）D3D12 硬體加速、`glxinfo` 驗證與 Gazebo 多重 `/clock` 黑畫面排除 SOP** $\rightarrow$ **[`wsl2_gpu_acceleration_guide.md`](../04_knowledge_base/04_simulation_and_env/wsl2_gpu_acceleration_guide.md)**

若 Docker 與 X11 視窗皆已正常啟動，但遇到以下 ROS 2 執行期問題，請直接參閱 **[`ros2_foundations_and_project_architecture.md`](../01_manuals/ros2_foundations_and_project_architecture.md)** 對應章節：

- **修改程式卻跑出舊版行為（陳舊 `install/setup.bash` vs `~/.uav_ros_install/` 雙重 Overlay 陷阱）** $\rightarrow$ [Module 1.2](../01_manuals/ros2_foundations_and_project_architecture.md#12-underlay-與-overlay-機制以及--雙重-overlay-陷阱)
- **`ros2 topic list` 看得到話題卻 `echo` 不出資料（`SensorDataQoS` / `BEST_EFFORT` 不相容）或多人同網段互相干擾 (`ROS_DOMAIN_ID`)** $\rightarrow$ [Module 4](../01_manuals/ros2_foundations_and_project_architecture.md#module-4qos-quality-of-service-與-dds-探索-ros_domain_id)
- **Dev Container 內執行 `hardware_h7v1.launch.py launch_teleop:=true` 找不到 `xterm`** $\rightarrow$ [Module 5.2](../01_manuals/ros2_foundations_and_project_architecture.md#52-launch-實碼關鍵提醒3-個真實專案細節)
- **ROS 2 CLI 實戰指令（`node info`、`topic info -v`、`param set`、`doctor`）與已知程式碼提醒** $\rightarrow$ [Module 7](../01_manuals/ros2_foundations_and_project_architecture.md#module-7實戰-ros-2-cli-除錯手冊與已知程式碼提醒)
