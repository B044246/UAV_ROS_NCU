# 🖥️ Windows 11 + WSL2 + Docker 雙顯卡硬體加速與 Gazebo 渲染指南 (`wsl2_gpu_acceleration_guide.md`)

> **所屬模組**：模組四 — 模擬環境與硬體加速指南 (`docs/04_knowledge_base/04_simulation_and_env/`)  
> **目標硬體環境**：ASUS TUF Gaming 筆電（Intel iGPU + **NVIDIA RTX 4050 Laptop GPU 6GB**）  
> **設定檔錨點**：[`.devcontainer/devcontainer.json`](../../../.devcontainer/devcontainer.json) | [`.devcontainer/Dockerfile`](../../../.devcontainer/Dockerfile) | [`sim.launch.py`](../../../src/drone_description/launch/sim.launch.py)  
> **排錯連動**：Docker 引擎無限轉圈或 `wsl --shutdown` 鎖死請參閱 [`docker_wsl_guide.md`](../../03_troubleshooting/docker_wsl_guide.md)

---

## 1. 為什麼 Gazebo 在雙顯卡 WSL2 容器內容易黑畫面或 CPU 飆高 90%？

在 Windows 11 雙顯卡筆電（Intel 內顯 + NVIDIA 獨顯）上使用 Docker Dev Container 跑 ROS 2 Jazzy + Gazebo Harmonic 時，常見三大地雷：
1. **退回 CPU 軟體光柵化（`llvmpipe`）**：若未正確設定 Mesa D3D12 直通，OpenGL 會退回 CPU 模擬，導致 Gazebo 僅剩 2~5 FPS、CPU 吃滿，進而拖慢 200Hz 飛控與 `/clock` 同步。
2. **抓錯顯卡（誤用 Intel 內顯）**：未指定適配器名稱時，D3D12 預設可能選用 Intel iGPU，在 Ogre 2 渲染管線下容易閃退或黑屏。
3. **Windows Docker CLI 掛載路徑解析錯誤**：在 `devcontainer.json` 使用 `mounts` 語法掛載 `/mnt/wslg` 常導致 Windows 端 Docker CLI 找不到路徑；改用 `runArgs` 直接綁定 `/usr/lib/wsl` 最穩定。

---

## 2. 標準硬體加速配置（對應 `.devcontainer/` 實碼）

### 2.1 `devcontainer.json` 關鍵設定（[`devcontainer.json#L17-L34`](../../../.devcontainer/devcontainer.json#L17-L34)）
```json
"runArgs": [
    "--net=host",
    "--ipc=host",
    "--privileged",
    "--gpus", "all",
    "-v", "/dev:/dev",
    "-v", "/tmp/.X11-unix:/tmp/.X11-unix",
    "-v", "/usr/lib/wsl:/usr/lib/wsl"
],
"containerEnv": {
    "DISPLAY": "host.docker.internal:0.0",
    "GALLIUM_DRIVER": "d3d12",
    "MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA",
    "LD_LIBRARY_PATH": "/usr/lib/wsl/lib:$LD_LIBRARY_PATH",
    "LIBGL_ALWAYS_SOFTWARE": "0",
    "NVIDIA_VISIBLE_DEVICES": "all",
    "NVIDIA_DRIVER_CAPABILITIES": "all,graphics,utility,display"
}
```

### 各項環境變數與參數的作用拆解

| 參數 / 變數 | 功用說明 |
| :--- | :--- |
| `--net=host` & `--ipc=host` | 讓容器直接共享主機網路（DDS 探索 + MAVLink UDP 14550）與 `/dev/shm`（DDS 共享記憶體零拷貝） |
| `-v /usr/lib/wsl:/usr/lib/wsl` | 掛載 WSL2 DirectX (`/dev/dxg`) 用戶態驅動函式庫，避開 Windows `mounts` 路徑錯誤 |
| `GALLIUM_DRIVER=d3d12` | 強制 Mesa 使用 Direct3D 12 後端將 OpenGL 指令轉譯至 Windows GPU |
| `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` | 鎖定獨顯（RTX 4050），避免被系統導向 Intel 內顯 |
| `LIBGL_ALWAYS_SOFTWARE=0` | 禁止退回 `llvmpipe` 純 CPU 軟體渲染 |
| `DISPLAY=host.docker.internal:0.0` | 指向 Windows 主機上執行的 X Server（VcXsrv / XLaunch）；若走原生 WSLg 則為 `:0` |

---

## 3. 驗證 GPU 加速是否生效（SOP）

[`.devcontainer/Dockerfile`](../../../.devcontainer/Dockerfile#L5-L10) 已預裝 `mesa-utils` 與 `iproute2`。進入容器後執行：

```bash
glxinfo | grep -E "OpenGL vendor|OpenGL renderer|direct rendering"
```

- **✅ 正常硬體加速輸出**：
  - `direct rendering: Yes`
  - `OpenGL renderer string: D3D12 (NVIDIA GeForce RTX 4050 Laptop GPU)`
- **❌ 異常（退回 CPU）**：
  - 若出現 `llvmpipe`，請檢查 `LIBGL_ALWAYS_SOFTWARE`、`/usr/lib/wsl/lib` 是否在 `LD_LIBRARY_PATH`，以及 VcXsrv 啟動時是否已勾選 **Disable access control**（且**取消勾選** Native opengl 若出現黑屏）。

---

## 4. Gazebo Harmonic 黑畫面與多重 `/clock` 殘留行程排除 SOP

當先前模擬異常中斷時，背景常殘留孤立的 `gz sim` 行程，造成：
1. 新舊兩個 Gazebo 伺服器同時搶奪 `/clock` 導致時間軸跳動或卡死；
2. Ogre 2 視窗凍結或黑畫面。

### 一鍵清理與穩定啟動指令
```bash
# 1. 徹底清除所有殘留的 Gazebo 與橋接行程
pkill -9 -f "gz sim" || true
pkill -9 -f "parameter_bridge" || true

# 2. 若僅需跑自動化驗證或無畫面測試，使用 headless 模式省下 100% GPU 資源
ros2 launch drone_description sim.launch.py headless:=true

# 3. 正常 3D 模擬（sim.launch.py 預設使用穩定 empty.sdf）
ros2 launch drone_description sim.launch.py
```

---

## 🔗 延伸閱讀
- Docker Engine 卡死 / WSL2 死結急救：[`docker_wsl_guide.md`](../../03_troubleshooting/docker_wsl_guide.md)
- 進入模組五：[`mastering_ros2_roadmap.md`](../05_curriculum_roadmap/mastering_ros2_roadmap.md) — 《Mastering ROS 2 (4th Ed)》全書 16 章與本專案實務對照地圖。
