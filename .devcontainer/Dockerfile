# 宣告基底映像檔為 ROS 2 Jazzy 完整桌面版
FROM osrf/ros:jazzy-desktop-full

# 更新套件庫並安裝開發所需的基礎工具與 OpenGL 檢查套件
RUN apt-get update && apt-get install -y \
    python3-pip \
    nano \
    mesa-utils \
    iproute2 \
    && rm -rf /var/lib/apt/lists/* \
    && pip install --no-cache-dir --break-system-packages pymavlink

# 自動載入 ROS 2 環境變數
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
    && echo "if [ -f /workspace/install/setup.bash ]; then source /workspace/install/setup.bash; fi" >> /root/.bashrc

# 設定顯示與 D3D12 硬體加速環境變數
RUN echo "export DISPLAY=\${DISPLAY:-host.docker.internal:0.0}" >> /root/.bashrc \
    && echo "export GALLIUM_DRIVER=d3d12" >> /root/.bashrc \
    && echo "export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA" >> /root/.bashrc \
    && echo "export LIBGL_ALWAYS_SOFTWARE=0" >> /root/.bashrc

# 預設啟動的終端機
CMD ["/bin/bash"]