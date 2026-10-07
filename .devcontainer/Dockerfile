# 宣告基底映像檔為 ROS 2 Jazzy 完整桌面版
FROM osrf/ros:jazzy-desktop-full

# 更新套件庫並安裝開發所需的基礎工具
RUN apt-get update && apt-get install -y \
    python3-pip \
    nano \
    && rm -rf /var/lib/apt/lists/*

# 自動載入 ROS 2 環境變數與預設 X11 顯示設定
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
    && echo "if [ -f /workspace/install/setup.bash ]; then source /workspace/install/setup.bash; fi" >> /root/.bashrc \
    && echo "export DISPLAY=\${DISPLAY:-host.docker.internal:0.0}" >> /root/.bashrc

# 預設啟動的終端機
CMD ["/bin/bash"]