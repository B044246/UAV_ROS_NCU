# 宣告基底映像檔為 ROS 2 Jazzy 完整桌面版
FROM osrf/ros:jazzy-desktop-full

# 更新套件庫並安裝開發所需的基礎工具
RUN apt-get update && apt-get install -y \
    python3-pip \
    nano \
    && rm -rf /var/lib/apt/lists/*

# 預設啟動的終端機
CMD ["/bin/bash"]