#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/.uav_ros_install/setup.bash" ]; then
    source "$HOME/.uav_ros_install/setup.bash"
elif [ -f "/mnt/d/uav_ros_ncu/install/setup.bash" ]; then
    source "/mnt/d/uav_ros_ncu/install/setup.bash"
fi

echo "⏳ 等待 ROS 2 與 H7V1 遙測節點初始化..."
sleep 3
ros2 run drone_mission_planner telemetry_dashboard --ros-args -p nominal_hover_thrust:=2.393 || {
    echo "❌ Telemetry HUD 啟動失敗，按 Enter 鍵關閉視窗..."
    read -r _
    exit 1
}
