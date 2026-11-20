#!/bin/bash
# 一鍵開啟無人機即時遙測儀表板與鍵盤遙控 (Live HUD & Keyboard Teleop)
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/.uav_ros_install/setup.bash" ]; then
    source "$HOME/.uav_ros_install/setup.bash"
elif [ -f "install/setup.bash" ]; then
    source install/setup.bash
elif [ -f "/workspace/install/setup.bash" ]; then
    source /workspace/install/setup.bash
fi

echo "啟動無人機即時遙測與鍵盤遙控終端 (Teleop HUD)..."
ros2 run drone_mission_planner teleop_keyboard
