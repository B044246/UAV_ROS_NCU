#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/.uav_ros_install/setup.bash" ]; then
    source "$HOME/.uav_ros_install/setup.bash"
elif [ -f "/mnt/d/uav_ros_ncu/install/setup.bash" ]; then
    source "/mnt/d/uav_ros_ncu/install/setup.bash"
fi

PROFILE="${SIM_PROFILE:-alan_x150_4s}"
if [ "${PROFILE}" = "180_micro" ]; then
    HOVER_THRUST="2.16"
    BOARD_NAME="Virtual ArduPilot FC (180 Micro)"
else
    HOVER_THRUST="2.393"
    BOARD_NAME="Virtual ArduPilot FC (ALAN X150 4S)"
fi

echo "⏳ 等待 Gazebo 與 200Hz 虛擬飛控節點初始化..."
sleep 4
echo "🎮 啟動無人機即時遙測 HUD 與鍵盤遙控終端 (${BOARD_NAME})..."
ros2 run drone_mission_planner teleop_keyboard --ros-args \
    -p nominal_hover_thrust:="${HOVER_THRUST}" \
    -p board_name:="${BOARD_NAME}" || {
    echo "❌ Teleop HUD 啟動失敗，按 Enter 鍵關閉視窗..."
    read -r _
    exit 1
}
