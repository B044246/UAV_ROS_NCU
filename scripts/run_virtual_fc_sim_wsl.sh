#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/.uav_ros_install/setup.bash" ]; then
    source "$HOME/.uav_ros_install/setup.bash"
elif [ -f "/mnt/d/uav_ros_ncu/install/setup.bash" ]; then
    source "/mnt/d/uav_ros_ncu/install/setup.bash"
fi

PROFILE="${SIM_PROFILE:-alan_x150_4s}"
HEADLESS="${SIM_HEADLESS:-false}"
ENABLE_GPS="${SIM_ENABLE_GPS:-false}"

echo "🚀 啟動 3D 虛擬飛控 + Gazebo Harmonic 物理模擬 (Profile: ${PROFILE}, GPS: ${ENABLE_GPS}, Headless: ${HEADLESS})..."
ros2 launch drone_description sim.launch.py \
    profile:="${PROFILE}" \
    headless:="${HEADLESS}" \
    enable_gps:="${ENABLE_GPS}" \
    launch_gcs_bridge:=true \
    launch_mission:=true \
    launch_dashboard:=false || {
    echo "❌ 虛擬飛控模擬啟動失敗，按 Enter 鍵關閉視窗..."
    read -r _
    exit 1
}
