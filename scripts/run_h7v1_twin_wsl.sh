#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/.uav_ros_install/setup.bash" ]; then
    source "$HOME/.uav_ros_install/setup.bash"
elif [ -f "/mnt/d/uav_ros_ncu/install/setup.bash" ]; then
    source "/mnt/d/uav_ros_ncu/install/setup.bash"
fi

echo "🚀 啟動 H7V1 實機橋接 + Gazebo Harmonic 3D 數位孿生 (ALAN X150 + H7V1)..."
ros2 launch drone_description hardware_h7v1.launch.py \
    port:=/dev/ttyACM0 \
    baud:=115200 \
    launch_gazebo_twin:=true \
    twin_profile:=alan_x150_4s \
    twin_tilt_translate:="${TWIN_TILT_TRANSLATE:-false}" \
    launch_dashboard:=false || {
    echo "❌ 啟動失敗，按 Enter 鍵關閉視窗..."
    read -r _
    exit 1
}
