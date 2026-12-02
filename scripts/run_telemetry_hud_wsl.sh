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
if [ "${TWIN_RC_OVERRIDE:-false}" = "true" ]; then
    echo "🎮 啟動 H7V1 虛擬 RC 遙控器與即時遙測儀表板 (按 [1] STABILIZE -> [K] 解鎖 -> [R/F] 油門)..."
    ros2 run drone_mission_planner teleop_keyboard --ros-args \
        -p nominal_hover_thrust:=2.393 \
        -p rc_stick_mode:=true \
        -p board_name:="翔大 H7V1 (SDMODELH7V1)" || {
        echo "❌ 虛擬 RC 遙控 HUD 啟動失敗，按 Enter 鍵關閉視窗..."
        read -r _
        exit 1
    }
else
    ros2 run drone_mission_planner telemetry_dashboard --ros-args -p nominal_hover_thrust:=2.393 || {
        echo "❌ Telemetry HUD 啟動失敗，按 Enter 鍵關閉視窗..."
        read -r _
        exit 1
    }
fi
