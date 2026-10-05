#!/bin/bash
# 一鍵開啟無人機即時飛行遙測儀表板 (Live HUD Telemetry)
source /opt/ros/jazzy/setup.bash
if [ -f "install/setup.bash" ]; then
    source install/setup.bash
fi

echo "啟動無人機即時遙測儀表板 (Telemetry Dashboard)..."
ros2 run drone_mission_planner telemetry_dashboard
