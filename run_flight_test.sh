#!/bin/bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/.uav_ros_install/setup.bash" ]; then
    source "$HOME/.uav_ros_install/setup.bash"
elif [ -f "$SCRIPT_DIR/install/setup.bash" ]; then
    source "$SCRIPT_DIR/install/setup.bash"
elif [ -f "/workspace/install/setup.bash" ]; then
    source /workspace/install/setup.bash
fi

echo "Starting full drone simulation stack..."
ros2 launch drone_description sim.launch.py \
    headless:=true \
    launch_controller:=true \
    launch_motor_bridge:=true \
    launch_mission:=true \
    "$@" > /tmp/sim_launch.log 2>&1 &
LAUNCH_PID=$!

# Wait for Gazebo and ROS nodes to spawn
sleep 2

echo "Running automated flight altitude verifier..."
python3 "$SCRIPT_DIR/verify_flight.py"
TEST_RES=$?

echo "Stopping simulation stack..."
kill -SIGINT $LAUNCH_PID 2>/dev/null
pkill -f gz 2>/dev/null
pkill -f flight_controller 2>/dev/null
pkill -f motor_bridge 2>/dev/null
pkill -f mission_planner 2>/dev/null
pkill -f sim_mavlink_gcs_bridge 2>/dev/null
pkill -f parameter_bridge 2>/dev/null
wait $LAUNCH_PID 2>/dev/null

echo "Test completed with exit code $TEST_RES"
exit $TEST_RES
