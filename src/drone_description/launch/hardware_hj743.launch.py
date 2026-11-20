#!/usr/bin/env python3
"""
ArkLab HJ743 (STM32H743) 實體飛控板專用啟動檔 (hardware_hj743.launch.py)

特點：
1. 完全解耦 Gazebo 模擬環境，零虛擬物理引擎負載。
2. 啟動 ArduPilot MAVLink 雙向通訊橋 (支援 /dev/ttyACM0 或 /dev/ttyTHS1 實體串口 @ 921600 bps)。
3. 預設啟動即時遙測儀表板 (telemetry_dashboard)，顯示真實高度、姿態、電壓與飛行模式。
4. 支援可選啟動鍵盤遙控與任務自動導航節點。
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 宣告啟動參數
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyACM0',
        description='Physical serial port of ArkLab HJ743 (e.g. /dev/ttyACM0, /dev/ttyTHS1, /dev/ttyUSB0)'
    )

    baud_arg = DeclareLaunchArgument(
        'baud',
        default_value='921600',
        description='Serial baud rate (default 921600 for ArduPilot high-speed MAVLink, or 115200)'
    )

    fcu_url_arg = DeclareLaunchArgument(
        'fcu_url',
        default_value='',
        description='Optional explicit FCU connection URL (e.g. /dev/ttyACM0:921600 or udp:127.0.0.1:14550)'
    )

    launch_dashboard_arg = DeclareLaunchArgument(
        'launch_dashboard',
        default_value='true',
        description='Whether to launch the real-time telemetry HUD dashboard'
    )

    launch_teleop_arg = DeclareLaunchArgument(
        'launch_teleop',
        default_value='false',
        description='Whether to launch the keyboard teleoperation node'
    )

    launch_mission_arg = DeclareLaunchArgument(
        'launch_mission',
        default_value='false',
        description='Whether to launch the autonomous mission planner node'
    )

    takeoff_altitude_arg = DeclareLaunchArgument(
        'takeoff_altitude',
        default_value='2.0',
        description='Default takeoff target altitude in meters'
    )

    auto_arm_arg = DeclareLaunchArgument(
        'auto_arm_and_takeoff',
        default_value='false',
        description='CAUTION: Automatically ARM and takeoff upon connection (Bench test must keep FALSE)'
    )

    control_mode_arg = DeclareLaunchArgument(
        'control_mode',
        default_value='velocity',
        description='Control mode for ArkLab HJ743: velocity (400Hz EKF3 GUIDED velocity loop) or attitude'
    )

    board_name_arg = DeclareLaunchArgument(
        'board_name',
        default_value='ArkLab HJ743',
        description='Flight controller board display name for logs and HUD'
    )

    mass_arg = DeclareLaunchArgument(
        'mass',
        default_value='1.15',
        description='Total physical drone mass in kg'
    )

    require_ekf_healthy_arg = DeclareLaunchArgument(
        'require_ekf_healthy',
        default_value='true',
        description='Require /ardupilot/ekf_healthy before MissionPlanner transitions STANDBY -> TAKEOFF'
    )

    # 1. ArkLab HJ743 MAVLink 雙向通訊橋接節點
    mavlink_bridge_node = Node(
        package='ardupilot_drone_core',
        executable='ardupilot_mavlink_bridge.py',
        name='ardupilot_mavlink_bridge',
        parameters=[{
            'board_name': LaunchConfiguration('board_name'),
            'port': LaunchConfiguration('port'),
            'baud': LaunchConfiguration('baud'),
            'fcu_url': LaunchConfiguration('fcu_url'),
            'odom_topic': '/odom',
            'takeoff_altitude': LaunchConfiguration('takeoff_altitude'),
            'auto_arm_and_takeoff': LaunchConfiguration('auto_arm_and_takeoff'),
            'control_mode': LaunchConfiguration('control_mode'),
            'stream_rate_attitude': 50,
            'stream_rate_position': 50,
            'stream_rate_extra': 10
        }],
        output='screen'
    )

    # 2. 即時飛行狀態與動力儀表板 (HUD)
    dashboard_node = Node(
        package='drone_mission_planner',
        executable='telemetry_dashboard',
        name='telemetry_dashboard',
        parameters=[{
            'board_name': LaunchConfiguration('board_name'),
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_dashboard'))
    )

    # 3. 鍵盤遙控操作節點 (可選)
    teleop_node = Node(
        package='drone_mission_planner',
        executable='teleop_keyboard',
        name='teleop_keyboard',
        prefix='xterm -e',  # 在獨立終端開啟以接收按鍵
        condition=IfCondition(LaunchConfiguration('launch_teleop'))
    )

    # 4. 上層任務導航節點 (可選)
    mission_planner_node = Node(
        package='drone_mission_planner',
        executable='mission_planner',
        name='mission_planner',
        parameters=[{
            'takeoff_altitude': LaunchConfiguration('takeoff_altitude'),
            'control_mode': LaunchConfiguration('control_mode'),
            'mass': LaunchConfiguration('mass'),
            'require_ekf_healthy': LaunchConfiguration('require_ekf_healthy'),
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_mission'))
    )

    return LaunchDescription([
        port_arg,
        baud_arg,
        fcu_url_arg,
        launch_dashboard_arg,
        launch_teleop_arg,
        launch_mission_arg,
        takeoff_altitude_arg,
        auto_arm_arg,
        control_mode_arg,
        board_name_arg,
        mass_arg,
        require_ekf_healthy_arg,
        mavlink_bridge_node,
        dashboard_node,
        teleop_node,
        mission_planner_node
    ])
