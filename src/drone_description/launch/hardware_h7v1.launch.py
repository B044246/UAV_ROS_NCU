#!/usr/bin/env python3
"""
翔大 H7V1 實體飛控板專用啟動檔 (hardware_h7v1.launch.py)

特點：
1. 完全解耦 Gazebo 模擬環境，零虛擬物理引擎負載。
2. 啟動 ArduPilot MAVLink 雙向通訊橋 (支援 /dev/ttyACM0 或 /dev/ttyUSB0 實體串口)。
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
        description='Physical serial port of XiangDa H7V1 (e.g. /dev/ttyACM0, /dev/ttyUSB0)'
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
        description='Control mode for XiangDa H7V1: velocity (400Hz EKF3 GUIDED velocity loop) or attitude'
    )

    board_name_arg = DeclareLaunchArgument(
        'board_name',
        default_value='翔大 H7V1 (SDMODELH7V1)',
        description='Flight controller board display name for logs and HUD'
    )

    mass_arg = DeclareLaunchArgument(
        'mass',
        default_value='0.22',
        description='Total physical drone mass in kg (0.22 kg AUW: 132g dry weight + 88g 3S battery; customizable for larger frames)'
    )

    min_thrust_arg = DeclareLaunchArgument(
        'min_thrust',
        default_value='0.6',
        description='Minimum total thrust clamp in N for MissionPlanner'
    )

    max_thrust_arg = DeclareLaunchArgument(
        'max_thrust',
        default_value='8.0',
        description='Maximum total thrust clamp in N for MissionPlanner'
    )

    hover_thrust_n_arg = DeclareLaunchArgument(
        'hover_thrust_n',
        default_value='2.16',
        description='Nominal hover total thrust in N (0.22 kg * 9.81 m/s^2 ≈ 2.16 N)'
    )

    hover_thrust_ratio_arg = DeclareLaunchArgument(
        'hover_thrust_ratio',
        default_value='0.25',
        description='Initial ArduPilot MOT_THST_HOVER ratio (0.125 ~ 0.6875)'
    )

    max_total_thrust_n_arg = DeclareLaunchArgument(
        'max_total_thrust_n',
        default_value='10.0',
        description='Maximum 4-motor total thrust in N (~1.0 kgf on 3S 3-inch)'
    )

    battery_cells_arg = DeclareLaunchArgument(
        'battery_cells',
        default_value='3',
        description='LiPo battery cell count (2~8S supported by SDMODELH7V1; default 3S for 180mm test quad, or 4S)'
    )

    nominal_voltage_arg = DeclareLaunchArgument(
        'nominal_voltage',
        default_value='12.0',
        description='Nominal loaded battery voltage in V (4.0V/cell * 3 = 12.0V)'
    )

    battery_warn_voltage_arg = DeclareLaunchArgument(
        'battery_warn_voltage',
        default_value='10.65',
        description='Battery warning threshold in V (3.55V/cell * 3 = 10.65V)'
    )

    battery_crit_voltage_arg = DeclareLaunchArgument(
        'battery_crit_voltage',
        default_value='10.2',
        description='Battery critical RTL/LAND failsafe threshold in V (3.4V/cell * 3 = 10.2V)'
    )

    require_ekf_healthy_arg = DeclareLaunchArgument(
        'require_ekf_healthy',
        default_value='true',
        description='Require /ardupilot/ekf_healthy before MissionPlanner transitions STANDBY -> TAKEOFF'
    )

    enable_vision_odom_arg = DeclareLaunchArgument(
        'enable_vision_odom',
        default_value='true',
        description='Enable forwarding /vision_odom to ArduPilot VISION_POSITION_ESTIMATE for indoor GPS-denied flight'
    )

    vision_odom_topic_arg = DeclareLaunchArgument(
        'vision_odom_topic',
        default_value='/vision_odom',
        description='Input external visual/LiDAR odometry topic (nav_msgs/Odometry in ENU frame)'
    )

    enable_gcs_forward_arg = DeclareLaunchArgument(
        'enable_gcs_forward',
        default_value='true',
        description='Enable bidirectional MAVLink forwarding to external Ground Control Station (GCS) via UDP'
    )

    gcs_url_arg = DeclareLaunchArgument(
        'gcs_url',
        default_value='127.0.0.1:14550',
        description='Destination address and UDP port for GCS (e.g. 127.0.0.1:14550 or Windows Host IP)'
    )

    # 1. 翔大 H7V1 MAVLink 雙向通訊橋接節點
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
            'vision_odom_topic': LaunchConfiguration('vision_odom_topic'),
            'enable_vision_odom': LaunchConfiguration('enable_vision_odom'),
            'takeoff_altitude': LaunchConfiguration('takeoff_altitude'),
            'auto_arm_and_takeoff': LaunchConfiguration('auto_arm_and_takeoff'),
            'control_mode': LaunchConfiguration('control_mode'),
            'hover_thrust_n': LaunchConfiguration('hover_thrust_n'),
            'hover_thrust_ratio': LaunchConfiguration('hover_thrust_ratio'),
            'max_total_thrust_n': LaunchConfiguration('max_total_thrust_n'),
            'battery_cells': LaunchConfiguration('battery_cells'),
            'nominal_voltage': LaunchConfiguration('nominal_voltage'),
            'battery_warn_voltage': LaunchConfiguration('battery_warn_voltage'),
            'battery_crit_voltage': LaunchConfiguration('battery_crit_voltage'),
            'enable_gcs_forward': LaunchConfiguration('enable_gcs_forward'),
            'gcs_url': LaunchConfiguration('gcs_url'),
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
            'nominal_hover_thrust': LaunchConfiguration('hover_thrust_n'),
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_dashboard'))
    )

    # 3. 鍵盤遙控操作節點 (可選)
    teleop_node = Node(
        package='drone_mission_planner',
        executable='teleop_keyboard',
        name='teleop_keyboard',
        parameters=[{
            'board_name': LaunchConfiguration('board_name'),
            'nominal_hover_thrust': LaunchConfiguration('hover_thrust_n'),
        }],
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
            'min_thrust': LaunchConfiguration('min_thrust'),
            'max_thrust': LaunchConfiguration('max_thrust'),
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
        min_thrust_arg,
        max_thrust_arg,
        hover_thrust_n_arg,
        hover_thrust_ratio_arg,
        max_total_thrust_n_arg,
        battery_cells_arg,
        nominal_voltage_arg,
        battery_warn_voltage_arg,
        battery_crit_voltage_arg,
        require_ekf_healthy_arg,
        enable_vision_odom_arg,
        vision_odom_topic_arg,
        enable_gcs_forward_arg,
        gcs_url_arg,
        mavlink_bridge_node,
        dashboard_node,
        teleop_node,
        mission_planner_node
    ])


