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
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _create_gazebo_twin_nodes(context, *args, **kwargs):
    launch_twin = LaunchConfiguration('launch_gazebo_twin').perform(context).strip().lower() in ('true', '1', 'yes')
    launch_rviz = LaunchConfiguration('launch_rviz').perform(context).strip().lower() in ('true', '1', 'yes')
    if not launch_twin and not launch_rviz:
        return []

    pkg_path = get_package_share_directory('drone_description')
    twin_profile = LaunchConfiguration('twin_profile').perform(context).strip().lower()
    headless = LaunchConfiguration('twin_headless').perform(context).strip().lower() in ('true', '1', 'yes')
    tilt_translate = LaunchConfiguration('twin_tilt_translate').perform(context).strip().lower() in ('true', '1', 'yes')
    pwm_lift_sim = LaunchConfiguration('twin_pwm_lift_sim').perform(context).strip().lower() in ('true', '1', 'yes')
    publish_synth_vio = LaunchConfiguration('publish_synth_vio').perform(context).strip().lower() in ('true', '1', 'yes')
    publish_synth_gps = LaunchConfiguration('publish_synth_gps').perform(context).strip().lower() in ('true', '1', 'yes')
    publish_synth_rangefinder = LaunchConfiguration('publish_synth_rangefinder').perform(context).strip().lower() in ('true', '1', 'yes')
    base_alt_str = LaunchConfiguration('twin_base_altitude').perform(context).strip()
    base_alt = float(base_alt_str) if base_alt_str else 0.60
    mass_str = LaunchConfiguration('mass').perform(context).strip()
    mass_kg = float(mass_str) if mass_str else 0.244
    max_total_str = LaunchConfiguration('max_total_thrust_n').perform(context).strip()
    max_motor_n = (float(max_total_str) / 4.0) if max_total_str else 4.2

    if twin_profile in ('180_micro', 'micro_180', 'quadrotor'):
        xacro_file = os.path.join(pkg_path, 'urdf', 'quadrotor.urdf.xacro')
    else:
        xacro_file = os.path.join(pkg_path, 'urdf', 'quadrotor_alan_x150.urdf.xacro')

    doc = xacro.process_file(
        xacro_file,
        mappings={
            'kinematic_twin': 'true',
            'enable_fpv_camera': 'false',
            'enable_barometer': 'false',
            'enable_magnetometer': 'false',
            'enable_gps': 'false',
            'enable_rangefinder': 'false',
        },
    )
    robot_desc = doc.toprettyxml(indent='  ')

    nodes = []
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc}],
        output='screen',
    )
    nodes.append(rsp_node)

    if launch_rviz:
        rviz_cfg = os.path.join(pkg_path, 'rviz', 'h7v1_twin.rviz')
        rviz_args = ['-d', rviz_cfg] if os.path.isfile(rviz_cfg) else []
        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=rviz_args,
            output='screen',
        ))

    if not launch_twin:
        if pwm_lift_sim or tilt_translate or publish_synth_vio or publish_synth_gps or publish_synth_rangefinder:
            nodes.append(Node(
                package='ardupilot_drone_core',
                executable='gazebo_h7v1_twin.py',
                name='gazebo_h7v1_twin',
                parameters=[{
                    'pose_topic': '/ardupilot/pose',
                    'odom_topic': '/odom',
                    'world_name': 'empty',
                    'model_name': 'quadrotor',
                    'base_altitude': base_alt,
                    'update_rate_hz': 30.0,
                    'tilt_translate': tilt_translate,
                    'pwm_lift_sim': pwm_lift_sim,
                    'drone_mass_kg': mass_kg,
                    'max_motor_thrust_n': max_motor_n,
                    'publish_synth_vio': publish_synth_vio,
                    'publish_synth_gps': publish_synth_gps,
                    'publish_synth_rangefinder': publish_synth_rangefinder,
                    'auto_focus_camera': False,
                    'headless': True,
                }],
                output='screen',
            ))
        return nodes

    drone_world = os.path.join(pkg_path, 'worlds', 'drone_world.sdf')
    world_file = drone_world if os.path.isfile(drone_world) else 'empty.sdf'

    gz_args = ['gz', 'sim', '-r']
    if headless:
        gz_args.append('-s')
    gz_args.append(world_file)

    gazebo_proc = ExecuteProcess(
        cmd=gz_args,
        output='screen',
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-string', robot_desc, '-name', 'quadrotor', '-allow_renaming', 'false', '-z', f'{base_alt:.2f}'],
        output='screen',
    )

    pose_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/world/empty/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
        output='screen',
    )

    twin_sync_node = Node(
        package='ardupilot_drone_core',
        executable='gazebo_h7v1_twin.py',
        name='gazebo_h7v1_twin',
        parameters=[{
            'pose_topic': '/ardupilot/pose',
            'odom_topic': '/odom',
            'world_name': 'empty',
            'model_name': 'quadrotor',
            'base_altitude': base_alt,
            'update_rate_hz': 30.0,
            'tilt_translate': tilt_translate,
            'pwm_lift_sim': pwm_lift_sim,
            'drone_mass_kg': mass_kg,
            'max_motor_thrust_n': max_motor_n,
            'publish_synth_vio': publish_synth_vio,
            'publish_synth_gps': publish_synth_gps,
            'publish_synth_rangefinder': publish_synth_rangefinder,
            'auto_focus_camera': True,
            'headless': headless,
        }],
        output='screen',
    )

    delayed_twin_sync = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[twin_sync_node],
        )
    )

    nodes.extend([gazebo_proc, spawn_entity, pose_bridge, delayed_twin_sync])
    return nodes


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

    launch_gazebo_twin_arg = DeclareLaunchArgument(
        'launch_gazebo_twin',
        default_value='false',
        description='Launch Gazebo Harmonic 3D Digital Twin synchronized with real H7V1 /ardupilot/pose'
    )

    twin_profile_arg = DeclareLaunchArgument(
        'twin_profile',
        default_value='alan_x150_4s',
        description='3D Digital Twin URDF profile: alan_x150_4s (1:1 CAD GLB) or 180_micro'
    )

    twin_headless_arg = DeclareLaunchArgument(
        'twin_headless',
        default_value='false',
        description='Run Gazebo Digital Twin without GUI (-s)'
    )

    twin_base_altitude_arg = DeclareLaunchArgument(
        'twin_base_altitude',
        default_value='0.60',
        description='Base hover altitude (m) for Gazebo Digital Twin visual model'
    )

    twin_tilt_translate_arg = DeclareLaunchArgument(
        'twin_tilt_translate',
        default_value='false',
        description='Enable tilt-driven XY kinematic translation in Gazebo Digital Twin when bare H7V1 board has no GPS/VIO'
    )

    twin_pwm_lift_sim_arg = DeclareLaunchArgument(
        'twin_pwm_lift_sim',
        default_value='false',
        description='Drive Gazebo 3D twin vertical lift and XY thrust projection from real H7V1 M1-M4 PWM'
    )

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='false',
        description='Launch RViz2 displaying H7V1 TF (odom->base_link FLU), IMU vector, pose, and URDF model'
    )

    enable_rc_override_arg = DeclareLaunchArgument(
        'enable_rc_override',
        default_value='false',
        description='Allow virtual RC override (/ardupilot/rc_override or /teleop_cmd in rc_override mode) to drive H7V1'
    )

    enable_sim_gps_arg = DeclareLaunchArgument(
        'enable_sim_gps',
        default_value='false',
        description='Forward /sim_sensor/gps_fix to H7V1 via MAVLink GPS_INPUT'
    )

    enable_sim_rangefinder_arg = DeclareLaunchArgument(
        'enable_sim_rangefinder',
        default_value='false',
        description='Forward /sim_sensor/rangefinder to H7V1 via MAVLink DISTANCE_SENSOR'
    )

    publish_synth_vio_arg = DeclareLaunchArgument(
        'publish_synth_vio',
        default_value='false',
        description='Publish synthetic /vision_odom from Digital Twin to H7V1 EKF3'
    )

    publish_synth_gps_arg = DeclareLaunchArgument(
        'publish_synth_gps',
        default_value='false',
        description='Publish synthetic /sim_sensor/gps_fix from Digital Twin to H7V1 EKF3'
    )

    publish_synth_rangefinder_arg = DeclareLaunchArgument(
        'publish_synth_rangefinder',
        default_value='false',
        description='Publish synthetic /sim_sensor/rangefinder from Digital Twin to H7V1'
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
            'enable_rc_override': LaunchConfiguration('enable_rc_override'),
            'enable_sim_gps': LaunchConfiguration('enable_sim_gps'),
            'enable_sim_rangefinder': LaunchConfiguration('enable_sim_rangefinder'),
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
        launch_gazebo_twin_arg,
        twin_profile_arg,
        twin_headless_arg,
        twin_base_altitude_arg,
        twin_tilt_translate_arg,
        twin_pwm_lift_sim_arg,
        launch_rviz_arg,
        enable_rc_override_arg,
        enable_sim_gps_arg,
        enable_sim_rangefinder_arg,
        publish_synth_vio_arg,
        publish_synth_gps_arg,
        publish_synth_rangefinder_arg,
        mavlink_bridge_node,
        dashboard_node,
        teleop_node,
        mission_planner_node,
        OpaqueFunction(function=_create_gazebo_twin_nodes),
    ])


