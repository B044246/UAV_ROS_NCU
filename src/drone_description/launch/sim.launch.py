import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def launch_setup(context, *args, **kwargs):
    pkg_path = get_package_share_directory('drone_description')
    model_name = LaunchConfiguration('model').perform(context).strip()
    if not model_name.endswith('.xacro'):
        model_name = f"{model_name}.urdf.xacro"

    if os.path.isabs(model_name) and os.path.isfile(model_name):
        xacro_file = model_name
    else:
        xacro_file = os.path.join(pkg_path, 'urdf', model_name)

    xacro_mappings = {
        'dry_mass': LaunchConfiguration('dry_mass').perform(context),
        'battery_mass': LaunchConfiguration('battery_mass').perform(context),
        'frame_side': LaunchConfiguration('frame_side').perform(context),
        'wheelbase_diag': LaunchConfiguration('wheelbase_diag').perform(context),
        'prop_diag_span': LaunchConfiguration('prop_diag_span').perform(context),
        'prop_radius': LaunchConfiguration('prop_radius').perform(context),
        'fc_board_size': LaunchConfiguration('fc_board_size').perform(context),
        'fuselage_width': LaunchConfiguration('fuselage_width').perform(context),
    }
    doc = xacro.process_file(xacro_file, mappings=xacro_mappings)
    robot_desc = doc.toprettyxml(indent='  ')

    headless_str = LaunchConfiguration('headless').perform(context).lower()
    headless = headless_str in ['true', '1', 'yes']

    # Gazebo 啟動指令 (使用預設 empty.sdf 確保無人機生成與 GUI 視窗百分之百正常)
    gz_args = ['gz', 'sim', '-r']
    if headless:
        gz_args.append('-s')
    gz_args.append('empty.sdf')

    gazebo = ExecuteProcess(
        cmd=gz_args,
        output='screen'
    )

    # 解析 URDF 模型並發布給其他節點
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc}],
        output='screen'
    )

    # 將無人機模型生成於 Gazebo 中
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-string', robot_desc, '-name', 'quadrotor', '-allow_renaming', 'true', '-z', '0.1'],
        output='screen'
    )

    # 跨界通訊橋 (ROS 2 <-> Gazebo)
    # 包含 4 組馬達推力指令、Gazebo 里程計姿態反饋與時鐘
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/quadrotor/cmd_thrust_rotor_0@std_msgs/msg/Float64]gz.msgs.Double',
            '/quadrotor/cmd_thrust_rotor_1@std_msgs/msg/Float64]gz.msgs.Double',
            '/quadrotor/cmd_thrust_rotor_2@std_msgs/msg/Float64]gz.msgs.Double',
            '/quadrotor/cmd_thrust_rotor_3@std_msgs/msg/Float64]gz.msgs.Double',
            '/model/quadrotor/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        remappings=[
            ('/model/quadrotor/odometry', '/odom'),
        ],
        output='screen'
    )

    flight_stack = LaunchConfiguration('flight_stack').perform(context).lower()

    # 底層飛控選擇：預設採用 ArduPilot (ArduCopter AC_AttitudeControl + AP_MotorsMatrix) 200Hz 串級控制器
    if flight_stack == 'native':
        controller_node = Node(
            package='native_drone_core',
            executable='flight_controller_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('launch_controller'))
        )
    else:
        ardupilot_pkg_path = get_package_share_directory('ardupilot_drone_core')
        params_file_val = LaunchConfiguration('params_file').perform(context).strip()
        if os.path.isabs(params_file_val) and os.path.isfile(params_file_val):
            ardupilot_params = params_file_val
        else:
            ardupilot_params = os.path.join(ardupilot_pkg_path, 'config', params_file_val)
        controller_node = Node(
            package='ardupilot_drone_core',
            executable='ardupilot_flight_controller_node',
            parameters=[
                ardupilot_params,
                {
                    'MOT_THST_HOVER': LaunchConfiguration('hover_thrust'),
                    'MOT_MAX_THRUST': LaunchConfiguration('max_motor_thrust'),
                }
            ],
            output='screen',
            condition=IfCondition(LaunchConfiguration('launch_controller'))
        )

    # 外部 ArduPilot SITL / Pixhawk MAVLink 雙向通訊橋接節點 (可選)
    mavlink_bridge_node = Node(
        package='ardupilot_drone_core',
        executable='ardupilot_mavlink_bridge.py',
        parameters=[{
            'fcu_url': LaunchConfiguration('fcu_url'),
            'gcs_url': LaunchConfiguration('gcs_url'),
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_mavlink_bridge'))
    )

    # Gazebo 模擬 <-> 官方 Mission Planner / QGC MAVLink 2 UDP 14550 橋接節點
    sim_gcs_bridge_node = Node(
        package='ardupilot_drone_core',
        executable='sim_mavlink_gcs_bridge.py',
        parameters=[{
            'gcs_url': LaunchConfiguration('gcs_url'),
            'nominal_hover_thrust': LaunchConfiguration('hover_thrust'),
            'max_motor_thrust': LaunchConfiguration('max_motor_thrust'),
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_gcs_bridge'))
    )

    # 馬達訊號橋接節點 (將 /velocity_controller/commands 轉為 4 顆馬達獨立推力)
    motor_bridge_node = Node(
        package='drone_mission_planner',
        executable='motor_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_motor_bridge'))
    )

    # 上層任務導航節點 (自動發送起飛與姿態指令，並載入試驗機質量與推力限制)
    mission_planner_node = Node(
        package='drone_mission_planner',
        executable='mission_planner',
        parameters=[{
            'mass': LaunchConfiguration('mass'),
            'min_thrust': LaunchConfiguration('min_thrust'),
            'max_thrust': LaunchConfiguration('max_thrust'),
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_mission'))
    )

    # 即時飛行狀態與馬達動態儀表板 (可選)
    dashboard_node = Node(
        package='drone_mission_planner',
        executable='telemetry_dashboard',
        parameters=[{
            'nominal_hover_thrust': LaunchConfiguration('hover_thrust'),
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_dashboard'))
    )

    return [
        robot_state_publisher_node,
        gazebo,
        spawn_entity,
        bridge,
        controller_node,
        mavlink_bridge_node,
        sim_gcs_bridge_node,
        motor_bridge_node,
        mission_planner_node,
        dashboard_node
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value='quadrotor',
            description='Drone URDF/Xacro model to load: quadrotor, quadrotor_micro_180, or full path to .xacro'
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value='arducopter_180_micro_params.yaml',
            description='ArduPilot controller parameter YAML file in ardupilot_drone_core/config'
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Whether to run Gazebo in headless mode without GUI'
        ),
        DeclareLaunchArgument(
            'flight_stack',
            default_value='ardupilot',
            description='Flight control stack to use: ardupilot (AC_AttitudeControl + AP_MotorsMatrix) or native'
        ),
        DeclareLaunchArgument(
            'launch_controller',
            default_value='true',
            description='Whether to launch the C++ flight controller node'
        ),
        DeclareLaunchArgument(
            'launch_mavlink_bridge',
            default_value='false',
            description='Whether to launch the external ArduPilot SITL / Pixhawk MAVLink bridge'
        ),
        DeclareLaunchArgument(
            'fcu_url',
            default_value='udp:127.0.0.1:14551',
            description='External ArduPilot SITL or FCU URL when launch_mavlink_bridge:=true (avoid colliding with GCS UDP 14550)'
        ),
        DeclareLaunchArgument(
            'launch_gcs_bridge',
            default_value='true',
            description='Whether to launch the MAVLink 2 UDP 14550 GCS bridge for ArduPilot Mission Planner / QGC'
        ),
        DeclareLaunchArgument(
            'gcs_url',
            default_value='127.0.0.1:14550',
            description='Destination host:port for Mission Planner / QGroundControl UDP telemetry'
        ),
        DeclareLaunchArgument(
            'launch_motor_bridge',
            default_value='true',
            description='Whether to launch the Python motor bridge node'
        ),
        DeclareLaunchArgument(
            'launch_mission',
            default_value='true',
            description='Whether to launch the Python mission planner node automatically'
        ),
        DeclareLaunchArgument(
            'launch_dashboard',
            default_value='false',
            description='Whether to launch the live telemetry HUD dashboard'
        ),
        DeclareLaunchArgument(
            'mass',
            default_value='0.22',
            description='Total drone flying mass in kg (0.22 kg AUW: 132g dry + 88g battery)'
        ),
        DeclareLaunchArgument(
            'hover_thrust',
            default_value='2.16',
            description='Nominal hover thrust in N (0.22 kg * 9.81 m/s^2 ≈ 2.16 N)'
        ),
        DeclareLaunchArgument(
            'min_thrust',
            default_value='0.6',
            description='Minimum total thrust in N'
        ),
        DeclareLaunchArgument(
            'max_thrust',
            default_value='8.0',
            description='Maximum total thrust in N'
        ),
        DeclareLaunchArgument(
            'max_motor_thrust',
            default_value='3.0',
            description='Maximum single motor thrust in N'
        ),
        DeclareLaunchArgument(
            'dry_mass',
            default_value='0.132',
            description='Drone dry mass in kg without battery (default 0.132 kg / 132g)'
        ),
        DeclareLaunchArgument(
            'battery_mass',
            default_value='0.088',
            description='Battery mass in kg (default 0.088 kg / 88g)'
        ),
        DeclareLaunchArgument(
            'frame_side',
            default_value='0.13',
            description='Frame side length in m (default 0.13 m / 13cm)'
        ),
        DeclareLaunchArgument(
            'wheelbase_diag',
            default_value='0.18',
            description='Diagonal motor-to-motor wheelbase in m (default 0.18 m / 18cm)'
        ),
        DeclareLaunchArgument(
            'prop_radius',
            default_value='0.038',
            description='Propeller radius in m (default 0.038 m / 3.8cm, 3-inch prop)'
        ),
        DeclareLaunchArgument(
            'fc_board_size',
            default_value='0.03',
            description='Flight controller board side length in m (default 0.03 m / 3cm)'
        ),
        DeclareLaunchArgument(
            'prop_diag_span',
            default_value='0.24',
            description='Total diagonal span including propellers in m (default 0.24 m / 24cm)'
        ),
        DeclareLaunchArgument(
            'fuselage_width',
            default_value='0.045',
            description='Central fuselage and electronics stack plate width in m (default 0.045 m / 4.5cm)'
        ),
        OpaqueFunction(function=launch_setup)
    ])
