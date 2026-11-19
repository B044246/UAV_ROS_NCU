import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


HARDWARE_PROFILES = {
    '180_micro': {
        'model': 'quadrotor',
        'params_file': 'arducopter_180_micro_params.yaml',
        'mass': '0.22',
        'hover_thrust': '2.16',
        'min_thrust': '0.6',
        'max_thrust': '8.0',
        'max_motor_thrust': '3.0',
        'dry_mass': '0.132',
        'battery_mass': '0.088',
        'prop_mass': '0.002',
        'frame_side': '0.13',
        'wheelbase_diag': '0.18',
        'prop_diag_span': '0.24',
        'prop_radius': '0.038',
        'fc_board_size': '0.03',
        'body_height': '0.03',
        'fuselage_width': '0.045',
        'battery_length': '0.060',
        'battery_width': '0.032',
        'battery_height': '0.022',
        'battery_top_mount': 'false',
        'battery_cells': '3',
        'use_cad_mesh': 'false',
        'camera_x': '0.0305',
        'camera_z': '0.015',
        'camera_pitch': '-0.2618',
    },
    'alan_x150_4s': {
        'model': 'quadrotor_alan_x150',
        'params_file': 'arducopter_alan_x150_4s_params.yaml',
        'mass': '0.244',
        'hover_thrust': '2.393',
        'min_thrust': '0.65',
        'max_thrust': '14.0',
        'max_motor_thrust': '4.2',
        'dry_mass': '0.145',
        'battery_mass': '0.099',
        'prop_mass': '0.0013',
        'frame_side': '0.106',
        'wheelbase_diag': '0.150',
        'prop_diag_span': '0.227',
        'prop_radius': '0.03825',
        'fc_board_size': '0.036',
        'body_height': '0.035',
        'fuselage_width': '0.044',
        'battery_length': '0.060',
        'battery_width': '0.030',
        'battery_height': '0.030',
        'battery_top_mount': 'true',
        'battery_cells': '4',
        'use_cad_mesh': 'true',
        'camera_x': '0.036',
        'camera_z': '-0.0017',
        'camera_pitch': '-0.2618',
    },
}


def resolve_profile_and_config(profile_arg: str, arg_overrides: dict):
    """依據 profile / model / params_file 解析硬體預設，並保持質量與懸停推力跨參數物理一致性"""
    prof = (profile_arg or '').strip().lower()
    model_override = (arg_overrides.get('model') or '').strip().lower()
    params_override = (arg_overrides.get('params_file') or '').strip().lower()

    if prof in ('', 'auto'):
        if 'alan_x150' in model_override or 'alan_x150' in params_override:
            prof = 'alan_x150_4s'
        else:
            prof = '180_micro'

    if prof not in HARDWARE_PROFILES:
        raise ValueError(
            f"Unknown hardware profile '{prof}'. Supported profiles: {list(HARDWARE_PROFILES.keys())}"
        )

    profile_defaults = HARDWARE_PROFILES[prof]
    explicit = {}
    cfg = {}
    for key, default_val in profile_defaults.items():
        raw = (arg_overrides.get(key) or '').strip()
        is_explicit = raw not in ('', 'auto')
        explicit[key] = is_explicit
        cfg[key] = raw if is_explicit else default_val

    # 若使用者僅覆寫 dry_mass / battery_mass 或僅覆寫 mass，保持 Gazebo 剛體重量與飛控懸停推力同步
    if (explicit['dry_mass'] or explicit['battery_mass']) and not explicit['mass']:
        total_m = max(0.05, float(cfg['dry_mass']) + float(cfg['battery_mass']))
        cfg['mass'] = f"{total_m:.4f}"
    elif explicit['mass'] and not explicit['dry_mass'] and not explicit['battery_mass']:
        target_m = max(0.05, float(cfg['mass']))
        dry_m = float(cfg['dry_mass'])
        if target_m > dry_m + 0.01:
            cfg['battery_mass'] = f"{target_m - dry_m:.4f}"
        else:
            ratio = target_m / max(0.05, dry_m + float(cfg['battery_mass']))
            cfg['dry_mass'] = f"{dry_m * ratio:.4f}"
            cfg['battery_mass'] = f"{float(cfg['battery_mass']) * ratio:.4f}"

    if (explicit['mass'] or explicit['dry_mass'] or explicit['battery_mass']) and not explicit['hover_thrust']:
        cfg['hover_thrust'] = f"{float(cfg['mass']) * 9.80665:.3f}"

    return prof, cfg


def launch_setup(context, *args, **kwargs):
    pkg_path = get_package_share_directory('drone_description')

    profile_raw = LaunchConfiguration('profile').perform(context)
    arg_overrides = {
        key: LaunchConfiguration(key).perform(context)
        for key in HARDWARE_PROFILES['180_micro']
    }
    _, cfg = resolve_profile_and_config(profile_raw, arg_overrides)

    enable_fpv_camera = LaunchConfiguration('enable_fpv_camera').perform(context).strip().lower()
    enable_barometer = LaunchConfiguration('enable_barometer').perform(context).strip().lower()
    enable_magnetometer = LaunchConfiguration('enable_magnetometer').perform(context).strip().lower()
    enable_gps = LaunchConfiguration('enable_gps').perform(context).strip().lower()
    enable_rangefinder = LaunchConfiguration('enable_rangefinder').perform(context).strip().lower()

    model_name = cfg['model']
    if not model_name.endswith('.xacro'):
        model_name = f"{model_name}.urdf.xacro"

    if os.path.isabs(model_name) and os.path.isfile(model_name):
        xacro_file = model_name
    else:
        xacro_file = os.path.join(pkg_path, 'urdf', model_name)

    xacro_mappings = {
        'dry_mass': cfg['dry_mass'],
        'battery_mass': cfg['battery_mass'],
        'prop_mass': cfg['prop_mass'],
        'frame_side': cfg['frame_side'],
        'wheelbase_diag': cfg['wheelbase_diag'],
        'prop_diag_span': cfg['prop_diag_span'],
        'prop_radius': cfg['prop_radius'],
        'fc_board_size': cfg['fc_board_size'],
        'body_height': cfg['body_height'],
        'fuselage_width': cfg['fuselage_width'],
        'battery_length': cfg['battery_length'],
        'battery_width': cfg['battery_width'],
        'battery_height': cfg['battery_height'],
        'battery_top_mount': cfg['battery_top_mount'],
        'use_cad_mesh': cfg['use_cad_mesh'],
        'camera_x': cfg['camera_x'],
        'camera_z': cfg['camera_z'],
        'camera_pitch': cfg['camera_pitch'],
        'enable_fpv_camera': enable_fpv_camera,
        'enable_barometer': enable_barometer,
        'enable_magnetometer': enable_magnetometer,
        'enable_gps': enable_gps,
        'enable_rangefinder': enable_rangefinder,
    }
    doc = xacro.process_file(xacro_file, mappings=xacro_mappings)
    robot_desc = doc.toprettyxml(indent='  ')

    headless_str = LaunchConfiguration('headless').perform(context).lower()
    headless = headless_str in ['true', '1', 'yes']

    world_arg = LaunchConfiguration('world').perform(context).strip()
    if world_arg in ('', 'auto'):
        if enable_gps in ['true', '1', 'yes']:
            world_file = os.path.join(pkg_path, 'worlds', 'drone_world.sdf')
        else:
            world_file = 'empty.sdf'
    elif world_arg.endswith('.sdf') and not os.path.isabs(world_arg) and os.path.isfile(os.path.join(pkg_path, 'worlds', world_arg)):
        world_file = os.path.join(pkg_path, 'worlds', world_arg)
    else:
        world_file = world_arg

    # Gazebo 啟動指令 (預設 empty.sdf，若開啟 GPS 則自動切換至含 NCU 地理座標之 drone_world.sdf)
    gz_args = ['gz', 'sim', '-r']
    if headless:
        gz_args.append('-s')
    gz_args.append(world_file)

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
    bridge_args = [
        '/quadrotor/cmd_thrust_rotor_0@std_msgs/msg/Float64]gz.msgs.Double',
        '/quadrotor/cmd_thrust_rotor_1@std_msgs/msg/Float64]gz.msgs.Double',
        '/quadrotor/cmd_thrust_rotor_2@std_msgs/msg/Float64]gz.msgs.Double',
        '/quadrotor/cmd_thrust_rotor_3@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/quadrotor/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
    ]
    if enable_fpv_camera in ['true', '1', 'yes']:
        bridge_args.extend([
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ])
    if enable_barometer in ['true', '1', 'yes']:
        bridge_args.append('/baro/pressure@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure')
    if enable_magnetometer in ['true', '1', 'yes']:
        bridge_args.append('/mag/data@sensor_msgs/msg/MagneticField[gz.msgs.Magnetometer')
    if enable_gps in ['true', '1', 'yes']:
        bridge_args.append('/gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat')
    if enable_rangefinder in ['true', '1', 'yes']:
        bridge_args.append('/rangefinder/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=bridge_args,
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
        params_file_val = cfg['params_file']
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
                    'MOT_THST_HOVER': float(cfg['hover_thrust']),
                    'MOT_MAX_THRUST': float(cfg['max_motor_thrust']),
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
            'battery_cells': int(cfg['battery_cells']),
            'nominal_hover_thrust': float(cfg['hover_thrust']),
            'max_motor_thrust': float(cfg['max_motor_thrust']),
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
            'mass': float(cfg['mass']),
            'min_thrust': float(cfg['min_thrust']),
            'max_thrust': float(cfg['max_thrust']),
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_mission'))
    )

    # 即時飛行狀態與馬達動態儀表板 (可選)
    dashboard_node = Node(
        package='drone_mission_planner',
        executable='telemetry_dashboard',
        parameters=[{
            'nominal_hover_thrust': float(cfg['hover_thrust']),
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
            'profile',
            default_value='auto',
            description='Hardware equipment preset: auto (infers alan_x150_4s if model:=quadrotor_alan_x150, else 180_micro), 180_micro, or alan_x150_4s'
        ),
        DeclareLaunchArgument(
            'model',
            default_value='auto',
            description='Drone URDF/Xacro model to load (auto resolves from profile, or quadrotor, quadrotor_micro_180, quadrotor_alan_x150, or path)'
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value='auto',
            description='ArduPilot controller parameter YAML file in ardupilot_drone_core/config (auto resolves from profile)'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='auto',
            description='Gazebo world SDF (auto uses empty.sdf, or drone_world.sdf when enable_gps:=true)'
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
            default_value='auto',
            description='Total drone flying mass in kg (auto from profile: 0.22 for 180_micro, 0.244 for alan_x150_4s)'
        ),
        DeclareLaunchArgument(
            'hover_thrust',
            default_value='auto',
            description='Nominal hover thrust in N (auto from profile: 2.16 or 2.393)'
        ),
        DeclareLaunchArgument(
            'min_thrust',
            default_value='auto',
            description='Minimum total thrust in N (auto from profile)'
        ),
        DeclareLaunchArgument(
            'max_thrust',
            default_value='auto',
            description='Maximum total thrust in N (auto from profile)'
        ),
        DeclareLaunchArgument(
            'max_motor_thrust',
            default_value='auto',
            description='Maximum single motor thrust in N (auto from profile: 3.0 or 4.2)'
        ),
        DeclareLaunchArgument(
            'dry_mass',
            default_value='auto',
            description='Drone dry mass in kg without battery (auto from profile)'
        ),
        DeclareLaunchArgument(
            'battery_mass',
            default_value='auto',
            description='Battery mass in kg (auto from profile: 0.088 or 0.099)'
        ),
        DeclareLaunchArgument(
            'prop_mass',
            default_value='auto',
            description='Single propeller mass in kg (auto from profile: 0.002 or 0.0013 for Gemfan 3020-3)'
        ),
        DeclareLaunchArgument(
            'battery_cells',
            default_value='auto',
            description='LiPo battery cell count (auto from profile: 3 for 180_micro, 4 for alan_x150_4s)'
        ),
        DeclareLaunchArgument(
            'battery_length',
            default_value='auto',
            description='Battery length in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'battery_width',
            default_value='auto',
            description='Battery width in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'battery_height',
            default_value='auto',
            description='Battery height in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'battery_top_mount',
            default_value='auto',
            description='Mount battery on top plate (true) or underslung (false)'
        ),
        DeclareLaunchArgument(
            'frame_side',
            default_value='auto',
            description='Frame side length in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'wheelbase_diag',
            default_value='auto',
            description='Diagonal motor-to-motor wheelbase in m (auto from profile: 0.18 or 0.150)'
        ),
        DeclareLaunchArgument(
            'prop_radius',
            default_value='auto',
            description='Propeller radius in m (auto from profile: 0.038 or 0.03825)'
        ),
        DeclareLaunchArgument(
            'fc_board_size',
            default_value='auto',
            description='Flight controller board side length in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'prop_diag_span',
            default_value='auto',
            description='Total diagonal span including propellers in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'fuselage_width',
            default_value='auto',
            description='Central fuselage plate width in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'body_height',
            default_value='auto',
            description='Body cage height in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'use_cad_mesh',
            default_value='auto',
            description='Render 1:1 Inventor CAD GLB mesh (true/false, auto from profile)'
        ),
        DeclareLaunchArgument(
            'camera_x',
            default_value='auto',
            description='FPV camera X offset in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'camera_z',
            default_value='auto',
            description='FPV camera Z offset in m (auto from profile)'
        ),
        DeclareLaunchArgument(
            'camera_pitch',
            default_value='auto',
            description='FPV camera pitch in rad (auto from profile, -0.2618 = 15 deg uptilt)'
        ),
        DeclareLaunchArgument(
            'enable_fpv_camera',
            default_value='true',
            description='Mount simulated 640x480@30fps FPV camera (/camera/image_raw)'
        ),
        DeclareLaunchArgument(
            'enable_barometer',
            default_value='true',
            description='Mount simulated BMP280 barometer (/baro/pressure)'
        ),
        DeclareLaunchArgument(
            'enable_magnetometer',
            default_value='false',
            description='Mount optional external magnetometer/compass (/mag/data)'
        ),
        DeclareLaunchArgument(
            'enable_gps',
            default_value='false',
            description='Mount optional external GNSS/GPS sensor (/gps/fix)'
        ),
        DeclareLaunchArgument(
            'enable_rangefinder',
            default_value='false',
            description='Mount optional downward ToF rangefinder (/rangefinder/scan)'
        ),
        OpaqueFunction(function=launch_setup)
    ])
