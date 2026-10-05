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
    xacro_file = os.path.join(pkg_path, 'urdf', 'quadrotor.urdf.xacro')
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toprettyxml(indent='  ')

    headless_str = LaunchConfiguration('headless').perform(context).lower()
    headless = headless_str in ['true', '1', 'yes']

    # Gazebo 啟動指令 (支援 headless 伺服器模式或完整 GUI 模式)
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
        ],
        remappings=[
            ('/model/quadrotor/odometry', '/odom'),
        ],
        output='screen'
    )

    # 底層 C++ 姿態控制器 (native_flight_controller)
    controller_node = Node(
        package='native_drone_core',
        executable='flight_controller_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_controller'))
    )

    # 馬達訊號橋接節點 (將 /velocity_controller/commands 轉為 4 顆馬達獨立推力)
    motor_bridge_node = Node(
        package='drone_mission_planner',
        executable='motor_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_motor_bridge'))
    )

    # 上層任務導航節點 (自動發送起飛與姿態指令)
    mission_planner_node = Node(
        package='drone_mission_planner',
        executable='mission_planner',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_mission'))
    )

    # 即時飛行狀態與馬達動態儀表板 (可選)
    dashboard_node = Node(
        package='drone_mission_planner',
        executable='telemetry_dashboard',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_dashboard'))
    )

    return [
        robot_state_publisher_node,
        gazebo,
        spawn_entity,
        bridge,
        controller_node,
        motor_bridge_node,
        mission_planner_node,
        dashboard_node
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Whether to run Gazebo in headless mode without GUI'
        ),
        DeclareLaunchArgument(
            'launch_controller',
            default_value='true',
            description='Whether to launch the C++ native flight controller node'
        ),
        DeclareLaunchArgument(
            'launch_motor_bridge',
            default_value='true',
            description='Whether to launch the Python motor bridge node'
        ),
        DeclareLaunchArgument(
            'launch_mission',
            default_value='false',
            description='Whether to launch the Python mission planner node automatically'
        ),
        DeclareLaunchArgument(
            'launch_dashboard',
            default_value='false',
            description='Whether to launch the live telemetry HUD dashboard'
        ),
        OpaqueFunction(function=launch_setup)
    ])
