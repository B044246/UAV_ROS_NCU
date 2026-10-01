from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
import os
from ament_index_python.packages import get_package_share_directory
import xacro

def generate_launch_description():
    pkg_path = os.path.join(get_package_share_directory('drone_description'))
    xacro_file = os.path.join(pkg_path, 'urdf', 'quadrotor.urdf.xacro')
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toprettyxml(indent='  ')

    # 解析 URDF 模型並發布給其他節點
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc}]
    )

    # 啟動 Gazebo 模擬器 (使用 gz sim)
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', 'empty.sdf'],
        output='screen'
    )

    # 將無人機模型生成於 Gazebo 中
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-string', robot_desc, '-name', 'quadrotor', '-allow_renaming', 'true'],
        output='screen'
    )

    # 載入控制器 (替換掉原本的 ExecuteProcess)
    load_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
    )
    load_vc = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['velocity_controller'],
    )


    # 加入跨界通訊橋 (ROS 2 -> Gazebo)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_thrust_rotor_0@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_thrust_rotor_1@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_thrust_rotor_2@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_thrust_rotor_3@std_msgs/msg/Float64]gz.msgs.Double',
        ],
        output='screen'
    )

    # 確保 bridge 變數有加進 return LaunchDescription 的陣列最後面


    return LaunchDescription([
        robot_state_publisher_node,
        gazebo,
        spawn_entity,
        load_jsb,
        load_vc,
        bridge # <--- 記得要在陣列最後加上這個
    ])
