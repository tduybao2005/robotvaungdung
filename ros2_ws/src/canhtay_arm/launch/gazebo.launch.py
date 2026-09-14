import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg = get_package_share_directory('canhtay_arm')
    xacro_file = os.path.join(pkg, 'urdf', 'canhtay.urdf.xacro')
    robot_description = xacro.process_file(xacro_file, mappings={'use_gazebo': 'true'}).toxml()

    world_file = os.path.join(pkg, 'worlds', 'ban_ve.sdf')
    rviz_config = os.path.join(pkg, 'rviz', 'canhtay.rviz')
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
                parameters=[{'use_sim_time': True}], output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')))
    # headless:=true -> chay server-only ('-r -s'), khong mo cua so Gazebo (may khong GPU / do tu dong)
    co_gz = PythonExpression(["'-r -s ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r '"])
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [co_gz, world_file]}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'canhtay', '-z', '0.0'],
                 output='screen')

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen')

    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'], output='screen')
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller'], output='screen')
    gripper = Node(package='controller_manager', executable='spawner',
                   arguments=['gripper_controller'], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='mo RViz kem Gazebo'),
        DeclareLaunchArgument('headless', default_value='false', description='chay Gazebo server-only'),
        gz, rsp, bridge, spawn, rviz,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, gripper])),
    ])
