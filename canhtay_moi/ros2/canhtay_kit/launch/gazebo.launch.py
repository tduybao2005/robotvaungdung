"""Chay ban MESH (hinh that tu CAD) trong Gazebo, kem bang chinh khop.

    ros2 launch canhtay_kit gazebo.launch.py              # co cua so Gazebo
    ros2 launch canhtay_kit gazebo.launch.py rviz:=true   # them RViz
    ros2 launch canhtay_kit gazebo.launch.py headless:=true   # server-only, may khong GPU
    ros2 launch canhtay_kit gazebo.launch.py bang:=false  # khong mo bang chinh khop

Khac gazebo.launch.py: file kia chay ban hinh khoi sinh tu bang DH.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg = get_package_share_directory('canhtay_kit')
    xacro_file = os.path.join(pkg, 'urdf', 'canhtay.urdf.xacro')
    robot_description = xacro.process_file(xacro_file, mappings={'use_gazebo': 'true'}).toxml()
    world_file = os.path.join(pkg, 'worlds', 'ban_ve.sdf')

    # Gazebo doi package://canhtay_kit/... thanh model://canhtay_kit/... roi tim trong
    # GZ_SIM_RESOURCE_PATH. Khong dat bien nay thi mesh KHONG nap duoc: robot van chay
    # (dieu khien vi tri) nhung trong Gazebo khong thay gi ca, log bao
    # "Unable to find file with URI [model://canhtay_kit/meshes/...]".
    duong_share = os.path.dirname(pkg)          # .../install/canhtay_kit/share
    dat_duong = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        duong_share + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', ''))

    co_gz = PythonExpression(["'-r -s ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r '"])
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [co_gz, world_file]}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'canhtay_kit', '-z', '0.0'],
                 output='screen')
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen')
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(pkg, 'rviz', 'canhtay.rviz')],
                parameters=[{'use_sim_time': True}], output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')))

    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'], output='screen')
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller'], output='screen')
    gripper = Node(package='controller_manager', executable='spawner',
                   arguments=['gripper_controller'], output='screen')
    bang = Node(package='canhtay_kit', executable='bang_khop',
                parameters=[{'use_sim_time': True}], output='screen',
                condition=IfCondition(LaunchConfiguration('bang')))

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='mo RViz kem Gazebo'),
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server-only'),
        DeclareLaunchArgument('bang', default_value='true', description='mo bang chinh khop'),
        dat_duong, gz, rsp, bridge, spawn, rviz,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, gripper, bang])),
    ])
