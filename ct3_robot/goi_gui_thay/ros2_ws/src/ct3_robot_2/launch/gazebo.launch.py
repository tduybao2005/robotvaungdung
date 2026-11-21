"""Chay canh tay ct3_robot_2 (dung tu STEP CT3) trong Gazebo.

    ros2 launch ct3_robot_2 gazebo.launch.py                  # co cua so Gazebo
    ros2 launch ct3_robot_2 gazebo.launch.py headless:=true   # server-only
    ros2 launch ct3_robot_2 gazebo.launch.py tcp_pose:=false  # khong chay node tcp_gazebo

Bac cau /model/ct3_robot_2/pose (gz.msgs.Pose_V cua PosePublisher) sang tf2_msgs/msg/TFMessage
(giu ten link) - node tcp_gazebo loc link "tcp" phat /tcp_pose.

Lenh khop di qua node cong_lenh (ct3_robot_2/cong_lenh.py): moi nguoi van gui vao
/arm_controller/joint_trajectory, con arm_controller nghe TOPIC_RA. Gazebo nhan URDF NOI RONG
gioi han (noi_rong_gioi_han) - robot_state_publisher / ros2_control / cong_lenh giu URDF goc.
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

from ct3_robot_2.cong_lenh import TOPIC_RA, TOPIC_VAO, noi_rong_gioi_han

TEN = 'ct3_robot_2'


def generate_launch_description():
    pkg = get_package_share_directory(TEN)
    robot_description = xacro.process_file(os.path.join(pkg, 'urdf', 'canhtay.urdf.xacro'),
                                           mappings={'use_gazebo': 'true'}).toxml()
    world_file = os.path.join(pkg, 'worlds', 'ban_ve.sdf')
    # Gazebo doi package:// thanh model:// roi tim trong GZ_SIM_RESOURCE_PATH - thieu la khong thay mesh
    dat_duong = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(pkg) + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', ''))
    co_gz = PythonExpression(["'-r -s ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r '"])
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [co_gz, world_file]}.items())
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')
    # Gazebo nhan ban NOI RONG gioi han (cham chan vat ly la DART bo lenh servo -> khop ket)
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-string', noi_rong_gioi_han(robot_description), '-name', TEN, '-z', '0.0'],
                 output='screen')
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                             '/model/%s/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' % TEN],
                  output='screen')
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'], output='screen')
    # arm_controller nghe TOPIC_RA (topic an); TOPIC_VAO de cho cong_lenh nhan lenh cua moi nguoi
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller', '--controller-ros-args', '-r %s:=%s' % (TOPIC_VAO, TOPIC_RA)],
               output='screen')
    cong = Node(package=TEN, executable='cong_lenh', parameters=[{'use_sim_time': True}],
                output='screen')
    tcp = Node(package=TEN, executable='tcp_gazebo', parameters=[{'use_sim_time': True}],
               output='screen', condition=IfCondition(LaunchConfiguration('tcp_pose')))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server-only'),
        DeclareLaunchArgument('tcp_pose', default_value='true', description='chay node tcp_gazebo'),
        dat_duong, gz, rsp, bridge, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, cong, tcp])),
    ])
