"""Chay canh tay nhom7 trong Gazebo.

    ros2 launch canhtay_nhom7 gazebo.launch.py                  # co cua so Gazebo
    ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true   # server-only
    ros2 launch canhtay_nhom7 gazebo.launch.py tcp_pose:=false  # khong chay node tcp_gazebo
    ros2 launch canhtay_nhom7 gazebo.launch.py ve_2d:=false     # khong mo trang ve 2D

Bac cau /model/canhtay_nhom7/pose (gz.msgs.Pose_V cua PosePublisher) sang tf2_msgs/msg/TFMessage
(giu ten link) - node tcp_gazebo loc link "tcp" phat /tcp_pose.

Lenh khop di qua node cong_lenh (canhtay_nhom7/cong_lenh.py): moi nguoi van gui vao
/arm_controller/joint_trajectory, con arm_controller nghe TOPIC_RA. Gazebo nhan URDF NOI RONG
gioi han (noi_rong_gioi_han) - robot_state_publisher / ros2_control / cong_lenh giu URDF goc.

Trang ve 2D (canhtay_nhom7/ve_2d.py): http://<IP may robot>:<8000 + ROS_DOMAIN_ID>/ - duong dau tay
nhin tu tren; dai viet |z| <= nguong_z_mm (mac dinh 10 mm) to theo z, tim = xuyen qua, xam = nhac but;
nut "Luot moi" xoa het cho nguoi sau.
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

from canhtay_nhom7.cong_lenh import TOPIC_RA, TOPIC_VAO, noi_rong_gioi_han

TEN = 'canhtay_nhom7'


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
    # tam voi TCP tren mat |z| <= 10 mm: 342 mm (FK URDF, 8 trieu tu the, 06/10/2026)
    ve = Node(package=TEN, executable='ve_2d', output='screen',
              parameters=[{'ten': TEN, 'cong': LaunchConfiguration('cong_ve'),
                           'nguong_z_mm': LaunchConfiguration('nguong_z_mm'), 'tam_voi_mm': 345.0}],
              condition=IfCondition(LaunchConfiguration('ve_2d')))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server-only'),
        DeclareLaunchArgument('tcp_pose', default_value='true', description='chay node tcp_gazebo'),
        DeclareLaunchArgument('ve_2d', default_value='true', description='trang web ve 2D duong dau tay'),
        DeclareLaunchArgument('cong_ve', default_value='0',
                              description='cong trang ve 2D, 0 = 8000 + ROS_DOMAIN_ID'),
        DeclareLaunchArgument('nguong_z_mm', default_value='10.0',
                              description='dai viet: |z| <= nguong (mm) quanh mat z = 0'),
        dat_duong, gz, rsp, bridge, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, cong, tcp, ve])),
    ])
