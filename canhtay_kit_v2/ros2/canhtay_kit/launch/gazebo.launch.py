"""Chay ban MESH (hinh that tu CAD) trong Gazebo, kem bang chinh khop.

    ros2 launch canhtay_kit gazebo.launch.py              # co cua so Gazebo
    ros2 launch canhtay_kit gazebo.launch.py rviz:=true   # them RViz
    ros2 launch canhtay_kit gazebo.launch.py headless:=true   # server-only, may khong GPU
    ros2 launch canhtay_kit gazebo.launch.py bang:=false  # khong mo bang chinh khop
    ros2 launch canhtay_kit gazebo.launch.py tcp_pose:=false  # khong publish /tcp_pose
    ros2 launch canhtay_kit gazebo.launch.py ve_2d:=false     # khong mo trang ve 2D (cong 8000+ID)

Khac gazebo.launch.py: file kia chay ban hinh khoi sinh tu bang DH.

Tu dong bac cau /model/canhtay_kit/pose (gz-transport, plugin PosePublisher) sang
ROS 2 (geometry_msgs/msg/PoseArray) - toa do diem cuoi THUAN Gazebo, khong qua
dong_hoc.py, xem urdf/tcp_native.xacro va canhtay_moi/command_check_topic.md.

Lenh khop di qua node cong_lenh (canhtay_kit/cong_lenh.py): moi nguoi (ke ca bang_khop) van gui
vao /arm_controller/joint_trajectory, con arm_controller nghe TOPIC_RA. Gazebo nhan URDF NOI
RONG gioi han (noi_rong_gioi_han) - robot_state_publisher / ros2_control / cong_lenh giu URDF goc.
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

from canhtay_kit.cong_lenh import TOPIC_RA, TOPIC_VAO, noi_rong_gioi_han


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
    # Gazebo nhan ban NOI RONG gioi han (cham chan vat ly la DART bo lenh servo -> khop ket)
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-string', noi_rong_gioi_han(robot_description), '-name', 'canhtay_kit',
                            '-z', '0.0'],
                 output='screen')
    # /model/canhtay_kit/pose: gz-transport thuan (plugin PosePublisher trong
    # tcp_native.xacro) - bac cau sang ROS 2 de doc bang ros2 topic/rqt. Mat
    # truong "name" khi bac cau (PoseArray khong co) - poses[0] la link "tcp".
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                             '/model/canhtay_kit/pose@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V'],
                  output='screen')
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(pkg, 'rviz', 'canhtay.rviz')],
                parameters=[{'use_sim_time': True}], output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')))

    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'], output='screen')
    # arm_controller nghe TOPIC_RA (topic an); TOPIC_VAO de cho cong_lenh nhan lenh cua moi nguoi
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller', '--controller-ros-args', '-r %s:=%s' % (TOPIC_VAO, TOPIC_RA)],
               output='screen')
    cong = Node(package='canhtay_kit', executable='cong_lenh', parameters=[{'use_sim_time': True}],
                output='screen')
    bang = Node(package='canhtay_kit', executable='bang_khop',
                parameters=[{'use_sim_time': True}], output='screen',
                condition=IfCondition(LaunchConfiguration('bang')))
    tcp_pose = Node(package='canhtay_kit', executable='tcp_pose',
                    parameters=[{'use_sim_time': True}], output='screen',
                    condition=IfCondition(LaunchConfiguration('tcp_pose')))

    # trang ve 2D: duong dau tay, dai viet +-nguong to theo z (canhtay_kit/ve_2d.py, y het nhom7)
    # tam voi TCP tren mat |z| <= 10 mm: 396 mm (FK URDF, 8 trieu tu the, 06/10/2026)
    ve = Node(package='canhtay_kit', executable='ve_2d', output='screen',
              parameters=[{'ten': 'canhtay_kit_v2', 'cong': LaunchConfiguration('cong_ve'),
                           'nguong_z_mm': LaunchConfiguration('nguong_z_mm'), 'tam_voi_mm': 400.0}],
              condition=IfCondition(LaunchConfiguration('ve_2d')))

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='mo RViz kem Gazebo'),
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server-only'),
        DeclareLaunchArgument('bang', default_value='true', description='mo bang chinh khop'),
        DeclareLaunchArgument('tcp_pose', default_value='true',
                              description='publish toa do diem cuoi len /tcp_pose'),
        DeclareLaunchArgument('ve_2d', default_value='true', description='trang web ve 2D duong dau tay'),
        DeclareLaunchArgument('cong_ve', default_value='0',
                              description='cong trang ve 2D, 0 = 8000 + ROS_DOMAIN_ID'),
        DeclareLaunchArgument('nguong_z_mm', default_value='10.0',
                              description='dai viet: |z| <= nguong (mm) quanh mat z = 0'),
        dat_duong, gz, rsp, bridge, spawn, rviz,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, cong, bang, tcp_pose, ve])),
    ])
