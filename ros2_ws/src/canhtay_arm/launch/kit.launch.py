"""Hien canh tay dung TU FILE CAD THAT cua kit (mesh) trong RViz.

    ros2 launch canhtay_arm kit.launch.py

Khac display.launch.py: file kia hien mo hinh sinh tu bang DH bang hinh khoi co ban,
file nay hien mesh lay thang tu canhtay_moi/mo_hinh/canhtay.FCStd.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg = get_package_share_directory('canhtay_arm')
    xacro_file = os.path.join(pkg, 'urdf', 'canhtay_kit.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()
    rviz_config = os.path.join(pkg, 'rviz', 'canhtay_kit.rviz')

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             output='screen'),
    ])
