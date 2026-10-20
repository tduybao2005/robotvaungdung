"""Chay node xe that (Pi 4 + 2 L298N) trong namespace /<ten>:

    ros2 launch xe_that xe_that.launch.py                        # ten:=xe_that
    ros2 launch xe_that xe_that.launch.py gia_lap:=true          # khong cham GPIO (chay thu tren may khac)

Topic (giong Gazebo): /<ten>/cmd_vel nhan [phi1..phi4] -1..1; /<ten>/phi, /<ten>/vel_robot phat ve.
Lenh duoc giu toi khi co lenh moi.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ten', default_value='xe_that', description='ten xe = namespace ROS'),
        DeclareLaunchArgument('gia_lap', default_value='false', description='true = khong cham GPIO'),
        Node(package='xe_that', executable='nut_xe_that', namespace=LaunchConfiguration('ten'), output='screen',
             additional_env={'XE_GIA_LAP': LaunchConfiguration('gia_lap')}),
    ])
