"""Chay node xe that (Pi 4 + 2 L298N) trong namespace /<ten>:

    ros2 launch xe_that xe_that.launch.py                        # ten:=xe_that
    ros2 launch xe_that xe_that.launch.py gia_lap:=true          # khong cham GPIO (chay thu tren may khac)
    ros2 launch xe_that xe_that.launch.py het_han:=0.5           # Nav2 lai: mat lenh 0.5 s (Wi-Fi rot) thi dung

Topic (giong Gazebo): /<ten>/cmd_vel nhan [phi1..phi4] -1..1; /<ten>/phi, /<ten>/vel_robot phat ve.
Lenh duoc giu toi khi co lenh moi (het_han:=0, mac dinh).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Fast DDS chi gui toi dia chi cung mang con voi Pi (bo dia chi Docker / Tailscale cua laptop): config/fastdds_pi.xml
FASTDDS = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'fastdds_pi.xml')


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.normpath(FASTDDS)),
        DeclareLaunchArgument('ten', default_value='xe_that', description='ten xe = namespace ROS'),
        DeclareLaunchArgument('gia_lap', default_value='false', description='true = khong cham GPIO'),
        DeclareLaunchArgument('het_han', default_value='0', description='> 0: mat lenh qua bay nhieu giay thi dung'),
        Node(package='xe_that', executable='nut_xe_that', namespace=LaunchConfiguration('ten'), output='screen',
             parameters=[{'het_han_s': ParameterValue(LaunchConfiguration('het_han'), value_type=float)}],
             additional_env={'XE_GIA_LAP': LaunchConfiguration('gia_lap')}),
    ])
