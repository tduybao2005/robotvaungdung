"""Mot lenh: the gioi + MOI xe trong config/doi_xe.yaml (mac dinh robot1, robot2, robot3).
Tuong duong the_gioi.launch.py roi sinh_xe.launch.py cho tung xe.

    ros2 launch xe_mecanum gazebo.launch.py [headless:=true] [doi_xe:=<file yaml khac>]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from xe_mecanum.sinh_xe import cac_xe, doc_doi_xe


def _cac_xe(context):
    ds = doc_doi_xe(LaunchConfiguration('doi_xe').perform(context))    # sai -> ValueError, khong sinh xe nao
    return [a for x in ds for a in cac_xe(x['ten'], x['x'], x['y'], x['theta'])]


def generate_launch_description():
    pkg = get_package_share_directory('xe_mecanum')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server-only'),
        DeclareLaunchArgument('doi_xe', default_value=os.path.join(pkg, 'config', 'doi_xe.yaml'),
                              description='danh sach xe sinh san (ten, x, y, theta)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'the_gioi.launch.py')),
            launch_arguments={'headless': LaunchConfiguration('headless')}.items()),
        OpaqueFunction(function=_cac_xe),
    ])
