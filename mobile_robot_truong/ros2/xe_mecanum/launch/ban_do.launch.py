"""VE BAN DO phong CHI bang lidar (user 20/10/2026, khong encoder) cho MOT xe: rf2o + slam_toolbox (CO SAN, launch
online_async_launch.py cua goi, cau hinh config/slam.yaml) + doi_xung + RViz. Lai xe bang phim trong app_xe (giu phim).

Mo phong: the gioi phong_thu + xe1 da sinh (docs/mo_phong.md), roi:
    ros2 launch xe_mecanum ban_do.launch.py ten:=xe1
    ros2 run xe_mecanum app_xe --ros-args -p ten:=xe1 -p use_sim_time:=true      # terminal khac
    ros2 run nav2_map_server map_saver_cli -f ~/ban_do/phong_thu --ros-args -p use_sim_time:=true  # luu ban do
Xe that: sim:=false (docs/xe_that.md).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from xe_mecanum.cau_hinh import file_theo_xe
from xe_mecanum.nav_xe import cac_node_lidar, node_rviz

GOI = 'xe_mecanum'


def _tao(context):
    ten = LaunchConfiguration('ten').perform(context)
    sim = LaunchConfiguration('sim').perform(context).lower() == 'true'
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': file_theo_xe(os.path.join(get_package_share_directory(GOI), 'config', 'slam.yaml'), ten),
            'use_sim_time': 'true' if sim else 'false'}.items())
    ds = cac_node_lidar(ten, sim) + [slam]
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        ds.append(node_rviz(ten, sim))
    return ds


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ten', description='BAT BUOC: ten xe (= namespace, tien to TF)'),
        DeclareLaunchArgument('sim', default_value='true', description='true: xe Gazebo (gio mo phong); false: xe that'),
        DeclareLaunchArgument('rviz', default_value='true', description='mo RViz'),
        OpaqueFunction(function=_tao),
    ])
