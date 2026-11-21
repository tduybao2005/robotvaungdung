"""Mo the gioi Gazebo (mac dinh worlds/world.sdf: san phang, co trong luc) - CHUA co xe. Xe sinh/xoa bang lenh CO
SAN cua ros_gz_sim, CHI tren may host (Gazebo chi nghe localhost: GZ_IP=127.0.0.1). Node quan_ly_xe chay cung the
gioi tu bat/tat node ROS cua tung xe (user 17/10/2026):
    ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=san_phang entity_name:=xe1 \
        file:=$(ros2 pkg prefix --share xe_mecanum)/urdf/xe_mecanum.sdf
    ros2 launch ros_gz_sim gz_remove_model.launch.py world:=san_phang entity_name:=xe1
World khac (them vat can...): the_gioi:=<file .sdf>, lenh sinh/xoa chi doi world:=<ten world moi>.
Phong co tuong cho SLAM / Nav2: the_gioi:=<share>/worlds/phong_thu.sdf, world:=phong_thu.

    ros2 launch xe_mecanum the_gioi.launch.py                  # co cua so Gazebo
    ros2 launch xe_mecanum the_gioi.launch.py headless:=true   # server-only
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

GOI = 'xe_mecanum'


def generate_launch_description():
    pkg = get_package_share_directory(GOI)
    # server-only khong co cua so: --headless-rendering (EGL) de gpu_lidar cua xe van render duoc
    co_gz = PythonExpression(["'-r -s --headless-rendering ' if '", LaunchConfiguration('headless'),
                              "' == 'true' else '-r '"])
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [co_gz, LaunchConfiguration('the_gioi')]}.items())
    dong_ho = Node(package='ros_gz_bridge', executable='parameter_bridge', name='cau_dong_ho',
                   arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server-only'),
        DeclareLaunchArgument('the_gioi', default_value=os.path.join(pkg, 'worlds', 'world.sdf'),
                              description='file .sdf cua the gioi'),
        # Gazebo doi package:// thanh model:// roi tim trong GZ_SIM_RESOURCE_PATH - thieu la mat mesh
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               os.path.dirname(pkg) + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
        # Gazebo (gz-transport) chi nghe localhost: may khac khong goi duoc dich vu tao/xoa model -> chi host sinh xe
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        gz, dong_ho,
        Node(package=GOI, executable='quan_ly_xe', name='quan_ly_xe', output='screen'),
    ])
