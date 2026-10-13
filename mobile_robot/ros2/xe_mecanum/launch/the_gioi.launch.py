"""Mo the gioi Gazebo (san phang, co trong luc) - CHUA co xe. Sinh xe sau bang sinh_xe.launch.py.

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
    co_gz = PythonExpression(["'-r -s ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r '"])
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [co_gz, LaunchConfiguration('the_gioi')]}.items())
    dong_ho = Node(package='ros_gz_bridge', executable='parameter_bridge', name='cau_dong_ho',
                   arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server-only'),
        DeclareLaunchArgument('the_gioi', default_value=os.path.join(pkg, 'worlds', 'san_phang.sdf'),
                              description='file .sdf cua the gioi'),
        # Gazebo doi package:// thanh model:// roi tim trong GZ_SIM_RESOURCE_PATH - thieu la mat mesh
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               os.path.dirname(pkg) + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
        gz, dong_ho,
    ])
