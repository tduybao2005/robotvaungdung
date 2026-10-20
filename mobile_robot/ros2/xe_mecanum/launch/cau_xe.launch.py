"""Node ROS cua MOT xe mecanum DA CO trong Gazebo (xe_mecanum/sinh_xe.py). Binh thuong KHONG goi tay: node
quan_ly_xe (chay cung the_gioi.launch.py) tu bat launch nay khi xe moi xuat hien, tu tat khi xe bi xoa. Xe sinh /
xoa bang lenh co san cua ros_gz_sim (gz_spawn_model / gz_remove_model). Goi tay de thu:

    ros2 launch xe_mecanum cau_xe.launch.py ten:=xe1 the_gioi:=san_phang
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from xe_mecanum.sinh_xe import cac_node_xe


def _tao(context):
    return cac_node_xe(LaunchConfiguration('ten').perform(context), LaunchConfiguration('the_gioi').perform(context))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ten', description='BAT BUOC: ten model trong Gazebo = namespace ROS = tien to TF'),
        DeclareLaunchArgument('the_gioi', description='BAT BUOC: ten world dang chay'),
        OpaqueFunction(function=_tao),
    ])
