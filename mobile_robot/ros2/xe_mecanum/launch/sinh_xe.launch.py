"""Sinh MOT xe mecanum vao the gioi Gazebo DANG CHAY (the_gioi.launch.py hoac gazebo.launch.py).
Goi nhieu lan, moi lan mot ten:

    ros2 launch xe_mecanum sinh_xe.launch.py ten:=robot4 x:=0.6 y:=0.0 theta:=0.0

Chi tiet cac node cua moi xe: xe_mecanum/sinh_xe.py. Ten topic: config/topic.yaml.
ma_sat_theo_than:=false chi de chay DOI CHUNG (fdir1 quay theo banh -> xe chay sai).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from xe_mecanum.sinh_xe import cac_xe


def _tao(context):
    g = {k: LaunchConfiguration(k).perform(context) for k in ('ten', 'x', 'y', 'theta', 'ma_sat_theo_than')}
    return cac_xe(g['ten'], float(g['x']), float(g['y']), float(g['theta']), g['ma_sat_theo_than'] == 'true')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ten', default_value='robot1', description='ten model = namespace ROS = tien to TF'),
        DeclareLaunchArgument('x', default_value='0.0', description='m, he the gioi'),
        DeclareLaunchArgument('y', default_value='0.0', description='m, he the gioi'),
        DeclareLaunchArgument('theta', default_value='0.0', description='rad, nguoc kim dong ho la duong'),
        DeclareLaunchArgument('ma_sat_theo_than', default_value='true',
                              description='false = DOI CHUNG: fdir1 theo he banh (xe chay sai)'),
        OpaqueFunction(function=_tao),
    ])
