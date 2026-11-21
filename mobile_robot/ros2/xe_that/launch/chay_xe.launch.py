"""MOT launch tren Pi (07/11/2026): bat lidar (lidar.launch.py goc_bo_sau_do:=0, giu ca vong) + motor
(xe_that.launch.py het_han:=0.5: mat lenh 0.5 s thi dung).

    ros2 launch xe_that chay_xe.launch.py                   # ten:=xe_that
    ros2 launch xe_that chay_xe.launch.py gia_lap:=true     # khong cham GPIO (thu tren may khac, khong co lidar)

Kiem truoc khi bat (kiem_pi): thieu ROS_DOMAIN_ID thi dung; node Pi dang chay (launch nay lan 2 hoac ~/chay_xe.sh dang
chay) thi dung - hai node cung gianh GPIO va cong lidar; Wi-Fi Pi dang tiet kiem pin thi chi canh bao. Thieu goi
sllidar_ros2 (chi build tren Pi, dong_bo_pi.py): gia_lap thi bo lidar, xe that thi dung.
"""
import os
import subprocess

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from xe_that.kiem_pi import canh_bao_wifi, loi_domain, MAU_PGREP, node_dang_chay


def _ps():
    return subprocess.run(['pgrep', '-af', MAU_PGREP], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          text=True, check=False).stdout


def _iw():
    try:
        return subprocess.run(['iw', 'dev', 'wlan0', 'get', 'power_save'], stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL, text=True, check=False, timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''


def _co_goi(ten):
    try:
        get_package_share_directory(ten)
        return True
    except PackageNotFoundError:
        return False


def _tao(context):
    loi = loi_domain(os.environ)
    if loi:
        raise RuntimeError(loi)
    dang = node_dang_chay(_ps(), os.getpid())
    if dang:
        raise RuntimeError('dang chay: %s -> tat truoc: ~/chay_xe.sh tat (hoac Ctrl+C launch kia)' % ' | '.join(dang))
    ten = LaunchConfiguration('ten').perform(context)
    gia_lap = LaunchConfiguration('gia_lap').perform(context)
    launch = os.path.join(get_package_share_directory('xe_that'), 'launch')
    ds = []
    canh_bao = canh_bao_wifi(_iw())
    if canh_bao:
        ds.append(LogInfo(msg=canh_bao))
    if _co_goi('sllidar_ros2'):
        ds.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch, 'lidar.launch.py')),
                                           launch_arguments={'ten': ten, 'goc_bo_sau_do': '0'}.items()))
    elif gia_lap.lower() == 'true':
        ds.append(LogInfo(msg='khong co goi sllidar_ros2 (chi build tren Pi): gia_lap nen bo lidar'))
    else:
        raise RuntimeError('khong co goi sllidar_ros2: tu laptop chay ./dong_bo_pi.py <xe> de chep + build tren Pi')
    ds.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch, 'xe_that.launch.py')),
                                       launch_arguments={'ten': ten, 'gia_lap': gia_lap, 'het_han': '0.5'}.items()))
    return ds


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ten', default_value='xe_that', description='ten xe = namespace ROS'),
        DeclareLaunchArgument('gia_lap', default_value='false', description='true = khong cham GPIO'),
        OpaqueFunction(function=_tao),
    ])
