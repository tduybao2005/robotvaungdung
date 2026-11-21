"""Launch thu HAI tren Pi (user 08/11/2026): phan cua cac ban, KHONG Nav2, laptop KHONG chay gi. Cac ban chi
export ROS_DOMAIN_ID (xe1 = 58, xe7 = 60) roi publish /xe_that/vrobot va subscribe /xe_that/pose_ban_do.

    ros2 launch xe_that vrobot.launch.py

Tren Pi: lidar (lidar.launch.py goc_bo_sau_do:=0 ra:=scan) + motor (xe_that.launch.py het_han:=0.5) + dinh vi bang
lidar NGAY TREN Pi, giong het phan cua thay tren laptop (dan_duong): rf2o -> TF odom, map_server + AMCL tren
phong_lop -> TF map, tu_dinh_vi tu tim cho xe, toa_do_xe -> /xe_that/pose_ban_do [x, y, theta]; doi_xung nhan
/xe_that/vrobot -> xung 4 banh /xe_that/cmd_vel. TF base_link -> lidar_quet: static_transform_publisher theo
hinh_hoc.goc_mat_quet (Pi khong co xacro / URDF). Khong planner / controller / bt_navigator / kiem_dich.

Kiem truoc khi bat: thieu ROS_DOMAIN_ID, thieu goi (in lenh cai), node Pi dang chay (chay_xe.launch.py / launch nay),
domain da co AMCL / doi_xung (laptop dang chay dieu_khien.launch.py) -> dung, bao ro.
"""
import os
import subprocess

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

from xe_that.kiem_pi import canh_bao_wifi, loi_domain, MAU_PGREP, node_dang_chay

# goi ROS can tren Pi -> cach co (apt hoac ./dong_bo_pi.py chep + build)
GOI_CAN = (('sllidar_ros2', './dong_bo_pi.py xe1 / xe7'), ('xe_mecanum', './dong_bo_pi.py xe1 / xe7'),
           ('rf2o_laser_odometry', './dong_bo_pi.py xe1 / xe7'), ('nav2_amcl', 'sudo apt install ros-jazzy-nav2-amcl'),
           ('nav2_map_server', 'sudo apt install ros-jazzy-nav2-map-server'),
           ('nav2_lifecycle_manager', 'sudo apt install ros-jazzy-nav2-lifecycle-manager'))
NODE_DINH_VI = ('map_server', 'amcl')


def _co_goi(ten):
    try:
        get_package_share_directory(ten)
        return True
    except PackageNotFoundError:
        return False


def thieu_goi(co_goi=_co_goi):
    """[(goi, cach co)] con thieu."""
    return [(g, c) for g, c in GOI_CAN if not co_goi(g)]


def _ps():
    return subprocess.run(['pgrep', '-af', MAU_PGREP], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          text=True, check=False).stdout


def _iw():
    try:
        return subprocess.run(['iw', 'dev', 'wlan0', 'get', 'power_save'], stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL, text=True, check=False, timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''


def _node_trong_domain():
    from xe_mecanum import dieu_khien as dk
    return dk.nav2_dang_chay(dk.ten_node_trong_domain(int(os.environ['ROS_DOMAIN_ID'])))


def tf_lidar(ts):
    """Doi so static_transform_publisher base_link -> lidar_quet (m): = khop lidar + khop_lidar_quet cua URDF."""
    from xe_mecanum import hinh_hoc as hh
    x, y, z = (v / 1000.0 for v in hh.goc_mat_quet(ts))
    return ['--x', '%.6f' % x, '--y', '%.6f' % y, '--z', '%.6f' % z]


def cac_node(ten, ban_do, launch_xe_that):
    """Node + include cua launch (khong kiem). launch_xe_that = thu muc launch cua xe_that."""
    from xe_mecanum import hinh_hoc as hh
    from xe_mecanum.cau_hinh import nav2_theo_xe, tham_so_chung_nav2, tham_so_rf2o
    from xe_mecanum.nav_xe import tham_so_doi_xung
    share = get_package_share_directory('xe_mecanum')
    ts = hh.doc(os.path.join(share, 'config', 'thong_so.yaml'))
    tham_so = nav2_theo_xe(os.path.join(share, 'config', 'nav2.yaml'), ten, xe_that=True)
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_xe_that, 'lidar.launch.py')),
                                 launch_arguments={'ten': ten, 'goc_bo_sau_do': '0', 'ra': 'scan'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_xe_that, 'xe_that.launch.py')),
                                 launch_arguments={'ten': ten, 'het_han': '0.5'}.items()),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_lidar', namespace=ten,
             arguments=tf_lidar(ts) + ['--frame-id', ten + '/base_link', '--child-frame-id', ten + '/lidar_quet']),
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node', name='rf2o', namespace=ten,
             output='screen', parameters=[tham_so_rf2o(ten, ts)]),
        GroupAction([SetParameter(name=k, value=v) for k, v in tham_so_chung_nav2(True).items()] + [
            Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                 parameters=[tham_so, {'yaml_filename': ban_do}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[tham_so]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[{'autostart': True, 'node_names': list(NODE_DINH_VI)}])]),
        Node(package='xe_mecanum', executable='tu_dinh_vi', namespace=ten, output='screen',
             parameters=[{'ten': ten, 'tim_ngay': True}]),
        Node(package='xe_mecanum', executable='toa_do_xe', namespace=ten, output='screen', parameters=[{'ten': ten}]),
        Node(package='xe_mecanum', executable='doi_xung', namespace=ten, output='screen',
             parameters=[tham_so_doi_xung(False, ts)]),
    ]


def _tao(context):
    loi = loi_domain(os.environ)
    if loi:
        raise RuntimeError(loi)
    thieu = thieu_goi()
    if thieu:
        raise RuntimeError('thieu goi tren Pi: %s' % '; '.join('%s -> %s' % gc for gc in thieu))
    dang = node_dang_chay(_ps(), os.getpid())
    if dang:
        raise RuntimeError('dang chay: %s -> tat truoc: ~/chay_xe.sh tat (hoac Ctrl+C launch kia)' % ' | '.join(dang))
    trung = _node_trong_domain()
    if trung:
        raise RuntimeError('domain %s da co dinh vi / Nav2 (laptop dang chay dieu_khien.launch.py?): %s -> tat no '
                           'roi chay lai' % (os.environ['ROS_DOMAIN_ID'], ', '.join(trung)))
    ten = LaunchConfiguration('ten').perform(context)
    ban_do = os.path.abspath(os.path.expanduser(LaunchConfiguration('ban_do').perform(context)))
    if not os.path.isfile(ban_do):
        raise FileNotFoundError('khong co file ban do %s' % ban_do)
    ds = [LogInfo(msg='vrobot (KHONG Nav2): %s, domain %s, map %s' % (ten, os.environ['ROS_DOMAIN_ID'], ban_do))]
    canh_bao = canh_bao_wifi(_iw())
    if canh_bao:
        ds.append(LogInfo(msg=canh_bao))
    return ds + cac_node(ten, ban_do, os.path.join(get_package_share_directory('xe_that'), 'launch'))


def generate_launch_description():
    try:
        phong_lop = os.path.join(get_package_share_directory('xe_mecanum'), 'ban_do', 'phong_lop.yaml')
    except PackageNotFoundError:
        phong_lop = ''
    return LaunchDescription([
        DeclareLaunchArgument('ten', default_value='xe_that', description='ten xe = namespace ROS'),
        DeclareLaunchArgument('ban_do', default_value=phong_lop, description='file .yaml ban do'),
        OpaqueFunction(function=_tao),
    ])
