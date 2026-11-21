"""MOT launch tren laptop thay (07/11/2026): dan_duong xe that (Nav2 + RViz + kiem_dich, tu dinh vi) tren ban do lop
+ cua so matplotlib chon_diem (bam ra x, y). Domain tu dat theo xe, khong can export ROS_DOMAIN_ID.

    ros2 launch xe_mecanum dieu_khien.launch.py                         # xe7, domain 60
    ros2 launch xe_mecanum dieu_khien.launch.py xe:=xe1                 # xe1, domain 58
    ros2 launch xe_mecanum dieu_khien.launch.py domain:=213 chon_diem:=false   # thu o domain rieng, khong co Pi
Phan cua cac ban (KHONG Nav2): chi chay tren Pi - ros2 launch xe_that vrobot.launch.py, laptop khong chay gi.

Truoc khi bat (xe_mecanum.dieu_khien): thieu goi thi dung, in MOT dong sudo apt install; domain da co Nav2 / doi_xung
(may khac dang dan duong cung xe) thi dung; ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST / ROS_LOCALHOST_ONLY=1 thi mo ra
mang con cho node cua launch nay; Wi-Fi dang tiet kiem pin thi canh bao.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from xe_mecanum import dieu_khien as dk

GOI = 'xe_mecanum'


def _tao(context):
    lc = {k: LaunchConfiguration(k).perform(context) for k in ('xe', 'domain', 'ban_do', 'rviz', 'chon_diem')}
    ve = dk.ve_home_neu_mat_thu_muc()
    thieu = dk.goi_thieu_tren_may()
    if thieu:
        raise RuntimeError('thieu goi, chay: ' + dk.lenh_apt(thieu))
    domain = dk.domain_cua(lc['xe'], lc['domain'])
    ban_do = os.path.abspath(os.path.expanduser(lc['ban_do']))
    if not os.path.isfile(ban_do):
        raise FileNotFoundError('khong co file ban do %s' % ban_do)
    mang = dk.moi_truong_mang(os.environ)
    nav2 = dk.nav2_dang_chay(dk.ten_node_trong_domain(domain, env_them=mang))
    if nav2:
        raise RuntimeError('domain %d da co Nav2 (may khac?): %s -> tat dan_duong / dieu_khien o may do roi chay lai'
                           % (domain, ', '.join(nav2)))
    ds = [SetEnvironmentVariable('ROS_DOMAIN_ID', str(domain))]
    ds += [SetEnvironmentVariable(k, v) for k, v in mang.items()]
    if ve:
        ds.append(LogInfo(msg='thu muc dang dung da bi xoa (giai nen lai?) -> chay tu %s' % ve))
    ds.append(LogInfo(msg='%s, domain %d, map %s' % (lc['xe'], domain, ban_do)))
    canh_bao = dk.canh_bao_tiet_kiem(*dk.wifi_dang_dung())
    if canh_bao:
        ds.append(LogInfo(msg=canh_bao))
    ds.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(GOI), 'launch', 'dan_duong.launch.py')),
        launch_arguments={'ten': 'xe_that', 'sim': 'false', 'ban_do': ban_do, 'rviz': lc['rviz']}.items()))
    if lc['chon_diem'].lower() == 'true':
        ds.append(Node(package=GOI, executable='chon_diem', arguments=[ban_do], output='screen'))
    return ds


def generate_launch_description():
    phong_lop = os.path.join(get_package_share_directory(GOI), 'ban_do', 'phong_lop.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('xe', default_value='xe7', description='xe7 (domain 60) / xe1 (domain 58)'),
        DeclareLaunchArgument('domain', default_value='', description='bo trong = theo xe; co = domain nay (thu)'),
        DeclareLaunchArgument('ban_do', default_value=phong_lop, description='file .yaml ban do'),
        DeclareLaunchArgument('rviz', default_value='true', description='mo RViz'),
        DeclareLaunchArgument('chon_diem', default_value='true', description='mo cua so matplotlib bam ra x, y'),
        OpaqueFunction(function=_tao),
    ])
