"""CHI DIEM CHO XE DI tren ban do da ve (user 20/10/2026): rf2o + Nav2 (CO SAN, launch localization_launch.py +
navigation_launch.py cua nav2_bringup, cau hinh config/nav2.yaml: map_server + AMCL dinh vi bang lidar, MPPI Omni)
+ doi_xung + RViz. Tren RViz bam "2D Goal Pose" roi keo -> xe tu tim duong toi diem do; node kiem_dich kiem lai dich
nhu app_xe (Nav2 bao toi ma toa do lech qua nguong thi gui lai dich).

Xe dat o DAU cung duoc (user + thay 27/10/2026): node tu_dinh_vi so lan quet voi ca ban do, tim ra vi tri + huong
roi gui cho AMCL (nhu bam "2D Pose Estimate"); xe bi dat lai sau khi mo cung tu tim lai. Mo phong (ban do mau
ve tren Gazebo nam trong test/du_lieu, khong cai vao share):
    ros2 launch xe_mecanum dan_duong.launch.py ten:=xe1 ban_do:=<repo>/ros2/xe_mecanum/test/du_lieu/phong_thu.yaml
Biet truoc cho xe: x:= y:= yaw:= (toa do ban do, m, rad) -> AMCL bat dau o do, tu_dinh_vi chi canh xe bi doi cho.
Xe that: sim:=false (docs/xe_that.md). nav2_xe_that:=true: dung cau hinh Nav2 cua xe that (cau_hinh.nav2_theo_xe
xe_that) tren Gazebo de thu truoc; bo trong = theo sim. Xe that con dat cho moi node Nav2 cau_hinh.tham_so_chung_nav2
(bond_timeout dai: Wi-Fi tac vai giay khong lam lifecycle_manager reset ca Nav2).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

from xe_mecanum.cau_hinh import nav2_theo_xe, tham_so_chung_nav2
from xe_mecanum.nav_xe import cac_node_lidar, node_rviz

GOI = 'xe_mecanum'


def _tao(context):
    lc = {k: LaunchConfiguration(k).perform(context)
          for k in ('ten', 'ban_do', 'x', 'y', 'yaw', 'sim', 'rviz', 'nav2_xe_that')}
    ten, sim = lc['ten'], lc['sim'].lower() == 'true'
    xe_that = (not sim) if lc['nav2_xe_that'] == '' else lc['nav2_xe_that'].lower() == 'true'
    ban_do = os.path.abspath(os.path.expanduser(lc['ban_do']))
    if not os.path.isfile(ban_do):
        raise FileNotFoundError('khong co file ban do %s (luu bang map_saver_cli khi chay ban_do.launch.py)' % ban_do)
    biet_cho = lc['x'] != ''
    tham_so = nav2_theo_xe(os.path.join(get_package_share_directory(GOI), 'config', 'nav2.yaml'), ten,
                           x=float(lc['x']) if biet_cho else None, y=float(lc['y'] or 0), yaw=float(lc['yaw'] or 0),
                           xe_that=xe_that)
    nav2 = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    chung = {'params_file': tham_so, 'use_sim_time': 'true' if sim else 'false', 'autostart': 'true',
             'use_composition': 'False'}
    ds = cac_node_lidar(ten, sim) + [
        GroupAction([SetParameter(name=k, value=v) for k, v in tham_so_chung_nav2(xe_that).items()] + [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2, 'localization_launch.py')),
                                     launch_arguments=dict(chung, map=ban_do).items()),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2, 'navigation_launch.py')),
                                     launch_arguments=chung.items())]),
        Node(package=GOI, executable='tu_dinh_vi', namespace=ten, output='screen',
             parameters=[{'ten': ten, 'tim_ngay': not biet_cho, 'use_sim_time': sim}]),
        # dich 2D Goal Pose tren RViz duoc kiem lai nhu app (07/11/2026)
        Node(package=GOI, executable='kiem_dich', namespace=ten, output='screen',
             parameters=[{'ten': ten, 'use_sim_time': sim}])]
    if lc['rviz'].lower() == 'true':
        ds.append(node_rviz(ten, sim))
    return ds


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ten', description='BAT BUOC: ten xe (= namespace, tien to TF)'),
        DeclareLaunchArgument('ban_do', description='BAT BUOC: file .yaml cua ban do (map_saver_cli)'),
        DeclareLaunchArgument('x', default_value='', description='bo trong = xe tu tim; co = cho xe bat dau (m)'),
        DeclareLaunchArgument('y', default_value='', description='(m)'),
        DeclareLaunchArgument('yaw', default_value='', description='(rad)'),
        DeclareLaunchArgument('sim', default_value='true', description='true: xe Gazebo (gio mo phong); false: xe that'),
        DeclareLaunchArgument('rviz', default_value='true', description='mo RViz'),
        DeclareLaunchArgument('nav2_xe_that', default_value='',
                              description='true: cau hinh Nav2 xe that ca khi sim (thu tren Gazebo); trong = theo sim'),
        OpaqueFunction(function=_tao),
    ])
