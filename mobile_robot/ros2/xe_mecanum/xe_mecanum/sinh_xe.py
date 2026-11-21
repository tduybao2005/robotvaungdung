"""Node ROS cua MOT xe mecanum DA CO trong Gazebo (sinh bang lenh co san cua ros_gz_sim). Dung boi cau_xe.launch.py;
node quan_ly_xe (chay cung the gioi) bat launch do khi thay model xe moi, tat khi model bi xoa (user 17/10/2026).

Moi xe ten <ten> (= entity_name luc sinh): model Gazebo <ten>, namespace ROS /<ten>, khung TF <ten>/...
  robot_state_publisher  /<ten>/robot_description; TF <ten>/base_link -> <ten>/banh_1..4
  cau ros_gz_bridge      topic MAC DINH cua plugin Gazebo (co ten model) <-> ten ROS quen thuoc:
                         ROS -> Gazebo: 4 lenh mo-men /model/<ten>/joint/khop_banh_N/cmd_force
                         Gazebo -> ROS: /model/<ten>/odometry -> /<ten>/odom, /world/<w>/model/<ten>/joint_state ->
                         /<ten>/joint_states, /model/<ten>/pose (PosePublisher, giu ten), quet lidar C1
                         /world/<w>/model/<ten>/link/base_link/sensor/lidar_c1/scan -> /<ten>/scan_gz
  nut_xe                 lenh cmd_vel (4 banh) -> Gazebo; phat phi / vel_robot / vel_global
  pose_xe                /<ten>/pose = [x, y, theta] = Pose cua model <ten> so voi world; TF world -> <ten>/base_link
                         (tat bang tham so tf_that khi SLAM / Nav2 dinh vi bang lidar)
  lidar_xe               /<ten>/scan_gz (frame '<ten>::base_link::lidar_c1') -> /<ten>/scan, frame <ten>/lidar_quet
"""
import math
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
import xacro

from xe_mecanum.nut_xe import KHOP
from xe_mecanum.pose_xe import topic_gazebo

GOI = 'xe_mecanum'
CACH_TOI_THIEU = 0.4        # m giua tam 2 xe (xe rong 0.195 m, dai 0.177 m)
TEN_HOP_LE = re.compile(r'[A-Za-z][A-Za-z0-9_]*')


def kiem_doi_xe(ds):
    """Danh sach xe [{ten, x, y, theta}] -> list cau bao loi (rong = hop le)."""
    loi = []
    ten = [x['ten'] for x in ds]
    if len(set(ten)) != len(ten):
        loi.append('ten xe bi trung: %s' % ten)
    for t in ten:
        if not TEN_HOP_LE.fullmatch(t):
            loi.append('ten "%s" khong dung lam namespace ROS (chu cai dau, roi chu/so/_)' % t)
    for i in range(len(ds)):
        for j in range(i + 1, len(ds)):
            d = math.hypot(ds[i]['x'] - ds[j]['x'], ds[i]['y'] - ds[j]['y'])
            if d < CACH_TOI_THIEU:
                loi.append('%s va %s chi cach %.2f m (< %.1f m)' % (ten[i], ten[j], d, CACH_TOI_THIEU))
    return loi


def cau_topic(ten, the_gioi):
    """Doi so ros_gz_bridge cua xe <ten> trong world <the_gioi> (topic mac dinh cua plugin Gazebo)."""
    return (['/model/%s/joint/%s/cmd_force@std_msgs/msg/Float64]gz.msgs.Double' % (ten, k) for k in KHOP]
            + ['/world/%s/model/%s/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model' % (the_gioi, ten),
               '/model/%s/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry' % ten,
               '%s@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' % topic_gazebo(ten),
               '%s@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' % topic_quet_gazebo(ten, the_gioi)])


def topic_quet_gazebo(ten, the_gioi):
    """Topic mac dinh cua gpu_lidar lidar_c1 (sdformat gop link lidar vao base_link)."""
    return '/world/%s/model/%s/link/base_link/sensor/lidar_c1/scan' % (the_gioi, ten)


def doi_ten_topic(ten, the_gioi):
    """Topic Gazebo -> ten ROS cu (/<ten>/odom, /<ten>/joint_states) ma nut_xe, kiem_gazebo, ban be dang dung."""
    return [('/model/%s/odometry' % ten, '/%s/odom' % ten),
            ('/world/%s/model/%s/joint_state' % (the_gioi, ten), '/%s/joint_states' % ten),
            (topic_quet_gazebo(ten, the_gioi), '/%s/scan_gz' % ten)]


def cac_node_xe(ten, the_gioi):
    """Moi Node ROS cua MOT xe da co trong Gazebo."""
    loi = kiem_doi_xe([{'ten': ten, 'x': 0.0, 'y': 0.0, 'theta': 0.0}])
    if loi:
        raise ValueError(loi[0])
    urdf = xacro.process_file(os.path.join(get_package_share_directory(GOI), 'urdf', 'xe.urdf.xacro')).toxml()
    gio = {'use_sim_time': True}
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ten,
               output='screen', parameters=[{'robot_description': urdf, 'frame_prefix': ten + '/'}, gio])
    cau = Node(package='ros_gz_bridge', executable='parameter_bridge', namespace=ten, output='screen',
               arguments=cau_topic(ten, the_gioi), remappings=doi_ten_topic(ten, the_gioi))
    nut = Node(package=GOI, executable='nut_xe', namespace=ten, output='screen',
               parameters=[{'ten': ten}, gio])
    tu_the = Node(package=GOI, executable='pose_xe', namespace=ten, output='screen',
                  parameters=[{'ten': ten}, gio])
    quet = Node(package=GOI, executable='lidar_xe', namespace=ten, output='screen',
                parameters=[{'ten': ten}, gio])
    return [rsp, cau, nut, tu_the, quet]
