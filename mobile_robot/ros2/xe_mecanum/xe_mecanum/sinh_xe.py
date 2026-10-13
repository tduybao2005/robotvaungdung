"""Action ROS cho MOT xe mecanum trong the gioi Gazebo DANG CHAY. Dung chung cho sinh_xe.launch.py
(1 xe, tham so dong lenh) va gazebo.launch.py (moi xe trong config/doi_xe.yaml).

Moi xe ten <ten>: model Gazebo <ten>, namespace ROS /<ten>, khung TF <ten>/...
  robot_state_publisher  /<ten>/robot_description; TF <ten>/base_link -> <ten>/banh_1..4
  static TF              world -> <ten>/odom, DONG NHAT: odom cua Gazebo tinh theo he THE GIOI
                         (gz-sim8 OdometryPublisher: pose = worldPose cua model)
  cau ros_gz_bridge      ROS -> Gazebo: 4 lenh toc do banh; Gazebo -> ROS: /<ten>/joint_states,
                         /<ten>/odom, TF <ten>/odom -> <ten>/base_link (doi ten /<ten>/tf_odom -> /tf)
  nut_xe                 lenh cmd_phi / cmd_vel_robot / cmd_vel_global -> 4 banh; phat phi / vel_robot / vel_global
"""
import math
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
import xacro
import yaml

from xe_mecanum.nut_xe import KHOP
from xe_mecanum.sdf_gazebo import urdf_sang_sdf

GOI = 'xe_mecanum'
Z_THA = 0.002               # tha cao 2 mm: qua cau banh khong lun san luc xuat hien, roi xuong theo trong luc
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


def doc_doi_xe(duong_dan):
    """doi_xe.yaml -> [{ten, x, y, theta}]; sai thi ValueError (truoc khi sinh xe nao)."""
    with open(duong_dan) as f:
        tho = yaml.safe_load(f)['xe']
    ds = [{'ten': str(x['ten']), 'x': float(x.get('x', 0.0)), 'y': float(x.get('y', 0.0)),
           'theta': float(x.get('theta', 0.0))} for x in tho]
    loi = kiem_doi_xe(ds)
    if loi:
        raise ValueError('%s: %s' % (duong_dan, '; '.join(loi)))
    return ds


def cac_xe(ten, x=0.0, y=0.0, theta=0.0, ma_sat_theo_than=True):
    """Moi Node cua MOT xe. ma_sat_theo_than=False chi de chay DOI CHUNG (xe chay sai)."""
    loi = kiem_doi_xe([{'ten': ten, 'x': 0.0, 'y': 0.0, 'theta': 0.0}])
    if loi:
        raise ValueError(loi[0])
    pkg = get_package_share_directory(GOI)
    urdf = xacro.process_file(os.path.join(pkg, 'urdf', 'xe_mecanum.urdf.xacro'),
                              mappings={'use_gazebo': 'true', 'ten': ten}).toxml()
    sdf = urdf_sang_sdf(urdf, ma_sat_theo_than=ma_sat_theo_than)
    gio = {'use_sim_time': True}
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ten,
               output='screen', parameters=[{'robot_description': urdf, 'frame_prefix': ten + '/'}, gio])
    goc_odom = Node(package='tf2_ros', executable='static_transform_publisher', namespace=ten,
                    output='screen', parameters=[gio],
                    arguments=['--frame-id', 'world', '--child-frame-id', ten + '/odom'])
    cau = Node(package='ros_gz_bridge', executable='parameter_bridge', namespace=ten, output='screen',
               arguments=['/model/%s/joint/%s/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double' % (ten, k)
                          for k in KHOP]
               + ['/%s/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model' % ten,
                  '/%s/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' % ten,
                  '/%s/tf_odom@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' % ten],
               remappings=[('/%s/tf_odom' % ten, '/tf')])
    spawn = Node(package='ros_gz_sim', executable='create', namespace=ten, output='screen',
                 arguments=['-string', sdf, '-name', ten, '-x', str(x), '-y', str(y),
                            '-z', str(Z_THA), '-Y', str(theta)])
    nut = Node(package=GOI, executable='nut_xe', namespace=ten, output='screen',
               parameters=[{'ten': ten}, gio])
    return [rsp, goc_odom, cau, spawn, nut]
