"""Node cua MOT xe mecanum, chay trong namespace /<ten xe> (xe_mecanum/sinh_xe.py bat).

NHAN lenh (ten topic: config/topic.yaml muc 'lenh'; mac dinh trong ngoac):
  phi        (cmd_phi)        Float64MultiArray [phi1..phi4] rad/s -> gui thang xuong 4 banh
  vel_robot  (cmd_vel_robot)  Twist Vr = (linear.x, linear.y, angular.z) = (x_dot_R, y_dot_R, theta_dot)
                              -> dong hoc nguoc -> phi
  vel_global (cmd_vel_global) Twist Vi = (x_dot_I, y_dot_I, theta_dot) -> Vr = R(theta) Vi -> phi;
                              theta THAT lay tu /<ten>/odom, tinh lai moi chu ky 50 Hz
Lenh moi nhat (loai nao cung vay) thang va duoc GIU toi khi co lenh moi: muon dung thi gui 0.
Lenh sai so phan tu hoac co NaN/inf bi bo (canh bao), xe giu lenh cu.
PHAT gia tri THAT tu Gazebo (muc 'do'):
  phi        toc do 4 khop do duoc (tu /<ten>/joint_states, xep theo so banh 1..4)
  vel_robot  twist cua /<ten>/odom - Gazebo tinh theo he xe (gz-sim8 OdometryPublisher)
  vel_global R(theta)^-1 vel_robot
Dau phi theo note.md: duong = banh quay nguoc kim dong ho khi nhin tu NGOAI vao banh.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray
import yaml

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh

KHOP = ['khop_banh_%d' % so for so in sorted(hh.BANH)]
CHU_KY = 0.02                   # s gio mo phong - gui toc do banh 50 lan/giay


def doc_topic(duong_dan=None):
    """{'lenh': {phi, vel_robot, vel_global}, 'do': {phi, vel_robot, vel_global}} tu config/topic.yaml."""
    if duong_dan is None:
        duong_dan = os.path.join(get_package_share_directory('xe_mecanum'), 'config', 'topic.yaml')
    with open(duong_dan) as f:
        return yaml.safe_load(f)


def lenh_hop_le(gia_tri, so_phan_tu):
    """Du so phan tu va moi so deu huu han (NaN/inf vao DART la hong mo phong ca lop)."""
    return len(gia_tri) == so_phan_tu and all(math.isfinite(v) for v in gia_tri)


def phi_theo_lenh(loai, gia_tri, theta, dong_hoc):
    """Lenh dang giu -> [phi1..phi4] rad/s. loai: 'phi' | 'vel_robot' | 'vel_global'."""
    if loai == 'phi':
        return [float(v) for v in gia_tri]
    if loai == 'vel_robot':
        return dong_hoc.phi_tu_vr(gia_tri)
    if loai == 'vel_global':
        return dong_hoc.phi_tu_vi(gia_tri, theta)
    raise ValueError('loai lenh la: %s' % loai)


def phi_theo_thu_tu(ten, van_toc):
    """JointState (ten, van toc) -> [phi1..phi4] theo so banh; thieu khop nao -> None."""
    d = dict(zip(ten, van_toc))
    if not all(k in d for k in KHOP):
        return None
    return [float(d[k]) for k in KHOP]


def twist(v):
    t = Twist()
    t.linear.x, t.linear.y, t.angular.z = (float(x) for x in v)
    return t


class NutXe(Node):
    def __init__(self):
        super().__init__('nut_xe')
        ten = self.declare_parameter('ten', 'robot1').value
        share = get_package_share_directory('xe_mecanum')
        tp = doc_topic()
        self.dong_hoc = dh.DongHoc(hh.doc(os.path.join(share, 'config', 'thong_so.yaml')))
        self.lenh = ('phi', [0.0] * 4)
        self.theta = None
        self.banh = [self.create_publisher(Float64, '/model/%s/joint/%s/cmd_vel' % (ten, k), 10)
                     for k in KHOP]
        self.pub_phi = self.create_publisher(Float64MultiArray, tp['do']['phi'], 10)
        self.pub_vr = self.create_publisher(Twist, tp['do']['vel_robot'], 10)
        self.pub_vi = self.create_publisher(Twist, tp['do']['vel_global'], 10)
        self.create_subscription(Float64MultiArray, tp['lenh']['phi'],
                                 lambda m: self._lenh('phi', m.data, 4), 10)
        for loai in ('vel_robot', 'vel_global'):
            self.create_subscription(
                Twist, tp['lenh'][loai],
                lambda m, loai=loai: self._lenh(loai, (m.linear.x, m.linear.y, m.angular.z), 3), 10)
        self.create_subscription(Odometry, 'odom', self._odom, 10)
        self.create_subscription(JointState, 'joint_states', self._khop, 10)
        self.create_timer(CHU_KY, self._gui_banh)

    def _lenh(self, loai, gia_tri, so_phan_tu):
        gia_tri = [float(v) for v in gia_tri]
        if not lenh_hop_le(gia_tri, so_phan_tu):
            self.get_logger().warn('bo lenh %s %s: can dung %d so huu han' % (loai, gia_tri, so_phan_tu),
                                   throttle_duration_sec=2.0)
            return
        self.lenh = (loai, gia_tri)

    def _odom(self, m):
        q = m.pose.pose.orientation
        self.theta = dh.goc_yaw(q.x, q.y, q.z, q.w)
        vr = [m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z]
        self.pub_vr.publish(twist(vr))
        self.pub_vi.publish(twist(dh.robot_sang_toan_cuc(vr, self.theta)))

    def _khop(self, m):
        phi = phi_theo_thu_tu(m.name, m.velocity)
        if phi is not None:
            self.pub_phi.publish(Float64MultiArray(data=phi))

    def _gui_banh(self):
        loai, gia_tri = self.lenh
        if loai == 'vel_global' and self.theta is None:
            return                              # chua co odom -> chua biet theta, banh giu toc do cu
        for pub, w in zip(self.banh, phi_theo_lenh(loai, gia_tri, self.theta, self.dong_hoc)):
            pub.publish(Float64(data=float(w)))


def main():
    rclpy.init()
    n = NutXe()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
