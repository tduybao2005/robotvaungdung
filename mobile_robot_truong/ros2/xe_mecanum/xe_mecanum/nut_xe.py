"""Node cua MOT xe mecanum, chay trong namespace /<ten xe> (xe_mecanum/sinh_xe.py bat; ten dat luc spawn).

NHAN lenh (ten topic: config/topic.yaml muc 'lenh'):
  cmd_vel    Float64MultiArray [u1..u4] la XUNG PWM 4 banh trong -1..1. Banh la motor DC (thong_so.yaml,
             gioi_han): gui MO-MEN u x momen_ket_n_m vao Gazebo, damping khop = back-EMF -> chay khong tai
             banh quay u x phi_toi_da_rad_s; co tai (xe keo/day) thi lech nhu motor that. Banh xung 0 bi ham
             chu KHONG khoa: 1 banh quay thi xe van chay, 3 banh kia bi keo quay theo (user 17/10/2026)
Gop y cua thay 14/10/2026: CHI gui toc do 4 banh. Lenh van toc robot cuc bo / toan cuc (dong hoc nguoc,
dong_hoc.DongHoc.phi_tu_vr / phi_tu_vi) tam bo, se lam lai khi user bao.
Lenh co so ngoai -1..1 thi ca lenh bi BO, bao loi len /rosout, xe giu lenh cu (user chot 14/10/2026).
Lenh sai so phan tu hoac co NaN/inf cung bi bo. Lenh moi nhat duoc GIU toi khi co lenh moi: muon dung thi
gui 0. Ban o xa xem loi bang `ros2 topic echo /rosout` (log cua node /<ten>/nut_xe).
PHAT gia tri THAT tu Gazebo (muc 'do'):
  phi        toc do 4 khop do duoc, CHUAN HOA cung don vi voi cmd_vel (rad/s chia phi_toi_da_rad_s),
             tu /<ten>/joint_states, xep theo so banh 1..4
  vel_robot  Float64MultiArray [x_dot_R, y_dot_R, theta_dot] m/s, m/s, rad/s - twist cua /<ten>/odom, Gazebo DO
             theo he xe (gz-sim8 OdometryPublisher), KHONG tinh tu dong hoc. Ban be tu doi ra % xung (user 16/10/2026):
             100% xung = dong_hoc.DongHoc.vr_100(phi_toi_da_rad_s) = [1.00008 m/s, 1.00008 m/s, 7.4494 rad/s]
  vel_global Float64MultiArray [x_dot_I, y_dot_I, theta_dot] = R(theta)^-1 vel_robot (theta tu odom), cung don vi
Dau phi theo note.md: duong = banh quay nguoc kim dong ho khi nhin tu NGOAI vao banh.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray
import yaml

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh

KHOP = ['khop_banh_%d' % so for so in sorted(hh.BANH)]
CHU_KY = 0.02                   # s gio mo phong - gui mo-men banh 50 lan/giay


def doc_topic(duong_dan=None):
    """{'lenh': {phi}, 'do': {phi, vel_robot, vel_global, pose}} tu config/topic.yaml."""
    if duong_dan is None:
        duong_dan = os.path.join(get_package_share_directory('xe_mecanum'), 'config', 'topic.yaml')
    with open(duong_dan) as f:
        return yaml.safe_load(f)


def lenh_hop_le(gia_tri, so_phan_tu, gioi_han=None):
    """Du so phan tu, moi so huu han (NaN/inf vao DART la hong mo phong ca lop) va, neu co gioi_han,
    nam trong [-gioi_han, gioi_han] (cmd_vel: xung PWM -1..1)."""
    return (len(gia_tri) == so_phan_tu and all(math.isfinite(v) for v in gia_tri)
            and (gioi_han is None or all(abs(v) <= gioi_han for v in gia_tri)))


def momen_tu_xung(xung, momen_ket):
    """[u1..u4] xung -1..1 -> mo-men 4 banh (N.m) = u x momen_ket. NutXe da bo lenh ngoai khoang; cat o day
    chi de chac chan."""
    return [max(-1.0, min(1.0, float(u))) * momen_ket for u in xung]


def phi_theo_thu_tu(ten, van_toc):
    """JointState (ten, van toc) -> [phi1..phi4] theo so banh; thieu khop nao -> None."""
    d = dict(zip(ten, van_toc))
    if not all(k in d for k in KHOP):
        return None
    return [float(d[k]) for k in KHOP]


class NutXe(Node):
    def __init__(self):
        super().__init__('nut_xe')
        ten = self.declare_parameter('ten', '').value
        if not ten:
            raise ValueError('nut_xe can tham so ten (ten xe, dat luc spawn)')
        share = get_package_share_directory('xe_mecanum')
        tp = doc_topic()
        ts = hh.doc(os.path.join(share, 'config', 'thong_so.yaml'))
        self.phi_max = hh.phi_toi_da_rad_s(ts)
        self.momen_ket = hh.momen_ket_n_m(ts)
        self.ten_lenh = tp['lenh']['phi']
        self.xung = [0.0] * 4
        self.banh = [self.create_publisher(Float64, '/model/%s/joint/%s/cmd_force' % (ten, k), 10)
                     for k in KHOP]
        self.pub_phi = self.create_publisher(Float64MultiArray, tp['do']['phi'], 10)
        self.pub_vr = self.create_publisher(Float64MultiArray, tp['do']['vel_robot'], 10)
        self.pub_vi = self.create_publisher(Float64MultiArray, tp['do']['vel_global'], 10)
        self.create_subscription(Float64MultiArray, self.ten_lenh, self._lenh, 10)
        self.create_subscription(Odometry, 'odom', self._odom, 10)
        self.create_subscription(JointState, 'joint_states', self._khop, 10)
        self.create_timer(CHU_KY, self._gui_banh)

    def _lenh(self, m):
        xung = [float(v) for v in m.data]
        if not lenh_hop_le(xung, 4, 1.0):
            self.get_logger().error('LOI %s %s: can dung 4 so, moi so trong -1..1; lenh KHONG duoc gui, '
                                    'xe giu lenh cu' % (self.ten_lenh, xung), throttle_duration_sec=1.0)
            return
        self.xung = xung

    def _odom(self, m):
        q = m.pose.pose.orientation
        theta = dh.goc_yaw(q.x, q.y, q.z, q.w)
        vr = [m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z]
        self.pub_vr.publish(Float64MultiArray(data=vr))
        self.pub_vi.publish(Float64MultiArray(data=dh.robot_sang_toan_cuc(vr, theta)))

    def _khop(self, m):
        phi = phi_theo_thu_tu(m.name, m.velocity)
        if phi is not None:
            self.pub_phi.publish(Float64MultiArray(data=[p / self.phi_max for p in phi]))

    def _gui_banh(self):
        for pub, tau in zip(self.banh, momen_tu_xung(self.xung, self.momen_ket)):
            pub.publish(Float64(data=float(tau)))


def main():
    rclpy.init()
    n = NutXe()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
