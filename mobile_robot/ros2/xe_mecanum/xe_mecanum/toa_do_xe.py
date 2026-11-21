"""Node TOA DO XE TREN BAN DO cua MOT xe, chay trong namespace /<ten> (nav_xe.cac_node_lidar): ban be subscribe duoc
vi tri xe ca luc quet map lan luc dan duong, xe that lan Gazebo.

  NHAN  TF <ten>/map -> <ten>/base_link. map -> odom: slam_toolbox luc quet, AMCL luc dan duong;
        odom -> base_link: rf2o.
  PHAT  pose_ban_do  std_msgs/Float64MultiArray [x, y, theta] m, m, rad (-pi..pi), 10 Hz, cung dinh dang /xe1/pose.
        nhan_toa_do  visualization_msgs/Marker chu "x .. y .. theta .." (y nhu app_xe) noi tren xe trong RViz, khung
                     <ten>/map, 10 Hz (user 07/11/2026: thay chi lai bang RViz). Mat TF thi chu "x - y - theta -" o
                     cho cu: thay biet xe mat dinh vi.

Khong dung /amcl_pose: AMCL chi cap nhat khi xe di >= 5 cm hoac quay >= 0.1 rad, va luc quet map khong co AMCL.
Lidar dut thi TF dung lai: stamp khong doi qua TF_CU_S giay -> NGUNG phat, khong lap so cu cho bo dieu khien cua ban be.

Chay tay: ros2 run xe_mecanum toa_do_xe --ros-args -r __ns:=/<ten> -p ten:=<ten>
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from xe_mecanum import dong_hoc as dh
from xe_mecanum.nut_xe import doc_topic

CHU_KY = 0.1            # s - 10 Hz
TF_CU_S = 1.0           # s stamp khong doi = TF da dung
CAO_CHU_M = 0.4         # m: chu toa do noi tren xe
CO_CHU_M = 0.12         # m: chieu cao chu
MAU_CHU = (0.0, 140 / 255, 0.0)     # xanh la dam nhu app_xe (0, 140, 0)


def toa_do_tu_tf(t):
    """geometry_msgs/Transform -> [x, y, theta]."""
    q = t.rotation
    return [t.translation.x, t.translation.y, dh.goc_yaw(q.x, q.y, q.z, q.w)]


def chu_toa_do(toa_do):
    """[x, y, theta] -> chu y nhu o toa do cua app_xe; None (mat TF) -> 'x -\ny -\ntheta -'."""
    if toa_do is None:
        return 'x -\ny -\ntheta -'
    x, y, theta = toa_do
    return 'x %.3f m\ny %.3f m\ntheta %.3f rad (%.1f do)' % (x, y, theta, math.degrees(theta))


def nhan_toa_do(khung, vi_tri, chu):
    """Marker chu `chu` noi tren diem vi_tri (x, y) m cua khung ban do; cung ns + id: moi lan phat thay chu cu."""
    m = Marker()
    m.header.frame_id = khung
    m.ns, m.id = 'toa_do_xe', 0
    m.type, m.action = Marker.TEXT_VIEW_FACING, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(vi_tri[0]), float(vi_tri[1]), CAO_CHU_M
    m.pose.orientation.w = 1.0
    m.scale.z = CO_CHU_M
    m.color.r, m.color.g, m.color.b = MAU_CHU
    m.color.a = 1.0
    m.text = chu
    return m


class TuoiTf:
    """TF con moi khong. stamp lay theo dong ho may phat (Pi), bay_gio theo gio may nay: 2 dong ho co the lech nhau
    nen khong tru cho nhau, chi do stamp da dung yen bao lau."""

    def __init__(self):
        self.stamp, self.t_doi = None, None

    def moi(self, stamp_ns, bay_gio):
        if stamp_ns != self.stamp:
            self.stamp, self.t_doi = stamp_ns, bay_gio
        return bay_gio - self.t_doi <= TF_CU_S


class ToaDoXe(Node):
    def __init__(self):
        super().__init__('toa_do_xe')
        ten = self.declare_parameter('ten', '').value
        if not ten:
            raise ValueError('toa_do_xe can tham so ten (ten xe)')
        self.khung_ban_do, self.khung_xe = ten + '/map', ten + '/base_link'
        self.tf = Buffer()
        self.nghe_tf = TransformListener(self.tf, self)
        self.tuoi = TuoiTf()
        tp = doc_topic()
        self.pub = self.create_publisher(Float64MultiArray, tp['dan_duong']['pose_ban_do'], 10)
        self.pub_chu = self.create_publisher(Marker, tp['dan_duong']['nhan_toa_do'], 10)
        self.vi_tri = (0.0, 0.0)                         # cho cuoi cung biet duoc: chu "x -" hien o day
        self.create_timer(CHU_KY, self._phat)

    def _phat(self):
        try:
            # Time() = moi nhat: rf2o phat TF tre 1 lan quet, tra theo gio hien tai se luon loi
            t = self.tf.lookup_transform(self.khung_ban_do, self.khung_xe, Time())
        except Exception:
            self.get_logger().info('chua co TF %s -> %s' % (self.khung_ban_do, self.khung_xe),
                                   throttle_duration_sec=5.0)
            self.pub_chu.publish(nhan_toa_do(self.khung_ban_do, self.vi_tri, chu_toa_do(None)))
            return
        s = t.header.stamp
        if not self.tuoi.moi(s.sec * 10 ** 9 + s.nanosec, time.monotonic()):
            self.get_logger().warn('TF %s -> %s khong doi qua %.0f s (lidar dut?) -> ngung phat' % (
                self.khung_ban_do, self.khung_xe, TF_CU_S), throttle_duration_sec=5.0)
            self.pub_chu.publish(nhan_toa_do(self.khung_ban_do, self.vi_tri, chu_toa_do(None)))
            return
        toa_do = toa_do_tu_tf(t.transform)
        self.pub.publish(Float64MultiArray(data=toa_do))
        self.vi_tri = (toa_do[0], toa_do[1])
        self.pub_chu.publish(nhan_toa_do(self.khung_ban_do, self.vi_tri, chu_toa_do(toa_do)))


def main():
    rclpy.init()
    n = ToaDoXe()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()
