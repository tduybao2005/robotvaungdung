"""
CONG LENH CT3 - loc moi lenh khop truoc khi toi arm_controller trong Gazebo.

    ros2 run <goi> cong_lenh          (gazebo.launch.py tu chay)

Moi nguoi van gui vao /arm_controller/joint_trajectory (ros2 topic pub, may sinh vien cung LAN).
arm_controller KHONG nghe topic do: gazebo.launch.py doi ten dau vao cua no thanh TOPIC_RA (dau
'_' = topic an, `ros2 topic list` khong hien). Node nay dung giua, voi moi lenh:

  1. Kep goc moi khop vao [lower, upper] cua URDF (+-90 do): khop vuot gioi han dung DUNG gioi han,
     khop chua toi gioi han van toi dung dich.
  2. Lenh co NaN/inf -> BO (gui toi Gazebo la no tung khop), tay dung yen.
  3. Lenh sai ten khop / thieu ten / khong co diem -> chuyen NGUYEN XI: arm_controller
     (allow_partial_joints_goal = false) tu choi ca lenh.
  Chi nghe lenh khi da noi toi arm_controller (lenh dau khong bi mat).

KHONG co san / vat can / kiem va cham: world khong co model nao, tay di toi DUNG goc da kep, ke ca
dau tay xuong duoi mat de (z < 0, goc base_link = mat duoi de van giu de tham chieu). Gazebo khong
kiem va cham (ke ca giua cac khau: self_collide mac dinh tat).

Vi sao kep + noi rong gioi han (tai hien 27/09/2026 o canhtay_nhom7, Jazzy: DART 6.13.2): khop NAM
TREN gioi han vi tri thi DART bo lenh servo, trong luc de khop dinh luon o do, moi lenh sau khong
nhuc nhich. Chong: gazebo.launch.py spawn vao Gazebo URDF NOI RONG gioi han BIEN_VAT_LY
(noi_rong_gioi_han), con lenh bi kep o gioi han THAT -> khop khong bao gio cham chan vat ly cua DART.

PHAT TRIEN TU cong lenh canhtay_nhom7 (canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py)
ngay 02/10/2026 - KHONG con la ban sao y het. Khac nhom7: BO TOAN BO phan chan san theo yeu cau user
02/10/2026 ("khong can san, cho no di toi diem ma ho muon"): khong doc mesh / world, khong tinh
khoang ho, khong can numpy / scipy. Ly do: nhanh "dang sat san ma dich an toan thi cho di het" cua
nhom7 cho CT3_Robot_2 di XUYEN san (bat tren Gazebo 02/10/2026); user chon bo han san. canhtay_nhom7
/ canhtay_kit van giu ban cu (con chan san, con loi xuyen san) - user se tinh sau.
"""
import copy
import math
import os
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

GOI = __name__.split('.')[0]          # ct3_robot_1 / ct3_robot_2 - cung mot file (khuon_ros2)
TOPIC_VAO = '/arm_controller/joint_trajectory'
TOPIC_RA = '/arm_controller/_lenh_da_loc'
BIEN_VAT_LY = math.radians(5.0)       # Gazebo cho khop qua gioi han URDF toi chung nay


def doc_urdf(goi=GOI):
    """URDF GOC (xacro da khai trien, use_gazebo=false) cua goi."""
    import xacro
    from ament_index_python.packages import get_package_share_directory
    return xacro.process_file(os.path.join(get_package_share_directory(goi), 'urdf',
                                           'canhtay.urdf.xacro')).toxml()


def doc_gioi_han(urdf_xml):
    """{ten_joint: (lower, upper)} cua moi khop quay co tam > 0 (tcp_joint 0..0 chi de Gazebo khong
    lump link tcp - khong phai khop dieu khien)."""
    ra = {}
    for j in ET.fromstring(urdf_xml).findall('joint'):
        gh = j.find('limit')
        if j.get('type') == 'revolute' and gh is not None:
            lo, hi = float(gh.get('lower', '0')), float(gh.get('upper', '0'))
            if hi > lo:
                ra[j.get('name')] = (lo, hi)
    return ra


class MoHinh:
    """Gioi han moi khop dieu khien - du de kep lenh."""

    def __init__(self, urdf_xml):
        self.gioi_han = doc_gioi_han(urdf_xml)

    @classmethod
    def tu_goi(cls, goi=GOI):
        return cls(doc_urdf(goi))

    def kep(self, ten, goc):
        lo, hi = self.gioi_han[ten]
        return min(max(float(goc), lo), hi)


def loc_lenh(mo_hinh, msg):
    """(lenh gui tiep | None, [ghi chu]). None = bo lenh (co NaN/inf). Lenh goc KHONG bi sua."""
    ten = list(msg.joint_names)
    if sorted(ten) != sorted(mo_hinh.gioi_han) or not msg.points or \
            any(len(d.positions) != len(ten) for d in msg.points):
        return msg, ['chuyen nguyen xi: ten %s, %d diem - de controller tu xu' % (ten, len(msg.points))]
    if not all(math.isfinite(g) for d in msg.points for g in d.positions):
        return None, ['BO lenh co NaN/inf: %s' % [list(d.positions) for d in msg.points]]
    ra, ghi = copy.deepcopy(msg), []
    for d in ra.points:
        kep = [mo_hinh.kep(t, g) for t, g in zip(ten, d.positions)]
        ghi += ['%s: %.2f do ngoai gioi han -> kep ve %.2f do' % (t, math.degrees(g), math.degrees(k))
                for t, g, k in zip(ten, d.positions, kep) if abs(g - k) > 1e-12]
        d.positions = kep
    return ra, ghi


def noi_rong_gioi_han(urdf_xml, bien=BIEN_VAT_LY):
    """URDF cho RIENG model spawn vao Gazebo: moi khop quay co tam > 0 noi rong `bien` moi dau.

    robot_state_publisher / ros2_control / cong lenh van dung URDF GOC. Lenh bi kep o gioi han
    goc nen khop khong bao gio cham chan vat ly cua DART (cham la DART bo lenh servo, trong luc
    de khop dinh luon - xem docstring module).
    """
    goc = ET.fromstring(urdf_xml)
    for j in goc.findall('joint'):
        gh = j.find('limit')
        if j.get('type') != 'revolute' or gh is None:
            continue
        lo, hi = float(gh.get('lower')), float(gh.get('upper'))
        if hi > lo:
            gh.set('lower', repr(lo - bien))
            gh.set('upper', repr(hi + bien))
    return ET.tostring(goc, encoding='unicode')


class CongLenh(Node):
    def __init__(self, mo_hinh, **kw):
        super().__init__('cong_lenh', **kw)
        self.mo_hinh, self.sub = mo_hinh, None
        self.pub = self.create_publisher(JointTrajectory, TOPIC_RA, 10)
        # Chi nghe TOPIC_VAO khi pub da NOI toi arm_controller: cong vua bat ma nhan lenh ngay thi
        # ban chuyen tiep roi mat vi DDS chua noi xong (mat lenh dau 1/8 lan, do 27/09/2026 o nhom7).
        # Dong ho STEADY: /clock (sim) co luc khong ve - timer theo sim time se khong chay, cong ket.
        self.cho_noi = self.create_timer(0.1, self._doi_controller,
                                         clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
        self.get_logger().info('%s -> %s | %d khop, chi kep gioi han (khong san) | doi arm_controller...'
                               % (TOPIC_VAO, TOPIC_RA, len(mo_hinh.gioi_han)))

    def _doi_controller(self):
        if self.sub is None and self.pub.get_subscription_count() > 0:
            self.cho_noi.cancel()
            self.sub = self.create_subscription(JointTrajectory, TOPIC_VAO, self._lenh, 10)
            self.get_logger().info('da noi arm_controller - nhan lenh o %s' % TOPIC_VAO)

    def _lenh(self, msg):
        ra, ghi = loc_lenh(self.mo_hinh, msg)
        for g in ghi:
            self.get_logger().warn(g)
        if ra is not None:
            self.pub.publish(ra)


def main():
    rclpy.init()
    node = CongLenh(MoHinh.tu_goi())
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
