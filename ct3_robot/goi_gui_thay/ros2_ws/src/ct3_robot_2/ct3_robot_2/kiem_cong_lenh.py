"""Kiem CONG LENH CT3 tren Gazebo THAT - chay SAU gazebo.launch.py cua cung goi:

    ros2 run <goi> kiem_cong_lenh

In OK/FAIL tung buoc, thoat 0 neu dat het (~3 phut). Dong 'SO LIEU' ghi lai cho tai lieu.
1. Tung khop, ca hai phia: lenh VUOT gioi han 0.5 rad -> khop do dung DUNG gioi han (+-90 do), cac
   khop khac giu 0; roi VE 0 duoc - khong ket.
2. Lenh co NaN -> bi BO: tay dung yen, Gazebo van chay (/clock tang); lenh binh thuong ngay sau van
   toi dich; ve 0 va /tcp_pose ve dung cho cu.

PHAT TRIEN TU kiem_cong_lenh.py cua canhtay_nhom7 ngay 02/10/2026 (cung dot voi cong_lenh.py CT3):
bo phan dam san (CT3 khong con san), them kiem lenh NaN. Khong con la ban sao y het nhom7.
"""
import math
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import cong_lenh as cl

KHUNG_GAZEBO = 'base_link'        # frame_id cua joint_state_broadcaster - bo ke la tren LAN
SAI_GOC = math.radians(0.3)       # Gazebo toi dich trong chung nay (PGS vong ~0.006 do)
VE_0 = math.radians(0.5)
CHO_DI = 6.0                      # s: lenh 2 s + vong P cua gz_ros2_control bam theo


class Kiem(Node):
    def __init__(self):
        super().__init__('kiem_cong_lenh')
        self.q, self.sim, self.tcp = {}, None, None
        self.create_subscription(JointState, '/joint_states', self._q, 10)
        self.create_subscription(Clock, '/clock', self._dong_ho, 10)
        self.create_subscription(PointStamped, '/tcp_pose', self._tcp, 10)
        self.pub = self.create_publisher(JointTrajectory, cl.TOPIC_VAO, 10)

    def _q(self, m):
        if m.header.frame_id == KHUNG_GAZEBO:
            self.q.update(zip(m.name, m.position))

    def _dong_ho(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9

    def _tcp(self, m):
        self.tcp = np.array([m.point.x, m.point.y, m.point.z])

    def cho(self, giay, xong=lambda: False):
        het = time.time() + giay
        while time.time() < het and not xong():
            rclpy.spin_once(self, timeout_sec=0.05)


def lenh(q, giay=2.0):
    m = JointTrajectory()
    m.joint_names = list(q)
    d = JointTrajectoryPoint()
    d.positions = [float(v) for v in q.values()]
    d.time_from_start = Duration(sec=int(giay), nanosec=int(round((giay % 1) * 1e9)))
    m.points = [d]
    return m


def main():
    rclpy.init()
    n = Kiem()
    mh = cl.MoHinh.tu_goi()
    ten = sorted(mh.gioi_han)
    loi = []

    def kiem(dat, chu):
        print('  %s %s' % ('OK  ' if dat else 'FAIL', chu))
        sys.stdout.flush()
        if not dat:
            loi.append(chu)

    # doi ca cong_lenh da nghe TOPIC_VAO: gui truoc luc DDS noi xong la mat lenh
    n.cho(90, lambda: all(t in n.q for t in ten) and n.sim is not None
          and n.tcp is not None and n.pub.get_subscription_count() > 0)
    kiem(all(t in n.q for t in ten), '/joint_states du %d khop' % len(ten))
    kiem(n.pub.get_subscription_count() > 0, 'cong_lenh dang nghe %s' % cl.TOPIC_VAO)
    kiem(n.tcp is not None, '/tcp_pose co du lieu')
    if loi:
        sys.exit(1)
    n.cho(2)
    tcp_base = n.tcp.copy()

    def chay(q, chu):
        m = lenh(q)
        du_kien, _ = cl.loc_lenh(mh, m)
        dich = dict(zip(du_kien.joint_names, du_kien.points[-1].positions))
        n.pub.publish(m)
        n.cho(CHO_DI)
        lech = max(abs(n.q[t] - dich[t]) for t in ten)
        kiem(lech < SAI_GOC, '%s: toi dung dich cong lenh (lech %.3f do)' % (chu, math.degrees(lech)))
        return dich

    def ve_0(chu):
        n.pub.publish(lenh({t: 0.0 for t in ten}))
        n.cho(CHO_DI)
        xa = max(abs(n.q[t]) for t in ten)
        kiem(xa < VE_0, '%s -> ve 0 duoc, khong ket (xa nhat %.3f do)' % (chu, math.degrees(xa)))

    for t in ten:
        lo, hi = mh.gioi_han[t]
        for dich, bien in ((hi + 0.5, hi), (lo - 0.5, lo)):
            chu = '%s = %+.1f do' % (t, math.degrees(dich))
            ra = chay({k: (dich if k == t else 0.0) for k in ten}, chu)
            kiem(ra[t] == bien and all(ra[k] == 0.0 for k in ten if k != t),
                 '%s: cong kep dung %+.1f do, khop khac giu 0 (doc %+.2f do)'
                 % (chu, math.degrees(bien), math.degrees(n.q[t])))
            ve_0(chu)

    q_truoc, sim0 = {t: n.q[t] for t in ten}, n.sim
    nan = {t: 0.3 for t in ten}
    nan[ten[1]] = float('nan')
    n.pub.publish(lenh(nan))
    n.cho(CHO_DI)
    xe = max(abs(n.q[t] - q_truoc[t]) for t in ten)
    kiem(xe < SAI_GOC, 'lenh co NaN bi BO: tay dung yen (xe dich %.3f do)' % math.degrees(xe))
    kiem(n.sim - sim0 > 3.0, 'Gazebo van chay sau lenh NaN (sim tang %.1f s)' % (n.sim - sim0))
    q = {t: 0.0 for t in ten}
    q[ten[0]] = 0.3
    chay(q, 'lenh binh thuong ngay sau lenh NaN')
    print('SO LIEU sau NaN: q = %s do  tcp = %s m'
          % ([round(math.degrees(n.q[t]), 2) for t in ten], [round(float(v), 4) for v in n.tcp]))
    ve_0('sau NaN')
    lech = float(np.linalg.norm(n.tcp - tcp_base)) * 1000
    kiem(lech < 2.0, '/tcp_pose ve dung cho base (lech %.2f mm)' % lech)
    print('TAT CA DAT.' if not loi else 'HONG: %s' % loi)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if loi else 0)


if __name__ == '__main__':
    main()
