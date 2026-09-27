"""Kiem CONG LENH tren Gazebo THAT - chay SAU gazebo.launch.py cua cung goi:

    ros2 run <goi> kiem_cong_lenh

In OK/FAIL tung buoc, thoat 0 neu dat het (~3 phut). Dong 'SO LIEU' ghi lai cho tai lieu.
1. Tung khop, ca hai phia: lenh VUOT gioi han 0.5 rad -> Gazebo toi dung dich cong lenh cho
   (gioi han, hoac cho dung tren san neu san chan truoc), roi VE 0 duoc - khong ket.
2. Mot tu the dam sau xuong san (chon trong mo hinh, hat giong co dinh) -> tay dung cach mat
   0..BIEN_SAN + 1 mm, Gazebo van chay (/clock tang), roi ve 0 va /tcp_pose ve dung cho cu.

BAN SAO Y HET giua canhtay_nhom7 va canhtay_kit - xem docstring cong_lenh.py.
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
        if m.header.frame_id == cl.KHUNG_GAZEBO:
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


def tu_the_dam_san(mh, ten):
    """Tu the ngau nhien (hat giong co dinh) cua 4 khop dau, lun >= 5 cm xuong thot/san."""
    rng = np.random.default_rng(7)
    for _ in range(20000):
        q = {t: (rng.uniform(*mh.gioi_han[t]) if i < 4 else 0.0) for i, t in enumerate(ten)}
        if mh.khoang_ho(q) < -0.05:
            return q
    raise RuntimeError('khong tim duoc tu the dam san - mo hinh/world doi?')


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
        du_kien, _ = cl.loc_lenh(mh, m, dict(n.q))
        dich = dict(zip(du_kien.joint_names, du_kien.points[-1].positions))
        n.pub.publish(m)
        n.cho(CHO_DI)
        lech = max(abs(n.q[t] - dich[t]) for t in ten)
        kiem(lech < SAI_GOC, '%s: toi dung dich cong lenh (lech %.3f do)' % (chu, math.degrees(lech)))
        return {t: n.q[t] for t in ten}

    def ve_0(chu):
        n.pub.publish(lenh({t: 0.0 for t in ten}))
        n.cho(CHO_DI)
        xa = max(abs(n.q[t]) for t in ten)
        kiem(xa < VE_0, '%s -> ve 0 duoc, khong ket (xa nhat %.3f do)' % (chu, math.degrees(xa)))

    for t in ten:
        lo, hi = mh.gioi_han[t]
        for dich in (hi + 0.5, lo - 0.5):
            chu = '%s = %+.1f do' % (t, math.degrees(dich))
            chay({k: (dich if k == t else 0.0) for k in ten}, chu)
            ve_0(chu)

    q_san = tu_the_dam_san(mh, ten)
    chu = 'dam san %s do' % [round(math.degrees(v), 1) for v in q_san.values()]
    sim0 = n.sim
    q_do = chay(q_san, chu)
    ho = mh.khoang_ho(q_do)
    kiem(-0.0005 <= ho <= cl.BIEN_SAN + 0.001, '%s: dung cach mat %.2f mm' % (chu, ho * 1000))
    kiem(n.sim - sim0 > 3.0, 'Gazebo van chay (sim tang %.1f s)' % (n.sim - sim0))
    print('SO LIEU dung san: q = %s do  tcp = %s m'
          % ([round(math.degrees(v), 2) for v in q_do.values()], [round(float(v), 4) for v in n.tcp]))
    ve_0(chu)
    lech = float(np.linalg.norm(n.tcp - tcp_base)) * 1000
    kiem(lech < 2.0, '/tcp_pose ve dung cho base (lech %.2f mm)' % lech)
    print('TAT CA DAT.' if not loi else 'HONG: %s' % loi)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if loi else 0)


if __name__ == '__main__':
    main()
