"""Kiem ct3_robot_2 tren Gazebo THAT (chay SAU gazebo.launch.py):  ros2 run ct3_robot_2 kiem_gazebo
In OK/FAIL tung buoc, thoat 0 neu dat het. Dong 'SO LIEU' chep vao CHUNG_MINH_TOPIC.md.
Theo canhtay_nhom7/kiem_gazebo.py; danh sach khop + diem cuoi doc tu config/khop.json (khong go tay).
Doi cong_lenh nghe xong moi gui (gui truoc luc DDS noi la mat lenh)."""
import json
import math
import os
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

GOI = 'ct3_robot_2'


class Kiem(Node):
    def __init__(self):
        super().__init__('kiem_gazebo')
        self.q, self.tcp = {}, None
        self.create_subscription(JointState, '/joint_states', self._q, 10)
        self.create_subscription(PointStamped, '/tcp_pose', self._tcp, 10)
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

    def _q(self, m):
        if m.header.frame_id == 'base_link':          # bo ke la tren mang LAN
            self.q.update(zip(m.name, m.position))

    def _tcp(self, m):
        self.tcp = (m.point.x, m.point.y, m.point.z)

    def cho(self, giay, xong=lambda: False):
        het = time.time() + giay
        while time.time() < het and not xong():
            rclpy.spin_once(self, timeout_sec=0.1)

    def gui(self, ten, goc, giay=2):
        m = JointTrajectory()
        m.joint_names = list(ten)
        d = JointTrajectoryPoint()
        d.positions = [float(x) for x in goc]
        d.time_from_start = Duration(sec=giay)
        m.points = [d]
        self.pub.publish(m)


def main():
    rclpy.init()
    n = Kiem()
    loi = []

    def kiem(dat, ten):
        print('  %s %s' % ('OK  ' if dat else 'FAIL', ten))
        sys.stdout.flush()
        if not dat:
            loi.append(ten)

    with open(os.path.join(get_package_share_directory(GOI), 'config', 'khop.json')) as f:
        kj = json.load(f)
    KHOP = kj['khop']
    tcp_step = [v / 1000.0 for v in kj['tcp_mm']]
    n.cho(90, lambda: all(k in n.q for k in KHOP) and n.tcp is not None and n.pub.get_subscription_count() > 0)
    kiem(all(k in n.q for k in KHOP), '/joint_states co du %d khop' % len(KHOP))
    kiem(n.tcp is not None, '/tcp_pose co du lieu tu plugin Gazebo')
    kiem(n.pub.get_subscription_count() > 0, 'cong_lenh dang nghe /arm_controller/joint_trajectory')
    if loi:
        sys.exit(1)
    n.cho(3)
    lech = math.dist(n.tcp, tcp_step) * 1000
    print('SO LIEU base: q = %s  tcp = %s' % ([round(n.q[k], 4) for k in KHOP], [round(v, 5) for v in n.tcp]))
    kiem(lech < 2.0, 'tcp tai base trung diem cuoi do tren STEP (lech %.2f mm)' % lech)
    q2 = n.q['joint_2']
    n.gui(KHOP[:-1], [(-0.3 if k == 'joint_2' else 0.0) for k in KHOP[:-1]])
    n.cho(5)
    kiem(abs(n.q['joint_2'] - q2) < 0.02, 'lenh thieu %s bi controller tu choi (joint_2 dung yen)' % KHOP[-1])
    tcp0 = n.tcp
    n.gui(KHOP, [(-0.5 if k == 'joint_2' else 0.0) for k in KHOP])
    n.cho(10)
    kiem(abs(n.q['joint_2'] + 0.5) < 0.05, 'joint_2 toi -0.5 rad (%.3f)' % n.q['joint_2'])
    kiem(all(abs(n.q[k]) < 0.02 for k in KHOP if k != 'joint_2'), 'cac khop khac van o 0')
    doi = math.dist(n.tcp, tcp0) * 1000
    print('SO LIEU joint_2=-0.5: q = %s  tcp = %s' % ([round(n.q[k], 4) for k in KHOP], [round(v, 5) for v in n.tcp]))
    kiem(doi > 5.0, 'tcp doi theo joint_2 (%.1f mm)' % doi)
    n.gui(KHOP, [0.0] * len(KHOP))
    n.cho(6)
    print('TAT CA DAT.' if not loi else 'HONG: %s' % loi)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if loi else 0)


if __name__ == '__main__':
    main()
