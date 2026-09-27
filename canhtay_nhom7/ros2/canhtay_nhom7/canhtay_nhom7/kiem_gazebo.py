"""Kiem canh tay nhom7 tren Gazebo THAT (chay SAU khi da launch gazebo.launch.py).
    ros2 run canhtay_nhom7 kiem_gazebo
In OK/FAIL tung buoc, thoat 0 neu dat het. Dong 'SO LIEU' dung cho CHUNG_MINH_TOPIC.md."""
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

KHOP = ['joint_%d' % i for i in range(1, 7)]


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

    with open(os.path.join(get_package_share_directory('canhtay_nhom7'), 'config', 'khop.json')) as f:
        tcp_cad = [v / 1000.0 for v in json.load(f)['tcp_mm']]
    n.cho(90, lambda: all(k in n.q for k in KHOP) and n.tcp is not None)
    kiem(all(k in n.q for k in KHOP), '/joint_states co du 6 khop')
    kiem(n.tcp is not None, '/tcp_pose co du lieu tu plugin Gazebo')
    if loi:
        sys.exit(1)
    n.cho(3)
    lech = math.dist(n.tcp, tcp_cad) * 1000
    print('SO LIEU base: q = %s  tcp = %s' % ([round(n.q[k], 4) for k in KHOP], [round(v, 5) for v in n.tcp]))
    kiem(lech < 2.0, 'tcp tai base trung CAD (lech %.2f mm)' % lech)
    q4 = n.q['joint_4']
    n.gui(KHOP[:4], [0, 0, 0, -0.3])
    n.cho(5)
    kiem(abs(n.q['joint_4'] - q4) < 0.02, 'lenh chi 4 ten bi controller tu choi (khop 4 dung yen)')
    tcp0 = n.tcp
    n.gui(KHOP, [0, 0, 0, -0.5, 0, 0])
    n.cho(10)
    kiem(abs(n.q['joint_4'] + 0.5) < 0.05, 'khop 4 toi -0.5 rad (%.3f)' % n.q['joint_4'])
    kiem(abs(n.q['joint_5']) < 0.02 and abs(n.q['joint_6']) < 0.02,
         'khop 5, 6 van o 0 (%.4f, %.4f)' % (n.q['joint_5'], n.q['joint_6']))
    doi = math.dist(n.tcp, tcp0) * 1000
    print('SO LIEU joint_4=-0.5: q = %s  tcp = %s' % ([round(n.q[k], 4) for k in KHOP], [round(v, 5) for v in n.tcp]))
    kiem(doi > 5.0, 'tcp doi theo khop 4 (%.1f mm)' % doi)
    n.gui(KHOP, [0] * 6)
    n.cho(6)
    print('TAT CA DAT.' if not loi else 'HONG: %s' % loi)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if loi else 0)


if __name__ == '__main__':
    main()
