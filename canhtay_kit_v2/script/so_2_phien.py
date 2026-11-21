"""Gui 1 loat lenh; moi lenh CHO TAY DUNG YEN roi ghi q (/joint_states), diem cuoi PosePublisher
poses[0] (vi tri + huong), /tcp_pose. So voi dong hoc cua goi GOC tinh tai DUNG q do.
Chay tren ca 2 phien (goc / v2) - chay_so_sanh.sh goi. Ghi them danh sach topic (-t), ten frame TF
va so phan tu PoseArray de so topic giu nguyen.

KHOI PHUC tu phien 17772b70 (29/09/2026, scratchpad da mat), them 04/10/2026: 2 tu the co trong luc,
topic/frame/so_pose, JSON dang dict."""
import importlib.util
import json
import subprocess
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped, PoseArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# dong_hoc cua goi GOC (doc URDF goc canh file do) - khong phai ban dang source
_sp = importlib.util.spec_from_file_location(
    'dh_goc', '/home/ncd/learnspaces/robot/canhtay_moi/ros2/canhtay_kit/canhtay_kit/dong_hoc.py')
dh = importlib.util.module_from_spec(_sp)
_sp.loader.exec_module(dh)
# GHIM URDF goc: dh.khung() mac dinh doc URDF cua goi 'canhtay_kit' DANG SOURCE (phien B = v2, he link
# moi) -> ghep voi DIEM_TCP he cu ra lech 136.3 mm (bat 04/10/2026). _MAC_DINH = URDF canh dong_hoc.py goc.
KHOP_GOC = dh.doc_khop(dh._MAC_DINH)

TEN = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
TU_THE = [[0.0] * 6, [0.3, -0.2, -0.3, 0.0, 0.0, 0.0], [-0.5, 0.25, -0.4, 0.4, -0.3, 0.2],
          [0.8, 0.1, -0.6, -0.5, 0.6, -0.4],
          [0.0, 1.2, -1.4, 0.6, 0.0, 0.0], [-0.9, 0.4, -0.2, -0.8, 1.0, 0.5],   # co trong luc (04/10)
          [0.0] * 6]


def quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return np.array([x, y, z, w])


def goc_q(a, b):
    return np.degrees(2 * np.arccos(min(1.0, abs(float(np.dot(a, b))))))


class N(Node):
    def __init__(s):
        super().__init__('so_2_phien')
        s.q = s.v = s.p = s.o = s.t = None
        s.so_pose = None
        s.create_subscription(JointState, '/joint_states', s.cb_q, 10)
        s.create_subscription(PoseArray, '/model/canhtay_kit/pose', s.cb_p, 10)
        s.create_subscription(PointStamped, '/tcp_pose', s.cb_t, 10)
        s.pub = s.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

    def cb_q(s, m):
        d = dict(zip(m.name, m.position))
        s.q = np.array([d[k] for k in TEN])
        dv = dict(zip(m.name, m.velocity)) if len(m.velocity) == len(m.name) else {}
        s.v = np.array([dv.get(k, 0.0) for k in TEN])

    def cb_t(s, m):
        s.t = np.array([m.point.x, m.point.y, m.point.z])

    def cb_p(s, m):
        s.so_pose = len(m.poses)
        if m.poses:
            a = m.poses[0]
            s.p = np.array([a.position.x, a.position.y, a.position.z])
            s.o = np.array([a.orientation.x, a.orientation.y, a.orientation.z, a.orientation.w])


def cho(n, giay):
    t = time.time()
    while time.time() - t < giay:
        rclpy.spin_once(n, timeout_sec=0.05)


def cho_dung_yen(n, toi_da=90):
    """Cho toi khi q khong doi qua 1e-5 rad trong 2 giay lien tiep."""
    t, q0, t0 = time.time(), None, time.time()
    while time.time() - t < toi_da:
        cho(n, 0.25)
        if q0 is None or np.abs(n.q - q0).max() > 1e-5:
            q0, t0 = n.q.copy(), time.time()
        elif time.time() - t0 > 2.0:
            return True
    return False


rclpy.init()
n = N()
t = time.time()
while (n.q is None or n.p is None or n.t is None) and time.time() - t < 90:
    rclpy.spin_once(n, timeout_sec=0.1)
if n.q is None or n.p is None or n.t is None:
    print('THIEU TOPIC', n.q is None, n.p is None, n.t is None)
    sys.exit(1)
while n.pub.get_subscription_count() == 0 and time.time() - t < 90:
    cho(n, 0.2)
cho_dung_yen(n)
# topic + frame: --spin-time 3 de discovery (khong daemon) thay du topic, khong phu thuoc may nhanh/cham
topic = subprocess.run(['ros2', 'topic', 'list', '-t', '--no-daemon', '--spin-time', '3'],
                       capture_output=True, text=True).stdout.split('\n')
topic = [x for x in topic if x.strip()]
khung = set()
n.create_subscription(TFMessage, '/tf', lambda m: khung.update(t.child_frame_id for t in m.transforms), 10)
n.create_subscription(TFMessage, '/tf_static', lambda m: khung.update(t.child_frame_id for t in m.transforms),
                      QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
cho(n, 3.0)
kq = []
for lenh in TU_THE:
    m = JointTrajectory()
    m.joint_names = TEN
    m.points = [JointTrajectoryPoint(positions=lenh, time_from_start=Duration(sec=2))]
    n.pub.publish(m)
    cho(n, 1.0)
    dung = cho_dung_yen(n)
    q = n.q.copy()
    qu = dh.tu_urdf(q)                              # goc nguoi dung, nhu tcp_pose.py
    P, RL, _ = dh.khung(qu, KHOP_GOC)
    tcp_goc = P[5] + RL[5] @ dh.DIEM_TCP            # dong hoc goi GOC (URDF goc)
    o_goc = quat(RL[5])                             # tcp_joint goc: rpy = 0 so voi link_6 goc
    r = {'lenh': lenh, 'q': q.tolist(), 'dung_yen': dung,
         'loi_vi_tri_mm': float(np.linalg.norm(n.p - tcp_goc) * 1000),
         'loi_huong_do': float(goc_q(n.o, o_goc)),
         'loi_tcp_pose_mm': float(np.linalg.norm(n.t - dh.tcp(qu)) * 1000),
         'pose_p': n.p.tolist()}
    kq.append(r)
    print('lenh %-36s dung_yen=%s q=%s | PosePublisher lech dong hoc goc: %.4f mm, huong %.4f do | /tcp_pose lech: %.4f mm'
          % (lenh, dung, np.round(q, 4).tolist(), r['loi_vi_tri_mm'], r['loi_huong_do'], r['loi_tcp_pose_mm']))
print('%d topic, %d frame TF, PoseArray %s phan tu' % (len(topic), len(khung), n.so_pose))
json.dump({'topic': sorted(topic), 'khung': sorted(khung), 'so_pose': n.so_pose, 'tu_the': kq},
          open(sys.argv[1], 'w'), indent=1)
