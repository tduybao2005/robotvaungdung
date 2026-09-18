"""
BANG CHINH TUNG KHOP cho ban MESH (canhtay.urdf.xacro).

Khac bang_khop.py: file kia gan chat vao bang DH 5 khop cua ban hinh khoi. Bang nay DOC
THANG ten khop + gioi han TU URDF, nen doi mo hinh khong phai sua code. No cung hien
DO RONG XUNG tuong ung moi khop - lay tu canhtay_moi/robot_that/xung_base.json, chinh la file
ma canhtay_moi/robot_that/bang_xung.py ghi ra khi ban do xung base tren robot that.

Keo thanh truot -> gui JointTrajectory toi /arm_controller (khop 1..5) va
/gripper_controller (khop 6). Cot "do duoc" doc tu /joint_states.

Chay:  ros2 launch canhtay_kit gazebo.launch.py           # da tu mo bang nay
       ros2 run canhtay_kit bang_khop --ros-args -p use_sim_time:=true
Tham so ROS:
       thoi_gian     (giay de toi goc moi, mac dinh 0.5)
       duong_xung    (duong file xung_base.json; de trong = canhtay_moi/robot_that/)
"""
import math
import os
import tkinter as tk
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_kit import xung as xg
from canhtay_kit.tu_the import BASE, DUOI_THANG

R2D = 180.0 / math.pi
NHIP_MS = 50
KHOP_TAY = ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5')
KHOP_KIM = ('joint_6',)



def doc_khop_tu_urdf():
    """[(ten, lower, upper)] cac khop revolute, theo dung thu tu trong URDF."""
    import xacro
    duong = os.path.join(get_package_share_directory('canhtay_kit'),
                         'urdf', 'canhtay.urdf.xacro')
    goc = ET.fromstring(xacro.process_file(duong).toxml())
    ra = []
    for j in goc.findall('joint'):
        if j.get('type') != 'revolute':
            continue
        gh = j.find('limit')
        ra.append((j.get('name'), float(gh.get('lower')), float(gh.get('upper'))))
    return ra


class NutBam(Node):
    def __init__(self, khop):
        super().__init__('bang_khop_kit')
        self.declare_parameter('thoi_gian', 0.5)
        self.declare_parameter('duong_xung', '')
        self.khop = khop
        self.q_do = {}
        self.pub = {
            'tay': self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10),
            'kim': self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10),
        }
        self.create_subscription(JointState, '/joint_states', self._nhan, 10)
        duong = self.get_parameter('duong_xung').value or None
        self.base = xg.doc_base(duong)

    def _nhan(self, msg):
        for ten, vt in zip(msg.name, msg.position):
            self.q_do[ten] = vt

    def gui(self, goc):
        """goc = {ten_khop: rad}. Gui 1 diem cho moi controller."""
        t = float(self.get_parameter('thoi_gian').value)
        for nhom, tens in (('tay', KHOP_TAY), ('kim', KHOP_KIM)):
            ten_co = [x for x in tens if x in goc]
            if not ten_co:
                continue
            msg = JointTrajectory()
            msg.joint_names = list(ten_co)
            d = JointTrajectoryPoint()
            d.positions = [goc[x] for x in ten_co]
            d.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            msg.points = [d]
            self.pub[nhom].publish(msg)


class GiaoDien:
    def __init__(self, node, root):
        self.node, self.root = node, root
        root.title('Bang chinh khop - canh tay kit (mesh)')
        self.bien, self.o_do, self.o_xung = {}, {}, {}

        tk.Label(root, text='khop', width=9, anchor='w').grid(row=0, column=0, padx=4)
        tk.Label(root, text='goc dat (do)', width=26).grid(row=0, column=1)
        tk.Label(root, text='do duoc', width=10).grid(row=0, column=2)
        tk.Label(root, text='xung (us)', width=12).grid(row=0, column=3)

        for i, (ten, lo, hi) in enumerate(node.khop, start=1):
            tk.Label(root, text=ten, anchor='w', width=9).grid(row=i, column=0, padx=4)
            v = tk.DoubleVar(value=BASE.get(ten, 0.0))
            self.bien[ten] = v
            tk.Scale(root, from_=lo * R2D, to=hi * R2D, resolution=0.5, length=260,
                     orient=tk.HORIZONTAL, variable=v, showvalue=True).grid(row=i, column=1)
            self.o_do[ten] = tk.Label(root, text='--', width=10)
            self.o_do[ten].grid(row=i, column=2)
            self.o_xung[ten] = tk.Label(root, text='--', width=12)
            self.o_xung[ten].grid(row=i, column=3)

        n = len(node.khop) + 1
        tk.Button(root, text='VE BASE', command=self.ve_base, bg='#060', fg='white',
                  font=('TkDefaultFont', 10, 'bold')).grid(row=n, column=0, pady=6)
        tk.Button(root, text='Duoi thang ngang', command=self.duoi_thang,
                  fg='#0050b0').grid(row=n, column=1, pady=6)
        tk.Button(root, text='Ve 0 het', command=self.ve_khong).grid(row=n, column=2, pady=6)
        self.o_tin = tk.Label(root, text='', anchor='w', justify='left')
        self.o_tin.grid(row=n + 1, column=0, columnspan=4, sticky='w', padx=4)
        thieu = xg.thieu_khop(node.base, len(node.khop))
        chua_he_so = xg.thieu_he_so(node.base, len(node.khop))
        if thieu:
            self.o_tin.config(text='Chua co xung base cho khop %s - chay robot_that/bang_xung.py de do.'
                                   % ', '.join(str(k) for k in thieu), fg='#b03000')
        elif chua_he_so:
            self.o_tin.config(
                text='Khop %s chua do he so us/do nen cot xung de trong. Cac khop khac da co so that.'
                     % ', '.join(str(k) for k in chua_he_so), fg='#a06000')
        self.da_gui = None

    def ve_khong(self):
        for v in self.bien.values():
            v.set(0.0)

    def ve_base(self):
        """Ve DIEM BASE - tu the ung voi xung base cua robot that."""
        for ten, v in self.bien.items():
            v.set(BASE.get(ten, 0.0))

    def duoi_thang(self):
        """Ve tu the duoi thang ngang - de so voi robot that tai diem base."""
        for ten, v in self.bien.items():
            v.set(DUOI_THANG.get(ten, 0.0))

    def goc_dat(self):
        return {ten: self.bien[ten].get() / R2D for ten, _, _ in self.node.khop}

    def nhip(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        g = self.goc_dat()
        if self.da_gui is None or any(abs(g[k] - self.da_gui[k]) > 1e-6 for k in g):
            self.node.gui(g)
            self.da_gui = dict(g)
        for i, (ten, _, _) in enumerate(self.node.khop, start=1):
            do = self.node.q_do.get(ten)
            self.o_do[ten].config(text='--' if do is None else '%.1f' % (do * R2D))
            us = xg.goc_sang_xung(g[ten], self.node.base.get(i), BASE.get(ten, 0.0))
            self.o_xung[ten].config(text='chua do' if us is None else '%.0f' % us)
        if not self.node.q_do and not self.o_tin.cget('text'):
            self.o_tin.config(text='(chua co /joint_states - da chay gazebo_kit.launch.py chua?)')
        self.root.after(NHIP_MS, self.nhip)


def main():
    rclpy.init()
    node = NutBam(doc_khop_tu_urdf())
    root = tk.Tk()
    gd = GiaoDien(node, root)
    try:
        gd.nhip()
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
