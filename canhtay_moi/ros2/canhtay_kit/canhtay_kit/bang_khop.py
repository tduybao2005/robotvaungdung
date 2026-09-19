"""
BANG CHINH TUNG KHOP cho Gazebo - dieu khien bang GOC (do / radian), khong phai xung.

Doc ten khop + gioi han THANG TU URDF nen doi mo hinh khong phai sua code. Moi hang co:

    ten khop | o NHAP goc | -10 -1 +1 +10 | goc Gazebo doc ve | xung servo tuong ung

va duoi cung la TOA DO DIEM CHAP HANH CUOI (TCP) - ca toa do DAT lan toa do Gazebo
DANG O. Day chinh la con so de doi chieu voi robot that: dat cung mot bo goc len hai
ben roi xem dau kim co toi cung mot cho khong.

Cot xung lay he so tu canhtay_moi/robot_that/xung_base.json - CHUNG file voi
canhtay_moi/robot_that/bang_xung.py, nen hai bang khong bao gio lech nhau.

KHONG con thanh truot: keo truot khong dat duoc goc chan phuong (10.0 do), ma bai toan
o day la go dung mot con so roi so sanh sim voi that.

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

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_kit import dong_hoc as dh
from canhtay_kit import xung as xg
from canhtay_kit.tu_the import BASE, TU_THE_KIEM

R2D = 180.0 / math.pi
NHIP_MS = 50
KHOP_TAY = ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5')
KHOP_KIM = ('joint_6',)

# Buoc cua 4 nut +/- theo tung don vi. User yeu cau -10 -1 +1 +10 cho DO; quy sang radian
# thi 1 do = 0.01745 rad nen lay buoc tron 0.01 / 0.1 cho de go.
BUOC = {'do': (1.0, 10.0), 'rad': (0.01, 0.1)}
NHAN_BUOC = {'do': ('-10', '-1', '+1', '+10'),
             'rad': ('-0.1', '-0.01', '+0.01', '+0.1')}
HE_SO = {'do': R2D, 'rad': 1.0}          # rad (nguon su that) -> don vi dang hien
DINH_DANG = {'do': '%.2f', 'rad': '%.4f'}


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
        self.khop_dh = dh.doc_khop()          # doc 1 lan, dung lai moi nhip cho nhe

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
        root.title('Bang chinh khop - canh tay kit (goc do/rad + toa do dau kim)')
        self.don_vi = tk.StringVar(value='do')
        self.goc = {ten: BASE.get(ten, 0.0) / R2D for ten, _, _ in node.khop}   # rad
        # Khop 5 (roll quanh truc dung cu) va khop 6 (dong/mo kim) user chot KHONG dung -
        # khoa hang cua chung lai de khong lo go nham roi lech voi robot that.
        self.co_dinh = {'joint_%d' % k
                        for k in xg.khop_co_dinh(node.base, len(node.khop))}
        self.o_nhap, self.van, self.o_do, self.o_xung, self.nut_buoc = {}, {}, {}, {}, {}

        khung = tk.Frame(root, padx=10, pady=8)
        khung.pack(fill='both', expand=True)

        for cot, (chu, rong) in enumerate((('khop', 9), ('goc dat', 11), ('', 4), ('', 4),
                                           ('', 4), ('', 4), ('Gazebo do ve', 13),
                                           ('xung (us)', 11))):
            tk.Label(khung, text=chu, width=rong,
                     anchor='w' if cot == 0 else 'center').grid(row=0, column=cot, padx=1)

        for i, (ten, lo, hi) in enumerate(node.khop, start=1):
            tk.Label(khung, text=ten, anchor='w', width=9).grid(row=i, column=0, padx=(0, 4))
            v = tk.StringVar()
            self.van[ten] = v
            khoa = ten in self.co_dinh
            o = tk.Entry(khung, textvariable=v, width=11, justify='right',
                         font=('TkFixedFont', 11),
                         state='disabled' if khoa else 'normal',
                         disabledbackground='#e8e8e8', disabledforeground='#888')
            o.grid(row=i, column=1, padx=2)
            o.bind('<Return>', lambda e, t=ten: self.nhap_xong(t))
            o.bind('<KP_Enter>', lambda e, t=ten: self.nhap_xong(t))
            o.bind('<FocusOut>', lambda e, t=ten: self.nhap_xong(t))
            self.o_nhap[ten] = o

            nut = []
            if khoa:
                tk.Label(khung, text='CO DINH', fg='#888', width=18
                         ).grid(row=i, column=2, columnspan=4)
            else:
                for cot, chi_so in ((2, 0), (3, 1), (4, 2), (5, 3)):
                    b = tk.Button(khung, width=4, padx=0,
                                  command=lambda t=ten, k=chi_so: self.buoc(t, k))
                    b.grid(row=i, column=cot, padx=1)
                    nut.append(b)
            self.nut_buoc[ten] = nut

            self.o_do[ten] = tk.Label(khung, text='--', width=13, relief='sunken')
            self.o_do[ten].grid(row=i, column=6, padx=(6, 2))
            self.o_xung[ten] = tk.Label(khung, text='--', width=11, relief='sunken')
            self.o_xung[ten].grid(row=i, column=7, padx=2)

        n = len(node.khop) + 1
        kdv = tk.Frame(khung)
        kdv.grid(row=n, column=0, columnspan=8, sticky='w', pady=(8, 2))
        tk.Label(kdv, text='Don vi goc:').pack(side='left', padx=(0, 6))
        for gt, chu in (('do', 'Do'), ('rad', 'Radian')):
            tk.Radiobutton(kdv, text=chu, variable=self.don_vi, value=gt,
                           command=self.doi_don_vi).pack(side='left')
        tk.Label(kdv, text='   (go so roi bam Enter)', fg='#666').pack(side='left')

        ktcp = tk.LabelFrame(khung, text='Diem chap hanh cuoi - TCP (trung diem 2 dau ham kim)',
                             padx=8, pady=5)
        ktcp.grid(row=n + 1, column=0, columnspan=8, sticky='ew', pady=(6, 4))
        tk.Label(ktcp, text='goc DAT   ->', anchor='w').grid(row=0, column=0, sticky='w')
        self.o_tcp_dat = tk.Label(ktcp, text='--', font=('TkFixedFont', 11), anchor='w')
        self.o_tcp_dat.grid(row=0, column=1, sticky='w', padx=6)
        tk.Label(ktcp, text='Gazebo do ve ->', anchor='w').grid(row=1, column=0, sticky='w')
        self.o_tcp_do = tk.Label(ktcp, text='--', font=('TkFixedFont', 11), anchor='w',
                                 fg='#0050b0')
        self.o_tcp_do.grid(row=1, column=1, sticky='w', padx=6)
        tk.Label(ktcp, fg='#666', anchor='w', justify='left',
                 text='x, y, z la TOA DO tren ba truc - KHONG phai khoang cach. Muon biet '
                      'dau kim xa goc bao nhieu thi xem hai so trong ngoac.\n'
                      'Goc toa do = truc khop 1 cat MAT TREN thot. Do ngoai doi: trung diem '
                      'hai dau ham kim.').grid(row=2, column=0, columnspan=2, sticky='w',
                                               pady=(4, 0))

        # Da BO hai nut cu: "Duoi thang ngang" dat khop 2 = +90 do, NGOAI tam that (+21.1)
        # nen chi bi kep lai thanh mot tu the vo nghia; con "Ve 0 het" thi y het VE BASE,
        # vi tu 19/09 base CHINH LA q = 0.
        knut = tk.Frame(khung)
        knut.grid(row=n + 2, column=0, columnspan=8, sticky='ew', pady=(4, 2))
        tk.Button(knut, text='VE BASE', command=self.ve_base, bg='#060', fg='white',
                  font=('TkDefaultFont', 10, 'bold')).pack(side='left', padx=(0, 8))
        tk.Button(knut, text='< Tu the kiem', command=lambda: self.doi_tu_the(-1)
                  ).pack(side='left')
        tk.Button(knut, text='Tu the kiem >', command=lambda: self.doi_tu_the(1)
                  ).pack(side='left', padx=(2, 8))
        self.i_kiem = -1
        self.o_kiem = tk.Label(knut, text='(chua chon tu the kiem nao)', fg='#0050b0',
                               anchor='w')
        self.o_kiem.pack(side='left', fill='x', expand=True)

        self.o_tin = tk.Label(khung, text='', anchor='w', justify='left', wraplength=680)
        self.o_tin.grid(row=n + 3, column=0, columnspan=8, sticky='w', pady=(4, 0))
        self.bao_thieu_so()
        self.da_gui = None
        self.doi_don_vi()

    # ---------------- trang thai ----------------

    def bao_thieu_so(self):
        n = len(self.node.khop)
        thieu = xg.thieu_khop(self.node.base, n)
        chua = xg.thieu_he_so(self.node.base, n)
        khoa = xg.khop_co_dinh(self.node.base, n)
        if thieu:
            self.o_tin.config(fg='#b03000',
                              text='Chua co xung base cho khop %s - chay robot_that/bang_xung.py de do.'
                                   % ', '.join(str(k) for k in thieu))
        elif chua:
            self.o_tin.config(fg='#a06000',
                              text='Khop %s chua do he so us/do nen cot xung de trong. '
                                   'Cac khop khac da co so DO DUOC.'
                                   % ', '.join(str(k) for k in chua))
        elif khoa:
            self.o_tin.config(fg='#555',
                              text='Khop %s CO DINH tai base (user chot khong dung) - da khoa. '
                                   'Toa do dau kim chi phu thuoc %d khop con lai.'
                                   % (', '.join(str(k) for k in khoa), n - len(khoa)))

    # ---------------- doi qua lai don vi ----------------

    def _hien(self, ten):
        """Do lai chu trong o nhap tu goc that (rad)."""
        dv = self.don_vi.get()
        self.van[ten].set(DINH_DANG[dv] % (self.goc[ten] * HE_SO[dv]))

    def doi_don_vi(self):
        dv = self.don_vi.get()
        for ten, _, _ in self.node.khop:
            for nut, chu in zip(self.nut_buoc[ten], NHAN_BUOC[dv]):
                nut.config(text=chu)
            self._hien(ten)

    def _gioi_han(self, ten):
        for t, lo, hi in self.node.khop:
            if t == ten:
                return lo, hi
        return -math.pi, math.pi

    def _dat(self, ten, goc_rad):
        """Dat goc (rad), kep vao gioi han URDF va ve lai o nhap.

        Khop co dinh thi bo qua moi yeu cau doi - no phai o base, khong thi Gazebo va
        robot that lech nhau ma khong ai thay.
        """
        if ten in self.co_dinh:
            self.goc[ten] = BASE.get(ten, 0.0) / R2D
            self._hien(ten)
            return
        lo, hi = self._gioi_han(ten)
        kep = min(max(goc_rad, lo), hi)
        if abs(kep - goc_rad) > 1e-9:
            self.o_tin.config(fg='#a06000',
                              text='%s: %.2f do NGOAI tam that (%.1f .. %.1f do) - da kep lai.'
                                   % (ten, goc_rad * R2D, lo * R2D, hi * R2D))
        self.goc[ten] = kep
        self._hien(ten)

    # ---------------- thao tac ----------------

    def nhap_xong(self, ten):
        """Doc o nhap. Go bay thi tra lai so cu chu khong nem loi ra man hinh."""
        try:
            gt = float(self.van[ten].get().strip().replace(',', '.'))
        except ValueError:
            self._hien(ten)
            return
        self._dat(ten, gt / HE_SO[self.don_vi.get()])

    def buoc(self, ten, chi_so):
        """chi_so 0..3 ung voi 4 nut: -lon, -nho, +nho, +lon (theo don vi dang chon)."""
        nho, lon = BUOC[self.don_vi.get()]
        self._dat(ten, self.goc[ten] + (-lon, -nho, nho, lon)[chi_so]
                  / HE_SO[self.don_vi.get()])

    def _ve_tu_the(self, bang):
        for ten, _, _ in self.node.khop:
            self._dat(ten, bang.get(ten, 0.0) / R2D)

    def ve_khong(self):
        self._ve_tu_the({})

    def ve_base(self):
        self._ve_tu_the(BASE)
        self.i_kiem = -1
        self.o_kiem.config(text='(chua chon tu the kiem nao)')

    def doi_tu_the(self, buoc):
        """Chay vong qua bo tu the kiem - dung bo voi canhtay_moi/robot_that/doi_chieu.md."""
        self.i_kiem = (self.i_kiem + buoc) % len(TU_THE_KIEM)
        ten, goc = TU_THE_KIEM[self.i_kiem]
        self._ve_tu_the(goc)
        self.o_kiem.config(text='%d/%d  %s' % (self.i_kiem + 1, len(TU_THE_KIEM), ten))

    # ---------------- nhip ----------------

    def _vec(self, lay):
        """[q1..q6] rad tu mot ham tra goc theo ten khop; None neu thieu khop nao."""
        ra = []
        for i in range(1, dh.SO_KHOP + 1):
            g = lay('joint_%d' % i)
            if g is None:
                return None
            ra.append(g)
        return np.array(ra)

    def _chu_tcp(self, q):
        """Toa do TCP + hai khoang cach.

        Khoang cach de canh toa do vi da co lan nham: nhin thay y = -18.6 roi tuong dau
        kim chi cach goc 18 mm, trong khi no dang chia ra 297 mm theo truc x. x, y, z la
        toa do tren ba truc chu khong phai khoang cach.
        """
        p = dh.tcp(q, self.node.khop_dh) * 1000.0
        return ('x %+8.1f   y %+8.1f   z %+8.1f   mm     (ngang %.1f | xa goc %.1f)'
                % (p[0], p[1], p[2], math.hypot(p[0], p[1]), float(np.linalg.norm(p))))

    def nhip(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        g = dict(self.goc)
        if self.da_gui is None or any(abs(g[k] - self.da_gui[k]) > 1e-9 for k in g):
            self.node.gui(g)
            self.da_gui = dict(g)

        for i, (ten, _, _) in enumerate(self.node.khop, start=1):
            do = self.node.q_do.get(ten)
            self.o_do[ten].config(text='--' if do is None else
                                  ('%+8.2f do' % (do * R2D) if self.don_vi.get() == 'do'
                                   else '%+8.4f rad' % do))
            us = xg.goc_sang_xung(g[ten], self.node.base.get(i), BASE.get(ten, 0.0))
            self.o_xung[ten].config(text='chua do' if us is None else '%.0f' % us)

        q_dat = self._vec(lambda t: g.get(t))
        if q_dat is not None:
            self.o_tcp_dat.config(text=self._chu_tcp(q_dat))
        q_thuc = self._vec(lambda t: self.node.q_do.get(t))
        if q_thuc is None:
            self.o_tcp_do.config(text='(chua co /joint_states)')
        else:
            self.o_tcp_do.config(text=self._chu_tcp(q_thuc))

        if not self.node.q_do and not self.o_tin.cget('text'):
            self.o_tin.config(text='(chua co /joint_states - da chay gazebo.launch.py chua?)')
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
