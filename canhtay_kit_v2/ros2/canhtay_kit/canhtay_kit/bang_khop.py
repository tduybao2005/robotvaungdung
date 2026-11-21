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
       khung_gazebo  (frame_id cua joint_state_broadcaster, mac dinh 'base_link' - bang
                      chi nghe ban tin /joint_states mang dung frame_id nay, xem _nhan)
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
KHOP_TAY = ('joint_1', 'joint_2', 'joint_3', 'joint_4')
# joint_5, joint_6: khoa MEM - user chot khong dung, KHONG dua vao ten_co trong gui() de
# khong bao gio chu dong gui lenh cho chung. Van nam trong arm_controller.joints (xem
# controllers.yaml) de Gazebo tiep tuc giu vi tri chu dong (thu bo hoan toan lam khop troi
# theo dong luc hoc - da kiem chung that 23/09/2026). allow_partial_joints_goal=true nen
# gui() bo qua duoc ca hai ma khong bi controller tu choi goal.
KHOP_KIM = ('joint_5', 'joint_6')

# Buoc cua 4 nut +/- theo tung don vi. User yeu cau -10 -1 +1 +10 cho DO; quy sang radian
# thi 1 do = 0.01745 rad nen lay buoc tron 0.01 / 0.1 cho de go.
BUOC = {'do': (1.0, 10.0), 'rad': (0.01, 0.1)}
NHAN_BUOC = {'do': ('-10', '-1', '+1', '+10'),
             'rad': ('-0.1', '-0.01', '+0.01', '+0.1')}
HE_SO = {'do': R2D, 'rad': 1.0}          # rad (nguon su that) -> don vi dang hien
DINH_DANG = {'do': '%.2f', 'rad': '%.4f'}


# Hai ham duoi day co BAN SAO Y HET trong canhtay_moi/robot_that/bang_xung.py (bang robot
# that). Sua ben nay thi sua luon ben kia, khong thi hai bang cho ra hai con so khac nhau
# va het doi chieu duoc sim voi that.

def chot_luoi(gia_tri, luoi):
    """Keo `gia_tri` ve boi gan nhat cua `luoi`. Dung cho 4 nut +/-.

    Ben bang that, nguon su that la XUNG (1 do khop 2 = 12.0807 us) nen goc gan nhu khong
    bao gio tron; ben nay goc tron san nhung van phai chot y het de hai bang khong lech
    nhau khi user go qua lai.
    """
    return round(gia_tri / luoi) * luoi


def so_gon(mau, gia_tri):
    """In so roi cat duoi '.00' thua: -10.00 -> '-10', con -10.016 van ra '-10.02'.

    Cat chu khong lam tron: so le THAT phai con thay duoc, khong duoc giau thanh so nguyen.

    In ra ma TOAN SO 0 thi in lai tu 0.0 duong, de khong lot ra '-0'. Do la dau am cua mot
    so BANG KHONG sau khi lam tron: khop 1 trong Gazebo dao trong -2.4e-18 .. +1.1e-18 rad
    (nhieu so cua bo giai, nho hon 1 dem PCA9685 khoang 10^15 lan) nhung du de LAT DAU
    ~98 lan moi giay -> o "Gazebo do ve" nhay '-0' <-> '+0', nhin nhu bang bi giat. Cac
    khop khac dung yen o mot so khac 0 (joint_2 = -6.6e-11) nen dau on, khong giat.
    """
    def cat(x):
        chu = mau % x
        return chu.rstrip('0').rstrip('.') if '.' in chu else chu

    chu = cat(gia_tri)
    return cat(0.0) if chu.lstrip('+-').strip('0.') == '' else chu


# frame_id ma joint_state_broadcaster cua Gazebo gan vao moi ban tin /joint_states. Doi
# chieu bang:  ros2 param get /joint_state_broadcaster frame_id
# Dung lam CHU KY de bo qua nhung ai khac cung phat len topic nay - xem _nhan().
KHUNG_GAZEBO = 'base_link'


def doc_khop_tu_urdf():
    """[(ten, lower, upper)] cac khop revolute, theo DUNG GOC URDF (khong doi dau).

    Bang nay CO CHU DICH hien dung goc URDF nhu topic that gui/nhan - khong con lop
    "GOC NGUOI DUNG" (dh.DAU) de tranh nham lan giua GUI va CLI: so tren bang phai
    GIONG HET so gui qua `ros2 topic pub`/doc tu `ros2 topic echo /joint_states`.
    Vi vay voi joint_2,3,4 (DAU = -1 trong dong_hoc.py), muon NANG TAY LEN phai nhap
    SO AM - dung ban chat cua URDF/topic, khong phai "+" = len nhu truoc.
    """
    import xacro
    duong = os.path.join(get_package_share_directory('canhtay_kit'),
                         'urdf', 'canhtay.urdf.xacro')
    goc = ET.fromstring(xacro.process_file(duong).toxml())
    ra = []
    for j in goc.findall('joint'):
        if j.get('type') != 'revolute':
            continue
        gh = j.find('limit')
        lo, hi = float(gh.get('lower')), float(gh.get('upper'))
        ra.append((j.get('name'), lo, hi))
    return ra


class NutBam(Node):
    def __init__(self, khop):
        super().__init__('bang_khop_kit')
        self.declare_parameter('thoi_gian', 0.5)
        self.declare_parameter('duong_xung', '')
        self.declare_parameter('khung_gazebo', KHUNG_GAZEBO)
        self.khung_gazebo = self.get_parameter('khung_gazebo').value
        self.khop = khop
        self.q_do = {}
        self.so_la = 0            # so ban tin /joint_states KHONG phai cua Gazebo
        self.khung_la = set()     # frame_id cua nhung nguoi phat la - de bao len bang
        # Khop 5, 6 khoa MEM: van nam trong arm_controller (Gazebo can chu dong giu vi
        # tri, bo command_interface lam khop troi - da kiem chung that 23/09/2026) nhung
        # gui() luon gui gia tri 0.0 cho chung, khong con gripper_controller rieng nua.
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self._nhan, 10)
        duong = self.get_parameter('duong_xung').value or None
        self.base = xg.doc_base(duong)
        self.khop_dh = dh.doc_khop()          # doc 1 lan, dung lai moi nhip cho nhe

    def _nhan(self, msg):
        """CHI nhan ban tin cua joint_state_broadcaster - xem test_bang_khop.py.

        /joint_states la topic AI CUNG PHAT LEN DUOC. Hai nguon hay chen vao:
          - `rviz.launch.py` chay kem: no bat joint_state_publisher_gui, phat goc cua
            thanh truot RViz chu khong phai goc trong Gazebo.
          - Mot MAY KHAC cung mang: ROS mac dinh khong dat ROS_DOMAIN_ID va
            ROS_AUTOMATIC_DISCOVERY_RANGE = SUBNET nen ca subnet chung mot do thi.
        Ban tin cua ho de frame_id rong, con Gazebo luon gan 'base_link'.

        KHONG loc im lang: dem lai de nhip() bao len bang, khong thi lan sau lai mat
        ca buoi mo xem tai sao so nhay lung tung.
        """
        if msg.header.frame_id != self.khung_gazebo:
            self.so_la += 1
            self.khung_la.add(msg.header.frame_id or '(rong)')
            return
        for ten, vt in zip(msg.name, msg.position):
            # Bang nay dung THANG GOC URDF - khong doi dau, dung y het so tren /joint_states.
            self.q_do[ten] = vt

    def gui(self, goc):
        """goc = {ten_khop: rad} theo DUNG GOC URDF. Gui 1 diem toi arm_controller.

        Gui DU ca KHOP_TAY va KHOP_KIM (6 ten) moi lan - arm_controller.joints can du
        6, khong dung allow_partial_joints_goal. joint_5/6 (KHOP_KIM) khoa o base trong
        `goc` (xem GiaoDien._dat: khop trong self.co_dinh luon ep ve BASE = 0.0) nen
        luon gui dung 0.0 cho chung.
        """
        t = float(self.get_parameter('thoi_gian').value)
        ten_co = [x for x in KHOP_TAY + KHOP_KIM if x in goc]
        if not ten_co:
            return
        msg = JointTrajectory()
        msg.joint_names = list(ten_co)
        d = JointTrajectoryPoint()
        # goc da la GOC URDF - gui thang, khong con doi dau (xem doc_khop_tu_urdf).
        d.positions = [goc[x] for x in ten_co]
        d.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        msg.points = [d]
        self.pub.publish(msg)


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

        # Hang canh bao RIENG cho ke la tren /joint_states (xem NutBam._nhan). Khong
        # dung chung o_tin vi o kia con phai bao kep gioi han va thieu so xung - de len
        # nhau thi mat canh bao. De trong thi hang nay khong chiem cho.
        self.o_la = tk.Label(khung, text='', anchor='w', justify='left', wraplength=680,
                             fg='#b03000')
        self.o_la.grid(row=n + 4, column=0, columnspan=8, sticky='w')
        self.so_la_da_hien = 0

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
        """Do lai chu trong o nhap tu goc that (rad). Cat duoi '.00' thua - xem so_gon."""
        dv = self.don_vi.get()
        self.van[ten].set(so_gon(DINH_DANG[dv], self.goc[ten] * HE_SO[dv]))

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
        """chi_so 0..3 ung voi 4 nut: -lon, -nho, +nho, +lon (theo don vi dang chon).

        CA BON nut deu chot ve luoi cua buoc nho truoc khi cong, y het bang robot that
        (canhtay_moi/robot_that/bang_xung.py): Do -> so nguyen do, Radian -> boi cua 0.01.
        Dang o goc le thi nut keo ve luoi luon, vi du -10.016 bam '+10' ra dung 0.
        """
        dv = self.don_vi.get()
        nho, lon = BUOC[dv]
        tren_luoi = chot_luoi(self.goc[ten] * HE_SO[dv], nho)
        self._dat(ten, (tren_luoi + (-lon, -nho, nho, lon)[chi_so]) / HE_SO[dv])

    def _ve_tu_the(self, bang):
        """bang (BASE/TU_THE_KIEM) noi GOC NGUOI DUNG (do, '+' = nang tay len) - bang
        chinh khop gio dung GOC URDF nen phai doi qua dh.DAU truoc khi dat."""
        for i, (ten, _, _) in enumerate(self.node.khop, start=1):
            self._dat(ten, (bang.get(ten, 0.0) / R2D) * dh.DAU[i - 1])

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

        q la GOC URDF (nhu tren bang) - dh.tcp() can GOC NGUOI DUNG nen doi qua dh.tu_urdf.
        """
        p = dh.tcp(dh.tu_urdf(q)) * 1000.0
        return ('x %8s   y %8s   z %8s   mm     (ngang %s | xa goc %s)'
                % (so_gon('%+.1f', p[0]), so_gon('%+.1f', p[1]), so_gon('%+.1f', p[2]),
                   so_gon('%.1f', math.hypot(p[0], p[1])),
                   so_gon('%.1f', float(np.linalg.norm(p)))))

    def nhip(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        g = dict(self.goc)
        if self.da_gui is None or any(abs(g[k] - self.da_gui[k]) > 1e-9 for k in g):
            self.node.gui(g)
            self.da_gui = dict(g)

        for i, (ten, _, _) in enumerate(self.node.khop, start=1):
            do = self.node.q_do.get(ten)
            self.o_do[ten].config(text='--' if do is None else
                                  ('%8s do' % so_gon('%+.2f', do * R2D)
                                   if self.don_vi.get() == 'do'
                                   else '%8s rad' % so_gon('%+.4f', do)))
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

        if self.node.so_la != self.so_la_da_hien:
            self.so_la_da_hien = self.node.so_la
            self.o_la.config(
                text='CO NGUOI KHAC CUNG PHAT /joint_states (frame_id: %s) - da BO QUA '
                     '%d ban tin. Dang chay rviz.launch.py kem thi tat di (dung '
                     'gazebo.launch.py rviz:=true). Khong phai thi la may khac cung mang: '
                     'dat ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST roi bat lai.'
                     % (', '.join(sorted(self.node.khung_la)), self.node.so_la))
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
