"""
BANG CHINH TUNG KHOP (tkinter) + O HIEN TOA DO DIEM CUOI tool0.

Keo slider mot khop -> gui JointTrajectory 1 diem du ca 5 khop toi
/arm_controller/joint_trajectory -> robot trong Gazebo chay that (co vat ly).
O toa do hien VI TRI DO DUOC, khong phai vi tri mong muon: doc /joint_states do
joint_state_broadcaster phat, chay FK giai tich (dong_hoc_v2.fk) roi lay cot dich [:3, 3].
Vi vay khi dang chay, so trong o chay dan toi gia tri moi (do tre cua bo dieu khien).

LUU Y ve so khop: chuoi dong hoc toi tool0 chi co 5 khop joint_1..joint_5.
  - joint_2 KHOA CUNG = 0 (GIOI_HAN[1] = (0, 0)) -> slider de disabled, keo khong duoc.
  - joint_5 la roll quanh chinh truc dung cu -> keo no KHONG doi X/Y/Z (dung vat ly, khong phai loi).
  - joint_6 la gripper, controller rieng, ngoai chuoi toi tool0 -> khong co trong bang nay.

Chay:  ros2 launch canhtay_arm gazebo.launch.py                              # terminal 1
       ros2 run canhtay_arm bang_khop --ros-args -p use_sim_time:=true       # terminal 2
Tham so: thoi_gian (giay de toi goc moi, mac dinh 0.5).
"""
import tkinter as tk

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from canhtay_arm.dong_hoc_v2 import fk, GIOI_HAN, TEN_KHOP
from canhtay_arm.ik_node import tao_trajectory

R2D = 180.0 / np.pi
D2R = np.pi / 180.0
NHIP_MS = 50            # chu ky vong nhip GUI (ms) -> toi da 20 lenh/giay xuong controller
BUOC_DO = 1.0           # moi lan bam mui ten: 1 do


def gioi_han_do(j):
    """Gioi han khop j (0..4) doi tu radian (GIOI_HAN) ra do."""
    lo, hi = GIOI_HAN[j]
    return lo * R2D, hi * R2D


def kep_do(j, goc_do):
    """Kep goc (do) vao trong gioi han cua khop j - dung khi nguoi dung GO so vao o nhap."""
    lo, hi = gioi_han_do(j)
    return float(min(max(float(goc_do), lo), hi))


def chuoi_diem_cuoi(q5):
    """Chuoi hien thi toa do tool0 (CM) ung voi 5 goc khop q5 (rad).
    FK tra ve met -> nhan 100. 2 chu so thap phan = 0.1 mm, du min cho moi thao tac tay."""
    p = fk(q5)[:3, 3] * 100.0
    return f'X = {p[0]:+7.2f}   Y = {p[1]:+7.2f}   Z = {p[2]:+7.2f}   (cm)'


class BangKhop(Node):
    """Phan ROS cua bang: gui goc khop xuong arm_controller, doc goc that tu /joint_states."""

    def __init__(self):
        super().__init__('bang_khop')
        self.declare_parameter('thoi_gian', 0.5)
        self.q_do = np.zeros(5)        # goc DO DUOC (rad), cap nhat tu /joint_states
        self.co_do = False             # da nhan duoc ban tin /joint_states nao chua
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint, 10)
        self.get_logger().info('bang_khop san sang - keo slider de dieu khien Gazebo')

    def cb_joint(self, msg):
        for ten, goc in zip(msg.name, msg.position):
            if ten in TEN_KHOP:
                self.q_do[TEN_KHOP.index(ten)] = goc
                self.co_do = True

    def gui_lenh(self, q5):
        """Gui 1 diem JointTrajectory (du ca 5 khop - arm_controller khong nhan thieu khop)."""
        t = self.get_parameter('thoi_gian').value
        self.pub.publish(tao_trajectory([q5], [t]))


class GiaoDien:
    """Cua so tkinter: 5 hang slider + o toa do diem cuoi. Chay ROS bang vong nhip after()."""

    def __init__(self, node, root):
        self.node = node
        self.root = root
        self.bien = []          # tk.DoubleVar cho tung khop, don vi DO
        self.thanh = []         # tk.Scale tuong ung
        self.nut = []           # (nut giam, nut tang) cho tung khop
        self.da_dong_bo = False

        root.title('Bang chinh tung khop - canh tay v2')
        khung = tk.Frame(root, padx=12, pady=10)
        khung.pack(fill='both', expand=True)

        tk.Label(khung, text=f'Keo slider, bam mui ten (+-{BUOC_DO:g} do), hoac go so roi Enter',
                 fg='#444').grid(row=0, column=0, columnspan=6, sticky='w', pady=(0, 8))

        for j, ten in enumerate(TEN_KHOP):
            lo, hi = gioi_han_do(j)
            khoa = (hi - lo) < 1e-9                     # joint_2: dai bang 0 -> khoa cung
            var = tk.DoubleVar(value=0.0)
            self.bien.append(var)

            tk.Label(khung, text=f'q{j + 1}  {ten}', width=14, anchor='w').grid(row=j + 1, column=0, sticky='w')
            thanh = tk.Scale(khung, from_=lo, to=hi, resolution=0.5, orient='horizontal',
                             length=300, variable=var, showvalue=False,
                             state=('disabled' if khoa else 'normal'))
            thanh.grid(row=j + 1, column=1, padx=6)
            self.thanh.append(thanh)

            trang_thai = 'disabled' if khoa else 'normal'
            nut_giam = tk.Button(khung, text='\u25c0', width=2, state=trang_thai, repeatdelay=400, repeatinterval=90,
                                 command=lambda jj=j: self.buoc(jj, -1))
            nut_giam.grid(row=j + 1, column=2, padx=(6, 1))

            o_nhap = tk.Entry(khung, width=8, justify='right', textvariable=var, state=trang_thai)
            o_nhap.grid(row=j + 1, column=3)
            o_nhap.bind('<Return>', lambda _e, jj=j: self.khi_go_so(jj))

            nut_tang = tk.Button(khung, text='\u25b6', width=2, state=trang_thai, repeatdelay=400, repeatinterval=90,
                                 command=lambda jj=j: self.buoc(jj, +1))
            nut_tang.grid(row=j + 1, column=4, padx=(1, 0))
            self.nut.append((nut_giam, nut_tang))

            chu_thich = 'KHOA = 0' if khoa else f'do   ({lo:.0f} .. {hi:.0f})'
            tk.Label(khung, text=chu_thich, fg=('#b00' if khoa else '#444'),
                     anchor='w', width=20).grid(row=j + 1, column=5, sticky='w', padx=(6, 0))

        tk.Frame(khung, height=2, bg='#ccc').grid(row=6, column=0, columnspan=6, sticky='ew', pady=10)
        tk.Label(khung, text='DIEM CUOI (tool0), don vi CM - do duoc tu /joint_states:',
                 font=('TkDefaultFont', 10, 'bold')).grid(row=7, column=0, columnspan=6, sticky='w')
        self.o_toa_do = tk.Label(khung, text='(dang cho /joint_states ...)', font=('TkFixedFont', 12),
                                 fg='#060', anchor='w')
        self.o_toa_do.grid(row=8, column=0, columnspan=6, sticky='w', pady=(4, 0))

        self.q_gui = self.q_lenh()      # = 0 -> khoi dong KHONG gui lenh nao, tay dung yen

    def q_lenh(self):
        """5 goc dang dat tren slider, doi ra radian."""
        q = np.zeros(5)
        for j, var in enumerate(self.bien):
            try:
                q[j] = kep_do(j, var.get()) * D2R
            except tk.TclError:         # dang go do dang (vd moi go dau '-') -> giu goc do duoc
                q[j] = self.node.q_do[j]
        return q

    def buoc(self, j, dau):
        """Bam mui ten: doi goc khop j di dau * BUOC_DO (do), kep trong GIOI_HAN.
        Khop khoa cung (dai gioi han = 0) thi kep_do() tra ve 0 nen khong nhuc nhich."""
        try:
            v = self.bien[j].get()
        except tk.TclError:                      # dang go do dang -> lay goc do duoc lam moc
            v = self.node.q_do[j] * R2D
        self.bien[j].set(round(kep_do(j, v + dau * BUOC_DO), 1))

    def khi_go_so(self, j):
        """Nguoi dung go so vao o nhap roi Enter -> kep vao gioi han."""
        try:
            v = self.bien[j].get()
        except tk.TclError:
            v = self.node.q_do[j] * R2D
        self.bien[j].set(round(kep_do(j, v), 1))

    def dong_bo_lan_dau(self):
        """Lan dau nhan duoc /joint_states: keo slider ve dung tu the that cua robot,
        va coi nhu da gui lenh do -> nhip se khong day robot di dau ca."""
        if self.da_dong_bo or not self.node.co_do:
            return
        for j, var in enumerate(self.bien):
            var.set(round(kep_do(j, self.node.q_do[j] * R2D), 1))
        self.q_gui = self.q_lenh()
        self.da_dong_bo = True

    def nhip(self):
        """Mot nhip 50 ms: quay ROS, gui lenh neu slider vua doi, cap nhat o toa do."""
        rclpy.spin_once(self.node, timeout_sec=0)
        self.dong_bo_lan_dau()

        q = self.q_lenh()
        if np.any(np.abs(q - self.q_gui) > 1e-6):
            self.node.gui_lenh(q)
            self.q_gui = q

        if self.node.co_do:
            self.o_toa_do.config(text=chuoi_diem_cuoi(self.node.q_do))
        else:
            self.o_toa_do.config(text='(chua co /joint_states - da chay gazebo.launch.py chua?)')

        self.root.after(NHIP_MS, self.nhip)


def main():
    rclpy.init()
    node = BangKhop()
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
