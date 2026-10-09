"""
Dong hoc nguoc GIAI TICH canhtay_nhom7: viet chu "TDBAO" (font Arial) len mat z = 0. Toa do chu KHAI BAO SAN
trong toa_do_tdbao.py (96 manh Bezier lay tu font 1 lan); file nay chi: lay diem tren phuong trinh -> IK -> gui
-> CHO TAY DUNG -> doc /tcp_pose -> ve -> manh sau.

Chay (cung ROS_DOMAIN_ID voi canhtay_nhom7 - mac dinh 2; lenh day du: CHAY_2_TERMINAL.md):
    python3 dong_hoc_nguoc.py                 # gui tung manh, in 1 dong / manh ra terminal
    python3 dong_hoc_nguoc.py --ve            # nhu tren + cua so matplotlib 3D (xem_3d.py), keo chuot de xoay
    python3 dong_hoc_nguoc.py --chi-tinh      # chi tinh IK + in tom tat, khong can Gazebo
    python3 dong_hoc_nguoc.py --chi-tinh --ve # xem que canh tay di qua cuoi tung manh, khong can Gazebo

Cac buoc (moi buoc la 1 khoi "BUOC n" ben duoi):
  1. BANG DH kieu DHViz (Modified DH / Craig) -> dong hoc thuan (FK).
  2. DONG HOC NGUOC GIAI TICH 1 diem: (x, y, z) + goc but phi = q2 + q3 + q4 -> q1..q4 bang cong thuc dong
     (khop 5 = khop 6 = 0 nhu quy uoc gui lenh). Giai chi tiet tung buoc: GIAI_IK_TUNG_BUOC.md.
  3. DUONG BUT tu bang khai bao: 96 manh viet + ha but / nhac but / di tren cao -> 125 manh.
  4. LAY DIEM cach <= 0.5 mm tren phuong trinh moi manh + IK tung diem -> 126 lenh (lenh 0 = ve diem dau).
     Tinh HET truoc khi gui: co diem ngoai tam thi bao loi, khong gui gi.
  5. GAZEBO: gui 1 lenh (1 manh) vao /arm_controller/joint_trajectory, nghe /tcp_pose toi khi tay DUNG.
  6. VONG CHINH: gui -> dung -> doc vet -> in + ve -> lenh sau.
Don vi: mm, rad (bang DH ghi do cho de doc). Goc gui di = goc URDF = goc trong bang DH.
"""
import argparse
import math
import os
import sys
import threading
import time

import numpy as np

import toa_do_tdbao

# ---------------------------------------------------------------------------
#  BANG DH KIEU DHViz (Modified DH / Craig) cua canhtay_nhom7
# ---------------------------------------------------------------------------
#   i-1_T_i = Rx(alpha_{i-1}) . Tx(a_{i-1}) . Rz(theta_i) . Tz(d_i),    theta_i = q_i + theta_lech_i
#   DHViz (dr-rodriguez-molina.com/dhviz) dung DUNG quy uoc nay, cot theo DUNG thu tu duoi day.
#
#  i | alpha(i-1) (do) | a(i-1) (mm) | d(i) (mm) | theta_lech(i) (do) | khop
# ---+-----------------+-------------+-----------+--------------------+---------------------------------
#  1 |        0        |    0        |  92.5970  |      0.000000      | joint_1 (de, quay quanh z)
#  2 |      -90        |   10.6250   |   0       |    -89.796704      | joint_2 (vai)
#  3 |        0        |   77.7865   |   0       |     -0.203296      | joint_3 (khuyu)
#  4 |        0        |  101.9860   |  15.5630  |     90.000000      | joint_4 (co tay gat len xuong)
#  5 |       90        |   27.2950   |  70.6860  |    -91.910309      | joint_5 (xoay kim)  - luon 0
#  6 |       90        |   13.0722   |   5.0468  |    100.490408      | joint_6 (servo kim) - luon 0
#  7 |        0        |   86.6229   |   0       |      0             | CO DINH: goc khung 7 = DIEM CUOI
#
# Khung 0 = base_link (goc = tam mat duoi de, z len). Khung i (1..6) nam TREN truc khop i, cung chieu <axis> URDF.
# Truc z5 = huong kim (q = 0: chia thang len). Go vao DHViz: bang_dhviz() (met, radian, 6 chu so).
BANG_DH_DO = np.array([
    [0.0, 0.0, 92.5970, 0.000000],
    [-90.0, 10.6250, 0.0, -89.796704],
    [0.0, 77.7865, 0.0, -0.203296],
    [0.0, 101.9860, 15.5630, 90.000000],
    [90.0, 27.2950, 70.6860, -91.910309],
    [90.0, 13.0722, 5.0468, 100.490408],
    [0.0, 86.6229, 0.0, 0.0],
])
_AL = np.radians(BANG_DH_DO[:, 0])
_A = BANG_DH_DO[:, 1]
_D = BANG_DH_DO[:, 2]
_TH0 = np.radians(BANG_DH_DO[:, 3])

KHOP = ['joint_%d' % i for i in range(1, 7)]
GIOI_HAN = np.radians(88.0)       # URDF +-90 do; chua 2 do de cong_lenh khong phai kep (GIAI_IK_TUNG_BUOC.md muc 7)
GOC_BUT_DO = 151.0                # phi = q2 + q3 + q4 = goc but trong mat phang canh tay (180 = but thang dung)
GOC_BUT = math.radians(GOC_BUT_DO)
# phi = 151 do (do 09/10/2026 tren ca 2712 diem duong but): phi <= 147.5 -> q3 vuot 88 do; phi >= 152 -> goc chu T
# (225.0, 70.8) ngoai tam (khuyu phai duoi qua thang). 151: moi khop cach +-88 do >= 7.9 do, khuyu q3 >= 20.2 do.

Z_VIET, Z_NHAC = 0.0, 15.0        # mm: but cham mat / nhac but
V_VIET, V_HA, V_DI = 15.0, 15.0, 40.0    # mm/s: viet / ha-nhac but / di tren cao (giu nhu ban Bezier)
T_DAU = 3.0                       # s: lenh 0, tu tu the hien tai toi tren diem dau chu
BUOC_IK_MM = 0.5                  # 2 diem IK lien nhau cach <= 0.5 mm -> noi thang khop lech net <= 0.0015 mm
CUA_SO_DUNG_S = 0.1               # "tay dung" = moi mau /tcp_pose trong 0.1 s (gio sim) cuoi ...
DUNG_YEN_MM = 0.005               # ... nam trong hop canh <= 0.005 mm
CHO_TCP_S = 10.0                  # s: cho Gazebo (nguoi nghe lenh + mau /tcp_pose dau tien)
PHA_DI, PHA_HA, PHA_VIET, PHA_NHAC = 'di', 'ha', 'viet', 'nhac'   # 4 kieu manh cua duong but


# ===========================================================================
#  BUOC 1 - DONG HOC THUAN (FK) theo BANG DH
# ===========================================================================
def _A_dh(i, q):
    """Ma tran hang i+1 (Craig, nhu DHViz): Rx(alpha_{i-1}) Tx(a_{i-1}) Rz(theta_i) Tz(d_i), theta_i = _TH0[i] + q."""
    t = _TH0[i] + q
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(_AL[i]), np.sin(_AL[i])
    return np.array([[ct, -st, 0.0, _A[i]],
                     [st * ca, ct * ca, -sa, -sa * _D[i]],
                     [st * sa, ct * sa, ca, ca * _D[i]],
                     [0.0, 0.0, 0.0, 1.0]])


def khung_dh(q6):
    """8 khung 4x4 (mm): khung 0 (base_link), khung 1..6 (tren truc khop 1..6), khung 7 (diem cuoi)."""
    T = np.eye(4)
    ds = [T]
    for i, q in enumerate([*q6, 0.0]):                  # hang 7 co dinh: q = 0
        T = T @ _A_dh(i, q)
        ds.append(T)
    return ds


def diem_cuoi(q4):
    """Diem cuoi (mm) khi khop 1..4 = q4, khop 5 = khop 6 = 0."""
    return khung_dh([*q4, 0.0, 0.0])[7][:3, 3]


def bang_dhviz():
    """Bang DH de GO VAO DHViz: 7 hang [alpha(i-1) rad, a(i-1) m, d(i) m, theta(i) rad] (thu tu cot DHViz, q = 0),
    lam tron 6 chu so -> diem cuoi lech <= 0.001 mm (do 08/10/2026)."""
    B = BANG_DH_DO
    return np.column_stack([np.radians(B[:, 0]), B[:, 1] / 1000.0, B[:, 2] / 1000.0, np.radians(B[:, 3])]).round(6)


# ===========================================================================
#  BUOC 2 - DONG HOC NGUOC GIAI TICH cho 1 diem (giai chi tiet: GIAI_IK_TUNG_BUOC.md)
# ===========================================================================
#  Hang so lay THANG tu bang DH (khong go tay):
#    khop 5 = khop 6 = 0 -> 3 hang cuoi nhan lai thanh 1 ma tran CO DINH 4_T_7; cot 4 cua no = dau but trong khung 4.
T_4_7 = _A_dh(4, 0.0) @ _A_dh(5, 0.0) @ _A_dh(6, 0.0)
R_BUT = T_4_7[:3, 3]              # (rx, ry, rz) = (22.341, -155.861, 2.866) mm
D1, A1, A2, A3 = _D[0], _A[1], _A[2], _A[3]  # 92.597, 10.625, 77.7865, 101.986 mm
E = _D[3] + R_BUT[2]              # lech ngang khoi mat phang canh tay = d4 + rz = 18.429 mm
#  He phuong trinh (cot 4 cua ma tran cuoi 0_T_7, theta_i = q_i + theta_lech_i, phi = theta2 + theta3 + theta4):
#    x = cos(t1) (A1 + u) - sin(t1) E          u = A2 cos(t2) + A3 cos(t2+t3) + rx cos(phi) - ry sin(phi)
#    y = sin(t1) (A1 + u) + cos(t1) E          v = A2 sin(t2) + A3 sin(t2+t3) + rx sin(phi) + ry cos(phi)
#    z = D1 - v
#  Phuong trinh thu 4: phi = GOC_BUT (do nghieng cua but, hang 3 cua phan xoay 0_R_7 chi phu thuoc phi).


def dong_hoc_nguoc(p, phi=None):
    """Goc khop 1..4 (rad) dua diem cuoi (theo BANG DH) toi p = (x, y, z) mm voi goc but phi = q2 + q3 + q4 (rad,
    mac dinh GOC_BUT); khop 5 = khop 6 = 0. Cong thuc DONG, khong lap. He co 4 nghiem (+-rho x +-theta3): chon rho > 0 (voi ve phia
    truoc) va theta3 > 0 (khuyu q3 > 0). Diem ngoai tam / can khop vuot +-GIOI_HAN -> ValueError."""
    phi = GOC_BUT if phi is None else float(phi)
    x, y, z = (float(c) for c in p)
    # (1) theta1: binh phuong + cong 2 phuong trinh x, y -> (A1 + u)^2 = x^2 + y^2 - E^2 = rho^2
    rho2 = x * x + y * y - E * E
    if rho2 <= 0.0:
        raise ValueError('diem (%.1f, %.1f, %.1f) mm qua sat truc khop 1 (x^2 + y^2 <= E^2)' % (x, y, z))
    rho = math.sqrt(rho2)
    t1 = math.atan2(y, x) - math.atan2(E, rho)
    # (2) toa do trong mat phang canh tay: u nam ngang huong ra, v huong xuong
    u, v = rho - A1, D1 - z
    # (3) bot phan cua khau cuoi (dau but) - da biet vi phi da biet -> con lai bai toan 2 khau (A2, A3)
    wu = u - (R_BUT[0] * math.cos(phi) - R_BUT[1] * math.sin(phi))
    wv = v - (R_BUT[0] * math.sin(phi) + R_BUT[1] * math.cos(phi))
    # (4) theta3: binh phuong + cong -> wu^2 + wv^2 = A2^2 + A3^2 + 2 A2 A3 cos(theta3)
    c3 = (wu * wu + wv * wv - A2 * A2 - A3 * A3) / (2.0 * A2 * A3)
    if abs(c3) > 1.0:
        raise ValueError('diem (%.1f, %.1f, %.1f) mm ngoai tam canhtay_nhom7 voi goc but %.1f do (cos theta3 = %.4f)'
                         % (x, y, z, math.degrees(phi), c3))
    t3 = math.acos(c3)
    # (5) theta2: khai trien cos/sin(theta2 + theta3)
    t2 = math.atan2(wv, wu) - math.atan2(A3 * math.sin(t3), A2 + A3 * math.cos(t3))
    # (6) theta4 tu goc but
    t4 = phi - t2 - t3
    # (7) goc khop = theta - theta_lech, dua ve [-180, 180) do
    q = (np.array([t1, t2, t3, t4]) - _TH0[:4] + math.pi) % (2.0 * math.pi) - math.pi
    vuot = np.flatnonzero(np.abs(q) > GIOI_HAN)
    if len(vuot):
        raise ValueError('diem (%.1f, %.1f, %.1f) mm can khop %d = %.1f do, vuot +-%.0f do'
                         % (x, y, z, vuot[0] + 1, math.degrees(q[vuot[0]]), math.degrees(GIOI_HAN)))
    return q


# ===========================================================================
#  BUOC 3 - DUONG BUT tu BANG KHAI BAO (toa_do_tdbao.py)
# ===========================================================================
def bezier(C, s):
    """Diem tren duong Bezier bac n = len(C) - 1 tai tham so s (so hoac mang m gia tri trong 0..1):
        C(s) = sum_k comb(n, k) (1-s)^(n-k) s^k C[k]
    C: (n+1) x d diem dieu khien -> (m x d)."""
    C = np.asarray(C, float)
    n = len(C) - 1
    s = np.atleast_1d(np.asarray(s, float))[:, None]
    return sum(math.comb(n, k) * (1.0 - s) ** (n - k) * s ** k * C[k] for k in range(n + 1))


class Manh:
    """1 MANH cua duong but = 1 duong Bezier 3D (mm) tay di deu toc do v (mm/s).
      C       diem dieu khien (n+1) x 3: 2 diem = doan thang, 3 diem = cong bac 2
      vong    vong vien chu (1..10);  pha  PHA_DI / PHA_HA / PHA_VIET / PHA_NHAC"""

    def __init__(self, C, vong, pha, v):
        self.C = np.asarray(C, float)
        self.vong, self.pha, self.v = int(vong), pha, float(v)

    @property
    def bac(self):
        return len(self.C) - 1


def duong_but(chu=None):
    """Duong but = list Manh 3D noi tiep, tu bang khai bao (mac dinh toa_do_tdbao.CHU_TDBAO). Moi vong k:
        [di tren cao z = Z_NHAC tu tren dau vong truoc - vong 1 khong co] -> ha but thang dung -> cac manh vien
        (z = Z_VIET) -> nhac but thang dung (ve lai tren diem dau vong). TDBAO: 9 di + 10 ha + 96 viet + 10 nhac."""
    chu = toa_do_tdbao.CHU_TDBAO if chu is None else chu
    ra, tren = [], None
    for k, vong in enumerate(chu, 1):
        x0, y0 = vong[0][0]
        dau, xuong = (x0, y0, Z_NHAC), (x0, y0, Z_VIET)
        if tren is not None:
            ra.append(Manh([tren, dau], k, PHA_DI, V_DI))
        ra.append(Manh([dau, xuong], k, PHA_HA, V_HA))
        for C in vong:
            ra.append(Manh([(x, y, Z_VIET) for x, y in C], k, PHA_VIET, V_VIET))
        ra.append(Manh([xuong, dau], k, PHA_NHAC, V_HA))
        tren = dau
    return ra


# ===========================================================================
#  BUOC 4 - LAY DIEM TREN PHUONG TRINH + IK TUNG DIEM -> LENH
# ===========================================================================
def diem_tren_manh(C, buoc=BUOC_IK_MM):
    """(n+1) diem C(s), s chia deu n doan, 2 dau dung P0 / P_cuoi. n = ceil(bac * max_k |P_{k+1} - P_k| / buoc):
    |C'(s)| <= bac * max_k |P_{k+1} - P_k| nen 2 diem lien nhau cach <= buoc."""
    C = np.asarray(C, float)
    bac = len(C) - 1
    n = max(1, int(math.ceil(bac * np.linalg.norm(np.diff(C, axis=0), axis=1).max() / buoc)))
    P = bezier(C, np.linspace(0.0, 1.0, n + 1))
    P[0], P[-1] = C[0], C[-1]
    return P


class Lenh:
    """1 LENH gui vao Gazebo = 1 manh cua duong but (lenh 0: tu tu the hien tai ve tren diem dau chu).
      so            0..125
      manh          Manh (None voi lenh 0)
      P_dau         diem dau manh = cho tay dang dung (None voi lenh 0)
      P (m x 3 mm)  cac diem tay di qua, nam DUNG tren phuong trinh manh (khong gom P_dau); P[-1] = dich
      Q (m x 4 rad) IK giai tich cua tung diem P
      t (m,) s      time_from_start: |P[j] - P[j-1]| / v cong don (lenh 0: T_DAU)"""

    def __init__(self, so, manh, P_dau, P, Q, t):
        self.so, self.manh, self.P_dau = int(so), manh, None if P_dau is None else np.asarray(P_dau, float)
        self.P, self.Q, self.t = np.asarray(P, float), np.asarray(Q, float), np.asarray(t, float)

    @property
    def T(self):
        """Thoi gian lenh (s) = time_from_start cua diem cuoi."""
        return float(self.t[-1])

    def duong(self):
        """Duong mong muon cua lenh de ve / tinh sai so: P_dau + P (lenh 0: chi P)."""
        return self.P if self.P_dau is None else np.vstack([self.P_dau, self.P])


def tinh_ca_chu(manh=None, phi=None):
    """Lenh 0 (ve tren diem dau, T_DAU) + 1 lenh / manh: diem_tren_manh -> IK giai tich tung diem -> thoi diem.
    Tinh HET truoc khi gui: diem nao ngoai tam -> ValueError (khong gui gi)."""
    manh = duong_but() if manh is None else manh
    phi = GOC_BUT if phi is None else phi
    p0 = manh[0].C[0]
    ra = [Lenh(0, None, None, [p0], [dong_hoc_nguoc(p0, phi)], [T_DAU])]
    for k, m in enumerate(manh, 1):
        D = diem_tren_manh(m.C)
        Q = [dong_hoc_nguoc(p, phi) for p in D[1:]]
        t = np.cumsum(np.linalg.norm(np.diff(D, axis=0), axis=1)) / m.v
        ra.append(Lenh(k, m, D[0], D[1:], Q, t))
    return ra


def tao_lenh(Q, t):
    """1 ban tin JointTrajectory: du 6 ten khop, khop 5 = khop 6 = 0, CHI positions (controller noi thang trong
    khong gian khop giua 2 diem, toi diem cuoi thi dung), time_from_start = t (s)."""
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    m = JointTrajectory()
    m.joint_names = list(KHOP)
    for q, ti in zip(Q, t):
        d = JointTrajectoryPoint()
        d.positions = [float(x) for x in q] + [0.0, 0.0]
        giay = int(ti)
        d.time_from_start = Duration(sec=giay, nanosec=min(int(round((ti - giay) * 1e9)), 999999999))
        m.points.append(d)
    return m


# ===========================================================================
#  BUOC 5 - GAZEBO: GUI 1 LENH, CHO TAY DUNG, DOC VET /tcp_pose
# ===========================================================================
def da_dung(mau, t_gui, T, cua_so=CUA_SO_DUNG_S, dung_yen=DUNG_YEN_MM):
    """mau (n x 4): [stamp (s, GIO SIM cua Gazebo), x, y, z (mm)] theo thu tu nhan, mau[0] = mau cuoi TRUOC khi gui.
    Tay DA DUNG khi: mau moi nhat co stamp >= t_gui + T (lenh da chay het, tinh theo gio sim nen Gazebo cham hon
    thoi gian thuc van dung) VA co du cua_so giay mau, moi mau trong cua_so giay cuoi nam trong hop canh <= dung_yen."""
    mau = np.asarray(mau, float).reshape(-1, 4)
    if not len(mau) or mau[-1, 0] < t_gui + T or mau[0, 0] > mau[-1, 0] - cua_so:
        return False
    cuoi = mau[mau[:, 0] >= mau[-1, 0] - cua_so, 1:]
    return bool(np.ptp(cuoi, axis=0).max() <= dung_yen)


class KetNoiGazebo:
    """Publisher /arm_controller/joint_trajectory + nghe /tcp_pose (geometry_msgs/PointStamped, met, ~1000 Hz) o
    1 luong nen. rclpy chua init thi tu init, dong() tu shutdown."""

    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PointStamped
        from rclpy.executors import SingleThreadedExecutor
        from trajectory_msgs.msg import JointTrajectory
        self._tu_init = not rclpy.ok()
        if self._tu_init:
            rclpy.init()
        self.node = rclpy.create_node('dong_hoc_nguoc_giai_tich')
        self.pub = self.node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self._khoa = threading.Lock()
        self._mau = []                                   # [stamp s, x, y, z mm]
        self.node.create_subscription(PointStamped, '/tcp_pose', self._nhan, 1000)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self.node)
        self._luong = threading.Thread(target=self._ex.spin, daemon=True)
        self._luong.start()

    def _nhan(self, m):
        if m.header.frame_id == 'base_link':
            with self._khoa:
                self._mau.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                  m.point.x * 1000.0, m.point.y * 1000.0, m.point.z * 1000.0))

    def san_sang(self, cho_s=None):
        """Doi toi khi co nguoi nghe lenh (node cong_lenh) VA da co mau /tcp_pose. Tra None neu san sang, chuoi
        bao loi neu het cho_s giay (mac dinh CHO_TCP_S)."""
        het = time.monotonic() + (CHO_TCP_S if cho_s is None else cho_s)
        while time.monotonic() < het:
            with self._khoa:
                co_mau = bool(self._mau)
            if co_mau and self.pub.get_subscription_count() > 0:
                return None
            time.sleep(0.05)
        thieu = []
        if self.pub.get_subscription_count() == 0:
            thieu.append('khong ai nghe /arm_controller/joint_trajectory')
        with self._khoa:
            if not self._mau:
                thieu.append('chua nhan /tcp_pose')
        return '%s (ROS_DOMAIN_ID = %s - nhom7 la 2; Gazebo canhtay_nhom7 da chay?)' % (
            ', '.join(thieu), os.environ.get('ROS_DOMAIN_ID', '0'))

    def chay_lenh(self, lenh, cho=time.sleep):
        """Gui `lenh`, cho (goi cho(0.02) lien tuc - cua so 3D dung plt.pause de van xoay duoc) toi khi tay DUNG
        (da_dung), tra VET (n x 4: stamp s, x, y, z mm) tu mau cuoi truoc khi gui toi mau dung. Qua 10 s + 4 T
        (gio that) ma chua dung -> TimeoutError."""
        with self._khoa:
            self._mau = self._mau[-1:]                   # chi giu mau cuoi: cho tay dang dung truoc lenh
            t_gui = self._mau[0][0]
        self.pub.publish(tao_lenh(lenh.Q, lenh.t))
        het = time.monotonic() + 10.0 + 4.0 * lenh.T
        while True:
            with self._khoa:
                vet = np.array(self._mau, float)
            if da_dung(vet, t_gui, lenh.T):
                return vet
            if time.monotonic() > het:
                raise TimeoutError('lenh %d: sau %.0f s tay van chua dung (Gazebo con chay? /tcp_pose con phat?)'
                                   % (lenh.so, 10.0 + 4.0 * lenh.T))
            cho(0.02)

    def dong(self):
        import rclpy
        self._ex.shutdown()
        # rclpy Jazzy: Executor.shutdown() tra ve NGAY, luong spin con trong code C++ -> phai join truoc khi huy node,
        # khong thi Python thoat giua chung -> 'terminate called without an active exception' (ma 134, 06/10/2026).
        self._luong.join(timeout=5.0)
        self.node.destroy_node()
        if self._tu_init:
            rclpy.try_shutdown()


# ===========================================================================
#  BUOC 6 - SAI SO + CHU IN RA + VONG CHINH
# ===========================================================================
def chieu_len_doan(X, A, B):
    """Khoang cach (n x m) tu MOI diem X (n x 3) toi MOI doan A[m] -> B[m] (m x 3)."""
    X = np.atleast_2d(np.asarray(X, float))
    A, B = np.asarray(A, float), np.asarray(B, float)
    AB = B - A
    L2 = np.einsum('mk,mk->m', AB, AB)
    u = np.einsum('nmk,mk->nm', X[:, None, :] - A[None, :, :], AB) / np.where(L2 > 0, L2, 1.0)
    u = np.clip(np.where(L2 > 0, u, 0.0), 0.0, 1.0)
    return np.linalg.norm(X[:, None, :] - (A[None, :, :] + u[:, :, None] * AB[None, :, :]), axis=2)


def sai_so(lenh, vet):
    """(sai so diem dung, sai so vet) mm: |mau cuoi - dich| va khoang cach lon nhat tu moi mau cua vet toi duong cong
    MONG MUON cua manh (lay day 0.05 mm tren phuong trinh). Lenh 0 (tu tu the bat ky): sai so vet = None."""
    g = vet[-1, 1:]
    dung = float(np.linalg.norm(g - lenh.P[-1]))
    if lenh.manh is None:
        return dung, None
    day = diem_tren_manh(lenh.manh.C, 0.05)
    return dung, float(chieu_len_doan(vet[:, 1:], day[:-1], day[1:]).min(axis=1).max())


def _goc(q):
    return '[' + ', '.join('%7.3f' % v for v in np.degrees(q)) + ']'


def chu_lenh(lenh, vet=None, ss=None):
    """Thong tin 1 lenh (in terminal + o chu cua so): dich, goc khop IK, diem Gazebo doc ve, sai so."""
    q, p = lenh.Q[-1], lenh.P[-1]
    if lenh.manh is None:
        d = ['lenh   0/125  ve tren diem dau chu  t = %.1f s' % lenh.T]
    else:
        m = lenh.manh
        d = ['lenh %3d/125  vong %2d  %-4s  %s  %3d diem IK  t = %.3f s'
             % (lenh.so, m.vong, m.pha, 'doan thang' if m.bac == 1 else 'cong bac 2', len(lenh.P), lenh.T)]
    d.append('  dich   (%8.3f, %8.3f, %7.3f) mm   q = %s do   q2+q3+q4 = %.3f'
             % (p[0], p[1], p[2], _goc(q), math.degrees(q[1:].sum())))
    if vet is not None:
        g = vet[-1, 1:]
        d.append('  Gazebo (%8.3f, %8.3f, %7.3f) mm   sai so diem dung %.4f mm%s'
                 % (g[0], g[1], g[2], ss[0], '' if ss[1] is None else '   sai so vet %.4f mm' % ss[1]))
    return '\n'.join(d)


def in_tom_tat(cac_lenh, ra=None):
    """Hang so IK + so manh / diem + goc khop nho / lon nhat + thoi gian du kien."""
    ra = ra or sys.stdout
    Q = np.vstack([l.Q for l in cac_lenh])
    P = np.vstack([l.P for l in cac_lenh])
    lech = max(np.linalg.norm(diem_cuoi(q) - p) for q, p in zip(Q, P))
    viet = [l for l in cac_lenh if l.manh is not None and l.manh.pha == PHA_VIET]
    print('IK giai tich: D1 = %.4f  A1 = %.4f  A2 = %.4f  A3 = %.4f  E = %.4f mm  (rx, ry, rz) = (%.4f, %.4f, %.4f)'
          ' mm  goc but phi = q2+q3+q4 = %.1f do' % (D1, A1, A2, A3, E, *R_BUT, GOC_BUT_DO), file=ra)
    print('chu "TDBAO": %d lenh = ve diem dau + %d manh (%d viet: %d doan thang, %d cong bac 2); %d diem IK'
          % (len(cac_lenh), len(cac_lenh) - 1, len(viet), sum(l.manh.bac == 1 for l in viet),
             sum(l.manh.bac == 2 for l in viet), len(P)), file=ra)
    print('IK: FK(IK) lech toi da %.1e mm; goc khop 1..4 (do) tu %s den %s; tay di het %.0f s (chua tinh luc dung)'
          % (lech, np.round(np.degrees(Q.min(0)), 1), np.round(np.degrees(Q.max(0)), 1),
             sum(l.T for l in cac_lenh)), file=ra)


def main(argv=None):
    ap = argparse.ArgumentParser(description='IK giai tich canhtay_nhom7: viet "TDBAO" (Arial) len mat z = 0')
    ap.add_argument('--chi-tinh', action='store_true', help='chi tinh IK + in tom tat, khong gui')
    ap.add_argument('--ve', action='store_true', help='mo cua so matplotlib 3D (keo chuot trai de xoay)')
    ap.add_argument('--luu-anh', metavar='PNG', help='cung --ve: khong mo cua so - chay het roi luu anh PNG')
    a = ap.parse_args(argv)
    if a.luu_anh and not a.ve:
        ap.error('--luu-anh chi dung cung --ve')
    if a.luu_anh:
        import matplotlib
        matplotlib.use('Agg')                   # luu anh: khong can man hinh
    try:
        cac_lenh = tinh_ca_chu()
    except ValueError as e:
        print('KHONG GUI: %s' % e)
        return 1
    in_tom_tat(cac_lenh)
    xem = None
    if a.ve:
        import xem_3d
        xem = xem_3d.Xem3D(cac_lenh)
    if a.chi_tinh:
        try:
            if xem is not None:                 # mo phong: que tay di qua cuoi tung manh, khong co vet do
                for lenh in cac_lenh:
                    xem.ve_lenh(lenh, None, chu_lenh(lenh), 'chi tinh (khong Gazebo): lenh %d/125' % lenh.so)
                    xem.cho(0.02)
                xem.ket_thuc(a.luu_anh)
            return 0
        finally:
            if xem is not None:
                xem.dong()
    ket_noi = KetNoiGazebo()
    try:
        loi = ket_noi.san_sang()
        if loi:
            print('KHONG GUI DUOC: %s' % loi)
            return 1
        bat_dau = time.monotonic()
        dung_max, vet_max = 0.0, 0.0
        for lenh in cac_lenh:
            vet = ket_noi.chay_lenh(lenh, cho=time.sleep if xem is None else xem.cho)
            ss = sai_so(lenh, vet)
            dung_max = max(dung_max, ss[0]) if lenh.manh is not None else dung_max
            if lenh.manh is not None and lenh.manh.pha == PHA_VIET:
                vet_max = max(vet_max, ss[1])
            chu = chu_lenh(lenh, vet, ss)
            print(chu, flush=True)
            if xem is not None:
                xem.ve_lenh(lenh, vet, chu, 'lenh %d/125   %.0f s   sai so diem dung lon nhat %.4f mm   sai so vet '
                            'luc viet lon nhat %.4f mm' % (lenh.so, time.monotonic() - bat_dau, dung_max, vet_max))
        print('XONG: %d lenh trong %.0f s; sai so diem dung lon nhat %.4f mm (lenh 1..125); sai so vet lon nhat luc '
              'viet %.4f mm' % (len(cac_lenh), time.monotonic() - bat_dau, dung_max, vet_max), flush=True)
        if xem is not None:
            xem.ket_thuc(a.luu_anh)
        return 0
    except TimeoutError as e:
        print('DUNG GIUA CHUNG: %s' % e)
        return 1
    finally:
        ket_noi.dong()
        if xem is not None:
            xem.dong()


if __name__ == '__main__':
    sys.exit(main())
