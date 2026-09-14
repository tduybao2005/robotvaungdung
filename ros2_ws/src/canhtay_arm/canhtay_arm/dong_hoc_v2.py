"""
Dong hoc canh tay 6 khop - PHIEN BAN 2 (base moi), bam theo bang DH.jpg nhap tren DHViz.

Quy uoc MODIFIED DH (Craig):   i-1_T_i = Rx(alpha_{i-1}) . Tx(a_{i-1}) . Rz(theta_i) . Tz(d_i)

 i | alpha  |  a   |  d  | theta | Y nghia
---+--------+------+-----+-------+------------------------------------------------
 1 |   0    |  0   | 0.2 |  q1   | KHOP 1 (base), truc z huong len
 2 |   0    |  0   |0.0155| 0    | co dinh - horn 1 (3.5) + tam ngang (2) + nua than servo 2 nam ngang (10)
 3 |   0    |  0   |  0  |  90   | co dinh - xoay Rz(90) chuan bi cho khop 2
 4 |  90    |  0   |  0  |  q2   | KHOP 2 (vai), truc z = +X the gioi  (ROBOT THAT: KHOA CUNG = 0)
 5 |   0    | -0.2 |  0  |  q3   | KHOP 3 (khuyu)
 6 |   0    | -0.2 |  0  |  q4   | KHOP 4 (co tay pitch)
 7 |   0    |  0   |  0  | -90   | co dinh
 8 |   0    |+0.025|  0  |  0    | co dinh - khop 5 THAP hon khop 4 25 mm (x7 = -Z; servo 5 nam ngay duoi servo 4)
 9 |  90    |  0   |  0  |  q5   | KHOP 5 (co tay roll), truc z doc theo dung cu
10 |   0    |  0   |0.14175| 0   | KHOP 6 + gripper: tool0 = TAM MA KEP (bo but)

Tai q = 0:  J1 (0,0,0.2)  J2 (0,0,0.2155)  J3 (0,-0.2,0.2155)  J4 (0,-0.4,0.2155)  J5 (0,-0.4,0.1905)
            tool0 = tam ma kep (0,-0.54175,0.1905), truc z dung cu = (0,-1,0)  -> tay nam ngang doc theo -Y.
Khop 1-2 sat nhau (servo 2 nam ngang trong cup) -> d2 nho; servo 5 treo NGAY DUOI servo 4 -> a7 = +0.025.

Dong hoc NGUOC: xem dong_hoc_nguoc.py (nghiem dong giai tich, thuan numpy).
"""
import numpy as np

PI2 = np.pi / 2
D2R = np.pi / 180

# (alpha_{i-1}, a_{i-1}, d_i, theta_offset_i, chi_so_khop)   chi_so_khop = None -> hang co dinh
DH_ROWS = [
    (0,    0,    0.2,  0,    0),     # hang 1  - KHOP 1
    (0,    0,    0.0155, 0,  None),  # hang 2  - co dinh: horn 1 (3.5) + tam ngang (2) + nua than servo 2 nam ngang (10)
    (0,    0,    0,    PI2,  None),  # hang 3  - co dinh Rz(90)
    (PI2,  0,    0,    0,    1),     # hang 4  - KHOP 2
    (0,   -0.2,  0,    0,    2),     # hang 5  - KHOP 3
    (0,   -0.2,  0,    0,    3),     # hang 6  - KHOP 4
    (0,    0,    0,   -PI2,  None),  # hang 7  - co dinh Rz(-90)
    (0,    0.025, 0,    0,   None),  # hang 8  - co dinh: khop 5 THAP hon khop 4 25 mm (x7 = -Z)
    (PI2,  0,    0,    0,    4),     # hang 9  - KHOP 5
    (0,    0,    0.14175, 0, None),  # hang 10 - KHOP 6 + gripper: tool0 = tam ma kep
]

# Hang (1-based) co khop / gripper -> ve khung toa do tai do
HANG_VE_FRAME = (1, 4, 5, 6, 9, 10)

# Gioi han khop (rad) theo thongso.md. Khop 2 khoa cung. Khop 5: tam dat +-90 do.
GIOI_HAN = {
    0: (-80 * D2R,  90 * D2R),
    1: (0.0,        0.0),
    2: (-38 * D2R, 136 * D2R),
    3: (-87 * D2R,  82 * D2R),
    4: (-90 * D2R,  90 * D2R),
}

TEN_KHOP = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']


def mdh(alpha, a, d, theta):
    """1 hang Modified DH: Rx(alpha) . Tx(a) . Rz(theta) . Tz(d)"""
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    return np.array([
        [ct,      -st,      0,    a],
        [st * ca,  ct * ca, -sa, -sa * d],
        [st * sa,  ct * sa,  ca,  ca * d],
        [0,        0,        0,   1],
    ])


def fk_all(q):
    """Tra ve 10 ma tran tich luy T (sau moi hang DH). q = 5 goc khop J1..J5 (rad)."""
    q = np.asarray(q, dtype=float)
    frames = []
    T = np.eye(4)
    for alpha, a, d, theta, j in DH_ROWS:
        goc = theta + (q[j] if j is not None else 0.0)
        T = T @ mdh(alpha, a, d, goc)
        frames.append(T.copy())
    return frames


def fk(q):
    """Dong hoc thuan: pose dau dung cu (frame 10 = tool0)."""
    return fk_all(q)[-1]


def joint_frames(q):
    """6 khung toa do tai J1, J2, J3, J4, J5 va khop 6/gripper (hang 1,4,5,6,9,10)."""
    tat_ca = fk_all(q)
    return [tat_ca[i - 1] for i in HANG_VE_FRAME]


def q_day_du(q_ik, khoa_khop_2=True):
    """Chuyen vector q cua robot IK (4 hoac 5 phan tu) thanh 5 goc J1..J5 (chen q2 = 0)."""
    q_ik = np.asarray(q_ik, dtype=float)
    if not khoa_khop_2:
        return q_ik.copy()
    return np.insert(q_ik, 1, 0.0)


def quat_tu_ma_tran(R):
    """
    Ma tran quay 3x3 -> quaternion (w, x, y, z). Tu viet de goi nay chi phu thuoc numpy
    (thay spatialmath.base.r2q). Thuat toan Shepperd: chon nhanh co mau so lon nhat
    de tranh chia cho so gan 0.
    """
    R = np.asarray(R, dtype=float)
    vet = R[0, 0] + R[1, 1] + R[2, 2]
    if vet > 0.0:
        s = np.sqrt(vet + 1.0) * 2.0
        q = (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q = ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s)
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q = ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s)
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q = ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s)
    return np.array(q)
