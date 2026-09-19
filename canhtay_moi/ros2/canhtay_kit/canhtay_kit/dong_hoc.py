"""
Dong hoc thuan cua canh tay kit - MOT nguon duy nhat cho ca Gazebo lan robot that.

Truoc day code FK bi chep o 3 noi. Hau qua that: sau khi nuong goc base vao <origin rpy>
(commit 7a9df3f), canhtay_moi/script/duoi_thang.py van doc URDF bang regex BO QUA rpy nen
in ra goc CU (46.80/98.42) ma khong crash - chi tra loi sai. Module nay de khong con ban
sao nua.

BAY DA MAC 3 LAN: thu tu gom khung BAT BUOC la

    tinh tien -> ap <origin rpy> -> xoay q

va R_link[i] phai GHI LAI SAU khi xoay q[i]. Ghi truoc la lay nham he cua link CHA.

Chuoi URDF khong phai bang DH. Bang DH (Craig) sinh ra tu chinh chuoi nay bang
canhtay_kit/bang_dh.py suy ra tu chinh chuoi nay, nen hai ben khong bao gio lech nhau.
"""
import math
import os
import re

import numpy as np

TEN_LINK = ['link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6']
SO_KHOP = 6
G = 9.81
R2D = 180.0 / math.pi
D2R = math.pi / 180.0

# ---------------------------------------------------------------------------
# BANG DH (Craig / Modified) - NGUON TINH TOA DO DAU KIM.
#
#     T(i-1 -> i) = Rot(x, alpha) . Tx(a) . Rot(z, theta + q) . Tz(d)
#
# Day dung la bang nhap vao DHViz: chay tu GOC THE GIOI (truc khop 1 cat mat tren thot)
# toi thang DIEM TCP, khong can them phep bien doi nao hai dau. Hang 1 da nuot phep dat
# de; hai hang cuoi co dinh, dua tu khung khop 6 ra dau kim.
#
# SINH TU DONG, DUNG SUA TAY:
#     python3 -c "from canhtay_kit import bang_dh; print(bang_dh.in_bang_dhviz())"
# va bang_dh.bang_dhviz() suy no ra tu chinh <origin>/<axis> cua URDF. Test
# test_BANG_DH_van_khop_URDF sinh lai roi doi chieu - URDF doi ma quen cap nhat bang nay
# thi test do ngay, khong de hai nguon lech nhau am tham.
#
# (alpha, theta: RADIAN | a, d: MET | phan tu cuoi: so khop, None = hang co dinh)
BANG_DH = (
    (+0.000000000000, +0.000000000000, +0.092597005368, +3.141560726675, 1),
    (-1.570796470619, +0.010813564530, +0.037320508935, -1.570825485702, 2),
    (+0.000000025127, +0.101986508250, -0.023717052992, -1.524878929100, 3),
    (-3.108579185552, +0.130508974736, -0.008647698018, -1.594346210667, 4),
    (-1.570796766205, +0.000000472766, +0.094750396429, +1.537454632283, 5),
    (+1.570796456767, +0.013071789128, +0.000000000000, +0.000000000000, 6),
    (-1.527334940699, -0.016908291241, +0.083539122780, +0.103333321716, None),
    (+1.450746010914, +0.000000000000, +0.000000000000, +0.231522932876, None),
)

# DIEM CHAP HANH CUOI (TCP), he truc link_6, met.
#
# Lay = TRUNG DIEM hai dau ham kim, do thang tu meshes/link_6.stl: ham A (x<0) dau o
# (-9.11, 86.64, 3.77) mm, ham B (x>0) dau o (15.31, 83.26, 6.23) mm, ho 24.42 mm.
# Ca hai ham deu nam trong link_6 (co cau 4 khau gop cung thanh mot khoi - xem ghi chu
# dau file URDF), nen diem nay CO DINH trong he link_6 va khong phu thuoc q6.
#
# Do ngoai doi: keo kim ve tu the base (q6 = 0), diem can do la diem GIUA hai dau ham.
DIEM_TCP = np.array([0.003098, 0.084953, 0.005000])

_MAC_DINH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         'urdf', 'canhtay.urdf.xacro')
_RX_KHOP = re.compile(
    r'<joint name="(joint_\d)".*?origin xyz="([^"]+)" rpy="([^"]+)".*?'
    r'axis xyz="([^"]+)".*?<limit lower="([^"]+)" upper="([^"]+)"', re.S)
_RX_LINK = re.compile(
    r'ten="(\w+)".*?m="([\d.]+)" cx="(-?[\d.]+)" cy="(-?[\d.]+)" cz="(-?[\d.]+)"')


def _duong(duong=None):
    if duong:
        return duong
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('canhtay_kit'),
                            'urdf', 'canhtay.urdf.xacro')
    except Exception:
        return _MAC_DINH


def _so(chuoi):
    return np.array([float(x) for x in chuoi.split()])


def _goc_gioi_han(chuoi):
    """'${-gh}' -> None (xacro chua khai trien); so that -> float."""
    try:
        return float(chuoi)
    except ValueError:
        return None


def doc_khop(duong=None):
    """[(ten, xyz_m, rpy_rad, axis, lower, upper)] dung thu tu joint_1..joint_6.

    lower/upper la rad, hoac None neu URDF con de dang bieu thuc xacro (${-gh}).
    """
    ra = [(m.group(1), _so(m.group(2)), _so(m.group(3)), _so(m.group(4)),
           _goc_gioi_han(m.group(5)), _goc_gioi_han(m.group(6)))
          for m in _RX_KHOP.finditer(open(_duong(duong)).read())]
    if len(ra) != SO_KHOP:
        raise RuntimeError('doc duoc %d khop, mong doi %d - URDF doi dinh dang?'
                           % (len(ra), SO_KHOP))
    return ra


def doc_khoi_luong(duong=None):
    """{ten_link: (m_kg, com_m)} lay thang tu <xacro:than> trong URDF."""
    return {m.group(1): (float(m.group(2)),
                         np.array([float(m.group(i)) for i in (3, 4, 5)]))
            for m in _RX_LINK.finditer(open(_duong(duong)).read())}


def R_rpy(rpy):
    """R = Rz(yaw).Ry(pitch).Rx(roll) - dung chuan URDF."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rodrigues(truc, goc_rad):
    k = np.asarray(truc, dtype=float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(goc_rad) * K + (1 - math.cos(goc_rad)) * K @ K


def khung(q, khop=None):
    """(P, R_link, truc) tai tu the q (6 goc rad).

    P[i]      goc khop i+1 (= goc he truc link i+1) trong he the gioi, met
    R_link[i] huong he than link i+1, DA gom phep quay q[i]
    truc[i]   huong truc quay khop i+1 trong he the gioi (don vi)
    """
    khop = khop if khop is not None else doc_khop()
    R, p = np.eye(3), np.zeros(3)
    P, RL, TR = [], [], []
    for i, (_, o, rpy, a, _, _) in enumerate(khop):
        p = p + R @ o
        R = R @ R_rpy(rpy)
        P.append(p.copy())
        TR.append(R @ (a / np.linalg.norm(a)))
        R = R @ rodrigues(a, q[i])
        RL.append(R.copy())
    return P, RL, TR


def _hang_dh(alpha, a, theta, d):
    """Mot hang Craig: Rot(x,alpha) . Tx(a) . Rot(z,theta) . Tz(d)."""
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return np.array([[ct, -st, 0.0, a],
                     [st * ca, ct * ca, -sa, -sa * d],
                     [st * sa, ct * sa, ca, ca * d],
                     [0.0, 0.0, 0.0, 1.0]])


def khung_tcp(q, bang=None):
    """(vi_tri_m, R_3x3) cua dau kim - TINH BANG BANG DH.

    Nhan ca bang DH khac qua `bang` de thu nghiem, mac dinh dung BANG_DH.
    """
    T = np.eye(4)
    for alpha, a, d, theta, bien in (bang if bang is not None else BANG_DH):
        T = T @ _hang_dh(alpha, a, theta + (0.0 if bien is None else q[bien - 1]), d)
    return T[:3, 3], T[:3, :3]


def tcp(q, bang=None):
    """Vi tri DIEM CHAP HANH CUOI trong he the gioi (met), goc = tam de robot.

    Di qua BANG_DH chu khong qua khung(). Hai duong cho ket qua lech duoi 1e-8 m -
    test_tcp_di_bang_DH_trung_duong_URDF chan neu chung roi nhau.
    """
    return khung_tcp(q, bang)[0]


def tcp_urdf(q, khop=None):
    """TCP tinh THANG TU CHUOI URDF - duong doc lap, de doi chieu voi tcp().

    Giu lai lam moc kiem chung: bang DH la thu SUY RA tu URDF, nen phai co mot duong
    khong di qua no thi moi phat hien duoc luc hai ben lech nhau.
    """
    P, RL, _ = khung(q, khop)
    return P[5] + RL[5] @ DIEM_TCP


def gioi_han(khop=None):
    """{so_khop: (lower_rad, upper_rad)} - bo qua khop nao URDF chua khai trien xacro."""
    khop = khop if khop is not None else doc_khop()
    return {i: (lo, hi) for i, (_, _, _, _, lo, hi) in enumerate(khop, 1)
            if lo is not None and hi is not None}
