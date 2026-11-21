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
# DAU - doi dau giua GOC NGUOI DUNG va GOC URDF  (chot 20/09/2026)
#
#     q_urdf[i] = DAU[i] * q_user[i]
#
# Vi sao phai co: user quy uoc huong mui ten Z lay tu mo hinh cu -
#     khop 1     chia LEN
#     khop 2,3,4 chia sang PHAI khi dung doi dien canh tay (mui gripper chia ve minh)
#     khop 5     chia VE TRUOC, phia dau gripper
# DONG THOI muon '+' la nang tay LEN (khop 2,3,4). Theo quy tac ban tay phai thi dieu do
# NGUOC voi mui ten, nen dau khong nhet vao <axis> duoc ma phai nam ngoai - dung y het
# canhtay/dong_hoc_v2.py DAU_KHOP cua mo hinh cu (DAU_KHOP = {0:+1, 1:-1, 2:-1, 3:-1, 4:+1}).
#
# KHOP 1 TRA LAI CHIEU THUAN TAY PHAI (22/09/2026, user chot): mui ten Z cua khop 1 chia
# LEN, nen '+' = xoay NGUOC chieu kim dong ho nhin tu tren, '-' = CUNG chieu kim dong ho.
# Dot lat chieu 20/09 tung dat khop 1 = cung chieu kim dong ho cho "thong nhat voi khop
# 2/3"; user bo quy uoc do - chi khop 4 con giu ban lat. Lat lai o DAY thi phai lat luon
# dau us_moi_do khop 1 trong xung_base.json, khong thi Gazebo va servo that chay nguoc nhau.
#
# Da thu cach gop dau vao <axis> (sang 20/09) roi bo: gop vao thi mui ten phai lat, khong
# con giong hinh mo hinh cu nua - mat mot trong hai thu user can.
#
# MOI HAM TRONG MODULE NAY NHAN/TRA GOC NGUOI DUNG. Chi doan giap ranh ROS moi quy ve goc
# URDF: gui JointTrajectory va doc /joint_states (bang_khop.py) - xem sang_urdf/tu_urdf.
DAU = np.array([+1.0, -1.0, -1.0, -1.0, +1.0, +1.0])


def sang_urdf(q_user):
    """Goc nguoi dung -> goc URDF (cai ma Gazebo/ROS hieu)."""
    return np.asarray(q_user, dtype=float) * DAU


def tu_urdf(q_urdf):
    """Goc URDF -> goc nguoi dung. DAU chi gom +-1 nen phep nguoc trung phep xuoi."""
    return np.asarray(q_urdf, dtype=float) * DAU


# ---------------------------------------------------------------------------
# BANG DH (Craig / Modified) - NGUON TINH TOA DO DAU KIM.
#
#     T(i-1 -> i) = Rot(x, alpha) . Tx(a) . Rot(z, theta + q) . Tz(d)
#
# Day dung la bang nhap vao DHViz: chay tu GOC THE GIOI (truc khop 1 cat mat tren thot)
# toi thang DIEM TCP, khong can them phep bien doi nao hai dau. Hang 1 da nuot phep dat
# de; hai hang cuoi co dinh, dua tu khung khop 6 ra dau kim.
#
# CHOT 21/09/2026: DO LAI TRUC TIEP TREN CAD, khong con sinh tu URDF nua.
#
# Truoc day bang nay sinh tu <origin>/<axis> cua URDF (URDF lai sinh tu CAD boi
# xuat_ros2.py) - hai buoc gian tiep. Lan nay do THANG 6 truc khop bang FreeCAD headless
# ngay tren mo_hinh/canhtay_tu_the_base.FCStd (tu the q=0 that), dua vao
# bang_dh.tinh_tu_truc(), roi doi chieu nguoc lai voi URDF - lech lon nhat 1.2e-5 (rad
# hoac m), kiem doc lap bang dong hoc thuan (fk_dhviz() vs tcp_urdf()) tren 500 tu the
# ngau nhien lech duoi 0.004mm. Chi tiet + so lieu do: xem canhtay_moi/kiem_chung_bang_dh.md.
#
# Khop 4,5 (2 truc gan song song) co 2 loi giai DH toan hoc tuong duong (phep tinh chon
# nhanh nao nhay voi sai so cuc nho) - da ep ve dung nhanh voi ban cu de giu quy uoc dau
# on dinh, khong doi ket qua dong hoc.
#
# MUON SINH LAI TU URDF (cach cu): python3 -c "from canhtay_kit import bang_dh; print(bang_dh.in_bang_dhviz())"
# Hai duong (do CAD / sinh tu URDF) phai luon gan nhau - test_BANG_DH_van_khop_URDF kiem dieu do (nguong 5e-5).
#
# (alpha, theta: RADIAN | a, d: MET | phan tu cuoi: so khop, None = hang co dinh)
BANG_DH = (
    (+0.000000000000, +0.000000000000, +0.092597000000, +3.141560653590, 1),
    (+1.570796326795, +0.010812805754, -0.037320346029, +1.570820016089, 2),
    (+0.000000000000, +0.101987000029, +0.023705136899, +1.524889037429, 3),
    (+0.033013740990, +0.130508426046, -0.008636886261, -1.594351301773, 4),
    (-1.570795978742, +0.000000426305, +0.094749954171, +1.537453956494, 5),
    (+1.570795604264, +0.013071272796, -0.000000000000, +0.000000000000, 6),
    (-1.511598748413, -0.015772180862, +0.085324613388, +0.103542803374, None),
    (+1.435094355678, +0.000000000000, +0.000000000000, +0.229884242825, None),
)

# BANG_DH o tren doi ra DO cho de doi chieu mat thuong (KHONG dung de tinh toan, chi de
# doc - code luon dung radian). Sinh lai bang:
#     python3 -c "
#     import math
#     from canhtay_kit import dong_hoc as dh
#     for i, (al, a, d, th, bien) in enumerate(dh.BANG_DH, 1):
#         print(i, math.degrees(al), a, d, math.degrees(th), bien)"
#
#   i | alpha (do)  |   a (m)    |   d (m)    | theta (do)  | bien
#  ---+-------------+------------+------------+-------------+---------
#   1 |    +0.0000  |  +0.000000 |  +0.092597 |  +179.9982  | khop 1
#   2 |   +90.0000  |  +0.010813 |  -0.037320 |   +90.0014  | khop 2
#   3 |    +0.0000  |  +0.101987 |  +0.023705 |   +87.3697  | khop 3
#   4 |    +1.8915  |  +0.130508 |  -0.008637 |   -91.3496  | khop 4
#   5 |   -90.0000  |  +0.000000 |  +0.094750 |   +88.0896  | khop 5
#   6 |   +90.0000  |  +0.013071 |  -0.000000 |    +0.0000  | khop 6
#   7 |   -86.6082  |  -0.015772 |  +0.085325 |    +5.9326  | co dinh
#   8 |   +82.2248  |  +0.000000 |  +0.000000 |   +13.1714  | co dinh

# DIEM CHAP HANH CUOI (TCP), he truc link_6, met.
#
# CHOT 22/09/2026: kim da KHEP LAI trong CAD nen day la DIEM HAI NGON CHAM NHAU - mot
# diem duy nhat, khong con la trung diem cua khe ho.
#
# Vi sao doi: file CAD nha san xuat luu kim MO SAN 18.03mm, TCP cu phai lay trung diem
# khe ho. Do thuc te tren robot that (7 tu the) cho thay dau kim nam gan diem CHAM hon,
# nen chot khep kim lam mac dinh - script/dong_gripper.py quay banh rang dan dong
# 17.5627 do, xuat_ros2.py goi no truoc khi xuat mesh.
#
# Do bang Shape.distToShape() tren khoi ran CAD tai goc do: khe ho hai ngon 0.001 mm
# (1 micron), the tich dam xuyen 0 mm3 - cham khit, khong long vao nhau.
#
#   diem cham (he CAD): (67.088125, 195.601111, 258.995782) mm
#   tru goc link_6    : (62.660407, 109.330613, 252.341685) mm
#   -> DIEM_TCP       : ( 4.427718,  86.270498,   6.654097) mm
#
# Co cau 4 khau van GOP CUNG thanh mot khoi trong link_6 (chua mo hinh hoa dong hoc rieng
# cua kim), nen diem nay CO DINH trong he link_6 va khong phu thuoc q6.
DIEM_TCP = np.array([-0.085046819610, -0.016443318185, 0.001746871867])
# Huong khung TCP so voi khung link_6 (v2: link_6 da xoay C6 nen R_TCP = C6^T; ban goc = I).
R_TCP = np.array([[-0.240755293089, -0.967482748332, -0.077550116251], [0.963421270951, -0.247904398711, 0.101798152137], [-0.117712970944, -0.050204987607, 0.991777755191]])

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
        R = R @ rodrigues(a, DAU[i] * q[i])      # q la GOC NGUOI DUNG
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

    """
    T = np.eye(4)
    for alpha, a, d, theta, bien in (bang if bang is not None else BANG_DH):
        T = T @ _hang_dh(alpha, a, theta + (0.0 if bien is None else
                                             DAU[bien - 1] * q[bien - 1]), d)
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
    """{so_khop: (lower_rad, upper_rad)} theo GOC NGUOI DUNG - bo khop chua khai trien xacro."""
    khop = khop if khop is not None else doc_khop()
    ra = {}
    for i, (_, _, _, _, lo, hi) in enumerate(khop, 1):
        if lo is None or hi is None:
            continue
        # URDF luu gioi han theo goc URDF; DAU = -1 thi doi dau VA doi cho hai dau.
        ra[i] = (lo, hi) if DAU[i - 1] > 0 else (-hi, -lo)
    return ra
