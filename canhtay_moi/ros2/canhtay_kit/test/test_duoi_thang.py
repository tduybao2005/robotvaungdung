"""
Ghim tu the DUOI THANG NGANG (canhtay_kit/tu_the.py) vao dung hinh hoc cua URDF.

Test tu cai dat lai dong hoc thuan bang numpy - KHONG goi script da sinh ra con so - de
neu URDF doi (do CAD doi) ma quen chay lai canhtay_moi/script/duoi_thang.py thi test do.
"""
import math
import os
import re

import numpy as np

from canhtay_kit.tu_the import BASE, DUOI_THANG

FILE_URDF = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         'urdf', 'canhtay.urdf.xacro')


def _khop():
    txt = open(FILE_URDF).read()
    ra = []
    for m in re.finditer(r'<joint name="(joint_\d)".*?origin xyz="([^"]+)".*?axis xyz="([^"]+)"',
                         txt, re.S):
        ra.append((m.group(1),
                   np.array([float(x) for x in m.group(2).split()]),
                   np.array([float(x) for x in m.group(3).split()])))
    return ra


def _vi_tri(q, khop):
    """[P1..P6] (m). q = 6 goc rad. Moi joint rpy = 0 nen chi tinh tien + xoay quanh axis."""
    R, p, ra = np.eye(3), np.zeros(3), []
    for i, (_, o, a) in enumerate(khop):
        p = p + R @ o
        ra.append(p.copy())
        k = a / np.linalg.norm(a)
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = R @ (np.eye(3) + math.sin(q[i]) * K + (1 - math.cos(q[i])) * K @ K)
    return ra


def _q(bang):
    return np.deg2rad([bang['joint_%d' % i] for i in range(1, 7)])


def test_duoi_thang_lam_j2_den_j5_nam_ngang():
    """Tai tu the DUOI_THANG, 4 truc khop 2..5 phai cung mot do cao."""
    P = _vi_tri(_q(DUOI_THANG), _khop())
    z = [p[2] for p in P[1:5]]
    assert max(z) - min(z) < 1e-4, 'J2..J5 khong nam ngang, z = %s' % [round(x, 5) for x in z]


def test_duoi_thang_lam_j2_den_j5_thang_hang():
    """Ba doan J2->J3, J3->J4, J4->J5 phai cung PHUONG (thang hang khi chieu len mp quay)."""
    khop = _khop()
    n = khop[1][2] / np.linalg.norm(khop[1][2])
    u = np.cross([0, 0, 1.0], n)
    u /= np.linalg.norm(u)
    P = _vi_tri(_q(DUOI_THANG), khop)
    for a, b in [(1, 2), (2, 3), (3, 4)]:
        d = P[b] - P[a]
        assert d @ u < 0, 'doan J%d->J%d khong cung chieu -u' % (a + 1, b + 1)
        assert abs(d @ [0, 0, 1.0]) < 1e-4, 'doan J%d->J%d con nghieng' % (a + 1, b + 1)


def test_tu_the_cad_KHONG_phai_duoi_thang():
    """Chot su that goc: q = 0 (tu the file CAD) la tu the GAP, khong phai duoi thang.

    Neu mot ngay test nay do, nghia la ai do da bake lai goc 0 cua URDF -> luc do
    DUOI_THANG phai ve gan 0 het va phai doi lai test nay cho khop.
    """
    P = _vi_tri(np.zeros(6), _khop())
    z = [p[2] for p in P[1:5]]
    assert max(z) - min(z) > 0.10, 'q = 0 da nam ngang roi? z = %s' % [round(x, 5) for x in z]


def test_khop_3_can_qua_90_do_nen_gioi_han_phai_rong_hon():
    """Ly do da noi gioi han: khop 3 can 98.4 do, +-90 do cu chan mat 8.4 do."""
    assert DUOI_THANG['joint_3'] > 90.0
    txt = open(FILE_URDF).read()
    gh = re.search(r'<xacro:property name="gh" value="\$\{([^}]+)\}"', txt).group(1)
    assert gh == 'pi', 'gioi han khop phai la pi (+-180 do), dang la %s' % gh


# --------------------------------------------------------------- DIEM BASE

def _khoi_luong():
    """{ten_link: (m, com)} doc tu chinh URDF."""
    txt = open(FILE_URDF).read()
    ra = {}
    for m in re.finditer(r'ten="(\w+)".*?m="([\d.]+)" cx="(-?[\d.]+)" cy="(-?[\d.]+)" cz="(-?[\d.]+)"', txt):
        ra[m.group(1)] = (float(m.group(2)),
                          np.array([float(m.group(i)) for i in (3, 4, 5)]))
    return ra


def _momen_khop_2(bang):
    """Momen tinh (kgf.cm) trong luong gay ra tai truc khop 2."""
    khop = _khop()
    q = _q(bang)
    R, p, F = np.eye(3), np.zeros(3), []
    for i, (_, o, a) in enumerate(khop):
        p = p + R @ o
        k = a / np.linalg.norm(a)
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        # BAY: phai xoay TRUOC roi moi ghi lai. F[i] la he cua LINK CON (link_i+1), tuc
        # da gom ca phep quay cua khop i. Ghi truoc khi xoay la lay nham he cua link CHA,
        # lam momen khop 2 ra 5.66 thay vi 6.77 kgf.cm.
        R = R @ (np.eye(3) + math.sin(q[i]) * K + (1 - math.cos(q[i])) * K @ K)
        F.append((p.copy(), R.copy()))
    kl = _khoi_luong()
    n = khop[1][2] / np.linalg.norm(khop[1][2])
    P2 = F[1][0]
    tong = np.zeros(3)
    for i, ten in enumerate(['link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6']):
        if i < 1:
            continue
        m, c = kl[ten]
        p_i, R_i = F[i]
        tong = tong + np.cross(p_i + R_i @ c - P2, np.array([0, 0, -m * 9.81]))
    return abs(tong @ n) * 10.1972


def test_base_co_canh_tren_dung_thang():
    """Khop 2 o BASE phai dung THANG - do TRONG MAT PHANG QUAY.

    Doan J2->J3 luon lech 49.5 mm ra NGOAI mat phang (cau tao that cua kit, xoay khop
    khong khu duoc), nen khong the doi no thang dung tuyet doi. Cai phai bang 0 la thanh
    phan NGANG NAM TRONG mat phang.
    """
    khop = _khop()
    # BAY: khop[1][2] la truc khop 2 trong he THAN cua link_1. O BASE thi khop 1 da quay
    # -81.44 do nen phap tuyen mat phang trong he THE GIOI da khac han. Phai quay no theo.
    c, s = math.cos(math.radians(BASE['joint_1'])), math.sin(math.radians(BASE['joint_1']))
    a = khop[1][2] / np.linalg.norm(khop[1][2])
    n = np.array([c * a[0] - s * a[1], s * a[0] + c * a[1], a[2]])
    u = np.cross([0, 0, 1.0], n)
    u /= np.linalg.norm(u)
    P = _vi_tri(_q(BASE), khop)
    d = P[2] - P[1]
    assert abs(d @ u) < 1e-3, 'J2->J3 khong dung trong mat phang, lech %.4f m' % (d @ u)
    assert d @ [0, 0, 1.0] > 0, 'J2->J3 chia XUONG chu khong phai len'
    assert abs(d @ n - -0.0495) < 1e-3, 'lech ngoai mat phang phai giu nguyen 49.5 mm'


def test_base_khong_co_khop_nao_chui_duoi_mat_thot():
    P = _vi_tri(_q(BASE), _khop())
    for i, p in enumerate(P, start=1):
        assert p[2] > 0, 'J%d o duoi mat thot: z = %.4f m' % (i, p[2])


def test_base_nhe_hon_han_tu_the_duoi_ngang():
    """LY DO doi base: nguon khong du dong nen khop 2 phai duoc nghi o base.

    Duoi ngang bat khop 2 ganh 6.77 kgf.cm; dung thang chi con ~0.1. Neu mot ngay ai do
    doi BASE lam so nay vot len thi servo se lai gong va nong - test nay chan viec do.
    Xem memory [[nguon-servo-yeu-khop-2]].
    """
    m_base = _momen_khop_2(BASE)
    m_ngang = _momen_khop_2(DUOI_THANG)
    assert m_ngang > 6.0, 'tu the duoi ngang phai nang, dang %.2f kgf.cm' % m_ngang
    # ~1.51 kgf.cm, KHONG phai 0.08 nhu tu the dung THANG HOAN TOAN: BASE co khuyu be 87
    # do nen cang tay chia ngang ra, keo lai mot phan momen. Van nhe hon duoi ngang 4.5 lan.
    assert m_base < 2.0, 'BASE bat khop 2 ganh %.2f kgf.cm - qua nang cho nguon hien tai' % m_base
    assert m_ngang / m_base > 4.0, 'BASE phai nhe hon duoi ngang it nhat 4 lan'


def test_base_giu_nguyen_khop_4_nhu_tu_the_duoi_thang():
    """User khong doi xung khop 4 (1175 us ca 2 lan do) nen goc phai giu y nguyen."""
    assert BASE['joint_4'] == DUOI_THANG['joint_4']
