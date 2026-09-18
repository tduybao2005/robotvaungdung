"""
Ghim tu the DUOI THANG NGANG (canhtay_kit/tu_the.py) vao dung hinh hoc cua URDF.

Test tu cai dat lai dong hoc thuan bang numpy - KHONG goi script da sinh ra con so - de
neu URDF doi (do CAD doi) ma quen chay lai canhtay_moi/script/duoi_thang.py thi test do.
"""
import math
import os
import re

import numpy as np

from canhtay_kit.tu_the import DUOI_THANG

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
