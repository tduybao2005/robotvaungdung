"""
Giai goc khop de canh tay DUOI THANG NGANG (vuong goc truc Z cua khop 1).

Vi sao can: file CAD cua nha san xuat luu o mot tu the GAP bat ky, nen q = 0 trong
canhtay.urdf.xacro ra tu the gap do. Nhung robot THAT o diem base (xung base) lai dang
duoi thang ngang. Hai moc khong trung nhau -> phai biet chenh bao nhieu do moi quy xung
ra goc dung duoc.

Hinh hoc: truc khop 2, 3, 4 song song nhau (phap tuyen n). Nen J2->J3->J4->J5 la mot
chuoi PHANG trong mat phang vuong goc n; "duoi thang ngang" = ca 3 doan cung nam ngang.
Cac doan con lech ra ngoai mat phang mot doan CO DINH (49.5 / 33.3 mm) - do la cau tao
that cua kit, xoay khop khong bo duoc.

Chay:  canhtay/venv/bin/python canhtay_moi/script/duoi_thang.py
"""
import math
import os
import re

import numpy as np

FILE_URDF = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         'ros2', 'canhtay_kit', 'urdf', 'canhtay.urdf.xacro')


def doc_khop(duong=FILE_URDF):
    """[(ten, origin_xyz, axis_xyz)] theo dung thu tu trong URDF."""
    txt = open(duong).read()
    ra = []
    for m in re.finditer(r'<joint name="(joint_\d)".*?origin xyz="([^"]+)".*?axis xyz="([^"]+)"',
                         txt, re.S):
        ra.append((m.group(1),
                   np.array([float(x) for x in m.group(2).split()]),
                   np.array([float(x) for x in m.group(3).split()])))
    return ra


def rodrigues(truc, goc):
    k = truc / np.linalg.norm(truc)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(goc) * K + (1 - math.cos(goc)) * K @ K


def vi_tri_khop(q, khop=None):
    """[P1..P6] vi tri 6 truc khop trong he the gioi (m). q = 6 goc rad."""
    khop = khop if khop is not None else doc_khop()
    R, p, ra = np.eye(3), np.zeros(3), []
    for i, (_, o, a) in enumerate(khop):
        p = p + R @ o
        ra.append(p.copy())
        R = R @ rodrigues(a, q[i])
    return ra


def goc_duoi_thang(khop=None):
    """{ten_khop: do} de J2->J3, J3->J4, J4->J5 cung nam ngang.

    Giai thang bang luong giac, khong can solver: moi doan chi viec xoay tu goc nghieng
    hien tai ve 180 do, va goc quay cong don doc theo chuoi.
    """
    khop = khop if khop is not None else doc_khop()
    n = khop[1][2] / np.linalg.norm(khop[1][2])        # truc khop 2 = phap tuyen mat phang
    u = np.cross([0, 0, 1.0], n)
    u /= np.linalg.norm(u)                              # huong NGANG nam trong mat phang
    w = np.array([0, 0, 1.0])

    P = vi_tri_khop(np.zeros(6), khop)
    nghieng = []                                        # goc nghieng tung doan tai q = 0
    for a, b in [(1, 2), (2, 3), (3, 4)]:
        d = P[b] - P[a]
        nghieng.append(math.degrees(math.atan2(d @ w, d @ u)))

    # doan i phai ve 180 do; goc quay cong don = tong q2..q(i+1) theo chieu duong cua mat phang
    dau = [np.sign(k[2] @ n) for k in khop[1:4]]        # khop 4 lap NGUOC chieu khop 2/3
    can = [180.0 - g for g in nghieng]                  # tong goc quay cong don can co
    q = [can[0], can[1] - can[0], can[2] - can[1]]
    q = [x / d for x, d in zip(q, dau)]                 # doi dau cho khop lap nguoc

    # Truc khop 2 va 3 song song n TUYET DOI nen q2, q3 tren la nghiem dung. Truc khop 4
    # lech n 1.8 do (sai so lap rap co that trong file CAD), nen cong thuc kin con du ~0.15
    # do -> do lai 1 chieu bang chia doi, tim q4 lam doan J4->J5 nam ngang han.
    def du(q4):
        P = vi_tri_khop(np.deg2rad([0.0, q[0], q[1], q4, 0.0, 0.0]), khop)
        return (P[4] - P[3]) @ w                        # thanh phan thang dung
    lo, hi = q[2] - 5.0, q[2] + 5.0
    if du(lo) * du(hi) < 0:
        for _ in range(60):
            gi = (lo + hi) / 2
            lo, hi = (gi, hi) if du(lo) * du(gi) > 0 else (lo, gi)
        q[2] = (lo + hi) / 2

    return {'joint_1': 0.0, 'joint_2': q[0], 'joint_3': q[1], 'joint_4': q[2],
            'joint_5': 0.0, 'joint_6': 0.0}


def main():
    khop = doc_khop()
    n = khop[1][2] / np.linalg.norm(khop[1][2])
    u = np.cross([0, 0, 1.0], n); u /= np.linalg.norm(u)
    w = np.array([0, 0, 1.0])

    print('Truc khop 2/3/4 (phap tuyen mat phang) n = %s' % n.round(4))
    print('Huong NGANG trong mat phang          u = %s\n' % u.round(4))

    for ten, q in [('TU THE CAD (q = 0)', np.zeros(6)),
                   ('DUOI THANG NGANG', np.deg2rad([goc_duoi_thang(khop)['joint_%d' % i]
                                                    for i in range(1, 7)]))]:
        P = vi_tri_khop(q, khop)
        print('--- %s ---' % ten)
        for i, p in enumerate(P, start=1):
            print('  J%d  (%8.2f, %8.2f, %8.2f) mm' % (i, p[0] * 1000, p[1] * 1000, p[2] * 1000))
        for a, b, tn in [(1, 2, 'J2->J3'), (2, 3, 'J3->J4'), (3, 4, 'J4->J5')]:
            d = P[b] - P[a]
            print('  %s: goc trong mp = %8.2f do | dai = %6.2f mm | lech ngoai mp = %6.2f mm'
                  % (tn, math.degrees(math.atan2(d @ w, d @ u)), math.hypot(d @ u, d @ w) * 1000,
                     (d @ n) * 1000))
        print()

    print('=> GOC CAN DAT (do):')
    for ten, g in goc_duoi_thang(khop).items():
        print('   %-8s %8.2f' % (ten, g))


if __name__ == '__main__':
    main()
