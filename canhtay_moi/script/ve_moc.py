"""
Ve HAI MOC cua he toa do de user biet chinh xac phai do tu dau toi dau:

  GOC (0,0,0) - truc quay khop 1 cat mat TREN thot go
  TCP         - trung diem hai dau ham kim

Ca hai deu doc tu mesh + URDF that, khong go tay.

Chay:  cd ros2_ws && source install/setup.bash
       python3 ../canhtay_moi/script/ve_moc.py [duong.png]
"""
import os
import struct
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt          # noqa: E402
import numpy as np                        # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

from ament_index_python.packages import get_package_share_directory   # noqa: E402

from canhtay_kit import dong_hoc as dh    # noqa: E402

MAU = ['#8a8a8a', '#c7c9cc', '#e07b1e', '#c7c9cc', '#e07b1e', '#c7c9cc', '#3a8fd0']


def dinh(ten, thua=2):
    M = get_package_share_directory('canhtay_kit')
    d = open(os.path.join(M, 'meshes', '%s.stl' % ten), 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    v = np.frombuffer(bytearray(d[84:84 + n * 50]), dtype=np.uint8).reshape(n, 50)[:, 12:48].copy()
    P = v.view('<f4').reshape(n * 3, 3).astype(float)
    return np.unique(P.round(2), axis=0)[::thua]


def diem_the_gioi(q):
    """[(ten, ndarray(n,3) mm)] toan bo dinh mesh dua ve he the gioi."""
    kh = dh.doc_khop()
    P, RL, _ = dh.khung(q, kh)
    ra = [('base_link', dinh('base_link'))]
    for i in range(6):
        V = dinh('link_%d' % (i + 1))
        ra.append(('link_%d' % (i + 1), (RL[i] @ V.T).T + P[i] * 1000))
    return ra, P, RL


def ve(duong):
    q = np.zeros(6)
    cum, P, RL = diem_the_gioi(q)
    tcp = (P[5] + RL[5] @ dh.DIEM_TCP) * 1000
    # hai dau ham trong he the gioi
    ham = [(RL[5] @ np.array(v) / 1000 + P[5]) * 1000
           for v in ((-9.11, 86.64, 3.77), (15.31, 83.26, 6.23))]

    f, (a1, a0, a2) = plt.subplots(1, 3, figsize=(21, 7.5),
                                   gridspec_kw={'width_ratios': [1.2, 1.2, 0.95]})

    # Panel GIUA: nhin TU TREN + ve han hai truc ra. Da co lan nham chieu: robot CU
    # (canhtay/dong_hoc_v2.py) cho canh tay chia doc -Y, dau gripper o y = -370 mm;
    # ban CAD nay lay he truc cua chinh file CAD nen o base tay chia doc +X.
    a0.add_patch(plt.Circle((-25.22, 0.75), 132.25, fc='#d9a86a', ec='#8a6030', lw=1.5,
                            zorder=1))
    for (ten, V), m in zip(cum, MAU):
        a0.plot(V[:, 0], V[:, 1], '.', color=m, ms=0.9, alpha=0.5, zorder=2)
    a0.annotate('', (255, 0), (0, 0), arrowprops=dict(arrowstyle='-|>', color='#c00', lw=2.5))
    a0.annotate('+X  canh tay chia ra\nx = %.1f mm (29.7 cm)' % tcp[0], (255, 0), (96, 12),
                color='#c00', fontsize=11, fontweight='bold')
    a0.annotate('', (0, 150), (0, 0), arrowprops=dict(arrowstyle='-|>', color='#087', lw=2.5))
    a0.annotate('+Y  doc hang 3 lo\ny = %.1f mm (chi 1.9 cm)' % tcp[1], (0, 150), (-150, 120),
                color='#087', fontsize=11, fontweight='bold')
    a0.plot([0], [0], 'P', color='#c00', ms=15, mec='black', mew=1.2, zorder=9)
    a0.plot([tcp[0]], [tcp[1]], 'o', color='#0050b0', ms=13, mec='white', mew=1.6, zorder=9)
    a0.plot([tcp[0], tcp[0]], [0, tcp[1]], color='#0050b0', lw=1.4, ls=':', zorder=8)
    a0.annotate('TCP', (tcp[0], tcp[1]), (tcp[0] - 30, tcp[1] - 45), color='#0050b0',
                fontsize=11, fontweight='bold',
                arrowprops=dict(arrowstyle='->', color='#0050b0'))
    a0.annotate('ROBOT CU chia tay doc -Y\n(dau gripper y = -370 mm)', (-95, -120),
                color='#888', fontsize=10, ha='center')
    a0.annotate('', (-95, -155), (-95, -60), arrowprops=dict(arrowstyle='-|>', color='#bbb', lw=2))
    a0.set_xlim(-175, 330)
    a0.set_ylim(-190, 175)
    a0.set_aspect('equal')
    a0.grid(alpha=0.25, ls=':')
    a0.set_xlabel('X (mm)')
    a0.set_ylabel('Y (mm)')
    a0.set_title('Nhin TU TREN - HAI TRUC CHIEU NAO', fontsize=11)

    # Panel trai: nhin NGANG (XZ). Panel phai: nhin TU TREN (XY) - phai vay moi thay hai
    # ham kim tach nhau, vi chung mo ra theo Y chu khong phai Z.
    a1.add_patch(Rectangle((-25.22 - 132.25, -34.5), 264.5, 34.5,
                           fc='#d9a86a', ec='#8a6030', lw=1.5, zorder=1))
    for (ten, V), m in zip(cum, MAU):
        a1.plot(V[:, 0], V[:, 2], '.', color=m, ms=0.9, alpha=0.55, zorder=2)
        a2.plot(V[:, 0], V[:, 1], '.', color=m, ms=1.6, alpha=0.55, zorder=2)
    a1.plot([0], [0], 'P', color='#c00', ms=15, mec='black', mew=1.2, zorder=9)
    a1.plot([0, 0], [-40, 120], color='#c00', lw=1, ls='--', zorder=8)
    a1.plot([tcp[0]], [tcp[2]], 'o', color='#0050b0', ms=13, mec='white', mew=1.6, zorder=9)
    a2.plot([tcp[0]], [tcp[1]], 'o', color='#0050b0', ms=13, mec='white', mew=1.6, zorder=9)
    for h in ham:
        a1.plot([h[0]], [h[2]], 'x', color='#062', ms=10, mew=2.5, zorder=9)
        a2.plot([h[0]], [h[1]], 'x', color='#062', ms=12, mew=3, zorder=9)
    for ax, xl, xh, yl, yh in ((a1, -190, 340, -45, 290), (a2, 240, 320, -48, 16)):
        ax.set_xlim(xl, xh)
        ax.set_ylim(yl, yh)
        ax.set_aspect('equal')
        ax.grid(alpha=0.25, ls=':')
        ax.set_xlabel('X (mm)  - huong canh tay chia ra')

    a1.set_ylabel('Z (mm)  - cao do, 0 = MAT TREN THOT')
    a2.set_ylabel('Y (mm)  - doc hang 3 lo')
    a1.annotate('GOC (0, 0, 0)\ntruc khop 1 cat MAT TREN THOT\n(khong phai day thot,\n'
                'khong phai mat ban)',
                (0, 0), (-175, 95), color='#c00', fontsize=10, fontweight='bold',
                arrowprops=dict(arrowstyle='->', color='#c00', lw=2))
    a1.annotate('TCP\n(%.1f, %.1f, %.1f)' % tuple(tcp), (tcp[0], tcp[2]), (215, 95),
                color='#0050b0', fontsize=10, fontweight='bold',
                arrowprops=dict(arrowstyle='->', color='#0050b0', lw=2))
    a1.set_title('Toan canh - tu the BASE (q = 0)', fontsize=11)

    a2.annotate('dau ham A', (ham[0][0], ham[0][1]), (250, 6), color='#062', fontsize=10,
                fontweight='bold', arrowprops=dict(arrowstyle='->', color='#062'))
    a2.annotate('dau ham B', (ham[1][0], ham[1][1]), (250, -42), color='#062', fontsize=10,
                fontweight='bold', arrowprops=dict(arrowstyle='->', color='#062'))
    a2.annotate('TCP = TRUNG DIEM hai dau ham', (tcp[0], tcp[1]), (246, -25),
                color='#0050b0', fontsize=10, fontweight='bold',
                arrowprops=dict(arrowstyle='->', color='#0050b0', lw=2))
    a2.annotate('', (ham[0][0], ham[0][1]), (ham[1][0], ham[1][1]),
                arrowprops=dict(arrowstyle='<|-|>', color='#062', lw=1.6))
    a2.annotate('ho %.1f mm' % np.linalg.norm(ham[0] - ham[1]),
                (tcp[0] + 9, tcp[1]), color='#062', fontsize=9, rotation=90, va='center')
    a2.set_title('Phong to cum kim, nhin TU TREN (kim MO, q6 = 0)', fontsize=11)

    f.suptitle('HAI MOC DE DO', fontsize=13)
    f.tight_layout()
    f.savefig(duong, dpi=105)
    print('da ghi %s' % duong)
    print('  GOC (0,0,0) = truc khop 1 cat mat TREN thot go')
    print('  TCP the gioi        = (%.1f, %.1f, %.1f) mm' % tuple(tcp))
    print('  dau ham A           = (%.1f, %.1f, %.1f) mm' % tuple(ham[0]))
    print('  dau ham B           = (%.1f, %.1f, %.1f) mm' % tuple(ham[1]))
    print('  ho giua hai dau ham = %.1f mm' % np.linalg.norm(ham[0] - ham[1]))
    print('  TCP trong he link_6 = (%.3f, %.3f, %.3f) mm' % tuple(dh.DIEM_TCP * 1000))


if __name__ == '__main__':
    ve(sys.argv[1] if len(sys.argv) > 1 else 'moc.png')
