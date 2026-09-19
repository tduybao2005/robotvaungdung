"""
Ve hinh chieu BANG: thot go tron + hai tam de + cac kich thuoc, de user doi chieu bang mat.

Moi con so deu doc tu nguon that (mesh base_link + world SDF), khong go tay, nen hinh
nay sai la mo hinh sai chu khong phai hinh ve sai.

Chay:  cd ros2_ws && source install/setup.bash
       python3 ../canhtay_moi/script/ve_thot.py [duong_file.png]
"""
import os
import struct
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt          # noqa: E402
import numpy as np                        # noqa: E402
from matplotlib.patches import Circle, Rectangle   # noqa: E402

# 4 khoang mep de -> mep thot, user do 19/09/2026 (mm): +X, -X, +Y, -Y.
# Ve ra de user xac nhan TOI HIEU DUNG cho dat thuoc truoc khi ho do lai.
DO_USER = (89.5, 83.0, 85.0, 85.0)

from ament_index_python.packages import get_package_share_directory   # noqa: E402


def _chia_tam(P, hut=8.0):
    """Tach lop day thanh cac TAM roi theo truc X (de kit co 2 tam nhom rieng)."""
    x = np.sort(np.unique(P[:, 0]))
    cat = [0] + [i for i in range(1, len(x)) if x[i] - x[i - 1] > hut] + [len(x)]
    ra = []
    for a, b in zip(cat[:-1], cat[1:]):
        lo, hi = x[a], x[b - 1]
        m = P[(P[:, 0] >= lo - 1e-6) & (P[:, 0] <= hi + 1e-6)]
        # >10 mm: hai tam nhom that rong ~20 mm; giua chung con mot dai rong 5.2 mm la
        # thanh dung cua gia chu U do servo 1, khong phai tam de - bo di cho khoi roi hinh.
        if hi - lo > 10.0:
            ra.append((lo, hi, m[:, 1].min(), m[:, 1].max()))
    return ra


def doc_tat_ca():
    M = get_package_share_directory('canhtay_kit')
    d = open(os.path.join(M, 'meshes', 'base_link.stl'), 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    v = np.frombuffer(bytearray(d[84:84 + n * 50]), dtype=np.uint8).reshape(n, 50)[:, 12:48].copy()
    P = np.unique(v.view('<f4').reshape(n * 3, 3).astype(float).round(3), axis=0)
    tam = _chia_tam(P[P[:, 2] <= 4.0])

    w = ET.parse(os.path.join(M, 'worlds', 'ban_ve.sdf')).getroot()
    m = w.find("world/model[@name='thot_go']")
    p = [float(x) for x in m.find('pose').text.split()]
    lk = m.find("link[@name='thot']")
    lp = [float(x) for x in lk.find('pose').text.split()]
    r = float(lk.find('visual/geometry/cylinder/radius').text) * 1000
    return tam, ((p[0] + lp[0]) * 1000, (p[1] + lp[1]) * 1000), r


def ve(duong):
    tam, (cx, cy), R = doc_tat_ca()
    f, ax = plt.subplots(figsize=(9, 9))
    ax.add_patch(Circle((cx, cy), R, fc='#d9a86a', ec='#8a6030', lw=2, zorder=1))
    ax.plot([cx], [cy], '+', color='#8a6030', ms=14, mew=2, zorder=4)
    ax.annotate('tam THOT', (cx, cy), (cx - 46, cy + 12), color='#7a4f22', fontsize=9)

    for i, (x0, x1, y0, y1) in enumerate(tam, 1):
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='#3a3a3a', ec='black',
                               lw=1.2, zorder=3))
        ax.annotate('tam de %d\n%.1f x %.1f' % (i, x1 - x0, y1 - y0),
                    ((x0 + x1) / 2, y1 + 6), color='black', fontsize=8, ha='center')

    ax.plot([0], [0], 'o', color='#c00', ms=9, zorder=6)
    ax.annotate('truc khop 1\n(goc toa do)', (0, 0), (14, -30), color='#c00', fontsize=9,
                arrowprops=dict(arrowstyle='->', color='#c00'))
    ax.annotate('', (118, 72), (30, 72), arrowprops=dict(arrowstyle='-|>', color='#c00', lw=2))
    ax.annotate('huong canh tay chia ra o BASE (+X)', (118, 72), (74, 78), color='#c00',
                fontsize=9, ha='center')

    xb = max(t[1] for t in tam)          # mep de phia +X (huong tay chia ra)
    xa = min(t[0] for t in tam)          # mep de phia -X
    yb = max(t[3] for t in tam)          # mep de phia +Y (canh TREN trong hinh)
    ya = min(t[2] for t in tam)          # mep de phia -Y (canh DUOI trong hinh)

    # 4 diem CUC TRI cua duong tron - "dinh hinh tron" theo tung phia
    for px, py in ((cx + R, cy), (cx - R, cy), (cx, cy + R), (cx, cy - R)):
        ax.plot([px], [py], 'o', color='#8a3000', ms=7, zorder=7)

    # duong giong tu 4 mep de ra cho de doi chieu bang mat
    ax.plot([xb, xb], [ya - 20, cy + R + 22], color='#0050b0', lw=0.9, ls=':', zorder=5)
    ax.plot([xa, xa], [ya - 20, cy + R + 22], color='#0050b0', lw=0.9, ls=':', zorder=5)
    ax.plot([xa - 22, cx + R + 22], [yb, yb], color='#0050b0', lw=0.9, ls=':', zorder=5)
    ax.plot([xa - 22, cx + R + 22], [ya, ya], color='#0050b0', lw=0.9, ls=':', zorder=5)

    # Hai phep do Y ve o giua TAM DE 2 chu khong o dinh duong tron: dinh duong tron nam
    # trong KHE giua hai tam de nen khong ke thuoc len do duoc. Do thang dung tai tam de 2
    # cho 84.35 mm, khop so user do (85.0) trong 0.6 mm - con do len dinh tron thi ra
    # 87.25, lech 2.2 mm. Nen day moi la cho user thuc su dat thuoc.
    xm = sum(tam[-1][:2]) / 2                       # giua tam de 2 theo X
    h = float(np.sqrt(R ** 2 - (xm - cx) ** 2))
    for a, b, ngang, do, ten in (((xb, cy), (cx + R, cy), True, DO_USER[0], '+X: phia tay chia ra'),
                                 ((cx - R, cy), (xa, cy), True, DO_USER[1], '-X: phia sau'),
                                 ((xm, yb), (xm, cy + h), False, DO_USER[2], '+Y: canh TREN'),
                                 ((xm, cy - h), (xm, ya), False, DO_USER[3], '-Y: canh DUOI')):
        tinh = (b[0] - a[0]) if ngang else (b[1] - a[1])
        khop = abs(tinh - do) < 2.5
        mau = '#0a7a24' if khop else '#c00'
        ax.annotate('', b, a, arrowprops=dict(arrowstyle='<|-|>', color=mau, lw=2.2))
        tx, ty = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        ax.annotate('%s\nban do %.1f\nmo hinh %.1f' % (ten, do, tinh),
                    (tx, ty), (tx, ty + (16 if ngang else 0)),
                    color=mau, fontsize=9, ha='center',
                    va='bottom' if ngang else 'center', fontweight='bold',
                    bbox=dict(boxstyle='round,pad=0.25', fc='white', ec=mau, alpha=0.9))

    ax.set_xlim(cx - R - 45, cx + R + 45)
    ax.set_ylim(cy - R - 45, cy + R + 45)
    ax.set_aspect('equal')
    ax.grid(alpha=0.25, ls=':')
    ax.set_xlabel('X (mm) - huong canh tay chia ra o base ->')
    ax.set_ylabel('Y (mm) - doc theo hang 3 lo')
    ax.set_title('TOI HIEU 4 PHEP DO CUA BAN NHU THE NAY - dung khong?\n'
                 'hai mui ten NGANG: do tai y = 0.  hai mui ten DUNG: do thang len tai giua tam de 2\n'
                 'xanh = khop mo hinh    do = lech qua 2.5 mm', fontsize=10)
    f.tight_layout()
    f.savefig(duong, dpi=110)
    print('da ghi %s' % duong)
    print('  thot: tam (%.2f, %.2f) mm, ban kinh %.2f mm' % (cx, cy, R))
    for i, (x0, x1, y0, y1) in enumerate(tam, 1):
        print('  tam de %d: x %+7.2f..%+7.2f  y %+7.2f..%+7.2f' % (i, x0, x1, y0, y1))
    print('  khoang mep de -> mep thot:          mo hinh  /  ban do  /  lech')
    for nhan, tinh, do in (('+X (phia tay chia ra)', cx + R - xb, DO_USER[0]),
                           ('-X (phia sau)        ', xa - (cx - R), DO_USER[1]),
                           ('+Y (canh TREN)       ', cy + h - yb, DO_USER[2]),
                           ('-Y (canh DUOI)       ', ya - (cy - h), DO_USER[3])):
        print('    %s  %7.2f  /  %5.1f  /  %+5.2f mm' % (nhan, tinh, do, tinh - do))


if __name__ == '__main__':
    ve(sys.argv[1] if len(sys.argv) > 1 else 'thot_de.png')
