"""
So bang DH cu (DHViz / ros2 canhtay_arm) voi bang suy tu CAD.

Hai bang tham so hoa khac nhau nen so tung o a/d/alpha la vo nghia - cung mot co cau
van ra hai bang khac nhau tuy cach dat goc khung. Phai so BAT BIEN HINH HOC: goc va
khoang cach giua hai truc khop lien tiep. Hai dai luong nay khong doi du dat khung kieu
gi, cung khong doi theo tu the (q_i quay truc i+1 QUANH truc i nen giu nguyen ca hai).

Chay:  cd ros2_ws && source install/setup.bash
       python3 ../canhtay_moi/script/so_bang_dh.py
"""
import math
import os
import sys

import numpy as np

_G = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_G, 'canhtay'))
sys.path.insert(0, os.path.join(_G, 'canhtay_moi', 'ros2', 'canhtay_kit'))

import dong_hoc_v2 as cu                      # noqa: E402
from canhtay_kit import dong_hoc as dh        # noqa: E402


def khoang_cach_hai_truc(p1, z1, p2, z2):
    """Khoang cach ngan nhat giua hai duong thang trong khong gian (m)."""
    n = np.cross(z1, z2)
    w = np.asarray(p2, float) - np.asarray(p1, float)
    if np.linalg.norm(n) < 1e-7:              # song song -> lay phan vuong goc
        return float(np.linalg.norm(w - (w @ z1) * z1))
    return float(abs(w @ (n / np.linalg.norm(n))))


def truc_mo_hinh_cu():
    F = cu.fk_all(np.zeros(5))
    hang = [i for i, r in enumerate(cu.DH_ROWS) if r[4] is not None]
    return [F[i][:3, 3] for i in hang], [F[i][:3, 2] for i in hang]


def main():
    Pc, Zc = truc_mo_hinh_cu()
    Pm, _, Zm = dh.khung(np.zeros(dh.SO_KHOP))
    print('BAT BIEN HINH HOC giua hai truc khop lien tiep')
    print('  cap  |       GOC giua hai duong thang      |      KHOANG CACH hai truc')
    print('       |  DHViz/cu    CAD moi     lech       |  DHViz/cu    CAD moi     lech')
    print('-' * 82)
    for i in range(len(Pc) - 1):
        gc = math.degrees(math.acos(abs(np.clip(Zc[i] @ Zc[i + 1], -1, 1))))
        gm = math.degrees(math.acos(abs(np.clip(Zm[i] @ Zm[i + 1], -1, 1))))
        kc = khoang_cach_hai_truc(Pc[i], Zc[i], Pc[i + 1], Zc[i + 1]) * 1000
        km = khoang_cach_hai_truc(Pm[i], Zm[i], Pm[i + 1], Zm[i + 1]) * 1000
        print('  %d-%d  | %8.3f do %8.3f do %+7.3f    | %8.2f mm %8.2f mm %+7.2f mm  %s'
              % (i + 1, i + 2, gc, gm, gm - gc, kc, km, km - kc,
                 'OK' if abs(gm - gc) < 0.5 and abs(km - kc) < 1.0 else 'KHAC'))
    print()
    print('Goc quy ve giua hai DUONG THANG (bo dau) - chieu duong cua truc la quy uoc,')
    print('khong phai hinh hoc.')


if __name__ == '__main__':
    main()
