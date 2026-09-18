"""
Do cac thong so DAI cua bang DH TRUC TIEP tu mo hinh CAD (canhtay_moi/mo_hinh/canhtay.FCStd),
roi doi chieu voi bang DH dang dung trong ros2_ws.

CHAY: KIT_MAIN=1 freecad.cmd canhtay_moi/script/do_bang_dh.py
Chi IN ra, khong sua file nao.
"""
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIT_MAIN', None))
import doc_kit as dk
import dung_kit as dg
import xuat_ros2 as xr


def phap_tuyen_chung(p1, a1, p2, a2):
    """(khoang cach, chan tren truc 1, chan tren truc 2) giua 2 duong thang cheo/song song."""
    w = p2.sub(p1)
    n = a1.cross(a2)
    if n.Length < 1e-6:                                   # song song
        v = w.sub(App.Vector(a1).multiply(w.dot(a1)))
        return v.Length, App.Vector(p1), p1.add(v)
    n.normalize()
    kc = abs(w.dot(n))
    # giai he 2 an de tim 2 chan
    a11, a12, a22 = a1.dot(a1), -a1.dot(a2), a2.dot(a2)
    b1, b2 = w.dot(a1), w.dot(a2)
    det = a11 * a22 - a12 * a12
    t = (b1 * a22 + a12 * b2) / det
    s = (a11 * b2 + a12 * b1) / det
    return kc, p1.add(App.Vector(a1).multiply(t)), p2.add(App.Vector(a2).multiply(s))


def main():
    doc, _ = dg.dung_tai_lieu()
    truc = xr.truc_khop(doc)
    mon = {xr.ten_ngan(o.Label): o for o in doc.Objects if o.TypeId == 'Part::Feature'}

    P = {i: App.Vector(truc['link_%d' % i][0]) for i in range(1, 7)}
    A = {i: App.Vector(truc['link_%d' % i][1]) for i in range(1, 7)}

    print('=== TRUC 6 KHOP (he robot: goc = tam de tren truc khop 1, z = 0 mat day de) ===')
    for i in range(1, 7):
        print('  J%d qua (%7.2f,%7.2f,%7.2f)  huong (%6.3f,%6.3f,%6.3f)'
              % (i, P[i].x, P[i].y, P[i].z, A[i].x, A[i].y, A[i].z))

    print()
    print('=== KHOANG CACH PHAP TUYEN CHUNG + DO LECH DOC TRUC ===')
    for i in range(1, 6):
        kc, c1, c2 = phap_tuyen_chung(P[i], A[i], P[i + 1], A[i + 1])
        goc = App.Vector(A[i]).getAngle(A[i + 1]) * 180 / 3.14159265358979
        print('  J%d -> J%d : a = %7.2f mm | alpha = %6.2f do | chan tren J%d tai z = %7.2f'
              % (i, i + 1, kc, goc, i, c1.z))

    # tool0 = tam 2 ma kep (2 chi tiet '5. holder')
    ma = [mon[t].Shape for t in ('5. holder-1', '5. holder-2')]
    tam = ma[0].BoundBox.Center.add(ma[1].BoundBox.Center).multiply(0.5)
    print()
    print('=== DIEM TOOL0 (tam giua 2 ma kep "5. holder") ===')
    print('  tool0 tai (%7.2f,%7.2f,%7.2f)' % (tam.x, tam.y, tam.z))
    for i in (5, 6):
        w = tam.sub(P[i])
        doc_truc = w.dot(A[i])
        vuong = w.sub(App.Vector(A[i]).multiply(doc_truc)).Length
        print('  tu J%d: doc truc %7.2f mm | vuong goc truc %7.2f mm | thang %7.2f mm'
              % (i, doc_truc, vuong, w.Length))

    print()
    print('=== DOI CHIEU VOI BANG DH DANG DUNG (ros2_ws/.../dong_hoc_v2.py) ===')
    kc12, c1, _ = phap_tuyen_chung(P[1], A[1], P[2], A[2])
    kc23, _, _ = phap_tuyen_chung(P[2], A[2], P[3], A[3])
    kc34, _, _ = phap_tuyen_chung(P[3], A[3], P[4], A[4])
    kc45, _, _ = phap_tuyen_chung(P[4], A[4], P[5], A[5])
    bang = [
        ('d1  (hang 1)  cao truc khop 1 tren mat de', 45.5, P[1].z),
        ('d2  (hang 2)  truc khop 1 -> mat phang khop 2', 15.5, c1.z - P[1].z),
        ('a3  (hang 3)  lech ngang khop 1 -> mat phang tay', 21.0, kc12),
        ('a_dot_23 (hang 5)  khop 2 -> khop 3', 104.0, kc23),
        ('a_dot_34 (hang 6)  khop 3 -> khop 4', 98.0, kc34),
        ('a7  (hang 8)  khop 4 -> khop 5', 24.0, kc45),
    ]
    print('%-52s %9s %9s %9s' % ('thong so', 'dang dung', 'tu CAD', 'lech'))
    for ten, cu, moi in bang:
        print('%-52s %9.2f %9.2f %+9.2f' % (ten, cu, moi, moi - cu))
    sys.stdout.flush()


if _CHAY:
    main()
