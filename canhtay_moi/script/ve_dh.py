"""
Ve cac doan a, d cua bang DH LEN CHINH CANH TAY de nhin thay "do tu dau toi dau".

Van de: nhin bang DH chi thay con so, khong biet `a3 = 101.987mm` la do tu diem nao toi
diem nao tren canh tay that. Script nay dung hinh hoc do ngay tren mo hinh, roi xuat ra
file FreeCAD mo len xem duoc.

MOI HANG DH LA MOT DUONG GAP KHUC 2 DOAN, di tu goc khung truoc toi goc khung nay:

    O(i-1)  --- a(i-1) doc theo truc x(i-1) --->  diem goc  --- d(i) doc theo truc z(i) --->  O(i)

Tuc la: KHONG phai "khoang cach giua hai khop", ma la hai canh goc vuong cua duong gap
khuc noi hai GOC KHUNG DH. Goc khung DH lai khong nam tren tam lo khop (xem `giai_tay_bang_dh.md`
muc 6) ma nam o CHAN DUONG VUONG GOC CHUNG giua hai truc khop ke nhau.

Mau sac trong file xuat ra:
    do   = doan a (doc truc x cua khung truoc)
    xanh = doan d (doc truc z cua khung nay)
    vang = truc z cua tung khop (keo dai 40mm cho de nhin)

CHAY TU GOC REPO:
    KIT_MAIN=1 freecad.cmd canhtay_moi/script/ve_dh.py
  -> canhtay_moi/mo_hinh/canhtay_bang_dh.FCStd
"""
import math
import os
import sys

import numpy as np
import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIT_MAIN', None))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'ros2', 'canhtay_kit'))

FILE_VAO = 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd'
FILE_RA = 'canhtay_moi/mo_hinh/canhtay_bang_dh.FCStd'

DAI_TRUC_Z = 40.0        # mm - chi de nhin, khong mang y nghia so lieu
MAU = {'a': (1.0, 0.1, 0.1), 'd': (0.1, 0.4, 1.0), 'z': (1.0, 0.85, 0.0)}


def doan_dh():
    """Moi hang BANG_DH -> (hang, a, d, O_truoc, goc_vuong, O_hang), don vi MET.

    DI THANG QUA BANG_DH chu khong tinh lai a,d tu hinh hoc. Ly do: hai truc khop 2-3
    SONG SONG nen chan duong vuong goc chung khong duy nhat - tinh lai se ra mot diem
    khac tren cung truc, lech ~0.012mm so voi so trong bang. Ma muc dich cua hinh nay
    la chi ra dung CON SO TRONG BANG do tu dau toi dau, nen phai lay so tu bang.

    Craig: T(i-1->i) = Rot(x,alpha) . Tx(a) . Rot(z,theta) . Tz(d)
      - Rot(x,alpha) khong doi goc, cung khong doi truc X  -> `a` chay tu O(i-1) DOC TRUC X(i-1)
      - Rot(z,theta) khong doi goc                          -> `d` chay tu goc vuong DOC TRUC Z(i)
    """
    from canhtay_kit import dong_hoc as dh

    ra = []
    T = np.eye(4)
    for i, (alpha, a, d, theta, _bien) in enumerate(dh.BANG_DH):
        O_tr, X_tr = T[:3, 3].copy(), T[:3, 0].copy()
        A = T @ dh._hang_dh(alpha, a, 0.0, 0.0)        # da quay x va tinh tien a -> goc vuong
        T = A @ dh._hang_dh(0.0, 0.0, theta, d)        # quay z roi tinh tien d -> khung i
        ra.append((i + 1, a, d, O_tr, A[:3, 3].copy(), T[:3, 3].copy(), X_tr, T[:3, 2].copy()))
    return ra


def _doan(doc, ten, p1, p2, mau):
    """Ve mot doan thang (don vi mm) va to mau."""
    o = doc.addObject('Part::Feature', ten.replace(' ', '_'))
    o.Label = ten
    o.Shape = Part.makeLine(App.Vector(*p1), App.Vector(*p2))
    if o.ViewObject is not None:                  # chay headless thi khong co ViewObject
        o.ViewObject.LineColor = mau
        o.ViewObject.LineWidth = 4.0
    return o


def ve(doc):
    """Ve toan bo doan a, d, z len tai lieu. Tra ve danh sach mo ta de in ra man hinh."""
    mm = 1000.0
    ghi_chu = []

    for hang, a, d, O_tr, goc_vuong, O_i, X_tr, Z_i in doan_dh():
        # kiem lai: duong gap khuc phai toi DUNG goc khung. Nguong 1 micron - duoi nua la
        # nhieu dau phay dong (1e-6 mm = 1 nanomet, vo nghia), tren nua moi la sai that.
        lech = np.linalg.norm((O_tr + a * X_tr + d * Z_i) - O_i) * mm
        if lech > 1e-3:
            raise RuntimeError('hang %d: a,d khong dung toi goc khung, lech %.6f mm' % (hang, lech))

        if abs(a) * mm > 1e-3:
            _doan(doc, 'a%d = %.3f mm' % (hang, a * mm), O_tr * mm, goc_vuong * mm, MAU['a'])
        if abs(d) * mm > 1e-3:
            _doan(doc, 'd%d = %.3f mm' % (hang, d * mm), goc_vuong * mm, O_i * mm, MAU['d'])
        _doan(doc, 'z%d (truc khung %d)' % (hang, hang),
              (O_i - Z_i * (DAI_TRUC_Z / 2 / mm)) * mm,
              (O_i + Z_i * (DAI_TRUC_Z / 2 / mm)) * mm, MAU['z'])

        ghi_chu.append((hang, a * mm, d * mm, O_tr * mm, goc_vuong * mm, O_i * mm))

    doc.recompute()
    return ghi_chu


def main():
    doc = App.openDocument(os.path.abspath(FILE_VAO))
    ghi_chu = ve(doc)
    print('%-5s %12s %12s   %-26s %-26s %s'
          % ('hang', 'a (mm)', 'd (mm)', 'tu O(i-1)', 'qua goc vuong', 'toi O(i)'))
    for i, a, d, o_tr, gv, o_i in ghi_chu:
        print('%-5d %12.4f %12.4f   (%6.1f,%6.1f,%6.1f)   (%6.1f,%6.1f,%6.1f)   (%6.1f,%6.1f,%6.1f)'
              % (i, a, d, o_tr[0], o_tr[1], o_tr[2], gv[0], gv[1], gv[2], o_i[0], o_i[1], o_i[2]))
    doc.saveAs(os.path.abspath(FILE_RA))
    print()
    print('DA LUU %s' % FILE_RA)
    print('Mo len xem: do = doan a, xanh = doan d, vang = truc z cua khop.')
    sys.stdout.flush()


if _CHAY:
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
