"""
Test oc vit khop lo tren mo_hinh/canhtay_tu_the_base.FCStd (file gui ban) - xem chinh_oc.py.
CHAY TU GOC REPO (~6 phut, test va cham chay boolean tren 157 mon oc):
    KIEM_OC=1 freecad.cmd canhtay_moi/script/kiem_tra_oc.py 2>&1 | grep -E "OK|FAIL|TEST|xception"
"""
import math
import os
import sys

import FreeCAD as App

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIEM_OC', None))
import chinh_oc as co
import dong_gripper as dgr
import tu_the_base as tb

GOC = '/home/ncd/learnspaces/robot'
FILE_NGUON = os.path.join(GOC, 'canhtay_moi/mo_hinh/canhtay.FCStd')
FILE_BASE = os.path.join(GOC, 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd')
FILE_GOI = os.path.join(GOC, 'canhtay_moi/goi_gui_ban/freecad/canhtay_tu_the_base.FCStd')
FILE_GOI_STEP = os.path.join(GOC, 'canhtay_moi/goi_gui_ban/freecad/canhtay_tu_the_base.step')
DONG_TRUC = 0.02        # mm - lech tam toi da de coi la dong truc

# Va cham oc <-> ket cau CO SAN trong file STEP, khong phai lech lo - giu lai co chu y:
CHO_PHEP_CHAM = {
    # oc giua horn van thang vao truc then servo (lo mo hinh O2.5 nho hon oc) - dung that
    ('pan cross head_am 1-27', 'Servo assembly 1-2/Servo 3-1'),
    ('pan cross head_am-63', 'Servo 3-3'),
    ('pan cross head_am-67', 'Servo assembly 1-5/Servo 3-1'),
    ('pan cross head_am-68', 'Servo assembly 1-3/Servo 3-1'),
    # 4 oc bat holder 2 vao horn 1: dai hon chong chi tiet, mui oc cham vo servo 1 (~1-1.5 mm3)
    ('pan cross head_am 1-13', 'Servo assembly 1-1/Servo 3-1'),
    ('pan cross head_am 1-14', 'Servo assembly 1-1/Servo 3-1'),
    ('pan cross head_am 1-15', 'Servo assembly 1-1/Servo 3-1'),
    ('pan cross head_am 1-17', 'Servo assembly 1-1/Servo 3-1'),
    # lo horn 2 va lo gia chu U-2 lech nhau 0.657 mm - sua phai doi cho gia chu U (doi bang DH)
    ('pan cross head_am 1-19', '1. Disk 1 (edited)-1'),
    # oc vong bi da ve dung truc vong bi; lo O3 vach holder lech 1.505 mm (loi chi tiet holder)
    ('pan cross head_am 1-22', 'Servo assembly 1-2/4. intermidiate servo holder- independent-1'),
    ('pan cross head_am 1-53', 'Servo assembly 1-3/4. intermidiate servo holder- independent-1'),
    ('pan cross head_am 1-54', 'Servo assembly 1-5/4. intermidiate servo holder- independent-1'),
}
_mo = {}


def mo(path):
    if path not in _mo:
        _mo[path] = App.openDocument(path)
    return _mo[path]


def lech_tam(q, p, a):
    v = q - p
    return (v - a * v.dot(a)).Length


def test_oc_vong_bi_dong_truc_vong_bi():
    """Oc, tan, long den thuong o truc phu khop 2/3/4 phai dong truc vong bi (long den hep)."""
    t = co.bang_mon(mo(FILE_BASE))
    for k, (bac, ds) in co.TRUC_PHU.items():
        p, a = co.truc_mon(t[bac].Shape)
        for ten in ds:
            q, b = co.truc_mon(t[ten].Shape)
            assert abs(b.dot(a)) > 0.9999, (k, ten)
            assert lech_tam(q, p, a) < DONG_TRUC, (k, ten, lech_tam(q, p, a))


def test_horn_khop6_trung_lo_banh_rang_va_2_oc():
    t = co.bang_mon(mo(FILE_BASE))
    p, a = co.truc_horn(t[co.HORN6].Shape)
    lo_horn = co.lo_quanh_truc(t[co.HORN6].Shape, 3.0, p, a, co.BAN_KINH_LO_HORN)
    lo_br = co.lo_quanh_truc(t[co.BANH_RANG].Shape, 3.0, p, a, co.BAN_KINH_LO_HORN)
    assert len(lo_horn) == 4 and len(lo_br) == 2, (len(lo_horn), len(lo_br))
    for q in lo_br:
        assert min(lech_tam(h, q, a) for h in lo_horn) < DONG_TRUC
    for ten in co.OC_HORN6:
        q, _ = co.truc_mon(t[ten].Shape)
        assert min(lech_tam(q, g, a) for g in lo_br) < DONG_TRUC, ten


def test_dong_kim_keo_horn_va_oc_theo_banh_rang():
    """Horn 6 bat cung banh rang dan dong: khep kim thi 2 oc phai o lai trong lo banh rang,
    va truc khop 6 (lo O21 cua horn) khong duoc xe dich."""
    doc = App.openDocument(FILE_NGUON)
    try:
        t = co.bang_mon(doc)
        p0, a0 = co.truc_horn(t[co.HORN6].Shape)
        dgr.dong_kim(doc)
        p1, a1 = co.truc_horn(t[co.HORN6].Shape)
        assert abs(a1.dot(a0)) > 1 - 1e-9 and lech_tam(p1, p0, a0) < 1e-6, (p0, p1)
        lo_br = co.lo_quanh_truc(t[co.BANH_RANG].Shape, 3.0, p1, a1, co.BAN_KINH_LO_HORN)
        for ten in co.OC_HORN6:
            q, _ = co.truc_mon(t[ten].Shape)
            assert min(lech_tam(q, g, a1) for g in lo_br) < DONG_TRUC, ten
    finally:
        App.closeDocument(doc.Name)


def test_oc_tai_servo_dung_lo_chi_tiet_ben_kia():
    t = co.bang_mon(mo(FILE_BASE))
    for ten, ref, d in co.THEO_LO:
        q, b = co.truc_mon(t[ten].Shape)
        p, _ = co.lo_gan(t[ref].Shape, d, q, b)
        assert lech_tam(q, p, b) < DONG_TRUC, (ten, ref, lech_tam(q, p, b))


def test_tru_do_kim_dong_truc_oc():
    t = co.bang_mon(mo(FILE_BASE))
    for tru, oc in co.TRU_DO:
        p, a = co.truc_mon(t[oc].Shape)
        q, _ = co.truc_mon(t[tru].Shape)
        assert lech_tam(q, p, a) < DONG_TRUC, (tru, lech_tam(q, p, a))


def test_bo_oc_de_khong_co_lo():
    t = co.bang_mon(mo(FILE_BASE))
    for ten in co.BO_KHONG_LO:
        assert ten not in t, ten
    assert len(t) == 198 - len(co.BO_KHONG_LO), len(t)


def test_moi_tan_long_den_dong_truc_oc_cua_no():
    """Moi tan/long den co oc song song di qua (lech < 3 mm, chong doan truc) thi oc gan nhat
    phai DONG TRUC - bat loi 'long den truot khoi oc' o bat ky khop nao."""
    doc = mo(FILE_BASE)
    oc = [o for o in doc.Objects if o.TypeId == 'Part::Feature' and co.la_oc(o.Label)]
    vit = [o for o in oc if co.la_vit(o.Label)]
    truc = {o.Name: co.truc_mon(o.Shape) for o in oc}
    sai = []
    for o in oc:
        if co.la_vit(o.Label):
            continue
        q, a = truc[o.Name]
        bb = App.BoundBox(o.Shape.BoundBox)
        bb.enlarge(3.0)
        kc = [lech_tam(truc[v.Name][0], q, a) for v in vit
              if bb.intersect(v.Shape.BoundBox) and abs(truc[v.Name][1].dot(a)) > 0.99]
        kc = [x for x in kc if x < 3.0]
        if kc and min(kc) > DONG_TRUC:
            sai.append((co.ten_ngan(o.Label), round(min(kc), 3)))
    assert not sai, sai


def test_khong_oc_nao_dam_vao_ket_cau():
    """Giao the tich oc <-> ket cau > 0.5 mm3 = oc khong nam trong lo (tru danh sach co san)."""
    doc = mo(FILE_BASE)
    ds = [o for o in doc.Objects if o.TypeId == 'Part::Feature']
    kc = [o for o in ds if not co.la_oc(o.Label)]
    sai = []
    for o in ds:
        if not co.la_oc(o.Label):
            continue
        bb = App.BoundBox(o.Shape.BoundBox)
        bb.enlarge(0.5)
        for x in kc:
            if not bb.intersect(x.Shape.BoundBox) or o.Shape.distToShape(x.Shape)[0] > 1e-6:
                continue
            cap = (co.ten_ngan(o.Label), co.ten_ngan(x.Label))
            if cap in CHO_PHEP_CHAM:
                continue
            v = o.Shape.common(x.Shape).Volume
            if v > 0.5:
                sai.append(cap + (round(v, 2),))
    assert not sai, sai


def test_ket_cau_khong_xe_dich():
    """chinh_oc chi duoc dung vao oc, 2 tru do va horn 6 (xoay quanh CHINH truc no):
    moi chi tiet ket cau khac trung khit ban xoay ve base khong qua chinh_oc; 6 truc khop giu nguyen."""
    import xuat_ros2 as xr
    ref = App.openDocument(FILE_NGUON)
    try:
        dgr.dong_kim(ref)
        tb.xoay_ve_base(ref)
        r = co.bang_mon(ref)
        m = co.bang_mon(mo(FILE_BASE))
        doi = {t for t, _ in co.TRU_DO} | {co.HORN6}
        for ten, o in r.items():
            if co.la_oc(o.Label) or ten in doi:
                continue
            d = (o.Shape.BoundBox.Center - m[ten].Shape.BoundBox.Center).Length
            assert d < 1e-6 and abs(o.Shape.Volume - m[ten].Shape.Volume) < 1e-6, (ten, d)
        t0, t1 = xr.truc_khop(ref), xr.truc_khop(mo(FILE_BASE))
        for k in t0:
            (p0, a0), (p1, a1) = t0[k], t1[k]
            assert abs(a0.dot(a1)) > 1 - 1e-9 and lech_tam(p1, p0, a0) < 1e-6, k
    finally:
        App.closeDocument(ref.Name)


def test_goi_gui_ban_trung_mo_hinh():
    """File trong goi phai la ban moi nhat: cung mon, cung vi tri; STEP cung so solid + the tich."""
    a, b = co.bang_mon(mo(FILE_BASE)), co.bang_mon(mo(FILE_GOI))
    assert set(a) == set(b), sorted(set(a) ^ set(b))
    for ten in a:
        assert (a[ten].Shape.BoundBox.Center - b[ten].Shape.BoundBox.Center).Length < 1e-6, ten
    import Part
    s = Part.read(FILE_GOI_STEP)
    ss = [x for o in a.values() for x in o.Shape.Solids]
    assert len(s.Solids) == len(ss), (len(s.Solids), len(ss))
    v0, v1 = sum(x.Volume for x in ss), s.Volume
    assert abs(v1 - v0) / v0 < 1e-3, (v0, v1)


def main():
    ten = [k for k in sorted(globals()) if k.startswith('test_')]
    hong = 0
    for k in ten:
        try:
            globals()[k]()
            print('  OK   %s' % k)
        except Exception as e:
            hong += 1
            print('  FAIL %s: %r' % (k, e))
        sys.stdout.flush()
    print('TAT CA TEST DAT.' if not hong else '%d/%d TEST HONG.' % (hong, len(ten)))
    sys.stdout.flush()
    return hong


if _CHAY:
    main()
