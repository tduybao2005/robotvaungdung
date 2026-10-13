"""Kiem tra mo hinh FreeCAD xe mecanum.  CHAY TU GOC REPO:
    freecad.cmd mobile_robot/cad/kiem_tra_xe.py
In 'TAT CA TEST DAT.' va thoat 0; hong thi in FAIL + traceback va thoat 1. freecad.cmd khong truyen
ma loi cua sys.exit -> flush roi os._exit (giong cad/khung_robot/kiem_tra_cad.py).
"""
import copy
import math
import os
import sys
import traceback

sys.path.insert(0, os.path.join(os.getcwd(), 'mobile_robot', 'cad'))
import FreeCAD as App  # noqa: E402
import Part  # noqa: E402
import dung_xe as dx  # noqa: E402  (khong co XE_MAIN -> import khong ghi file nao)

hh = dx.hh
TS = hh.doc()


def gan(a, b, tol=0.01):
    return abs(a - b) <= tol


def test_mica_dung_kich_thuoc():
    bb = dx.mica(TS).BoundBox
    assert gan(bb.XMin, -88.5) and gan(bb.XMax, 88.5), bb
    assert gan(bb.YMin, -64.25) and gan(bb.YMax, 64.25), bb
    assert gan(bb.ZMin, 44.0) and gan(bb.ZMax, 49.0), bb


def test_mica_bo_4_goc():
    m = TS['mica']
    r = m['bo_goc']
    s = dx.mica(TS)
    the_tich = (m['doc_x'] * m['ngang_y'] - 4 * (1 - math.pi / 4) * r * r) * m['day']
    assert abs(s.Volume - the_tich) < 0.5, (s.Volume, the_tich)
    # goc vuong cu (88.5, 64.25) da bi cat: diem lui vao 1 mm theo duong cheo nam NGOAI mica
    assert not s.isInside(App.Vector(87.5, 63.25, 46.5), 0.01, True)
    assert not s.isInside(App.Vector(-87.5, -63.25, 46.5), 0.01, True)


def test_banh_nam_gon_trong_bao_48_x_24_5():
    for loai in 'AB':
        s = dx.banh(TS, loai)
        assert s.isValid(), loai
        assert len(s.Solids) == 3 + TS['banh']['so_con_lan'], (loai, len(s.Solids))
        bb = s.optimalBoundingBox()
        assert gan(bb.YMin, -12.25) and gan(bb.YMax, 12.25), (loai, bb)
        assert gan(bb.ZMin, -24.0), (loai, bb)                  # con lan 0 cham san
        for v in (bb.XMin, bb.XMax, bb.ZMax):
            assert 23.0 <= abs(v) <= 24.01, (loai, bb)


def test_con_lan_cham_san_dung_loai():
    for loai in 'AB':
        lan0 = dx.banh(TS, loai).Solids[3]                  # sau may o + 2 dia ben
        pp = lan0.PrincipalProperties
        truc = min(zip(pp['Moments'], (pp['FirstAxisOfInertia'], pp['SecondAxisOfInertia'],
                                       pp['ThirdAxisOfInertia'])),
                   key=lambda t: t[0])[1]                   # truc dai cua con lan = moment nho nhat
        d = hh.huong_con_lan_cham_san(loai)
        # A va B vuong goc nhau (cos = 0) -> nguong 0.95 du phan biet
        assert abs(truc.x * d[0] + truc.y * d[1] + truc.z * d[2]) > 0.95, (loai, truc)


def test_than_xe_dung_vi_tri_va_khe_ho():
    bb = Part.makeCompound(dx.than(TS)).optimalBoundingBox()
    k = hh.khe_ho(TS)
    assert gan(bb.ZMin, k['ke_cach_san']) and gan(bb.ZMax, 49.0), bb    # ke L thap nhat: 9 mm
    assert gan(bb.XMax, 88.5) and gan(bb.YMax, 85.25), bb               # truc motor toi tam banh
    m1, m2 = dx.motor(TS, 1)[1], dx.motor(TS, 2)[1]                    # than motor trai/phai cung x
    assert gan(m1.distToShape(m2)[0], k['hai_motor_cach_nhau']), m1.distToShape(m2)[0]


def test_lap_rap_banh_dung_tam():
    doc = App.newDocument('kiem_lap_rap')
    try:
        dx.dung(doc)
        for so in hh.BANH:
            p = doc.getObject('banh_%d' % so).Placement.Base
            assert all(gan(a, b) for a, b in zip((p.x, p.y, p.z), hh.tam_banh(TS, so))), (so, p)
        con = [o for o in doc.getObject('base_link').Group if o.TypeId == 'Part::Feature']
        assert len(con) == 1 + 4 * 4, len(con)
    finally:
        App.closeDocument(doc.Name)


def test_dung_tu_choi_thong_so_lech():
    ts = copy.deepcopy(TS)
    ts['mica']['ngang_y'] = 130.0                           # quen sua tong 195
    doc = App.newDocument('kiem_lech')
    try:
        try:
            dx.dung(doc, ts)
            raise AssertionError('dung() phai bao loi khi thong so lech')
        except ValueError as e:
            assert 'ngang_ngoai_banh_y' in str(e), e
    finally:
        App.closeDocument(doc.Name)


def test_file_da_xuat():
    """Chi dat SAU khi chay 'XE_MAIN=1 freecad.cmd mobile_robot/cad/dung_xe.py'."""
    assert os.path.getsize(dx.FCSTD) > 10000
    for ten in ('base_link', 'banh_A', 'banh_B'):
        assert os.path.getsize(os.path.join(dx.MESHES, ten + '.stl')) > 10000, ten


def chay():
    hong = 0
    for ten, f in sorted(globals().items()):
        if ten.startswith('test_') and callable(f):
            try:
                f()
                print('OK   ' + ten)
            except Exception:
                hong += 1
                print('FAIL ' + ten)
                traceback.print_exc()
    print('TAT CA TEST DAT.' if hong == 0 else '%d TEST HONG.' % hong)
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(1 if hong else 0)


chay()
