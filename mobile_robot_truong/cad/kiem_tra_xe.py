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
        for ten, goc in (('mica_tren', hh.goc_mica_tren(TS)), ('lidar', hh.goc_lidar(TS))):
            p = doc.getObject(ten).Placement.Base
            assert all(gan(a, b) for a, b in zip((p.x, p.y, p.z), goc)), (ten, p)
        assert [o.Name for o in doc.getObject('mica_tren').Group] == ['mica_tren_hinh'] + [
            'ong_dong_%d' % i for i in hh.BANH]
        assert [o.Name for o in doc.getObject('lidar').Group] == ['lidar_hinh']
    finally:
        App.closeDocument(doc.Name)


def test_khong_con_cham_do_tam_xe():
    """User 17/10/2026: bo tam xe - toa do xe = Pose cua model trong Gazebo (goc base_link, tren mat san)."""
    doc = App.newDocument('kiem_tam_xe')
    try:
        dx.dung(doc)
        assert doc.getObject('tam_xe') is None
        assert [o.Name for o in doc.getObject('xe_mecanum').Group] == (
            ['base_link'] + ['banh_%d' % i for i in hh.BANH] + ['mica_tren', 'lidar'])
    finally:
        App.closeDocument(doc.Name)



def _dat(shape, goc):
    """Shape trong he link (goc = goc link trong base_link, mm) -> ban sao trong he base_link."""
    s = shape.copy()
    s.translate(App.Vector(*goc))
    return s


def _tang_tren():
    """(mica_tren, [4 ong dong], lidar) trong he base_link."""
    g = hh.goc_mica_tren(TS)
    return (_dat(dx.mica_tren(TS), g), [_dat(o, g) for o in dx.ong_dong(TS)],
            _dat(dx.lidar(TS), hh.goc_lidar(TS)))


def test_mica_tren_dung_kich_thuoc_va_bo_4_goc():
    # kich_thuoc.md 20/10/2026: le 21 mm moi ben theo x, 18.5 mm theo y; mat tren cach mat tren mica duoi 47 mm
    s = _tang_tren()[0]
    bb = s.BoundBox
    assert gan(bb.XMin, -67.5) and gan(bb.XMax, 67.5), bb
    assert gan(bb.YMin, -45.75) and gan(bb.YMax, 45.75), bb
    assert gan(bb.ZMin, 91.0) and gan(bb.ZMax, 96.0), bb
    r = TS['mica_tren']['bo_goc']
    assert abs(s.Volume - (135.0 * 91.5 - 4 * (1 - math.pi / 4) * r * r) * 5.0) < 0.5, s.Volume
    assert not s.isInside(App.Vector(66.5, 44.75, 93.5), 0.01, True)


def test_ong_dong_noi_mat_tren_mica_duoi_voi_mat_duoi_mica_tren():
    mica_duoi = dx.mica(TS)
    mica_tren, ong, _ = _tang_tren()
    assert len(ong) == 4
    for so, o in zip(hh.BANH, ong):
        assert o.isValid(), so
        bb = o.BoundBox
        assert gan(bb.ZMin, 49.0) and gan(bb.ZMax, 91.0), (so, bb)
        x, y = hh.tam_ong_dong(TS)[so]
        assert gan((bb.XMin + bb.XMax) / 2, x) and gan((bb.YMin + bb.YMax) / 2, y), (so, bb)
        assert gan(bb.XMax - bb.XMin, TS['ong_dong']['luc_giac']) or gan(
            bb.YMax - bb.YMin, TS['ong_dong']['luc_giac']), (so, bb)   # 2 mat song song cach 5 mm
        for tam in (mica_duoi, mica_tren):
            assert gan(o.distToShape(tam)[0], 0.0), so              # cham ca 2 tam mica
            assert o.common(tam).Volume < 1e-6, so                  # khong dam xuyen


def test_lidar_ngoi_tren_mica_tren_mep_truoc_trung_nhau():
    # user 20/10/2026: RPLIDAR 53 x 53, cao 42 mm; mep ngoai lidar dat o mep ngoai mica tren, giua theo y
    mica_tren, _, li = _tang_tren()
    bb = li.BoundBox
    assert li.isValid()
    assert gan(bb.XMax, mica_tren.BoundBox.XMax) and gan(bb.XMin, 67.5 - 53.0), bb
    assert gan(bb.YMin, -26.5) and gan(bb.YMax, 26.5), bb
    assert gan(bb.ZMin, 96.0) and gan(bb.ZMax, 96.0 + 42.0), bb
    assert li.common(mica_tren).Volume < 1e-6


def test_tang_tren_khong_chong_len_khoi_nao():
    mica_tren, ong, li = _tang_tren()
    moi = [mica_tren] + ong + [li]
    cu = dx.than(TS) + [_dat(dx.banh(TS, hh.loai(TS, so)), hh.tam_banh(TS, so)) for so in hh.BANH]
    for i, a in enumerate(moi):
        for b in moi[i + 1:] + cu:
            assert a.common(b).Volume < 1e-6, i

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
    for ten in ('base_link', 'banh_A', 'banh_B', 'mica_tren', 'ong_dong', 'lidar'):
        assert os.path.getsize(os.path.join(dx.MESHES, ten + '.stl')) > 1000, ten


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
