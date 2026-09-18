"""
Test cho ban dung kit tu file STEP.
CHAY TU GOC REPO:  KIT_MAIN=1 freecad.cmd cad/kit/kiem_tra_kit.py

Test o day chay TRONG FreeCAD (can Part/Import) - khac test_ve_ban_ve.py thuan Pillow.
"""
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ.pop('KIT_MAIN', None)                 # khong cho module con tu chay main()
import doc_kit as dk
import dung_kit as dg

_doc = None
_dem = None


def tai():
    global _doc, _dem
    if _doc is None:
        _doc, _dem = dg.dung_tai_lieu()
    return _doc, _dem


def mon(doc):
    return [o for o in doc.Objects if o.TypeId == 'Part::Feature']


def gan(a, b, sai=0.01):
    return abs(a - b) < sai


def test_chieu_dung_huong_khong_lech_90_do():
    """TechDraw.projectEx co he 2D rieng (chieu theo Y ra 2D = (Z,X), lech 90 do).
    Hop 10(X) x 20(Y) x 30(Z) phai ra dung rong x cao o tung hinh chieu."""
    h = Part.makeBox(10, 20, 30)
    mong = {'truoc': (10, 30), 'tren': (10, 20), 'phai': (20, 30)}
    for ten, v, len_ in dk.HUONG:
        if ten not in mong:
            continue
        d = dk.chieu(h, v, len_)
        xs = [p[0] for l in d for p in l]
        ys = [p[1] for l in d for p in l]
        r, c = max(xs) - min(xs), max(ys) - min(ys)
        assert gan(r, mong[ten][0]) and gan(c, mong[ten][1]), (ten, r, c, mong[ten])


def test_du_so_mon_va_so_loai():
    doc, dem = tai()
    assert len(mon(doc)) == 198, len(mon(doc))
    assert len(dem) == 23, sorted(dem)
    assert sum(len(o.Shape.Solids) for o in mon(doc)) == 246


def test_du_6_servo_cho_6_khop():
    """File STEP cu chi co 2/6 servo. Ban moi phai du 6, moi cai gan dung 1 khop."""
    doc, dem = tai()
    assert dem['Servo 3'] == 6, dem['Servo 3']
    # nhan khop dan cho CA CUM (ke ca oc vit trong cum servo) - o day chi xet than servo
    khop = sorted(o.Label.split(' | ')[0] for o in mon(doc)
                  if ' | ' in o.Label and 'Servo 3-' in o.Label)
    assert khop == sorted(dk.KHOP_CUA_SERVO.values()), khop
    # moi cum servo phai o do cao khac nhau doc truc khop 1 -> khong bi trung vi tri
    z = sorted(round(o.Shape.BoundBox.Center.z, 1) for o in mon(doc)
               if ' | ' in o.Label and 'Servo 3-' in o.Label)
    assert len(set(z)) == 6, z


def test_gan_servo_dung_khop_theo_hinh_hoc():
    """KHOP_CUA_SERVO gan theo TEN trong file STEP - phai doi chieu lai bang HINH HOC.
    Do duoc (he robot, mm):
        khop 1 cach de  4.5 | khop 2: 53.6 | khop 3: 141.5 | khop 4: 183.4 | khop 5: 203.2
        khop 6 cham cum kim (0.0), khop 5 cach kim 2.5
        cap ke nhau rat sat: 1-2 = 4.3, 4-5 = 4.2, 5-6 = 17.0
    Tu the trong file la tu the GAP nen cum co tay 4/5/6 don cuc lai - vi vay chi kiem
    thu tu theo khoang cach den de cho khop 1..5, con khop 6 nhan ra bang viec cham kim."""
    doc, dem = tai()
    sv = {o.Label.split(' | ')[0]: o.Shape for o in mon(doc)
          if ' | ' in o.Label and 'Servo 3-' in o.Label}
    de = Part.Compound([o.Shape for o in mon(doc) if o.Label.startswith('2. Base')])
    kim = [o.Shape for o in mon(doc) if o.Label.startswith('9. gripper')][0]
    ten = [dk.KHOP_CUA_SERVO['Servo assembly 1-1'], dk.KHOP_CUA_SERVO['Servo assembly 1-2'],
           dk.KHOP_CUA_SERVO['Servo assembly 1-3'], dk.KHOP_CUA_SERVO['Servo assembly 1-5'],
           dk.KHOP_CUA_SERVO['Servo 3-2'], dk.KHOP_CUA_SERVO['Servo 3-3']]

    toi_de = [de.distToShape(sv[t])[0] for t in ten]
    assert toi_de[0] < 10, toi_de[0]                       # khop 1 bat thang len de
    for i in range(4):
        assert toi_de[i] < toi_de[i + 1], (i, toi_de)      # khop 1..5 xa de dan

    toi_kim = [kim.distToShape(sv[t])[0] for t in ten]
    assert toi_kim[5] < 0.2, toi_kim                        # khop 6 la servo kep kim
    assert toi_kim[5] == min(toi_kim), toi_kim

    for i, gioi_han in ((0, 10), (3, 10), (4, 25)):         # cac cap dinh sat nhau
        assert sv[ten[i]].distToShape(sv[ten[i + 1]])[0] < gioi_han, (i, ten[i])


def test_co_du_oc_tan_long_den():
    """Ban STEP cu thieu toan bo chi tiet chuan (GrabCAD bao '24 dependent files not found')."""
    doc, dem = tai()
    assert dem['hex nut style 1_am'] == 55
    assert dem['pan cross head_am'] + dem['pan cross head_am 1'] == 62
    assert dem['hex flange machine screw_am'] == 20
    assert dem['flat washer regular_am'] + dem['flat washer narrow_am'] == 22


def test_he_truc_robot_goc_tai_tam_de():
    """Sau khi doi he truc: mat day de nam dung z = 0, truc khop 1 trung truc Z."""
    doc, dem = tai()
    de = Part.Compound([o.Shape for o in mon(doc) if o.Label.startswith('2. Base')])
    assert gan(de.BoundBox.ZMin, 0.0, 0.02), de.BoundBox.ZMin
    dia = [o.Shape for o in mon(doc) if o.Label.startswith('1. Disk-')]
    assert len(dia) == 1, len(dia)
    d, truc, diem = sorted(dk._truc_lo(dia[0]), key=lambda x: -x[0])[0]
    assert gan(abs(truc.z), 1.0, 1e-6), (truc.x, truc.y, truc.z)      # truc khop 1 // Z
    assert gan(diem.x, 0.0, 0.02) and gan(diem.y, 0.0, 0.02), (diem.x, diem.y)


def test_khong_mon_nao_chui_xuong_duoi_mat_de():
    doc, dem = tai()
    thap = min(o.Shape.BoundBox.ZMin for o in mon(doc))
    assert thap >= -0.02, thap


def test_canh_tay_lien_khoi_khong_con_cum_roi():
    """Gop het 198 mon lai chi duoc ra 1 CUM duy nhat (an toan hon: dem cum theo va cham).
    File STEP cu ra 8 cum roi vi thieu oc vit noi chung."""
    doc, dem = tai()
    hinh = [o.Shape for o in mon(doc)]
    bb = [s.BoundBox for s in hinh]
    cha = list(range(len(hinh)))

    def tim(i):
        while cha[i] != i:
            cha[i] = cha[cha[i]]
            i = cha[i]
        return i

    for i in range(len(hinh)):
        for j in range(i + 1, len(hinh)):
            a, b = bb[i], bb[j]
            if (a.XMin > b.XMax + 0.2 or b.XMin > a.XMax + 0.2 or
                    a.YMin > b.YMax + 0.2 or b.YMin > a.YMax + 0.2 or
                    a.ZMin > b.ZMax + 0.2 or b.ZMin > a.ZMax + 0.2):
                continue                                    # bbox khong cham -> bo qua
            if tim(i) == tim(j):
                continue
            if hinh[i].distToShape(hinh[j])[0] < 0.2:       # cham thuc su
                cha[tim(i)] = tim(j)
    so_cum = len({tim(i) for i in range(len(hinh))})
    assert so_cum == 1, 'canh tay bi tach thanh %d cum roi' % so_cum


def test_doi_cho_khop_1_la_phep_bien_doi_CUNG():
    """Dat lai cum khop 1 sang tam nhom kia KHONG duoc doi kich thuoc chi tiet nao:
    the tich va kich thuoc bao nho nhat cua tung mon phai y het."""
    doc, _ = tai()
    cu = {o.Label: (round(o.Shape.Volume, 6), sorted(round(v, 6) for v in
                    (o.Shape.BoundBox.XLength, o.Shape.BoundBox.YLength, o.Shape.BoundBox.ZLength)))
          for o in mon(doc)}
    d2 = dg.dung_tai_lieu(xoay_khop_1=True)[0]
    moi = {o.Label: (round(o.Shape.Volume, 6), o.Shape) for o in mon(d2)}
    assert set(cu) == set(moi), set(cu) ^ set(moi)
    for ten, (tt, kt) in cu.items():
        tt2, s2 = moi[ten]
        assert abs(tt - tt2) < 1e-6, (ten, tt, tt2)       # the tich khong doi
    # xoay quanh truc DUNG nen kich thuoc theo Z cua tung mon giu nguyen
    for ten, (tt, kt) in cu.items():
        assert abs(sorted(kt)[0] - sorted(
            round(v, 6) for v in (moi[ten][1].BoundBox.XLength, moi[ten][1].BoundBox.YLength,
                                  moi[ten][1].BoundBox.ZLength))[0]) < 1e-6, ten
    App.closeDocument(d2.Name)


def test_doi_cho_khop_1_giu_truc_dung_va_de_dung_yen():
    """Sau khi dat lai: 2 tam nhom de KHONG nhuc nhich, truc khop 1 VAN thang dung
    (nen bang DH giu nguyen dang, chi doi toa do goc), va servo doi sang tam kia."""
    goc_de = {}
    for xoay in (False, True):
        d = dg.dung_tai_lieu(xoay_khop_1=xoay)[0]
        m = {o.Label: o.Shape for o in mon(d)}
        for t in m:
            if t.startswith('2. Base'):
                bb = m[t].BoundBox
                goc_de.setdefault(t, []).append((round(bb.XMin, 3), round(bb.YMin, 3), round(bb.ZMin, 3)))
        dia = [s for t, s in m.items() if t.startswith('1. Disk-')][0]
        _, truc, diem = sorted(dk._truc_lo(dia), key=lambda x: -x[0])[0]
        assert gan(abs(truc.z), 1.0, 1e-6), (xoay, truc.x, truc.y, truc.z)
        sv = [s for t, s in m.items() if 'Servo assembly 1-1/Servo 3-' in t][0]
        b1 = [s for t, s in m.items() if t.startswith('2. Base-1')][0]
        b2 = [s for t, s in m.items() if t.startswith('2. Base-2')][0]
        gan_hon = 'Base-1' if b1.distToShape(sv)[0] < b2.distToShape(sv)[0] else 'Base-2'
        assert gan_hon == ('Base-2' if xoay else 'Base-1'), (xoay, gan_hon)
        if xoay:
            App.closeDocument(d.Name)
    for t, v in goc_de.items():
        assert v[0] == v[1], (t, v)          # tam de dung yen


def main():
    ten = [k for k in sorted(globals()) if k.startswith('test_')]
    hong = 0
    for k in ten:
        try:
            globals()[k]()
            print('  OK   %s' % k)
        except Exception as e:
            hong += 1
            print('  FAIL %s: %s' % (k, e))
    print('TAT CA TEST DAT.' if not hong else '%d/%d TEST HONG.' % (hong, len(ten)))
    sys.stdout.flush()               # freecad.cmd nuot stdout neu khong flush truoc khi thoat
    return hong


if os.environ.get('KIEM_KIT'):
    main()
