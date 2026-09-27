"""Test canhtay_nhom7_h (chu H khop 3-4) - chay TRONG FreeCAD (kieu kiem_tra_nhom7.py).
CHAY TU GOC REPO:
    KIEM_NHOM7=1 freecad.cmd canhtay_nhom7/script/kiem_tra_nhom7_h.py 2>&1 | grep -E "OK|FAIL|TEST|xception"
"""
import hashlib
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET
import zipfile

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIEM_NHOM7', None))
import hinh_hoc as hh

NGUON = os.path.join(hh.GOC, 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd')
V1 = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd')
V2 = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd')
BAO_CAO = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/bao_cao_nhom7_h.json')
_mo = {}


def mo(path):
    if path not in _mo:
        _mo[path] = App.openDocument(path)
    return _mo[path]


def bao():
    with open(BAO_CAO) as f:
        return json.load(f)


def test_khung_truc_chuan():
    o = App.Vector(1, 2, 3)
    M = hh.khung(App.Vector(0, 0, -1), App.Vector(-1, 0, 0.3), o)
    e = [App.Vector(M.A11, M.A21, M.A31), App.Vector(M.A12, M.A22, M.A32), App.Vector(M.A13, M.A23, M.A33)]
    assert (M.multVec(App.Vector()) - o).Length < 1e-12
    assert (e[0] - App.Vector(0, 0, -1)).Length < 1e-12
    assert (e[1] - App.Vector(-1, 0, 0)).Length < 1e-12          # da tru phan // e1
    assert (e[0].cross(e[1]) - e[2]).Length < 1e-12


def test_quet_khop_hai_hop():
    """Thanh dai 20 quay quanh Z; hop o goc phan tu thu nhat -> quay duong cham o 20 do,
    quay am tu do toi -180."""
    tay = Part.makeBox(20, 2, 2, App.Vector(0, -1, -1))
    tuong = Part.makeBox(10, 10, 2, App.Vector(5, 5, -1))
    lo, hi, c_lo, c_hi = hh.quet_khop({'tay': tay}, {'tuong': tuong}, App.Vector(), App.Vector(0, 0, 1))
    assert (lo, hi) == (-180, 10), (lo, hi)
    assert c_lo is None and c_hi == ['tay', 'tuong'], (c_lo, c_hi)


def _truc(doc, k):
    import dung_nhom7_h as d7
    return hh.truc_horn(hh.tim(doc, d7.HORN[k]).Shape)


def test_file_vao_khong_bi_sua():
    with open(V1, 'rb') as f:
        assert hashlib.md5(f.read()).hexdigest() == bao()['md5_v1']


def test_motor2_lat_van_bat_vao_horn1():
    import dung_nhom7_h as d7
    v1, v2 = mo(V1), mo(V2)
    a_cu = hh.huong_ra(hh.tim(v1, d7.SERVO[2]).Shape, hh.tim(v1, d7.HORN[2]).Shape)
    a_moi = hh.huong_ra(hh.tim(v2, d7.SERVO[2]).Shape, hh.tim(v2, d7.HORN[2]).Shape)
    assert a_cu.dot(a_moi) < -0.99, (a_cu, a_moi)
    h2 = hh.tim(v2, d7.H % 2).Shape
    assert h2.distToShape(hh.tim(v2, d7.HORN[1]).Shape)[0] < 0.05
    for i in (13, 14, 15, 17):                              # 4 oc bat holder 2 vao horn 1: dung yen, van xuyen holder
        t = 'pan cross head_am 1-%d' % i
        oc1, oc2 = hh.tim(v1, t).Shape, hh.tim(v2, t).Shape
        assert (hh.tam_khoi(oc1) - hh.tam_khoi(oc2)).Length < 1e-6, t
        assert oc2.distToShape(h2)[0] < 0.05 and hh.giao(oc2, h2) < 0.5, t


def test_motor3_lat_than_bat_len_tay_tren():
    import dung_nhom7_h as d7
    v1, v2 = mo(V1), mo(V2)
    a_cu = hh.huong_ra(hh.tim(v1, d7.SERVO[3]).Shape, hh.tim(v1, d7.HORN[3]).Shape)
    a_moi = hh.huong_ra(hh.tim(v2, d7.SERVO[3]).Shape, hh.tim(v2, d7.HORN[3]).Shape)
    assert a_cu.dot(a_moi) < -0.99, (a_cu, a_moi)
    ab2, b2 = hh.tim(v2, d7.AB2).Shape, hh.tim(v2, d7.B2).Shape
    assert ab2.distToShape(b2)[0] < 0.05 and hh.giao(ab2, b2) < 0.5
    lo_ab = [p for p, a in hh.lo_d(ab2, 2.0) if abs(a.z) > 0.99]
    lo_b2 = [p for p, a in hh.lo_d(b2, 2.0) if abs(a.z) > 0.99]
    trung = [p for p in lo_ab if any(math.hypot(p.x - q.x, p.y - q.y) < hh.SAI_LO for q in lo_b2)]
    assert len(trung) >= 4, (lo_ab, lo_b2)                  # 4 lo M2 chan L trung 4 lo M2 de bracket-2
    assert hh.tim(v2, d7.B3).Shape.distToShape(b2)[0] > 1.0  # chu H cu tren cot da thao


def test_chu_H34_giong_chu_H23():
    import dung_nhom7_h as d7
    v1, v2 = mo(V1), mo(V2)
    u, b3 = hh.tim(v2, d7.U_MOI).Shape, hh.tim(v2, d7.B3).Shape
    assert u.distToShape(b3)[0] < 0.05
    (p2, a2), (p3, _) = _truc(v1, 2), _truc(v1, 3)
    (q3, b3a), (q4, b4a) = _truc(v2, 3), _truc(v2, 4)

    def kc(p, q, a):
        v = q - p
        return (v - a * v.dot(a)).Length
    assert abs(kc(q3, q4, b3a) - kc(p2, p3, a2)) < 0.1, (kc(q3, q4, b3a), kc(p2, p3, a2))
    assert abs(b3a.dot(b4a)) > 0.999


def test_motor4_trong_U_moi():
    import dung_nhom7_h as d7
    v2 = mo(V2)
    u = hh.tim(v2, d7.U_MOI).Shape
    horn4, s4 = hh.tim(v2, d7.HORN[4]).Shape, hh.tim(v2, d7.SERVO[4]).Shape
    assert horn4.distToShape(s4)[0] < 1.0                    # xuat_ros2.truc_khop can
    assert horn4.distToShape(u)[0] < 0.05                    # horn 4 bat vao cang U moi
    for t in (d7.H % 5, d7.SERVO[4], d7.H % 6, d7.SERVO[5]):
        assert hh.giao(hh.tim(v2, t).Shape, u) < 0.5, t


def test_bo_ong_va_angle_bracket_1():
    import dung_nhom7_h as d7
    v2, b = mo(V2), bao()
    ten = [hh.ten_ngan(o.Label) for o in hh.mon(v2)]
    for t in d7.BO:
        assert t not in ten, t
    for t in b['bo']:
        assert t in d7.BO or hh.la_oc(t), t
    assert len(ten) == len(set(ten))
    assert len(ten) == b['so_mon_v1'] - len(b['bo']) + len(b['them']) - len(b['thay']), len(ten)
    assert sum('intermidiate servo holder' in t for t in ten) == 5
    assert sum(t.split('/')[-1].startswith('Servo 3-') for t in ten) == 6
    assert sum('mid link servo bracket' in t for t in ten) == 3


def test_cang_tay_dung_thang_co_tay_theo():
    """User 26/09/2026: base khop 3 = cang tay THANG DUNG LEN; co tay di theo nhu khoi cung."""
    import dung_nhom7_h as d7
    v2 = mo(V2)
    (q3, a3), (q4, _) = _truc(v2, 3), _truc(v2, 4)
    w = q4 - q3
    w = w - a3 * w.dot(a3)
    w.normalize()
    assert w.z > math.cos(math.radians(0.5)), w              # truc 3 -> truc 4 thang dung, huong LEN
    _, a5 = _truc(v2, 5)
    assert abs(a5.z) > math.cos(math.radians(3)), a5         # gripper chia len theo cang tay
    n4, _ = hh.mat_de(hh.tim(v2, d7.H % 5).Shape, hh.tam_khoi(hh.tim(v2, d7.SERVO[4]).Shape))
    assert abs(n4.dot(w)) < math.sin(math.radians(8)), n4    # de holder 4 van // cang tay nhu v1


def test_khop4_quay_duoc():
    g = bao()['gioi_han_hinh_hoc']
    lo, hi = g['4']
    assert -70 <= lo <= -50 and 0 <= hi <= 20, (lo, hi)     # do khi lap plan 26/09/2026: [-60, +10], buoc 10
    for k in ('2', '3'):
        assert g[k][0] < 0 < g[k][1], (k, g[k])


def _cap_giao(doc, nguon):
    """{(a, b): the tich} moi cap mon KET CAU giao > 0.5 mm3; ten mon chep quy ve ten nguon."""
    ds = [(hh.ten_ngan(o.Label), o.Shape) for o in hh.mon(doc) if not hh.la_oc(o.Label)]
    ra = {}
    for i, (ta, sa) in enumerate(ds):
        for tb, sb in ds[i + 1:]:
            g = hh.giao(sa, sb)
            if g > 0.5:
                ra[tuple(sorted((nguon.get(ta, ta), nguon.get(tb, tb))))] = g
    return ra


def test_khong_va_cham_moi():
    b = bao()
    cu, moi = _cap_giao(mo(V1), {}), _cap_giao(mo(V2), b['nguon_chep'])
    them = {k: round(v, 1) for k, v in moi.items() if k not in cu}
    assert not them, them


def _mo_coi(doc):
    ket = [o.Shape for o in hh.mon(doc) if not hh.la_oc(o.Label)]
    ra = set()
    for o in hh.mon(doc):
        if not hh.la_oc(o.Label):
            continue
        bb = App.BoundBox(o.Shape.BoundBox)
        bb.enlarge(1.0)
        if not any(bb.intersect(s.BoundBox) and o.Shape.distToShape(s)[0] < 0.3 for s in ket):
            ra.add(hh.ten_ngan(o.Label))
    return ra


def test_khong_sinh_them_oc_mo_coi():
    nguon = bao()['nguon_chep']
    moi = {nguon.get(t, t) for t in _mo_coi(mo(V2))} - _mo_coi(mo(V1))
    assert not moi, sorted(moi)


def test_oc_chu_H_moi_khong_dam():
    """Oc chep sang chu H moi + 4 oc de-de cu (nay bat L) khong chong ket cau / oc khac.
    So voi CAP TUONG DUONG trong v1 (khong dam MOI): mo hinh kit von cho vit long vao tan cua no
    1.63 mm3, vit horn long horn 0.63, vit truc phu vao vach holder 2.97 (do tren v1 26/09/2026).
    Tuong duong: ban chep -> nguon (nguon_chep); holder 4 dong vai holder 2 (chu H 3-4 ~ chu H 2-3)."""
    import dung_nhom7_h as d7
    v1, v2 = mo(V1), mo(V2)
    td = dict(bao()['nguon_chep'])
    td[d7.H % 5] = d7.H % 2
    soi = [o for o in hh.mon(v2) if hh.la_oc(o.Label) and (hh.ten_ngan(o.Label).startswith(d7.TIEN_TO)
           or hh.ten_ngan(o.Label) in ('pan cross head_am 1-%d' % i for i in (23, 24, 25, 26)))]
    loi = []
    for a in soi:
        ta = hh.ten_ngan(a.Label)
        for b in hh.mon(v2):
            if b.Name == a.Name:
                continue
            g = hh.giao(a.Shape, b.Shape)
            if g <= 0.5:
                continue
            tb = hh.ten_ngan(b.Label)
            g1 = hh.giao(hh.tim(v1, td.get(ta, ta)).Shape, hh.tim(v1, td.get(tb, tb)).Shape)
            if g - g1 > 0.5:
                loi.append((ta, tb, round(g, 2), round(g1, 2)))
    assert not loi, loi


def test_tcp_nguon_trung_gazebo_canhtay_moi():
    import dung_nhom7_h as d7
    p = d7.diem_tcp(mo(NGUON))
    assert (p - App.Vector(298.7167, -19.6942, 217.8022)).Length < 0.5, p   # Gazebo canhtay_moi tai base


def test_tcp_ban_H_trong_bao_cao():
    import dung_nhom7_h as d7
    p = d7.diem_tcp(mo(V2))
    assert (p - App.Vector(*bao()['tcp_mm'])).Length < 1e-3, p


def test_file_mo_len_thay_ca_canh_tay():
    """FreeCAD luu camera vao file: phai la toan canh (> 200 mm) va khong mon nao bi an."""
    z = zipfile.ZipFile(V2)
    g = z.read('GuiDocument.xml').decode()
    cao = [float(x) for x in re.findall(r'height ([0-9.eE+-]+)', g)]
    assert cao and cao[-1] > 200, cao
    an = []
    for vp in ET.fromstring(g).iter('ViewProvider'):
        for pr in vp.iter('Property'):
            if pr.get('name') == 'Visibility':
                b = pr.find('Bool')
                if b is not None and b.get('value') == 'false':
                    an.append(vp.get('name'))
    assert not an, an


def test_chia_link_ban_H_du_va_dung_cho():
    import xuat_ros2_nhom7 as x7
    import dung_nhom7_h as d7
    lk = x7.chia_link(mo(V2))
    assert sum(len(v) for v in lk.values()) == len(hh.mon(mo(V2)))
    ten = {k: {hh.ten_ngan(o.Label) for o in v} for k, v in lk.items()}
    assert d7.SERVO[3] in ten['link_2'] and d7.SERVO[4] in ten['link_4'] and d7.U_MOI in ten['link_3']
    for k, v in lk.items():                                  # moi link lien khoi ket cau
        assert any(not hh.la_oc(o.Label) for o in v), k


def test_urdf_va_khop_json_sinh_ra():
    import xuat_ros2_nhom7 as x7
    with open(x7.FILE_KHOP) as f:
        k = json.load(f)
    r = ET.parse(x7.FILE_URDF).getroot()
    j = {e.get('name'): e for e in r.findall('joint')}
    assert all(j['joint_%d' % i].get('type') == 'revolute' for i in range(1, 7))
    assert j['joint_4'].find('limit') is not None
    assert all(k['gioi_han_do'][str(i)] == [-90.0, 90.0] for i in range(1, 7)), k['gioi_han_do']
    assert k['tam_hinh_hoc_do'] == bao()['gioi_han_hinh_hoc']
    for i in range(1, 7):
        assert os.path.getsize(os.path.join(x7.THU_MUC_MESH, 'link_%d.stl' % i)) > 1000
    assert (App.Vector(*k['tcp_mm']) - App.Vector(*bao()['tcp_mm'])).Length < 1e-3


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
    print('TAT CA TEST DAT.' if not hong else '%d/%d TEST HONG.' % (hong, len(ten)))
    sys.stdout.flush()
    return hong


if _CHAY:
    main()
