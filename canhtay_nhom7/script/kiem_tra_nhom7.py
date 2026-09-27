"""Test canhtay_nhom7 - chay TRONG FreeCAD (kieu canhtay_moi/script/kiem_tra_kit.py).
CHAY TU GOC REPO:
    KIEM_NHOM7=1 freecad.cmd canhtay_nhom7/script/kiem_tra_nhom7.py 2>&1 | grep -E "OK|FAIL|TEST|xception"
"""
import json
import math
import os
import sys

import FreeCAD as App

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIEM_NHOM7', None))
import hinh_hoc as hh

FILE_VAO = os.path.join(hh.GOC, 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd')
FILE_RA = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd')
FILE_BAO_CAO = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/bao_cao_nhom7.json')
_mo = {}


def mo(path):
    if path not in _mo:
        _mo[path] = App.openDocument(path)
    return _mo[path]


def test_he_servo_chep_servo4_trung_khit_servo5():
    """Hai servo cung 1 chi tiet: he truc tu horn + truc dai than phai dua servo4 trung servo5."""
    doc = mo(FILE_VAO)
    s4 = hh.tim(doc, 'Servo assembly 1-5/Servo 3-1').Shape
    s5 = hh.tim(doc, 'Servo 3-2').Shape
    M4 = hh.he_servo(s4, hh.tim(doc, '1. Disk 1 (edited)-9').Shape)
    M5 = hh.he_servo(s5, hh.tim(doc, '1. Disk 1 (edited)-10').Shape)
    x = s4.copy()
    x.transformShape(hh.nhan(M5, M4.inverse()))
    r = x.common(s5).Volume / s5.Volume
    assert r > 0.999, r


def test_holder_om_servo_cung_mot_kieu_o_cum_2_3_5():
    """Chep holder sang motor 5 chi hop le neu moi cum dung CUNG quan he holder<->servo."""
    doc = mo(FILE_VAO)
    horn = {'2': '1. Disk 1 (edited)-1', '3': '1. Disk 1 (edited)-4', '5': '1. Disk 1 (edited)-9'}
    tam = []
    for n, h in horn.items():
        M = hh.he_servo(hh.tim(doc, 'Servo assembly 1-%s/Servo 3-1' % n).Shape, hh.tim(doc, h).Shape)
        c = hh.tam_khoi(hh.tim(doc, 'Servo assembly 1-%s/4. intermidiate servo holder- independent-1' % n).Shape)
        tam.append(M.inverse().multVec(c))
    for t in tam[1:]:
        assert (t - tam[0]).Length < 0.05, [(round(v.x, 2), round(v.y, 2), round(v.z, 2)) for v in tam]


def test_tim_vi_tri_bat_bo_ung_vien_de_len_vung_cam():
    """Ham thuan: 2 lo trung nhung de len vung cam -> loai; ngoai vung cam -> giu, xep nhieu lo truoc."""
    co_dinh = [(3.0, 0.0, 0.0), (3.0, 10.0, 0.0), (3.0, 50.0, 0.0), (3.0, 60.0, 0.0), (3.0, 50.0, 10.0)]
    di_dong = [(3.0, 0.0, 0.0), (3.0, 10.0, 0.0), (3.0, 0.0, 10.0)]
    khung = (-2.0, 12.0, -2.0, 12.0)
    ra = hh.tim_vi_tri_bat(co_dinh, di_dong, khung, (-5.0, 20.0, -5.0, 20.0), (-5.0, 70.0, -5.0, 20.0))
    assert ra and ra[0][0] == 3 and abs(ra[0][2] - 50.0) < 1e-9, ra
    assert all(r[2] > 20.0 for r in ra), ra


def bao_cao():
    with open(FILE_BAO_CAO) as f:
        return json.load(f)


def test_file_ra_dung_so_mon():
    import dung_nhom7 as dn
    ra, bc = mo(FILE_RA), bao_cao()
    ten = [hh.ten_ngan(o.Label) for o in hh.mon(ra)]
    assert dn.THANH_U not in ten
    assert sum('intermidiate servo holder' in t for t in ten) == 5
    assert sum(t.split('/')[-1].startswith('Servo 3-') for t in ten) == 6
    assert len(bc['them']) == 13, bc['them']                      # holder + 4 oc + 4 tan + 4 long den
    assert len(ten) == 198 - len(bc['bo']) + len(bc['them']), (len(ten), len(bc['bo']))
    for t in bc['bo']:
        assert t == dn.THANH_U or hh.la_oc(t), t                  # chi bo thanh U va oc vit
        assert not t.startswith('Servo assembly'), t              # khong dung vao oc cua cum servo
    for t in dn.TRUC_PHU_KHOP4:
        assert t in bc['bo'], t


def test_holder5_ap_sat_day_holder4_va_om_vua_motor5():
    import dung_nhom7 as dn
    ra = mo(FILE_RA)
    h4, h5 = hh.tim(ra, dn.HOLDER4).Shape, hh.tim(ra, dn.HOLDER5).Shape
    s4, s5 = hh.tim(ra, dn.SERVO4).Shape, hh.tim(ra, dn.SERVO5).Shape
    assert h5.distToShape(h4)[0] < 0.05, h5.distToShape(h4)[0]
    assert hh.giao(h5, h4) < 0.5
    n4, _ = hh.mat_de(h4, hh.tam_khoi(s4))
    n5, _ = hh.mat_de(h5, hh.tam_khoi(s5))
    assert abs(math.degrees(n4.getAngle(n5)) - 180.0) < 0.05, math.degrees(n4.getAngle(n5))
    assert h5.distToShape(s5)[0] < 0.05 and hh.giao(h5, s5) < 0.5


def test_trung_it_nhat_2_lo_M3():
    import dung_nhom7 as dn
    ra = mo(FILE_RA)
    h4, h5 = hh.tim(ra, dn.HOLDER4).Shape, hh.tim(ra, dn.HOLDER5).Shape
    n4, _ = hh.mat_de(h4, hh.tam_khoi(hh.tim(ra, dn.SERVO4).Shape))
    u, w = hh.he_mat_phang(n4)
    L4, L5 = hh.lo_tren_mat(h4, n4, u, w), hh.lo_tren_mat(h5, n4, u, w)
    trung = [d5 for d5, u5, w5 in L5
             if any(hh.cung_co(d5, d4) and math.hypot(u5 - u4, w5 - w4) < hh.SAI_LO for d4, u4, w4 in L4)]
    assert len(trung) >= 2 and all(d <= hh.M3_TOI_DA for d in trung), trung


def test_motor5_nam_duoi_motor4_gripper_ha_xuong():
    import dung_nhom7 as dn
    vao, ra = mo(FILE_VAO), mo(FILE_RA)
    b4, b5 = hh.tim(ra, dn.SERVO4).Shape.BoundBox, hh.tim(ra, dn.SERVO5).Shape.BoundBox
    assert b5.ZMax < b4.ZMin, (b5.ZMax, b4.ZMin)
    assert min(b5.XMax, b4.XMax) - max(b5.XMin, b4.XMin) > 5.0      # motor 5 chong duoi motor 4 theo X
    p_cu, a_cu = hh.truc_horn(hh.tim(vao, dn.HORN5).Shape)
    p_moi, a_moi = hh.truc_horn(hh.tim(ra, dn.HORN5).Shape)
    D = p_moi - p_cu
    assert (D - App.Vector(-22.76, 13.33, -29.51)).Length < 0.5, D  # neo tu khao sat 25/09/2026
    assert math.degrees(a_cu.getAngle(a_moi)) < 2.0


def test_cum_gripper_di_theo_horn5_nguyen_khoi():
    import dung_nhom7 as dn
    vao, ra, bc = mo(FILE_VAO), mo(FILE_RA), bao_cao()
    p_cu, _ = hh.truc_horn(hh.tim(vao, dn.HORN5).Shape)
    p_moi, _ = hh.truc_horn(hh.tim(ra, dn.HORN5).Shape)
    for t in bc['sau']:
        if hh.la_oc(t):
            continue
        o0, o1 = hh.tim(vao, t).Shape, hh.tim(ra, t).Shape
        assert abs(o0.Volume - o1.Volume) < 1e-3, t
        d0, d1 = (hh.tam_khoi(o0) - p_cu).Length, (hh.tam_khoi(o1) - p_moi).Length
        assert abs(d0 - d1) < 0.01, (t, d0, d1)


def test_khong_va_cham_giua_phan_di_chuyen_va_phan_dung_yen():
    ra, bc = mo(FILE_RA), bao_cao()
    dong = set(bc['sau']) | set(bc['theo_servo5']) | set(bc['them'])
    ds_dong = [o for o in hh.mon(ra) if hh.ten_ngan(o.Label) in dong and not hh.la_oc(o.Label)]
    ds_yen = [o for o in hh.mon(ra) if hh.ten_ngan(o.Label) not in dong and not hh.la_oc(o.Label)]
    loi = []
    for a in ds_dong:
        for b in ds_yen:
            g = hh.giao(a.Shape, b.Shape)
            if g > 0.5:
                loi.append((hh.ten_ngan(a.Label), hh.ten_ngan(b.Label), round(g, 2)))
    assert not loi, loi


def _mo_coi(doc):
    ket_cau = [o.Shape for o in hh.mon(doc) if not hh.la_oc(o.Label)]
    ra = set()
    for o in hh.mon(doc):
        if not hh.la_oc(o.Label):
            continue
        bb = App.BoundBox(o.Shape.BoundBox)
        bb.enlarge(1.0)
        if not any(bb.intersect(s.BoundBox) and o.Shape.distToShape(s)[0] < 0.3 for s in ket_cau):
            ra.add(hh.ten_ngan(o.Label))
    return ra


def test_khong_sinh_them_oc_mo_coi():
    """Ban chep cum 1-6 so voi ban goc cum 1-5: 4 tan goc von chi cham oc, khong cham ket cau."""
    import dung_nhom7 as dn
    ra = {t.replace(dn.CUM_MOI, dn.CUM4, 1) for t in _mo_coi(mo(FILE_RA))}
    moi = ra - _mo_coi(mo(FILE_VAO))
    assert not moi, sorted(moi)


def test_oc_cum_moi_khong_chong_oc_khac():
    """Oc cu bat tai servo 5 vao thanh U tung chong len oc tai cua cum holder moi (8.9 mm3)."""
    import dung_nhom7 as dn
    ra = mo(FILE_RA)
    oc = [o for o in hh.mon(ra) if hh.la_oc(o.Label)]
    moi = [o for o in oc if hh.ten_ngan(o.Label).startswith(dn.CUM_MOI)]
    khac = [o for o in oc if not hh.ten_ngan(o.Label).startswith(dn.CUM_MOI)]
    loi = []
    for a in moi:
        for b in khac:
            g = hh.giao(a.Shape, b.Shape)
            if g > 0.5:
                loi.append((hh.ten_ngan(a.Label), hh.ten_ngan(b.Label), round(g, 2)))
    assert not loi, loi


def test_oc_truc_phu_motor_2_3_thang_truc_bac():
    import dung_nhom7 as dn
    import xuat_ros2 as xr
    vao, ra = mo(FILE_VAO), mo(FILE_RA)
    truc = xr.truc_khop(vao)
    for k, (bac, ds) in dn.TRUC_PHU.items():
        p, a = truc['link_%d' % k]
        r = hh.truc_gan_nhat(hh.tim(ra, bac).Shape, p, a)
        for t in ds:
            truoc = hh.lech_truc(hh.truc_gan_nhat(hh.tim(vao, t).Shape, p, a), p, a)
            sau = hh.lech_truc(hh.truc_gan_nhat(hh.tim(ra, t).Shape, r, a), r, a)
            assert abs(truoc - 1.50) < 0.05, (k, t, truoc)        # loi co san trong STEP
            assert sau < 0.05, (k, t, sau)


def test_phan_con_lai_khong_xe_dich():
    import dung_nhom7 as dn
    vao, ra, bc = mo(FILE_VAO), mo(FILE_RA), bao_cao()
    cu = {hh.ten_ngan(o.Label): o.Shape.BoundBox for o in hh.mon(vao)}
    assert len(cu) == len(hh.mon(vao))                            # nhan ngan la duy nhat
    doi = (set(bc['sau']) | set(bc['theo_servo5']) | set(bc['bo']) | set(bc['them'])
           | {t for _, ds in dn.TRUC_PHU.values() for t in ds})
    lech = []
    for o in hh.mon(ra):
        t = hh.ten_ngan(o.Label)
        if t in doi:
            continue
        b0, b1 = cu[t], o.Shape.BoundBox
        if max(abs(b0.XMin - b1.XMin), abs(b0.YMin - b1.YMin), abs(b0.ZMin - b1.ZMin),
               abs(b0.XMax - b1.XMax), abs(b0.YMax - b1.YMax), abs(b0.ZMax - b1.ZMax)) > 1e-6:
            lech.append(t)
    assert not lech, lech


def test_file_mo_len_thay_ca_canh_tay():
    """chup_nhom7.py tung luu kem camera can canh 23 mm (anh cuoi) -> mo file thay 1 mang xam.
    Camera luu trong GuiDocument.xml phai bao duoc ca canh tay (cao ~260 mm) va moi mon dang hien."""
    import re
    import zipfile
    g = zipfile.ZipFile(FILE_RA).read('GuiDocument.xml').decode()
    cao = float(re.search(r'<Camera settings="[^"]*?height ([\d.]+)', g, re.S).group(1))
    assert cao > 200.0, cao
    an = re.findall(r'<ViewProvider name="(ct\d*)"[^>]*>(?:(?!</ViewProvider>).)*?name="Visibility"'
                    r'(?:(?!</ViewProvider>).)*?value="false"', g, re.S)
    assert not an, an


def test_xuat_ros2_bao_loi_ro_tren_nhom7():
    """nhom7 chua co URDF: xuat_ros2 phai dung lai bao thieu thanh U, khong xuat mesh sai."""
    import xuat_ros2 as xr
    try:
        xr.chia_link(mo(FILE_RA))
    except RuntimeError as e:
        assert 'top link servo bracket' in str(e), e
    else:
        raise AssertionError('chia_link chay duoc tren nhom7 - URDF se sai')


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
