"""
Dung canhtay_nhom7.FCStd tu canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd (KHONG ghi vao nguon):
  1) bo thanh U '7. top link servo bracket-1' + oc cham no + bo oc truc phu khop 4
  2) lat than motor 5 180 do quanh truc ra, nghieng cho de holder song song, treo sat duoi
     holder motor 4 bang 1 holder moi (chep cum 'Servo assembly 1-5' tru servo) tai vi tri
     trung >= 2 lo M3 ma khong de len '3. Angle bracket-1'
  3) link_5 + link_6 (gripper) di theo horn 5: KHONG lat, chi nghieng + tinh tien
  4) doi oc truc phu motor 2, 3 ve dung truc bac (long den hep)
Moi phep doi la bien doi CUNG tren Placement (giong tu_the_base.py).
CHAY TU GOC REPO:  NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/dung_nhom7.py
"""
import json
import os
import sys

import FreeCAD as App

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('NHOM7_MAIN', None))
import hinh_hoc as hh
import xuat_ros2 as xr

FILE_VAO = os.path.join(hh.GOC, 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd')
FILE_RA = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd')
FILE_BAO_CAO = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/bao_cao_nhom7.json')

THANH_U = '7. top link servo bracket-1'
HOLDER4 = 'Servo assembly 1-5/4. intermidiate servo holder- independent-1'
HOLDER5 = 'Servo assembly 1-6/4. intermidiate servo holder- independent-1'
SERVO4 = 'Servo assembly 1-5/Servo 3-1'
SERVO5 = 'Servo 3-2'
ANGLE1 = '3. Angle bracket-1'
HORN4 = '1. Disk 1 (edited)-9'
HORN5 = '1. Disk 1 (edited)-10'
CUM4, CUM_MOI = 'Servo assembly 1-5/', 'Servo assembly 1-6/'
NHAN_KHOP5 = 'khop 5 (co tay 2)'
# bo oc truc phu khop 4: chi kep canh sau thanh U vao vach holder 4 -> bo cung thanh U
TRUC_PHU_KHOP4 = ['pan cross head_am 1-54', 'hex nut style 1_am-48',
                  'flat washer narrow_am-4', 'flat washer regular_am-5']
# khop: (bac lam chuan truc, [mon lech 1.5 mm can doi])  - do 25/09/2026
TRUC_PHU = {
    2: ('flat washer narrow_am-2', ['pan cross head_am 1-22', 'hex nut style 1_am-13', 'flat washer regular_am-3']),
    3: ('flat washer narrow_am-3', ['pan cross head_am 1-53', 'hex nut style 1_am-47', 'flat washer regular_am-4']),
}


def nhom_cua(o):
    for g in o.InList:
        if g.TypeId == 'App::DocumentObjectGroup':
            return g
    return None


def dat(o, M):
    o.Placement = App.Placement(M).multiply(o.Placement)


def vl(v):
    return [round(v.x, 4), round(v.y, 4), round(v.z, 4)]


def main():
    doc = App.openDocument(FILE_VAO)
    tt = {hh.ten_ngan(o.Label): o for o in hh.mon(doc)}

    # ---- 1) DO tren trang thai nguon, chua sua gi ----
    link_mon = xr.chia_link(doc)
    truc = xr.truc_khop(doc)
    s4, s5, h4 = tt[SERVO4].Shape, tt[SERVO5].Shape, tt[HOLDER4].Shape
    T0 = hh.nhan(hh.he_servo(s5, tt[HORN5].Shape), hh.he_servo(s4, tt[HORN4].Shape).inverse())
    p5, a5 = hh.truc_horn(tt[HORN5].Shape)
    LAT = hh.xoay(p5, a5, 180.0)
    n4, q4 = hh.mat_de(h4, hh.tam_khoi(s4))
    tam = h4.copy(); tam.transformShape(hh.nhan(LAT, T0))
    s5l = s5.copy(); s5l.transformShape(LAT)
    n5, _ = hh.mat_de(tam, hh.tam_khoi(s5l))
    SONG, goc_song = hh.xoay_cho_song_song(n5, n4 * -1, p5)
    G = hh.nhan(SONG, LAT)
    h5 = h4.copy(); h5.transformShape(hh.nhan(G, T0))
    s5g = s5.copy(); s5g.transformShape(G)
    _, q5 = hh.mat_de(h5, hh.tam_khoi(s5g))
    dn = n4 * (q4 - q5).dot(n4)
    h5.translate(dn)
    u, w = hh.he_mat_phang(n4)
    ung = hh.tim_vi_tri_bat(hh.lo_tren_mat(h4, n4, u, w), hh.lo_tren_mat(h5, n4, u, w),
                            hh.khung_uw(h5, u, w), hh.khung_uw(tt[ANGLE1].Shape, u, w),
                            hh.khung_uw(h4, u, w))
    if not ung:
        raise RuntimeError('khong co vi tri trung >= 2 lo M3 ma khong de len Angle bracket-1')
    so_lo, chong, du, dw, dk_lo = ung[0]
    D = dn + u * du + w * dw
    M_SERVO5 = hh.nhan(hh.tinh_tien(D), G)           # than motor 5 (lat + nghieng + doi)
    M_CUM5 = hh.nhan(hh.tinh_tien(D), G, T0)         # holder + oc chep tu cum 1-5
    M_SAU = hh.nhan(hh.tinh_tien(D), SONG)           # gripper: KHONG lat

    u_hinh = tt[THANH_U].Shape
    bo = [THANH_U] + list(TRUC_PHU_KHOP4)
    for t, o in tt.items():
        if (hh.la_oc(t) and not t.startswith('Servo assembly') and t not in bo
                and o.Shape.BoundBox.intersect(u_hinh.BoundBox)
                and o.Shape.distToShape(u_hinh)[0] < 0.05):
            bo.append(t)
    # oc bat tai servo 5 vao thanh U xuyen lo co khe ho (cach thanh U 0.25-0.5 mm) nen luat
    # "cham" o tren khong bat duoc; de lai thi chong len 4 oc tai cua cum holder moi -> bo.
    horn4 = tt[HORN4].Shape
    theo_servo5 = [SERVO5]
    for o in link_mon['link_4']:
        t = hh.ten_ngan(o.Label)
        if t in bo or not hh.la_oc(t):
            continue
        if o.Shape.distToShape(s5)[0] < o.Shape.distToShape(horn4)[0]:
            bo.append(t)
    sau = [hh.ten_ngan(o.Label) for k in ('link_5', 'link_6') for o in link_mon[k]
           if hh.ten_ngan(o.Label) not in bo]
    # doi TUNG mon: long den thuong lech bac theo huong khac voi oc + tan
    doi_phu = {}
    for k, (bac, ds) in TRUC_PHU.items():
        p, a = truc['link_%d' % k]
        r = hh.truc_gan_nhat(tt[bac].Shape, p, a)
        for t in ds:
            v = r - hh.truc_gan_nhat(tt[t].Shape, r, a)
            doi_phu[t] = v - a * v.dot(a)

    # ---- 2) SUA ----
    for t in sau:
        dat(tt[t], M_SAU)
    for t in theo_servo5:
        dat(tt[t], M_SERVO5)
    them = []
    for t, o in list(tt.items()):
        if not t.startswith(CUM4) or t == SERVO4:
            continue
        m = doc.addObject('Part::Feature', 'ct')
        m.Shape = o.Shape.copy()
        m.Placement = App.Placement(M_CUM5).multiply(o.Placement)
        moi = t.replace(CUM4, CUM_MOI, 1)
        m.Label = '%s | %s' % (NHAN_KHOP5, moi)
        g = nhom_cua(o)
        if g is not None:
            g.addObject(m)
        them.append(moi)
    for t, v in doi_phu.items():
        dat(tt[t], hh.tinh_tien(v))
    for t in bo:
        doc.removeObject(tt[t].Name)
    doc.recompute()

    # ---- 3) LUU + BAO CAO ----
    t2 = {hh.ten_ngan(o.Label): o.Shape for o in hh.mon(doc)}
    khe = {
        'holder5_holder4': t2[HOLDER5].distToShape(t2[HOLDER4])[0],
        'holder5_angle_bracket1': t2[HOLDER5].distToShape(t2[ANGLE1])[0],
        'holder5_horn4': t2[HOLDER5].distToShape(t2[HORN4])[0],
        'servo5_servo4': t2[SERVO5].distToShape(t2[SERVO4])[0],
        'servo5_angle_bracket1': t2[SERVO5].distToShape(t2[ANGLE1])[0],
    }
    os.makedirs(os.path.dirname(FILE_RA), exist_ok=True)
    doc.saveAs(FILE_RA)
    bc = {
        'bo': bo, 'them': them, 'theo_servo5': theo_servo5, 'sau': sau,
        'horn5_cu': vl(p5), 'horn5_moi': vl(p5 + D), 'D': vl(D),
        'goc_song_song': round(goc_song, 4), 'so_lo_trung': so_lo,
        'duong_kinh_lo_trung': dk_lo, 'dien_tich_chong': round(chong, 1),
        'truc_phu': {t: vl(v) for t, v in doi_phu.items()},
        'khe_ho': {k: round(v, 3) for k, v in khe.items()},
    }
    with open(FILE_BAO_CAO, 'w') as f:
        json.dump(bc, f, indent=2, ensure_ascii=False)
    print('BO %d mon: %s' % (len(bo), bo))
    print('THEM %d mon, DOI GRIPPER %d mon, THEO SERVO5 %s' % (len(them), len(sau), theo_servo5))
    print('HORN 5: %s -> %s  (D = %s)  nghieng %.3f do  lo trung %d %s'
          % (vl(p5), vl(p5 + D), vl(D), goc_song, so_lo, dk_lo))
    print('KHE HO: %s' % bc['khe_ho'])
    print('TRUC PHU: %s' % bc['truc_phu'])
    print('DA LUU %s' % FILE_RA)
    sys.stdout.flush()


if _CHAY:
    main()
