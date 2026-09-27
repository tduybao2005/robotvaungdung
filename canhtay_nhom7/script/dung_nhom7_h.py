"""
Dung canhtay_nhom7_h.FCStd tu canhtay_nhom7.FCStd (v1) - KHONG ghi vao file vao:
  1) LAT motor 2: xoay 180 do quanh truc dung qua tam 4 oc bat holder 2 vao horn 1 -> horn 2
     sang phia bac cu, holder 2 van bat dung lo horn 1. Chu U doi xung nen phan tren TINH TIEN.
  2) Tay tren moi: bracket-2 -> '3. Angle bracket-2' (chan dung ap de bracket-2, 4 lo M2 trung)
     -> holder 3 + motor 3: THAN motor 3 bat cung len tay tren; chon huong dat cho horn 3 LAT.
  3) Cang tay = chu H moi: bracket-3 (van kep truc motor 3) + 1 U MOI (chep bracket-2) de-de,
     dung quan he bracket-2/bracket-3 cua chu H khop 2-3. U moi kep truc motor 4 (horn 4 = ban
     chep horn 2 + bac chep bo truc phu khop 2) y nhu bracket-2 kep motor 2.
  4) Bo ong 1-1, dia -5, dia -8, Angle bracket-1 + oc cua chung.
  5) Cum co tay (motor 4, holder 4, holder 5, motor 5, gripper) giu quan he voi cang tay nhu v1.
  6) Xoay cang tay + co tay quanh truc khop 3 cho truc 3 -> truc 4 THANG DUNG LEN (user 26/09/2026:
     base khop 3 dung thang thay vi nam ngang ~87 do).
  7) Quet va cham khop 2, 3, 4 -> tam hinh hoc (chua do robot that, chi de canh bao).
Moi phep doi la bien doi CUNG tren Placement (giong dung_nhom7.py).
CHAY TU GOC REPO:  NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/dung_nhom7_h.py
"""
import hashlib
import json
import math
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('NHOM7_MAIN', None))
import hinh_hoc as hh

FILE_VAO = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd')
FILE_RA = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd')
FILE_BAO_CAO = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/bao_cao_nhom7_h.json')

X, Y, Z = App.Vector(1, 0, 0), App.Vector(0, 1, 0), App.Vector(0, 0, 1)
KHE_MAT = 0.01      # mm - chua khe giua 2 mat phang ap nhau, tranh the tich giao so hoc (da do 3.6 mm3)
H = 'Servo assembly 1-%s/4. intermidiate servo holder- independent-1'
SV = 'Servo assembly 1-%s/Servo 3-1'
HORN = {1: '1. Disk-1', 2: '1. Disk 1 (edited)-1', 3: '1. Disk 1 (edited)-4',
        4: '1. Disk 1 (edited)-9', 5: '1. Disk 1 (edited)-10', 6: '1. Disk 1 (edited)-11'}
SERVO = {1: SV % 1, 2: SV % 2, 3: SV % 3, 4: SV % 5, 5: 'Servo 3-2', 6: 'Servo 3-3'}
B2, B3, AB2 = '5. mid link servo bracket-2', '5. mid link servo bracket-3', '3. Angle bracket-2'
TIEN_TO = 'H34/'
U_MOI = TIEN_TO + '5. mid link servo bracket'
NHAN_H34 = 'khop 4 (co tay 1)'
# huong truc khop theo quy uoc canhtay_moi (GOC_KHOP.md): 1 len, 2-3-4 sang phai khi dung doi
# dien canh tay (= +Y), 5 ve phia dau kim, 6 = anh cua '+Z khi kim nam ngang' (nhu canhtay_moi).
# Cang tay DUNG THANG (quyet dinh 5) -> dau kim chia LEN: 5 = +Z; 6 = anh cua +Z qua phep dung
# cang tay (xoay quanh +Y dua +X -> +Z thi dua +Z -> -X) = -X. De X/Z nhu luc cang tay nam ngang
# thi a5.X, a6.Z ~ 0.0005 -> dau truc 5/6 bi chon hu hoa.
HUONG_QUY_UOC = {1: Z, 2: Y, 3: Y, 4: Y, 5: Z, 6: X * -1}

# ---- nhom KET CAU theo cach di chuyen (oc vit tu theo mon ket cau gan nhat, tru OC_GAN_TAY) ----
DE = ['2. Base-1', '2. Base-2', H % 1, SV % 1, HORN[1]]
M2 = [H % 2, SV % 2, HORN[2]]
TAY_TREN = [B2]
M3 = [H % 3, SV % 3, AB2]                 # than motor 3 tren tay tren
CANG = [HORN[3], B3]                      # cang tay: horn 3 bat vao bracket-3, quay theo khop 3
BO = ['1-1', '1. Disk 1 (edited)-5', '1. Disk 1 (edited)-8', '3. Angle bracket-1']
CO_TAY = [H % 5, SV % 5, H % 6, 'Servo 3-2', HORN[5], 'Flange 2-1', '9. gripper_new_base 2-1',
          '1. cylinder-1', '1. cylinder-2', 'Servo 3-3', '8. gear link holder-1',
          '8. gear link holder-2', '8. gear link holder-3', HORN[6], '3. gear_link-2',
          '4. gear link smal hole-2', '5. holder-1', '5. holder-2', '6. link1-1', '6. link1-2']
# HORN[4] cu bi XOA, thay bang ban chep horn 2 dat len cang U moi.

# Oc noi 2 nhom khac nhau -> chot tay (do 26/09/2026), khong theo luat "gan nhat":
OC_GAN_TAY = {}
for _i in (13, 14, 15, 17):          # 4 oc bat holder 2 vao horn 1: lat 180 quanh tam chung -> trung cho cu
    OC_GAN_TAY['pan cross head_am 1-%d' % _i] = 'DE'
for _i in (7, 8, 9, 10):             # 4 tan duoi horn 1
    OC_GAN_TAY['hex nut style 1_am-%d' % _i] = 'DE'
for _t in ('pan cross head_am 1-18', 'pan cross head_am 1-19', 'hex nut style 1_am-11',
           'hex nut style 1_am-12',  # oc bat horn 2 vao cang bracket-2: theo horn 2 sang cang kia
           'flat washer narrow_am-2', 'pan cross head_am 1-22', 'hex nut style 1_am-13',
           'flat washer regular_am-3'):   # bo truc phu khop 2: van vao vach holder 2
    OC_GAN_TAY[_t] = 'M2'
for _t in ('flat washer narrow_am-3', 'pan cross head_am 1-53', 'hex nut style 1_am-47',
           'flat washer regular_am-4'):   # bo truc phu khop 3
    OC_GAN_TAY[_t] = 'M3'
for _t in ('pan cross head_am 1-23', 'pan cross head_am 1-24', 'pan cross head_am 1-25',
           'pan cross head_am 1-26', 'hex nut style 1_am-14', 'hex nut style 1_am-15',
           'hex nut style 1_am-17', 'hex nut style 1_am-18'):   # oc de-de cu: o lai, nay bat L
    OC_GAN_TAY[_t] = 'TAY_TREN'
# Phan cung chep sang chu H moi bang M_B (y nhu chep nua duoi chu H khop 2-3):
CHEP_H34 = [B2, HORN[2],
            'pan cross head_am 1-18', 'pan cross head_am 1-19', 'hex nut style 1_am-11', 'hex nut style 1_am-12',
            'flat washer narrow_am-2', 'pan cross head_am 1-22', 'hex nut style 1_am-13', 'flat washer regular_am-3',
            'pan cross head_am 1-23', 'pan cross head_am 1-24', 'pan cross head_am 1-25', 'pan cross head_am 1-26',
            'hex nut style 1_am-14', 'hex nut style 1_am-15', 'hex nut style 1_am-17', 'hex nut style 1_am-18']
# Bo truc phu khop 4 (ban chep bo truc phu khop 2): vit van vao vach HOLDER 4 -> chep theo holder 4 (giong
# bo truc phu khop 2 theo 'M2', khop 3 theo 'M3'), KHONG theo U moi. Theo U moi thi holder 4 lech 270 do
# quanh truc 4 so voi holder 2 <-> bracket-2 trong v1, vit lech truc 0.33 mm dam holder 4 4.60 mm3
# (v1: vit truc phu khop 2 ^ holder 2 = 2.97 mm3). Do 26/09/2026.
TRUC_PHU_H34 = ['flat washer narrow_am-2', 'pan cross head_am 1-22', 'hex nut style 1_am-13',
                'flat washer regular_am-3']

# ---- link DONG HOC cua ban H (quet khop + xuat URDF dung chung) ----
THU_TU = ['base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6']
LINK = {
    'base_link': ['2. Base-1', '2. Base-2', H % 1, SV % 1],
    'link_1': [HORN[1], H % 2, SV % 2],
    'link_2': [HORN[2], B2, AB2, H % 3, SV % 3],
    'link_3': [HORN[3], B3, U_MOI, HORN[4]],
    'link_4': [H % 5, SV % 5, H % 6, 'Servo 3-2'],
    'link_5': [HORN[5], 'Flange 2-1', '9. gripper_new_base 2-1', '1. cylinder-1', '1. cylinder-2',
               'Servo 3-3', '8. gear link holder-1', '8. gear link holder-2', '8. gear link holder-3'],
    'link_6': [HORN[6], '3. gear_link-2', '4. gear link smal hole-2', '5. holder-1', '5. holder-2',
               '6. link1-1', '6. link1-2'],
}


def nhom_cua(o):
    for g in o.InList:
        if g.TypeId == 'App::DocumentObjectGroup':
            return g
    return None


def dat(o, M):
    o.Placement = App.Placement(M).multiply(o.Placement)


def bien(M, s):
    s = s.copy()
    s.transformShape(M)
    return s


def vl(v):
    return [round(v.x, 4), round(v.y, 4), round(v.z, 4)]


def truc_quy_uoc(horn, k):
    p, a = hh.truc_horn(horn)
    return p, (a if a.dot(HUONG_QUY_UOC[k]) > 0 else a * -1)


def diem_tcp(doc):
    """Diem hai ngon kim cham nhau = trung diem cap diem gan nhat giua '5. holder-1' va
    '5. holder-2' (cung cach chot DIEM_TCP cua canhtay_moi/dong_hoc.py).
    Hai ngon cham theo 1 DOAN dai 2.75 mm doc truc 6 -> distToShape tra 2 nghiem (2 dau doan),
    thu tu khong co nghia. Lay dau XA tam servo 6 ('Servo 3-3'): tieu chi noi tai cua kim (khong
    phu thuoc tu the), cho dung diem canhtay_moi chot (Gazebo tai base lech < 0.01 mm; dau kia
    lech 2.75 mm). Do 26/09/2026."""
    d, cap, _ = hh.tim(doc, '5. holder-1').Shape.distToShape(hh.tim(doc, '5. holder-2').Shape)
    if d > 0.05:
        raise RuntimeError('hai ngon kim khong cham nhau (%.3f mm)' % d)
    s6 = hh.tam_khoi(hh.tim(doc, SERVO[6]).Shape)
    ds = [(App.Vector(a) + App.Vector(b)) * 0.5 for a, b in cap]
    return max(ds, key=lambda m: (m - s6).Length)


def tinh_M_B(tt, a3_v1):
    """Phep dat chan dung Angle bracket-2 (kem holder 3, motor 3, bracket-3) len de bracket-2.
    Tra (M, d): d la huong ngang ma chan nam cua L chia toi - chon cai lam horn 3 LAT."""
    S = lambda t: tt[t].Shape
    tam_h3 = hh.tam_khoi(S(H % 3))
    lo_ngang = [x for x in hh.lo_d(S(AB2), 8.0) if abs(x[1].z) < 0.5]
    if len(lo_ngang) != 1:
        raise RuntimeError('lo O8 chan dung Angle bracket-2: %d' % len(lo_ngang))
    p_ab, a_ab = lo_ngang[0]
    if a_ab.dot(p_ab - tam_h3) < 0:
        a_ab = a_ab * -1                                     # chia RA XA holder 3 = mat ngoai
    O_AB = hh.chieu_len_mat(p_ab, a_ab, hh.mat_phang_xa_nhat(S(AB2), a_ab, p_ab))
    lo_de = hh.lo_d(S(B2), 8.0, Z)
    if len(lo_de) != 1:
        raise RuntimeError('lo O8 de bracket-2: %d' % len(lo_de))
    p_b2 = lo_de[0][0]
    # de bracket-2 NGHIENG 0.186 do trong v1 (phap tuyen (0.0032, 0, 1)): ap theo phap tuyen THAT,
    # ap theo Z dung thi mep chan L lun 0.03 mm vao de (giao 1.86 mm3). Do 26/09/2026.
    f_b2 = hh.mat_phang_xa_nhat(S(B2), Z, p_b2)
    n_b2 = App.Vector(f_b2.Surface.Axis)
    n_b2.normalize()
    if n_b2.z < 0:
        n_b2 = n_b2 * -1
    O_B2 = hh.chieu_len_mat(p_b2, n_b2, f_b2) + n_b2 * KHE_MAT
    nguon = hh.khung(a_ab, Z, O_AB)
    for d in (X * -1, X):
        M = hh.nhan(hh.khung(n_b2 * -1, d, O_B2), nguon.inverse())
        if hh.huong_ra(bien(M, S(SERVO[3])), bien(M, S(HORN[3]))).dot(a3_v1) < -0.99:
            p3, _ = hh.truc_horn(bien(M, S(HORN[3])))
            if hh.tam_khoi(bien(M, S(B3))).x < p3.x + 20:
                raise RuntimeError('cang tay khong chia ve phia truoc')
            return M, d
    raise RuntimeError('khong huong nao lam motor 3 lat')


def truc4(tt, M_B):
    """Truc khop 4 (truoc R3, T2) = anh truc khop 2 qua M_B."""
    p2, a2 = hh.truc_horn(tt[HORN[2]].Shape)
    p4 = M_B.multVec(p2)
    return p4, M_B.multVec(p2 + a2) - p4


def tinh_M_C(tt, M_B):
    """Dat motor 4 vao U moi dung quan he motor 2 <-> bracket-2, roi xoay quanh truc khop 4
    (buoc 90 do) sao cho holder 4 giu huong v1 nhat."""
    S = lambda t: tt[t].Shape
    p4, a4 = truc4(tt, M_B)
    giong2 = hh.nhan(M_B, hh.he_servo(S(SERVO[2]), S(HORN[2])),
                     hh.he_servo(S(SERVO[4]), S(HORN[4])).inverse())
    n_v1, _ = hh.mat_de(S(H % 5), hh.tam_khoi(S(SERVO[4])))
    tot = None
    for g in (0, 90, 180, 270):
        M = hh.nhan(hh.xoay(p4, a4, g), giong2)
        n, _ = hh.mat_de(bien(M, S(H % 5)), hh.tam_khoi(bien(M, S(SERVO[4]))))
        if tot is None or n.dot(n_v1) > tot[0]:
            tot = (n.dot(n_v1), M, g)
    if tot[0] < 0.99:
        raise RuntimeError('khong goc nao giu huong holder 4 nhu v1 (%.3f)' % tot[0])
    return tot[1], tot[2]


def tinh_R3(tt, M_B):
    """Xoay quanh truc khop 3 (sau M_B) cho duong truc 3 -> truc 4 thang dung, huong LEN (+Z).
    Tra (Matrix, goc do)."""
    S = lambda t: tt[t].Shape
    p3, a3 = hh.truc_horn(bien(M_B, S(HORN[3])))
    p2, _ = hh.truc_horn(S(HORN[2]))
    w = M_B.multVec(p2) - p3                  # truc 3 -> truc 4 (= anh truc 2 qua M_B)
    w = w - a3 * w.dot(a3)
    t = Z - a3 * Z.dot(a3)
    goc = math.degrees(math.atan2(a3.dot(w.cross(t)), w.dot(t)))
    return hh.xoay(p3, a3, goc), goc


def chon_bo(tt):
    """BO + oc cham chung (< 0.6 mm) + tan/long den chi con cham oc da bo."""
    S = lambda t: tt[t].Shape
    bo = list(BO)
    for t, o in tt.items():
        if not hh.la_oc(t) or t in OC_GAN_TAY or t.startswith('Servo assembly'):
            continue
        if any(o.Shape.BoundBox.intersect(S(b).BoundBox) and o.Shape.distToShape(S(b))[0] < 0.6 for b in BO):
            bo.append(t)
    con = [S(t) for t in tt if not hh.la_oc(t) and t not in BO and t != HORN[4]]
    oc_bo = [S(t) for t in bo if hh.la_oc(t)]
    for t, o in tt.items():
        if not hh.la_oc(t) or t in bo or t in OC_GAN_TAY or t.startswith('Servo assembly'):
            continue
        bb = App.BoundBox(o.Shape.BoundBox)
        bb.enlarge(1.0)
        if (any(bb.intersect(s.BoundBox) and o.Shape.distToShape(s)[0] < 0.3 for s in oc_bo)
                and not any(bb.intersect(s.BoundBox) and o.Shape.distToShape(s)[0] < 0.3 for s in con)):
            bo.append(t)
    return bo


def gan_nhom(tt, bo):
    nhom = {}
    for ten, ds in (('DE', DE), ('M2', M2), ('TAY_TREN', TAY_TREN), ('M3', M3), ('CANG', CANG),
                    ('CO_TAY', CO_TAY)):
        for t in ds:
            nhom[t] = ten
    ket = [(t, tt[t].Shape) for t in list(nhom)]
    for t, o in tt.items():
        if t in nhom or t in bo or t == HORN[4]:
            continue
        if not hh.la_oc(t):
            raise RuntimeError('mon ket cau %r chua gan nhom' % t)
        nhom[t] = OC_GAN_TAY.get(t) or nhom[hh.gan_nhat(o, ket)]
    return nhom


def main():
    with open(FILE_VAO, 'rb') as f:
        md5 = hashlib.md5(f.read()).hexdigest()
    doc = App.openDocument(FILE_VAO)
    tt = {hh.ten_ngan(o.Label): o for o in hh.mon(doc)}
    so_mon_v1 = len(tt)
    ket = sorted(t for t in tt if not hh.la_oc(t))
    khai = sorted(DE + M2 + TAY_TREN + M3 + CANG + CO_TAY + BO + [HORN[4]])
    if khai != ket:
        raise RuntimeError('nhom ket cau lech file: thieu %s, thua %s'
                           % (sorted(set(ket) - set(khai)), sorted(set(khai) - set(ket))))
    S = lambda t: tt[t].Shape
    a_v1 = {k: hh.huong_ra(S(SERVO[k]), S(HORN[k])) for k in (2, 3)}

    # ---- 1) DO tren v1, chua sua gi ----
    oc = [S('pan cross head_am 1-%d' % i) for i in (13, 14, 15, 17)]
    c1 = sum((hh.tam_khoi(s) for s in oc), App.Vector()) * 0.25
    R2 = hh.xoay(c1, Z, 180.0)
    p2, a2 = hh.truc_horn(S(HORN[2]))
    m2 = p2 + a2 * (hh.tam_khoi(S(B2)) - p2).dot(a2)          # tam chu U tren truc khop 2
    D2 = R2.multVec(m2) - m2
    M_B, huong_d = tinh_M_B(tt, a_v1[3])
    M_C, goc4 = tinh_M_C(tt, M_B)
    R3, goc3 = tinh_R3(tt, M_B)
    bo = chon_bo(tt)
    nhom = gan_nhom(tt, bo)
    T2 = hh.tinh_tien(D2)
    BIEN = {'DE': None, 'M2': R2, 'TAY_TREN': T2, 'M3': hh.nhan(T2, M_B),
            'CANG': hh.nhan(T2, R3, M_B), 'CO_TAY': hh.nhan(T2, R3, M_C)}
    M_CHEP = hh.nhan(T2, R3, M_B)
    p4, a4 = truc4(tt, M_B)
    M_CHEP_PHU = hh.nhan(T2, R3, hh.xoay(p4, a4, goc4), M_B)     # bo truc phu khop 4 theo holder 4

    # ---- 2) SUA: xoa horn 4 cu + mon bo, chep (can vi tri v1), roi moi doi cho ----
    nguon_chep, them = {}, []
    ban_chep = [(t, tt[t]) for t in CHEP_H34]
    doc.removeObject(tt[HORN[4]].Name)
    for t in bo:
        doc.removeObject(tt[t].Name)
    for t, o in ban_chep:
        m = doc.addObject('Part::Feature', 'h34')
        m.Shape = o.Shape.copy()
        m.Placement = App.Placement(M_CHEP_PHU if t in TRUC_PHU_H34 else M_CHEP).multiply(o.Placement)
        ten = HORN[4] if t == HORN[2] else (U_MOI if t == B2 else TIEN_TO + t)
        m.Label = '%s | %s' % (NHAN_H34, ten)
        g = nhom_cua(o)
        if g is not None:
            g.addObject(m)
        them.append(ten)
        nguon_chep[ten] = t
    for t, g in nhom.items():
        if BIEN[g] is not None:
            dat(tt[t], BIEN[g])
    doc.recompute()

    # ---- 3) KIEM + QUET + LUU ----
    t2 = {hh.ten_ngan(o.Label): o.Shape for o in hh.mon(doc)}
    if len(t2) != len(hh.mon(doc)):
        raise RuntimeError('nhan ngan bi trung sau khi chep')
    for k in (2, 3):
        if hh.huong_ra(t2[SERVO[k]], t2[HORN[k]]).dot(a_v1[k]) > -0.99:
            raise RuntimeError('motor %d chua lat' % k)
    truc = {k: truc_quy_uoc(t2[HORN[k]], k) for k in range(1, 7)}
    w = truc[4][0] - truc[3][0]
    w = w - truc[3][1] * w.dot(truc[3][1])
    w.normalize()
    if w.z < math.cos(math.radians(0.5)):
        raise RuntimeError('cang tay chua thang dung: %s' % w)
    khe = {
        'ab2_bracket2': t2[AB2].distToShape(t2[B2])[0],
        'umoi_bracket3': t2[U_MOI].distToShape(t2[B3])[0],
        'holder4_umoi': t2[H % 5].distToShape(t2[U_MOI])[0],
        'holder5_umoi': t2[H % 6].distToShape(t2[U_MOI])[0],
        'servo3_bracket2': t2[SERVO[3]].distToShape(t2[B2])[0],
        'holder3_bracket3': t2[H % 3].distToShape(t2[B3])[0],
    }
    print('KHE HO: %s' % {k: round(v, 3) for k, v in khe.items()})
    sys.stdout.flush()
    nen = Part.makeBox(800, 800, 10, App.Vector(-400, -400, -10))    # mat ban (z < 0)
    gioi, cham = {}, {}
    for k in (2, 3, 4):
        dong = {t: t2[t] for l in THU_TU[k:] for t in LINK[l] if t != HORN[k]}
        tinh = {t: t2[t] for l in THU_TU[:k] for t in LINK[l] if t != HORN[k]}
        tinh['mat_ban'] = nen
        lo, hi, c_lo, c_hi = hh.quet_khop(dong, tinh, truc[k][0], truc[k][1])
        gioi[str(k)], cham[str(k)] = [lo, hi], [c_lo, c_hi]
        print('QUET khop %d: tu do [%d, %d] do  (cham %s | %s)' % (k, lo, hi, c_lo, c_hi))
        sys.stdout.flush()
    tcp = diem_tcp(doc)
    doc.saveAs(FILE_RA)
    bc = {
        'md5_v1': md5, 'so_mon_v1': so_mon_v1, 'bo': bo, 'them': them, 'thay': [HORN[4]],
        'nguon_chep': nguon_chep, 'D2': vl(D2), 'tam_lat_m2': vl(c1), 'huong_d': vl(huong_d),
        'goc4': goc4, 'goc3_dung': round(goc3, 4),
        'truc': {str(k): vl(p) + vl(a) for k, (p, a) in truc.items()},
        'khe_ho': {k: round(v, 3) for k, v in khe.items()},
        'gioi_han_hinh_hoc': gioi, 'cham_bien': cham, 'tcp_mm': vl(tcp),
    }
    with open(FILE_BAO_CAO, 'w') as f:
        json.dump(bc, f, indent=2, ensure_ascii=False)
    print('BO %d mon: %s' % (len(bo), bo))
    print('THEM %d mon, THAY %s' % (len(them), [HORN[4]]))
    print('LAT M2 quanh %s, D2 = %s | L huong %s | goc4 %d | dung cang tay %.3f do'
          % (vl(c1), vl(D2), vl(huong_d), goc4, goc3))
    for k in range(1, 7):
        print('TRUC %d qua %s huong %s' % (k, vl(truc[k][0]), vl(truc[k][1])))
    print('TCP %s' % vl(tcp))
    print('DA LUU %s' % FILE_RA)
    sys.stdout.flush()


if _CHAY:
    main()
