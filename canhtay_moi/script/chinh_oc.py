"""
Chinh oc vit cho KHOP LO - sua Placement tai cho tren tai lieu canh tay, tu the nao cung
duoc (moi so do lai tu hinh hoc, khong ghim vector). Chay lai lan 2 thi khong doi gi.

Do 28/09/2026 bang do lech tam truc oc <-> truc lo tren ca 4 chang (STEP goc, canhtay.FCStd,
tu the base, file gui ban) - biet loi nao CO SAN trong STEP, loi nao do pipeline:

  1) Oc truc phu phia VONG BI khop 2, 3, 4. Lo O3 vach sau holder lech truc ra servo 1.505 mm
     o ca 4 holder (loi chi tiet holder trong STEP; servo KHONG dat lech - 4 lo tai lech doi
     xung +-1.75 mm). Oc + tan + long den thuong theo lo holder nen lech tam vong bi (long den
     hep nam trong lo O8 cua gia chu U) 1.2-1.5 mm. tu_the_base con xoay long den theo gia chu U,
     oc theo holder -> long den truot khoi oc them 0.3-1.1 mm.
     -> doi oc, tan, long den thuong ve DUNG TRUC VONG BI. Lo O3 vach holder van lech (khong sua
     chi tiet) nen than oc chong vao vach holder - ngoai doi muon oc thang truc thi nong lo.
  2) Horn servo 6 trong STEP xoay lech 16.395 do quanh CHINH truc no: 2 lo O3 bat banh rang
     dan dong lech 1.711 mm. Xoay horn quanh truc cua no cho trung lo - truc khop 6 khong doi.
  3) Oc tai servo: lo tai O4.4 ho 0.7 mm quanh oc M3, nen oc phai dong truc lo O3 cua chi tiet
     ben kia (de kim lech 0.572 mm, thanh U tren lech 0.246 mm).
  4) 2 tru do duoi tai servo 6 lech oc 1.928 mm (hon khe ho lo tai) -> doi tru do ve truc oc.
     Tru do chi tua len de kim + tai servo, khong co lo nao khac giu no.
  5) Oc thu 5 bat holder khop 1 xuong de: sau khi dung_kit dat lai khop 1 sang tam de kia va
     xoay +90 do, cho do la DUONG RAP giua 2 tam nhom, khong co lo -> oc + tan xuyen dac ca 2
     tam. Bo 2 mon nay.

Loi CO SAN khong sua (sua phai doi cho chi tiet ket cau -> doi bang DH): xem CHO_PHEP_CHAM
trong kiem_tra_oc.py.

Dung trong tu_the_base.py: chinh_oc(doc) SAU khi xoay ve base, truoc khi luu.
"""
import math
import os
import sys

import FreeCAD as App

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ.pop('KIT_MAIN', None)       # import doc_kit khi KIT_MAIN bat se chay lai main() cua no
import doc_kit as dk  # noqa: E402

OC = ('hex nut', 'hex flange', 'pan cross head', 'flat washer')
VIT = ('hex flange', 'pan cross head')

# khop: (vong bi = long den hep lam chuan truc, [mon doi ve truc do])
TRUC_PHU = {
    2: ('flat washer narrow_am-2', ['pan cross head_am 1-22', 'hex nut style 1_am-13', 'flat washer regular_am-3']),
    3: ('flat washer narrow_am-3', ['pan cross head_am 1-53', 'hex nut style 1_am-47', 'flat washer regular_am-4']),
    4: ('flat washer narrow_am-4', ['pan cross head_am 1-54', 'hex nut style 1_am-48', 'flat washer regular_am-5']),
}
HORN6 = '1. Disk 1 (edited)-11'
BANH_RANG = '3. gear_link-2'
OC_HORN6 = ['pan cross head_am-71', 'pan cross head_am-73']
BAN_KINH_LO_HORN = 6.0
# (mon oc, chi tiet co lo O3 lam chuan, duong kinh lo)
THEO_LO = [
    ('pan cross head_am-4', '9. gripper_new_base 2-1', 3.0),
    ('pan cross head_am-5', '9. gripper_new_base 2-1', 3.0),
    ('hex flange machine screw_am-3', '7. top link servo bracket-1', 3.0),
    ('hex nut style 1_am-34', '7. top link servo bracket-1', 3.0),
    ('hex flange machine screw_am-4', '7. top link servo bracket-1', 3.0),
    ('hex nut style 1_am-33', '7. top link servo bracket-1', 3.0),
]
TRU_DO = [('1. cylinder-1', 'pan cross head_am-7'), ('1. cylinder-2', 'pan cross head_am-6')]
BO_KHONG_LO = ['pan cross head_am 1-2', 'hex nut style 1_am-2']
TAM_DE = ('2. Base-1', '2. Base-2')
DOI_TOI_DA = 2.5        # mm - doi xa hon muc nay la khop nham lo, bao loi thay vi doi bua


def ten_ngan(label):
    return label.split(' | ')[-1]


def la_oc(label):
    return ten_ngan(label).split('/')[-1].startswith(OC)


def la_vit(label):
    return ten_ngan(label).split('/')[-1].startswith(VIT)


def bang_mon(doc):
    return {ten_ngan(o.Label): o for o in doc.Objects if o.TypeId == 'Part::Feature'}


def _vuong(v, a):
    """Phan cua v vuong goc voi a."""
    return v - a * v.dot(a)


def truc_mon(shape):
    """(diem, huong) truc chinh cua 1 mon tron xoay (oc, tan, long den, tru do): truc chung cua
    NHIEU mat tru nhat. Ren oc la mat B-spline nen khong lay 1 mat tru bat ky duoc."""
    ds = dk._truc_lo(shape)
    if not ds:
        raise RuntimeError('mon khong co mat tru nao')
    diem = []
    for _, a, p in ds:
        n = sum(1 for _, b, q in ds if abs(b.dot(a)) > 0.999 and _vuong(q - p, a).Length < 0.02)
        diem.append((n, App.Vector(p), App.Vector(a)))
    _, p, a = max(diem, key=lambda x: x[0])
    return p, a


def truc_horn(shape):
    """(diem, huong) lo lon nhat O21 cua dia horn = truc khop."""
    d, a, p = sorted(dk._truc_lo(shape), key=lambda x: -x[0])[0]
    if abs(d - 21.0) > 0.5:
        raise RuntimeError('lo lon nhat O%g, mong doi O21' % d)
    return App.Vector(p), App.Vector(a)


def lo_gan(shape, d, q, a):
    """(diem, huong) lo duong kinh d, truc // a, gan duong (q, a) nhat."""
    ung = [(App.Vector(p), App.Vector(b)) for dd, b, p in dk._truc_lo(shape)
           if abs(dd - d) < 0.1 and abs(b.dot(a)) > 0.999]
    if not ung:
        raise RuntimeError('khong co lo O%g song song truc' % d)
    return min(ung, key=lambda x: _vuong(x[0] - q, a).Length)


def lo_quanh_truc(shape, d, p, a, r, sai=0.3):
    """Tam cac lo duong kinh d, truc // a, cach truc (p, a) dung r (+-sai)."""
    return [App.Vector(q) for dd, b, q in dk._truc_lo(shape)
            if abs(dd - d) < 0.1 and abs(b.dot(a)) > 0.999 and abs(_vuong(q - p, a).Length - r) < sai]


def doi_ve_truc(obj, p, a):
    """Tinh tien obj vuong goc truc de truc chinh cua no trung duong (p, a). Tra so mm da doi."""
    q, b = truc_mon(obj.Shape)
    if abs(b.dot(a)) < 0.999:
        raise RuntimeError('%s: truc mon khong song song truc dich' % ten_ngan(obj.Label))
    v = _vuong(p - q, a)
    if v.Length > DOI_TOI_DA:
        raise RuntimeError('%s: phai doi %.2f mm - khop nham lo?' % (ten_ngan(obj.Label), v.Length))
    obj.Placement = App.Placement(v, App.Rotation()).multiply(obj.Placement)
    return v.Length


def _goc_quanh(v, a):
    """Goc (do, chieu tay phai quanh a) cua vector v trong mat phang vuong goc a."""
    e1 = _vuong(App.Vector(1, 0, 0) if abs(a.x) < 0.9 else App.Vector(0, 1, 0), a)
    e1.normalize()
    e2 = a.cross(e1)
    return math.degrees(math.atan2(v.dot(e2), v.dot(e1)))


def xoay_horn6_trung_banh_rang(t):
    """Goc (do) da xoay horn 6 quanh chinh truc no de 2 lo O3 trung 2 lo banh rang."""
    horn = t[HORN6]
    p, a = truc_horn(horn.Shape)
    lo_h = lo_quanh_truc(horn.Shape, 3.0, p, a, BAN_KINH_LO_HORN)
    lo_b = lo_quanh_truc(t[BANH_RANG].Shape, 3.0, p, a, BAN_KINH_LO_HORN)
    if len(lo_h) != 4 or len(lo_b) != 2:
        raise RuntimeError('horn %d lo, banh rang %d lo O3 quanh truc - mong doi 4 va 2'
                           % (len(lo_h), len(lo_b)))
    goc = []
    for g in lo_b:
        tg = _goc_quanh(g - p, a)
        d = min(((tg - _goc_quanh(h - p, a) + 180) % 360 - 180 for h in lo_h), key=abs)
        goc.append(d)
    if abs(goc[0] - goc[1]) > 0.05:
        raise RuntimeError('2 lo banh rang doi hai goc khac nhau: %s' % goc)
    d = sum(goc) / 2
    horn.Placement = App.Placement(App.Vector(), App.Rotation(a, d), p).multiply(horn.Placement)
    return d


def bo_oc_khong_lo(doc, t):
    """Bo oc + tan o BO_KHONG_LO - chi khi chac chan khong co lo tam de nao duoi truc oc."""
    if BO_KHONG_LO[0] not in t:
        return []
    q, a = truc_mon(t[BO_KHONG_LO[0]].Shape)
    for de in TAM_DE:
        for d, b, p in dk._truc_lo(t[de].Shape):
            if abs(b.dot(a)) > 0.999 and _vuong(App.Vector(p) - q, a).Length < 1.0:
                raise RuntimeError('%s co lo O%g duoi oc %s - xem lai, dung bo'
                                   % (de, d, BO_KHONG_LO[0]))
    ra = []
    for ten in BO_KHONG_LO:
        if ten in t:
            doc.removeObject(t.pop(ten).Name)
            ra.append(ten)
    return ra


def chinh_oc(doc):
    """Chinh tai cho, tra bao cao {muc: so lieu}."""
    t = bang_mon(doc)
    bc = {'truc_phu': {}, 'theo_lo': {}, 'tru_do': {}}
    for k, (bac, ds) in TRUC_PHU.items():
        p, a = truc_mon(t[bac].Shape)
        for ten in ds:
            bc['truc_phu'][ten] = round(doi_ve_truc(t[ten], p, a), 3)
    bc['horn6_xoay_do'] = round(xoay_horn6_trung_banh_rang(t), 3)
    p, a = truc_horn(t[HORN6].Shape)
    lo_b = lo_quanh_truc(t[BANH_RANG].Shape, 3.0, p, a, BAN_KINH_LO_HORN)
    for ten in OC_HORN6:
        q, _ = truc_mon(t[ten].Shape)
        g = min(lo_b, key=lambda x: _vuong(x - q, a).Length)
        bc['theo_lo'][ten] = round(doi_ve_truc(t[ten], g, a), 3)
    for ten, ref, d in THEO_LO:
        q, a = truc_mon(t[ten].Shape)
        p, _ = lo_gan(t[ref].Shape, d, q, a)
        bc['theo_lo'][ten] = round(doi_ve_truc(t[ten], p, a), 3)
    for tru, oc in TRU_DO:
        p, a = truc_mon(t[oc].Shape)
        bc['tru_do'][tru] = round(doi_ve_truc(t[tru], p, a), 3)
    bc['bo'] = bo_oc_khong_lo(doc, t)
    doc.recompute()
    return bc
