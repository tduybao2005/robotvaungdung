"""
Khep hai ngon kim ve tu the CHAM NHAU - chay trong bo nho, KHONG sua canhtay.FCStd goc.

Vi sao can: file CAD cua nha san xuat luu kim dang MO SAN 18.03mm (do bang
Shape.distToShape tren khoi ran). Do thuc te tren robot that (22/09/2026) cho thay diem
chap hanh cuoi nam gan vi tri HAI NGON CHAM NHAU hon la trung diem khe ho, nen chot lay
tu the DONG lam mac dinh cho ca mesh Gazebo lan DIEM_TCP.

CO CAU (do nguoc tu chinh CAD, xem canhtay_moi/dong_gripper.md):

    servo 6 --> '3. gear_link-2'          (banh rang dan dong, quay quanh truc khop 6)
                    | an khop rang
                    v
                '4. gear link smal hole-2' (banh rang bi dan, quay quanh truc rieng)

    Moi ben la MOT CO CAU 4 KHAU rieng:
      ben 1: A (truc khop 6) -> gear_link-2 -> holder-1 -> link1-2 -> D (chot co dinh)
      ben 2: E (truc banh rang bi dan) -> gear-smal -> holder-2 -> link1-1 -> G (co dinh)

    Hai ben doi xung guong: crank/coupler/rocker lech nhau duoi 0.0003mm, nen ti so rang
    la 1:1 va hai crank quay NGUOC CHIEU cung mot goc.

GOC_DONG tim bang cach quet goc crank roi do Shape.distToShape(holder-1, holder-2) - lay
goc NHO NHAT ma khoang cach vua bang 0 (cham khit, chua dam xuyen). Dung 0 thi hai ngon
bat dau long vao nhau, khong con dung vat ly.

CHAY RIENG (xuat file de mo xem trong FreeCAD):
    KIT_MAIN=1 freecad.cmd canhtay_moi/script/dong_gripper.py
  -> canhtay_moi/mo_hinh/canhtay_gripper_dong.FCStd

DUNG TRONG PIPELINE: xuat_ros2.py va tu_the_base.py goi dong_kim(doc) ngay sau khi mo tai
lieu, truoc khi chia link / xuat mesh.
"""
import os
import sys

import numpy as np
import FreeCAD as App

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIT_MAIN', None))
import doc_kit as dk

FILE_RA = 'canhtay_moi/mo_hinh/canhtay_gripper_dong.FCStd'

# Goc quay cua banh rang dan dong de hai ngon CHAM KHIT (do). Tim bang tim_goc_cham()
# duoi day: chia doi tren [15, 20] do, tieu chi distToShape(holder-1, holder-2) == 0.
# Tai goc nay: khe ho hai ngon 0.001 mm (1 micron), the tich dam xuyen 0 mm3.
# Goc duoc do khi truc quay con lam tron 3 chu so; nay truc doc thang tu hinh hoc nen
# con du 1 micron - nho hon dung sai luoi hoa mesh (0.8mm) hang tram lan, bo qua duoc.
GOC_DONG = 17.562681

# Truc quay chung cua ca co cau = truc khop 6 (moi chot deu song song voi no). KHONG ghim
# cung so: doc thang tu lo O21 cua dia horn, de goi duoc ca khi tai lieu da xoay ve tu the
# base (luc do link_6 da quay, huong truc khac han tu the CAD goc).

# Ten 6 chi tiet DI CHUYEN khi khep kim (+ dia horn servo 6, xem HORN_6).
CHI_TIET = ('3. gear_link-2', '4. gear link smal hole-2',
            '6. link1-2', '6. link1-1', '5. holder-1', '5. holder-2')
# Dia horn servo 6 bat CUNG vao gear_link-2 bang 2 oc -> quay CUNG banh rang. Quay quanh
# chinh truc cua no (lo O21 dong truc lo O25 banh rang, lech 0.0000 mm) nen truc khop 6 -
# va bang DH - khong doi. Truoc 28/09/2026 horn dung yen: 2 oc bat banh rang gan theo horn
# (cham ca hai, khoang cach deu 0) nen o lai, banh rang quay di -> oc lech lo 1.83 mm.
HORN_6 = '1. Disk 1 (edited)-11'

# Oc vit phai DI THEO chi tiet no bat vao, khong thi mesh co oc lo lung giua khong khi.
# Cach gan giong het chia_link() trong xuat_ros2.py: loc ung vien bang bounding box roi
# lay mon KET CAU gan nhat - nho vay oc di theo dung link nhu luc chia mesh.
OC = ('hex nut', 'hex flange', 'pan cross head', 'flat washer')


def _la_oc(label):
    return _ten_ngan(label).split('/')[-1].startswith(OC)


def _ten_ngan(label):
    return label.split(' | ')[-1]


def _lo(shape, duong_kinh):
    """Tam lo tron co duong kinh gan `duong_kinh` nhat tren shape."""
    return _lo_va_truc(shape, duong_kinh)[0]


def _lo_va_truc(shape, duong_kinh):
    """(tam, huong truc) cua lo tron co duong kinh gan `duong_kinh` nhat."""
    ds = sorted(dk._truc_lo(shape), key=lambda x: abs(x[0] - duong_kinh))
    return App.Vector(ds[0][2]), App.Vector(ds[0][1])


def _chot_co_cau(doc):
    """Tra ve dict cac diem chot cua co cau, doc thang tu hinh hoc CAD.

    A, E   = hai truc banh rang (co dinh)
    D, G   = hai chot co dinh cua thanh link1-2 / link1-1
    B0, C0 = hai chot tren holder-1 (noi voi gear_link-2 va link1-2)
    F0, H0 = hai chot tren holder-2 (noi voi gear-smal va link1-1)
    """
    T = {_ten_ngan(o.Label): o for o in doc.Objects if o.TypeId == 'Part::Feature'}

    tam_horn, truc = _lo_va_truc(T['1. Disk 1 (edited)-11'].Shape, 21.0)
    A = (tam_horn + _lo(T['3. gear_link-2'].Shape, 25.0)) * 0.5
    B0 = (_lo(T['3. gear_link-2'].Shape, 9.01) + _lo(T['5. holder-1'].Shape, 10.0)) * 0.5
    E = _lo(T['4. gear link smal hole-2'].Shape, 25.0)
    F0 = (_lo(T['4. gear link smal hole-2'].Shape, 9.01) + _lo(T['5. holder-2'].Shape, 10.0)) * 0.5

    # Thanh link1 co dung 2 lo O4: mot noi holder, mot la chot co dinh -> phan biet bang
    # khoang cach toi lo O12 tren holder.
    def tach_link1(ten_link1, ten_holder):
        lo4 = [App.Vector(p) for d, _, p in dk._truc_lo(T[ten_link1].Shape) if abs(d - 4.0) < 0.1]
        tren_holder = _lo(T[ten_holder].Shape, 12.0)
        lo4 = sorted(lo4, key=lambda p: (p - tren_holder).Length)
        return (tren_holder + lo4[0]) * 0.5, lo4[1]      # (chot chung, chot co dinh)

    C0, D = tach_link1('6. link1-2', '5. holder-1')
    H0, G = tach_link1('6. link1-1', '5. holder-2')
    return dict(A=A, B0=B0, C0=C0, D=D, E=E, F0=F0, H0=H0, G=G, T=T, truc=truc)


def _he_phang(truc):
    """(k, e1, e2) - truc quay va hai vector don vi cua mat phang vuong goc voi no."""
    k = np.asarray(truc, float)
    k = k / np.linalg.norm(k)
    e1 = np.array([1.0, 0.0, 0.0]) - k * k[0]
    e1 = e1 / np.linalg.norm(e1)
    return k, e1, np.cross(k, e1)


def _giai_4khau(A2, D2, r_crank, r_rocker, L_coupler, goc_crank, C_truoc):
    """Vi tri hai chot cua co cau 4 khau tai goc crank cho truoc (bai toan 2D).

    Dau ra C la giao cua hai duong tron - co 2 nghiem, lay nghiem GAN C_truoc de khong
    nhay sang nhanh lap rap kia (co cau se bi "lat" thanh hinh khac).
    """
    B = A2 + r_crank * np.array([np.cos(goc_crank), np.sin(goc_crank)])
    d = np.linalg.norm(B - D2)
    a = (L_coupler ** 2 - r_rocker ** 2 + d ** 2) / (2 * d)
    h = np.sqrt(max(L_coupler ** 2 - a ** 2, 0.0))
    giua = B + a * (D2 - B) / d
    vuong = np.array([-(D2 - B)[1], (D2 - B)[0]]) / d
    C1, C2 = giua + h * vuong, giua - h * vuong
    return B, (C1 if np.linalg.norm(C1 - C_truoc) < np.linalg.norm(C2 - C_truoc) else C2)


def _goc(u, v):
    return np.arctan2(v[1], v[0]) - np.arctan2(u[1], u[0])


def dong_kim(doc, goc_do=GOC_DONG):
    """Khep hai ngon kim lai `goc_do` do (mac dinh = tu the cham khit). Sua Placement
    cua 6 chi tiet trong `doc` ngay tai cho; KHONG luu file.

    Tu kiem o cuoi: khe ho PHAI nho di. Huong truc doc tu hinh hoc bi CHUAN HOA DAU
    (doc_kit._truc_lo lat dau theo quy uoc (z,y,x) < 0), nen o tu the khac dau co the lat
    -> quay nguoc -> kim MO RA. Khong bat thi mesh xuat ra sai ma khong ai biet.
    """
    khe_truoc = khe_ho(doc)
    c = _chot_co_cau(doc)
    T = c['T']
    k, e1, e2 = _he_phang((c['truc'].x, c['truc'].y, c['truc'].z))
    kv = App.Vector(*k)

    def p2(p):
        v = np.array([p.x - c['A'].x, p.y - c['A'].y, p.z - c['A'].z])
        return np.array([v @ e1, v @ e2])

    A2, B02, C02, D2 = p2(c['A']), p2(c['B0']), p2(c['C0']), p2(c['D'])
    E2, F02, H02, G2 = p2(c['E']), p2(c['F0']), p2(c['H0']), p2(c['G'])

    dp = np.radians(goc_do)
    B1, C1 = _giai_4khau(A2, D2, np.linalg.norm(B02 - A2), np.linalg.norm(C02 - D2),
                         np.linalg.norm(B02 - C02), np.arctan2(*(B02 - A2)[::-1]) + dp, C02)
    B2, C2 = _giai_4khau(E2, G2, np.linalg.norm(F02 - E2), np.linalg.norm(H02 - G2),
                         np.linalg.norm(F02 - H02), np.arctan2(*(F02 - E2)[::-1]) - dp, H02)

    def phep(tam, goc, dich2d=None):
        """Phep doi hinh: quay quanh `tam` mot goc, roi dich them `dich2d` (trong mat
        phang co cau). Banh rang/thanh link1 quay thuan (dich2d = None) vi chot co dinh
        cua chung dung yen; holder thi vua xoay vua bi keo di theo crank."""
        v = App.Vector(0, 0, 0) if dich2d is None else App.Vector(*(e1 * dich2d[0] + e2 * dich2d[1]))
        return App.Placement(v, App.Rotation(kv, np.degrees(goc)), tam)

    bien_doi = {
        HORN_6: phep(c['A'], dp),
        '3. gear_link-2': phep(c['A'], dp),
        '4. gear link smal hole-2': phep(c['E'], -dp),
        '6. link1-2': phep(c['D'], _goc(C02 - D2, C1 - D2)),
        '6. link1-1': phep(c['G'], _goc(H02 - G2, C2 - G2)),
        '5. holder-1': phep(c['B0'], _goc(C02 - B02, C1 - B1), B1 - B02),
        '5. holder-2': phep(c['F0'], _goc(H02 - F02, C2 - B2), B2 - F02),
    }

    # Oc vit phai di theo mon ket cau gan nhat - tim TRUOC khi doi cho mon nao (neu doi
    # truoc thi khoang cach da sai). Chi xet oc nam gan cum kim cho nhanh.
    ket_cau = [o for o in doc.Objects if o.TypeId == 'Part::Feature' and not _la_oc(o.Label)]
    hop_bb = [T[t].Shape.BoundBox for t in CHI_TIET + (HORN_6,)]
    hop = App.BoundBox(min(b.XMin for b in hop_bb) - 5, min(b.YMin for b in hop_bb) - 5,
                       min(b.ZMin for b in hop_bb) - 5, max(b.XMax for b in hop_bb) + 5,
                       max(b.YMax for b in hop_bb) + 5, max(b.ZMax for b in hop_bb) + 5)
    oc_theo_mon = {}
    for o in doc.Objects:
        if o.TypeId != 'Part::Feature' or not _la_oc(o.Label) or not hop.intersect(o.Shape.BoundBox):
            continue
        bb = o.Shape.BoundBox
        ung_vien = [x for x in ket_cau if x.Shape.BoundBox.intersect(
            App.BoundBox(bb.XMin - 3, bb.YMin - 3, bb.ZMin - 3, bb.XMax + 3, bb.YMax + 3, bb.ZMax + 3))]
        if not ung_vien:
            continue
        gan = min(ung_vien, key=lambda x: o.Shape.distToShape(x.Shape)[0])
        ten = _ten_ngan(gan.Label)
        if ten in bien_doi:
            oc_theo_mon.setdefault(ten, []).append(o)

    for ten, pl in bien_doi.items():
        T[ten].Placement = pl.multiply(T[ten].Placement)
        for o in oc_theo_mon.get(ten, []):
            o.Placement = pl.multiply(o.Placement)
    doc.recompute()
    khe_sau = khe_ho(doc)
    if khe_sau > khe_truoc + 1e-6:
        raise RuntimeError('khep kim lam khe ho TANG (%.4f -> %.4f mm) - chieu quay bi lat, '
                           'kiem lai dau cua truc doc tu hinh hoc' % (khe_truoc, khe_sau))
    return goc_do, {t: len(v) for t, v in oc_theo_mon.items()}


def khe_ho(doc):
    """Khoang cach ngan nhat giua hai ngon kim (mm). 0 = cham nhau hoac dam xuyen."""
    T = {_ten_ngan(o.Label): o for o in doc.Objects if o.TypeId == 'Part::Feature'}
    return T['5. holder-1'].Shape.distToShape(T['5. holder-2'].Shape)[0]


def tim_goc_cham(doc, lo=0.0, hi=25.0, so_lan=30):
    """Chia doi tim goc NHO NHAT lam hai ngon cham nhau. Cham thi phai mo lai tai lieu
    giua cac lan thu, nen ham nay tu luu/khoi phuc Placement."""
    # Luu Placement CUA MOI MON (khong chi 6 mon ket cau): dong_kim() con doi cho ca oc
    # vit, khong khoi phuc het thi cac lan thu cong don len nhau.
    mon = [o for o in doc.Objects if o.TypeId == 'Part::Feature']
    goc_cu = {o.Name: App.Placement(o.Placement) for o in mon}

    def khoi_phuc():
        for o in mon:
            o.Placement = App.Placement(goc_cu[o.Name])
        doc.recompute()

    def thu(g):
        khoi_phuc()
        dong_kim(doc, g)
        return khe_ho(doc)

    for _ in range(so_lan):
        giua = (lo + hi) / 2
        if thu(giua) > 1e-7:
            lo = giua
        else:
            hi = giua
    khoi_phuc()
    return hi


def main():
    import dung_kit as dg
    doc, _ = dg.dung_tai_lieu()
    print('khe ho truoc khi dong: %.4f mm' % khe_ho(doc))
    _, oc = dong_kim(doc)
    print('da quay banh rang dan dong %.6f do' % GOC_DONG)
    print('oc vit di theo: %s (tong %d con)' % (oc, sum(oc.values())))
    print('khe ho sau khi dong:   %.4f mm' % khe_ho(doc))
    doc.saveAs(os.path.abspath(FILE_RA))
    print('DA LUU %s' % FILE_RA)
    sys.stdout.flush()


if _CHAY:
    # FreeCAD nuot traceback khi chay script tu dong lenh - in tay ra khong thi loi im lang.
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
