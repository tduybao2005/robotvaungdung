"""
STAGE 1: doc file STEP cua kit 6 DOF, gom chi tiet trung nhau, do kich thuoc trong HE TRUC RIENG
cua tung chi tiet, chieu ra 4 hinh (truoc / tren / phai / iso) roi ghi JSON.

CHAY TU GOC REPO:  KIT_MAIN=1 freecad.cmd canhtay_moi/script/doc_kit.py
  -> canhtay_moi/script/du_lieu_kit.json   (stage 2 `ve_ban_ve.py` doc file nay de ve PNG)

Vi sao phai reset Placement: trong file STEP moi chi tiet dang o TU THE LAP RAP, nen BoundBox
toan cuc KHONG phai kich thuoc that cua mon do (cung 1 cai horn ra 3 bbox khac nhau). Dat
Placement = identity dua shape ve he truc goc cua chinh no.

CAU TRUC FILE STEP (ban xuat day du 18/09/2026): Import.insert tra ve 246 Part::Feature PHANG,
KHONG co App::Part nao. Quan he cha-con nam trong NHAN, dang:
    'Servo assembly 1-5/Servo 3-1-solid9'  =  cum / ten chi tiet - so instance - so solid
    'pan cross head_am 1-36-solid1'        =  (khong cum) ten - instance - solid
Nen phai gom lai bang RX_NHAN: 246 solid -> 198 instance -> 23 loai chi tiet.
"""
import json
import math
import os
import re
import sys

import FreeCAD as App
import Part
import TechDraw

FILE_STEP = 'canhtay_moi/nguon/2. 6 DOF ARM ASSEMBLY.step'
FILE_JSON = 'canhtay_moi/script/du_lieu_kit.json'
DO_LECH = 0.12          # do lech khi roi rac hoa cung thanh doan thang (mm)
# 4 huong nhin: ten, vector tu vat HUONG RA MAY ANH, vector chi huong LEN tren anh.
# Phai ghi ca 'len': TechDraw.projectEx co he 2D rieng, chieu theo Y ra 2D = (Z, X) -
# tuc lech 90 do. Do duoc bang hop 10x20x30 (xem chieu() ben duoi).
HUONG = [
    ('truoc', (0, -1, 0), (0, 0, 1)),
    ('tren',  (0, 0, 1),  (0, 1, 0)),
    ('phai',  (1, 0, 0),  (0, 0, 1)),
    ('iso',   (1, -1, 0.8), (0, 0, 1)),
]


def ten_goc(label):
    """'1. Disk 1 (edited)-003' -> '1. Disk 1 (edited)';  'Servo 3-2 <1>' -> 'Servo 3-2'."""
    s = re.sub(r'\s*<\d+>$', '', label)
    s = re.sub(r'-\d+$', '', s)
    return s.strip()


def _mat_phang_lon_nhat(shape):
    """Mat phang co dien tich lon nhat -> (phap tuyen, mat). None neu chi tiet khong co mat phang."""
    tot, mat = 0.0, None
    for f in shape.Faces:
        if f.Surface.TypeId != 'Part::GeomPlane':
            continue
        if f.Area > tot:
            tot, mat = f.Area, f
    if mat is None:
        return None, None
    n = mat.Surface.Axis
    return App.Vector(n.x, n.y, n.z).normalize(), mat


def _canh_dai_nhat(mat):
    """Huong cua canh THANG dai nhat tren mat -> Vector, hoac None."""
    tot, huong = 0.0, None
    for e in mat.Edges:
        if e.Curve.TypeId != 'Part::GeomLine' or e.Length <= tot:
            continue
        v = e.valueAt(e.LastParameter).sub(e.valueAt(e.FirstParameter))
        if v.Length > 1e-9:
            tot, huong = e.Length, App.Vector(v).normalize()
    return huong


def ve_goc_toa_do(shape, can_truc=True):
    """
    can_truc=False: giu nguyen tu the (dung cho CUM LAP RAP - tu the lap rap la co y nghia).
    Dua chi tiet ve he truc RIENG, can truc cho 3 hinh chieu sach:
      z = phap tuyen mat phang LON NHAT (mat "day" cua chi tiet)
      x = canh thang dai nhat nam tren mat do
    Chi tiet trong file STEP dang o TU THE LAP RAP (nghieng), khong can thi 3 hinh chieu vo vun.
    Khong co mat phang nao (vd. tru tron) -> giu nguyen, chi bo Placement.
    """
    s = shape.copy()
    s.Placement = App.Placement()
    if not can_truc:
        return s
    z, mat = _mat_phang_lon_nhat(s)
    if z is None:
        return s
    x = _canh_dai_nhat(mat)
    if x is None or abs(x.dot(z)) > 0.999:
        x = App.Vector(1, 0, 0) if abs(z.x) < 0.9 else App.Vector(0, 1, 0)
    x = x.sub(App.Vector(z.x, z.y, z.z).multiply(x.dot(z)))      # truc giao hoa x voi z
    if x.Length < 1e-9:
        return s
    x.normalize()
    y = z.cross(x)
    m = App.Matrix(x.x, y.x, z.x, 0, x.y, y.y, z.y, 0, x.z, y.z, z.z, 0, 0, 0, 0, 1)
    s.transformShape(m.inverse())          # dua x,y,z cua chi tiet ve trung X,Y,Z the gioi
    s.translate(App.Vector(*(-v for v in (s.BoundBox.XMin, s.BoundBox.YMin, s.BoundBox.ZMin))))
    return s


RX_NHAN = re.compile(r'^(?:(?P<cum>.+?)/)?(?P<ten>.+?)(?:-(?P<sn>\d+))?(?:-solid(?P<sol>\d+))?$')


def _truc_lo(shape):
    """[(duong_kinh, huong_truc_chuan_hoa, diem_tren_truc)] - moi LO 1 muc, da gop mat tru trung."""
    ra = []
    for f in shape.Faces:
        m = f.Surface
        if m.TypeId != 'Part::GeomCylinder':
            continue
        ax = App.Vector(m.Axis)
        if ax.Length < 1e-9:
            continue
        ax.normalize()
        if (ax.z, ax.y, ax.x) < (0, 0, 0):        # chuan hoa chieu truc de 2 nua lo gop duoc
            ax = ax.multiply(-1)
        goc = App.Vector(m.Center)
        cm = f.CenterOfMass
        # GeomCylinder.Center la goc THAM SO, khong phai tam lo -> chieu trong tam mat len truc
        p = goc.add(App.Vector(ax).multiply(cm.sub(goc).dot(ax)))
        d = round(m.Radius * 2, 2)
        for dd, aa, pp in ra:                      # da co lo nay chua?
            if dd == d and abs(aa.dot(ax)) > 0.999:
                v = p.sub(pp)
                if v.sub(App.Vector(aa).multiply(v.dot(aa))).Length < 0.05:
                    break
        else:
            ra.append((d, ax, p))
    return ra


def khoang_cach_lo(shape, toi_da=4):
    """{duong_kinh: [khoang cach tam-tam]} - so DE DO NHAT bang thuoc kep sau duong kinh lo.
    Chi tinh giua cac lo SONG SONG truc (khoang cach vuong goc giua 2 duong truc)."""
    lo = _truc_lo(shape)
    ra = {}
    for i in range(len(lo)):
        d1, a1, p1 = lo[i]
        for j in range(i + 1, len(lo)):
            d2, a2, p2 = lo[j]
            if d1 != d2 or abs(a1.dot(a2)) < 0.999:
                continue
            v = p2.sub(p1)
            kc = round(v.sub(App.Vector(a1).multiply(v.dot(a1))).Length, 2)
            # 2 lo tron cung co, song song truc, khong long nhau -> tam cach nhau >= 1 duong kinh.
            # Nho hon la 2 mat tru cua CUNG 1 lo (vat mep, ren, khoet bac) chua gop het.
            if kc >= d1 * 0.9:
                ra.setdefault(d1, set()).add(kc)
    return {d: sorted(v)[:toi_da] for d, v in sorted(ra.items(), key=lambda x: -x[0]) if v}


def do_lo(shape):
    """Dem lo tron theo TRUC lo (moi lo 1 muc), ghi duong kinh de do bang thuoc kep.

    Truoc day ham nay dem mat tru roi chia 2, lay co "moi lo gom 2 nua mat tru". Sai:
    tuy chi tiet ma mot lo co the la 1 mat tru lien (chia 2 -> dem thieu mot nua). Vi du
    `3. Angle bracket` co 4 lo Ø2 that o mat truoc nhung bi ghi thanh 2.
    Nay dung chung `_truc_lo()` voi phan ve hinh, nen SO TREN HINH VA SO TRONG BANG
    LUON KHOP NHAU - khong con canh bang ghi mot dang, hinh ghi mot neo.
    """
    dem = {}
    for d, _ax, _p in _truc_lo(shape):
        dem[d] = dem.get(d, 0) + 1
    # KHONG cat bot o day: `Servo 3` co toi 12 co lo, cat con 8 thi hinh ve Ø3/Ø2.5/Ø2/Ø1.5
    # ma bang chu khong co -> trong nhu mau thuan. Muon cat thi cat o lop hien thi, co ghi ro.
    return sorted(([d, n] for d, n in dem.items()), key=lambda x: -x[0])


def chieu(shape, huong, len_tren=(0, 0, 1)):
    """
    Chieu shape -> list polyline 2D [[(x,y), ...], ...] (chi canh THAY DUOC, da khu net khuat).

    `huong` = vector tu vat huong ra may anh, `len_tren` = huong muon thay LEN TREN anh.

    BAY: TechDraw.projectEx tu chon he 2D theo huong chieu, khong theo y minh. Do bang hop
    10(X) x 20(Y) x 30(Z):
        chieu theo (0,0,1) -> 2D = (X, Y)     <- duy nhat dung y minh
        chieu theo (0,1,0) -> 2D = (Z, X)     <- lech 90 do
        chieu theo (1,0,0) -> 2D = (Z, Y)
    Nen o day XOAY HINH ve tu the mong muon truoc, roi luon chieu theo (0,0,1).
    """
    ra_ngoai = App.Vector(*huong)
    if ra_ngoai.Length < 1e-9:
        return []
    ra_ngoai.normalize()
    len_ = App.Vector(*len_tren)
    len_ = len_.sub(App.Vector(ra_ngoai).multiply(len_.dot(ra_ngoai)))
    if len_.Length < 1e-9:                      # 'len' trung truc nhin -> chon tam
        len_ = App.Vector(0, 1, 0) if abs(ra_ngoai.z) > 0.9 else App.Vector(0, 0, 1)
        len_ = len_.sub(App.Vector(ra_ngoai).multiply(len_.dot(ra_ngoai)))
    len_.normalize()
    phai = len_.cross(ra_ngoai)                 # phai x len = ra_ngoai (thuan tay phai)
    m = App.Matrix(phai.x, phai.y, phai.z, 0,
                   len_.x, len_.y, len_.z, 0,
                   ra_ngoai.x, ra_ngoai.y, ra_ngoai.z, 0,
                   0, 0, 0, 1)
    try:
        s = shape.copy()
        s.transformShape(m)
        nhom = TechDraw.projectEx(s, App.Vector(0, 0, 1))
    except Exception:
        return []
    if not nhom or nhom[0] is None or nhom[0].isNull():
        return []
    duong = []
    for e in nhom[0].Edges:
        try:
            diem = e.discretize(Deflection=DO_LECH)
        except Exception:
            try:
                diem = [e.valueAt(e.FirstParameter), e.valueAt(e.LastParameter)]
            except Exception:
                continue
        if len(diem) >= 2:
            duong.append([[round(p.x, 3), round(p.y, 3)] for p in diem])
    return duong


def _he_chieu(huong, len_tren):
    """Ma tran chieu dung Y HET `chieu()` - tach ra de cho tam lo dung cung he 2D voi net ve."""
    ra_ngoai = App.Vector(*huong)
    if ra_ngoai.Length < 1e-9:
        return None
    ra_ngoai.normalize()
    len_ = App.Vector(*len_tren)
    len_ = len_.sub(App.Vector(ra_ngoai).multiply(len_.dot(ra_ngoai)))
    if len_.Length < 1e-9:
        len_ = App.Vector(0, 1, 0) if abs(ra_ngoai.z) > 0.9 else App.Vector(0, 0, 1)
        len_ = len_.sub(App.Vector(ra_ngoai).multiply(len_.dot(ra_ngoai)))
    len_.normalize()
    phai = len_.cross(ra_ngoai)
    return phai, len_, ra_ngoai


def lo_chieu(shape, huong, len_tren=(0, 0, 1), nguong=0.94):
    """[(duong_kinh, x2d, y2d)] cho cac lo NHIN THANG VAO MAT LO o huong nay.

    Chi lay lo co truc gan song song huong nhin (|cos| >= nguong): chi khi do lo moi hien
    ra la duong TRON tren hinh chieu, ghi Ø vao mep no moi co nghia. Lo nam ngang thi
    tren hinh chi la 2 vach thang, ghi Ø vao se gay hieu nham.

    Toa do 2D tinh bang dung ma tran cua `chieu()` nen cham dung vao net da ve.
    """
    he = _he_chieu(huong, len_tren)
    if he is None:
        return []
    phai, len_, ra_ngoai = he
    ra = []
    for d, ax, p in _truc_lo(shape):
        if abs(ax.dot(ra_ngoai)) < nguong:
            continue
        ra.append([d, round(p.dot(phai), 3), round(p.dot(len_), 3)])
    return sorted(ra, key=lambda x: -x[0])


TEN_CUM = '0. TOAN BO CANH TAY (cum lap rap)'
# 6 cum servo cua 6 bac tu do - dat ten theo khop de doi chieu voi bang DH
KHOP_CUA_SERVO = {
    'Servo assembly 1-1': 'khop 1 (xoay than)',
    'Servo assembly 1-2': 'khop 2 (vai)',
    'Servo assembly 1-3': 'khop 3 (khuyu)',
    'Servo assembly 1-5': 'khop 4 (co tay 1)',
    'Servo 3-2':          'khop 5 (co tay 2)',
    'Servo 3-3':          'khop 6 (kim kep)',
}


def he_truc_robot(inst):
    """
    File STEP xuat tu SolidWorks nen he truc cua no KHONG phai he truc robot: do duoc
    truc quay khop 1 chay doc truc Y cua file, con mat day de thi vuong goc Y. Tuc la
    ca canh tay dang NAM NGHIENG - mo GUI ra thi "nhin truoc/nhin tren" deu sai huong.

    Ham nay DO LAI tu hinh hoc (khong chep so cung) roi tra ve ma tran dua ve he chuan:
        goc  = giao diem cua truc khop 1 voi MAT DAY DE
        +Z   = huong len theo truc khop 1
        X, Y = mat phang lap de
    -> (ma_tran, {so lieu do duoc}) de in ra kiem chung.
    """
    dia = Part.Compound([ss for (c, t, sn), ss in inst.items() if t == '1. Disk'][0])
    lo = sorted(_truc_lo(dia), key=lambda x: -x[0])
    if not lo:
        raise RuntimeError("khong tim duoc lo nao tren '1. Disk' de lay truc khop 1")
    z = App.Vector(lo[0][1])                   # lo lon nhat = truc quay horn servo 1

    de = Part.Compound([s for (c, t, sn), ss in inst.items() if t == '2. Base' for s in ss])
    tat_ca = Part.Compound([s for ss in inst.values() for s in ss])
    # CHIEU +Z: tu de HUONG LEN phia canh tay. Phai chot dau TRUOC khi do mat day,
    # neu khong thi min() ra mat TREN cua de (loi da mac: goc len y = 67.8 thay vi 38.8).
    if z.dot(tat_ca.BoundBox.Center.sub(de.BoundBox.Center)) < 0:
        z = z.multiply(-1)

    mat = [f for f in de.Faces if f.Surface.TypeId == 'Part::GeomPlane'
           and abs(abs(App.Vector(f.Surface.Axis).dot(z)) - 1) < 1e-6]
    if not mat:
        raise RuntimeError("khong co mat phang nao cua '2. Base' vuong goc truc khop 1")
    muc_day = min(f.CenterOfMass.dot(z) for f in mat)          # mat THAP nhat theo +Z
    dt = sum(f.Area for f in mat if abs(f.CenterOfMass.dot(z) - muc_day) < 1e-6)

    x = App.Vector(1, 0, 0) if abs(z.x) < 0.9 else App.Vector(0, 1, 0)
    x = x.sub(App.Vector(z).multiply(x.dot(z))).normalize()
    y = z.cross(x)
    diem = App.Vector(lo[0][2])                                 # 1 diem tren truc khop 1
    goc = diem.sub(App.Vector(z).multiply(diem.dot(z) - muc_day))

    m = App.Matrix(x.x, x.y, x.z, -x.dot(goc),
                   y.x, y.y, y.z, -y.dot(goc),
                   z.x, z.y, z.z, -z.dot(goc),
                   0, 0, 0, 1)
    return m, {'truc_khop_1': (round(z.x, 4), round(z.y, 4), round(z.z, 4)),
               'goc_he_robot': (round(goc.x, 3), round(goc.y, 3), round(goc.z, 3)),
               'dien_tich_mat_de': round(dt, 1)}


def _lo_giua_tam_de(inst, khoa, m):
    """Tam lo O8 O GIUA (trong 3 lo) cua 1 tam nhom de, da doi ve he robot."""
    s = Part.Compound(list(inst[khoa])).copy()
    s.transformShape(m)
    lo = sorted([p for d, a, p in _truc_lo(s) if abs(d - 8) < 0.1], key=lambda p: p.y)
    if len(lo) != 3:
        raise RuntimeError('tam de %s co %d lo O8, mong doi 3' % (khoa[1], len(lo)))
    return lo[1]


def doi_cho_khop_1(inst, m, goc=-90.0):
    """
    Dat lai cum khop 1: XOAY `goc` do quanh TRUC DUNG (tam xoay = lo giua dang bat),
    roi doi sang LO GIUA cua tam nhom con lai.

    Khong doi kich thuoc chi tiet nao - day la phep bien doi CUNG, chi doi cho lap.
    Truc khop 1 van thang dung nen bang DH giu nguyen dang, chi doi toa do goc.

    Ap cho MOI mon TRU 2 tam nhom de (ca canh tay phai di theo, neu khong thi roi ra).
    Tra ve (ma_tran, {so lieu do duoc}).
    """
    de = [k for k in inst if k[1] == '2. Base']
    if len(de) != 2:
        raise RuntimeError('mong doi 2 tam de, thay %d' % len(de))
    lo = {k: _lo_giua_tam_de(inst, k, m) for k in de}
    # tam dang mang khop 1 = tam co lo giua NAM TREN truc khop 1 (goc he robot, x = y = 0)
    dang, kia = sorted(de, key=lambda k: lo[k].Length)
    A, B = lo[dang], lo[kia]

    # p -> Rz(goc) * (p - A) + B   (chi trong mat phang ngang, z giu nguyen)
    c, sn = math.cos(math.radians(goc)), math.sin(math.radians(goc))
    m2 = App.Matrix(c, -sn, 0, B.x - c * A.x + sn * A.y,
                    sn, c, 0, B.y - sn * A.x - c * A.y,
                    0, 0, 1, 0,
                    0, 0, 0, 1)
    return m2, {'goc': goc, 'tam_dang_lap': dang[1] + '-' + (dang[2] or ''),
                'tam_chuyen_sang': kia[1] + '-' + (kia[2] or ''),
                'lo_cu': (round(A.x, 2), round(A.y, 2), round(A.z, 2)),
                'lo_moi': (round(B.x, 2), round(B.y, 2), round(B.z, 2)),
                'doi_cho': round(B.sub(A).Length, 2)}


GOC_XOAY_KHOP_1 = 90.0     # chot 18/09/2026: xoay +90 (bracket chi thua 8.5 mm thay vi 28.5)


def bien_doi_lap(inst, dat_lai_khop_1=True, goc=GOC_XOAY_KHOP_1):
    """
    Ma tran dua bo lap rap ve he robot chuan, co ke ca viec DAT LAI cum khop 1.

    Tra ve (m_de, m_khac, so_lieu):
      m_de   ap cho 2 tam nhom de
      m_khac ap cho moi mon con lai
    Hai ma tran chi khac nhau khi dat_lai_khop_1=True (luc do ca canh tay xoay + doi cho,
    con 2 tam de dung yen tai cho cu tren ban).

    Sau khi dat lai, GOC HE TRUC DUOC DOI theo trục khop 1 MOI: goc luon nam tren truc
    khop 1, cao do z = 0 tai mat day de. Nho vay bang DH ben ROS2 dung thang duoc,
    khong phai cong tru toa do.
    """
    m = he_truc_robot(inst)[0]
    if not dat_lai_khop_1:
        return m, m, {'dat_lai': False}
    m2, so_lieu = doi_cho_khop_1(inst, m, goc)

    m_de, m_khac = m, m2.multiply(m)
    # do lai truc khop 1 SAU khi dat lai, roi doi goc he truc ve dung do
    dia = Part.Compound(list([v for (c, t, sn), v in inst.items() if t == '1. Disk'][0])).copy()
    dia.transformShape(m_khac)
    _, _, p = sorted(_truc_lo(dia), key=lambda x: -x[0])[0]
    doi = App.Matrix(1, 0, 0, -p.x, 0, 1, 0, -p.y, 0, 0, 1, 0, 0, 0, 0, 1)
    so_lieu.update({'dat_lai': True, 'truc_khop_1_truoc_khi_doi_goc': (round(p.x, 2), round(p.y, 2))})
    return doi.multiply(m_de), doi.multiply(m_khac), so_lieu


def gom_instance(doc):
    """246 Part::Feature phang -> {(cum, ten, sn): [Shape]}. Moi instance la 1 mon do THAT."""
    ra = {}
    for o in doc.Objects:
        if o.TypeId != 'Part::Feature':
            continue
        s = getattr(o, 'Shape', None)
        if s is None or s.isNull() or not s.Solids:
            continue
        m = RX_NHAN.match(o.Label)
        if m is None:
            continue
        ra.setdefault((m.group('cum'), m.group('ten'), m.group('sn')), []).append(s)
    return ra


def _dat(shape, m):
    s = shape.copy()
    s.transformShape(m)
    return s


def gom_chi_tiet(doc):
    """{ten_goc: {'shape', 'so_luong', 'cum', 'dung_o'}}.
    'cum' = so solid cua 1 instance (servo = 9 mon dinh lien).
    Them muc dac biet TEN_CUM = ca bo lap rap, GIU NGUYEN tu the lap (khong can truc)."""
    inst = gom_instance(doc)
    tat_ca = [s for ss in inst.values() for s in ss]
    # Cum lap rap: GIU tu the lap (khong can truc tung mon), nhung doi ve HE TRUC ROBOT
    # (Z len, goc tai tam de) - neu khong thi 'nhin truoc/nhin tren' la huong SolidWorks,
    # canh tay nam nghieng, nhin khong ra gi.
    m_de, m_khac, _ = bien_doi_lap(inst)
    cum = Part.Compound([_dat(s, m_de if t == '2. Base' else m_khac)
                         for (c, t, sn), ss in inst.items() for s in ss]).copy()
    ra = {TEN_CUM: {'shape': cum, 'so_luong': 1, 'cum': len(tat_ca), 'dung_o': []}}
    for (cum, ten, sn), ss in inst.items():
        muc = ra.get(ten)
        if muc is None:
            hinh = ss[0] if len(ss) == 1 else Part.Compound(ss)
            muc = ra[ten] = {'shape': ve_goc_toa_do(hinh), 'so_luong': 0,
                             'cum': len(ss), 'dung_o': []}
        muc['so_luong'] += 1
        nhan = ('%s/' % cum if cum else '') + ('%s-%s' % (ten, sn) if sn else ten)
        khop = KHOP_CUA_SERVO.get(cum) or KHOP_CUA_SERVO.get('%s-%s' % (ten, sn))
        # khop dat TRUOC: dong nay hay bi cat cho vua khoi chan, giu lai phan quan trong nhat
        muc['dung_o'].append(('%s | ' % khop if khop else '') + nhan)
    for muc in ra.values():
        muc['dung_o'].sort()
    return ra


def main():
    goc = os.getcwd()
    doc = App.newDocument('kit')
    Import_ = __import__('Import')
    Import_.insert(os.path.join(goc, FILE_STEP), 'kit')
    nhom = gom_chi_tiet(doc)
    print('SO LOAI CHI TIET: %d' % len(nhom))

    ra = []
    for ten in sorted(nhom):
        muc = nhom[ten]
        s = muc['shape']
        bb = s.BoundBox
        try:
            obb = s.optimalBoundingBox()
            kt_toi_uu = sorted([obb.XLength, obb.YLength, obb.ZLength], reverse=True)
        except Exception:
            kt_toi_uu = sorted([bb.XLength, bb.YLength, bb.ZLength], reverse=True)
        ct = {
            'ten': ten,
            'so_luong': muc['so_luong'],
            'so_mon_trong_cum': muc['cum'],
            'kich_thuoc': [round(bb.XLength, 2), round(bb.YLength, 2), round(bb.ZLength, 2)],
            'kich_thuoc_toi_uu': [round(v, 2) for v in kt_toi_uu],
            'the_tich': round(s.Volume, 1),
            'so_mat': len(s.Faces),
            'lo': [] if ten == TEN_CUM else do_lo(s),
            'kc_lo': {} if ten == TEN_CUM else
                     {str(d): v for d, v in khoang_cach_lo(s).items()},
            'dung_o': muc['dung_o'],
            'hinh': {},
            'hinh_lo': {},
        }
        for ten_huong, v, len_tren in HUONG:
            ct['hinh'][ten_huong] = chieu(s, v, len_tren)
            ct['hinh_lo'][ten_huong] = [] if ten == TEN_CUM else lo_chieu(s, v, len_tren)
        n_duong = sum(len(x) for x in ct['hinh'].values())
        kc = ';'.join('%s:%s' % (d, '/'.join('%g' % x for x in v[:2]))
                      for d, v in list(ct['kc_lo'].items())[:2])
        print('CT|%-42s| x%-2d | %7.2f x %7.2f x %7.2f | lo=%-16s | kc=%-18s | %4d duong'
              % (ten, ct['so_luong'], bb.XLength, bb.YLength, bb.ZLength,
                 ','.join('%gx%d' % (d, n) for d, n in ct['lo'][:3]) or '-', kc or '-', n_duong))
        ra.append(ct)

    duong_json = os.path.join(goc, FILE_JSON)
    os.makedirs(os.path.dirname(duong_json), exist_ok=True)
    with open(duong_json, 'w') as f:
        json.dump({'nguon': FILE_STEP, 'chi_tiet': ra}, f)
    print('DA GHI %s (%.1f KB)' % (FILE_JSON, os.path.getsize(duong_json) / 1024))


if os.environ.get('KIT_MAIN'):
    main()
