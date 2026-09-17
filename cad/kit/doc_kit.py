"""
STAGE 1: doc file STEP cua kit 6 DOF, gom chi tiet trung nhau, do kich thuoc trong HE TRUC RIENG
cua tung chi tiet, chieu ra 4 hinh (truoc / tren / phai / iso) roi ghi JSON.

CHAY TU GOC REPO:  KIT_MAIN=1 freecad.cmd cad/kit/doc_kit.py
  -> cad/kit/du_lieu_kit.json   (stage 2 `ve_ban_ve.py` doc file nay de ve PNG)

Vi sao phai reset Placement: trong file STEP moi chi tiet dang o TU THE LAP RAP, nen BoundBox
toan cuc KHONG phai kich thuoc that cua mon do (cung 1 cai horn ra 3 bbox khac nhau). Dat
Placement = identity dua shape ve he truc goc cua chinh no.
"""
import json
import os
import re
import sys

import FreeCAD as App
import Part
import TechDraw

FILE_STEP = 'canhtay/2. 6 DOF ARM ASSEMBLY.step'
FILE_JSON = 'cad/kit/du_lieu_kit.json'
DO_LECH = 0.12          # do lech khi roi rac hoa cung thanh doan thang (mm)
# 4 huong nhin: ten, vector chieu, nhan truc ngang/doc sau khi chieu
HUONG = [
    ('truoc', (0, -1, 0)),
    ('tren',  (0, 0, 1)),
    ('phai',  (1, 0, 0)),
    ('iso',   (1, -1, 0.8)),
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


def do_lo(shape):
    """Dem lo tron: gom cac mat tru theo ban kinh (lam tron 0.05 mm)."""
    dem = {}
    for f in shape.Faces:
        mat = f.Surface
        if mat.TypeId != 'Part::GeomCylinder':
            continue
        r = round(mat.Radius * 2, 2)          # ghi DUONG KINH cho de do bang thuoc kep
        dem[r] = dem.get(r, 0) + 1
    # moi lo tron thuong gom 2 nua mat tru -> chia 2 cho sat thuc te
    return sorted(([d, max(1, n // 2)] for d, n in dem.items()), key=lambda x: -x[0])[:8]


def chieu(shape, huong):
    """Chieu shape theo huong -> list polyline 2D [[(x,y), ...], ...] (chi canh THAY DUOC)."""
    try:
        nhom = TechDraw.projectEx(shape, App.Vector(*huong))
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


TEN_CUM = '0. TOAN BO CANH TAY (cum lap rap)'


def gom_chi_tiet(doc):
    """{ten_goc: {'shape': Shape trong he truc rieng, 'so_luong': n}} - servo gom ca cum 9 mon.
    Them 1 muc dac biet TEN_CUM = ca bo lap rap, GIU NGUYEN tu the (khong can truc)."""
    ra = {}
    trong_servo = set()
    for o in doc.Objects:
        if o.TypeId == 'App::Part' and 'ASSEMBLY' in o.Label.upper():
            ra[TEN_CUM] = {'shape': ve_goc_toa_do(o.Shape, can_truc=False),
                           'so_luong': 1, 'cum': len(o.Shape.Solids)}
            break
    for o in doc.Objects:
        if o.TypeId != 'App::Part' or not o.Label.startswith('Servo'):
            continue
        for k in o.Group:
            trong_servo.add(k.Name)
        ten = ten_goc(o.Label)
        muc = ra.setdefault(ten, {'shape': ve_goc_toa_do(o.Shape), 'so_luong': 0, 'cum': len(o.Group)})
        muc['so_luong'] += 1
    for o in doc.Objects:
        if o.TypeId != 'Part::Feature' or o.Name in trong_servo:
            continue
        s = getattr(o, 'Shape', None)
        if s is None or s.isNull() or not s.Solids:
            continue
        ten = ten_goc(o.Label)
        muc = ra.setdefault(ten, {'shape': ve_goc_toa_do(s), 'so_luong': 0, 'cum': 1})
        muc['so_luong'] += 1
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
            'hinh': {},
        }
        for ten_huong, v in HUONG:
            ct['hinh'][ten_huong] = chieu(s, v)
        n_duong = sum(len(x) for x in ct['hinh'].values())
        print('CT|%-30s| x%-2d | %7.2f x %7.2f x %7.2f | lo=%-18s | %4d duong'
              % (ten, ct['so_luong'], bb.XLength, bb.YLength, bb.ZLength,
                 ','.join('%gx%d' % (d, n) for d, n in ct['lo'][:3]) or '-', n_duong))
        ra.append(ct)

    duong_json = os.path.join(goc, FILE_JSON)
    os.makedirs(os.path.dirname(duong_json), exist_ok=True)
    with open(duong_json, 'w') as f:
        json.dump({'nguon': FILE_STEP, 'chi_tiet': ra}, f)
    print('DA GHI %s (%.1f KB)' % (FILE_JSON, os.path.getsize(duong_json) / 1024))


if os.environ.get('KIT_MAIN'):
    main()
