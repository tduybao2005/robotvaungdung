"""
Dung tai lieu FreeCAD tu file STEP CUA KIT (ban xuat day du 18/09/2026).

KHAC voi ban truoc: file STEP nay DA LAP SAN - 246 solid deu nam dung tu the lap rap,
khong cai nao o goc toa do. Nen KHONG con lap tay nua (script lap_kit.py cu da bo):
chi doc vao, gom solid thanh mon, xep vao thu muc theo loai, to mau roi luu.

CHAY TU GOC REPO:
    KIT_MAIN=1 freecad.cmd cad/kit/dung_kit.py        # dung file, khong co mau GUI
    KIT_MAIN=1 DISPLAY=:1 freecad cad/kit/chup_gui.py # dung + to mau + chup anh
  -> cad/kit_canhtay.FCStd
"""
import math
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
FILE_STEP = 'canhtay/2. 6 DOF ARM ASSEMBLY.step'
FILE_RA = 'cad/kit_canhtay.FCStd'
FILE_RA_XOAY = 'cad/kit_canhtay_khop1_xoay%+.0f.FCStd'   # %+.0f = goc xoay

# mau theo vai tro, de nhin ra ngay cai gi la cai gi
MAU = {
    'servo':  (0.13, 0.13, 0.15),      # than servo den
    'khung':  (0.78, 0.80, 0.83),      # nhom/nhua ket cau
    'khop':   (0.90, 0.45, 0.10),      # dia/horn/truc xoay - cam
    'kim':    (0.20, 0.55, 0.85),      # cum kim kep - xanh
    'oc':     (0.55, 0.57, 0.60),      # oc, tan, long den
}
VAI_TRO = {
    'Servo 3': 'servo',
    '1. Disk': 'khop', '1. Disk 1 (edited)': 'khop', '1. cylinder': 'khop', 'Flange 2': 'khop',
    '3. gear_link': 'kim', '4. gear link smal hole': 'kim', '5. holder': 'kim',
    '6. link1': 'kim', '8. gear link holder': 'kim', '9. gripper_new_base 2': 'kim',
}
DAU_OC = ('hex nut', 'hex flange', 'pan cross head', 'flat washer')


def nap_doc_kit():
    """Import doc_kit an toan. BAY: freecad.cmd dat __name__ = ten file, nen doc_kit.py dung
    guard KIT_MAIN; import khi bien do dang bat se chay lai ca main() cua no."""
    giu = os.environ.pop('KIT_MAIN', None)
    try:
        import doc_kit
        return doc_kit
    finally:
        if giu is not None:
            os.environ['KIT_MAIN'] = giu


def _lo_giua_tam_de(inst, khoa, m):
    """Tam lo O8 O GIUA (trong 3 lo) cua 1 tam nhom de, da doi ve he robot."""
    s = Part.Compound(list(inst[khoa])).copy()
    s.transformShape(m)
    lo = sorted([p for d, a, p in nap_doc_kit()._truc_lo(s) if abs(d - 8) < 0.1], key=lambda p: p.y)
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


def vai_tro(ten):
    if ten in VAI_TRO:
        return VAI_TRO[ten]
    return 'oc' if ten.startswith(DAU_OC) else 'khung'


def dung_tai_lieu(xoay_khop_1=False, goc=-90.0):
    """Doc STEP -> tai lieu FreeCAD, 1 Part::Feature cho MOI MON (khong phai moi solid).
    xoay_khop_1=True: dat lai cum khop 1 sang tam nhom kia, xoay -90 quanh truc dung."""
    import Import
    dk = nap_doc_kit()

    tam = App.newDocument('kit_tam')
    Import.insert(os.path.abspath(FILE_STEP), tam.Name)
    inst = dk.gom_instance(tam)

    m, do = dk.he_truc_robot(inst)
    print('HE TRUC ROBOT (do tu hinh hoc, khong chep so cung):')
    print('   truc khop 1 trong file STEP : (%g, %g, %g)' % do['truc_khop_1'])
    print('   goc he robot trong file STEP: (%.3f, %.3f, %.3f)' % do['goc_he_robot'])
    print('   dien tich mat day de        : %.1f mm2' % do['dien_tich_mat_de'])

    m2 = None
    if xoay_khop_1:
        m2, d2 = doi_cho_khop_1(inst, m, goc)
        print('DAT LAI CUM KHOP 1: %s -> %s, lo giua %s -> %s, doi cho %.2f mm, xoay %+g quanh truc dung'
              % (d2['tam_dang_lap'], d2['tam_chuyen_sang'], d2['lo_cu'], d2['lo_moi'],
                 d2['doi_cho'], d2['goc']))

    doc = App.newDocument('kit_canhtay')
    thu_muc = {}
    dem = {}
    for (cum, ten, sn), ss in sorted(inst.items(), key=lambda k: (k[0][1], k[0][2] or '')):
        tm = thu_muc.get(ten)
        if tm is None:
            tm = thu_muc[ten] = doc.addObject('App::DocumentObjectGroup', 'g')
            tm.Label = ten
        o = doc.addObject('Part::Feature', 'ct')
        hinh = (ss[0] if len(ss) == 1 else Part.Compound(ss)).copy()
        hinh.transformShape(m)             # ve he robot: Z len, goc tai tam de
        if m2 is not None and ten != '2. Base':   # 2 tam de dung yen, ca canh tay di theo
            hinh.transformShape(m2)
        o.Shape = hinh
        khop = dk.KHOP_CUA_SERVO.get(cum) or dk.KHOP_CUA_SERVO.get('%s-%s' % (ten, sn))
        o.Label = (('%s | ' % khop) if khop else '') + \
                  (('%s/' % cum) if cum else '') + ('%s-%s' % (ten, sn) if sn else ten)
        tm.addObject(o)
        dem[ten] = dem.get(ten, 0) + 1
    App.closeDocument(tam.Name)
    doc.recompute()
    return doc, dem


def to_mau(doc):
    """Chi chay duoc khi co GUI. Khong co GUI thi bo qua (freecad.cmd)."""
    try:
        import FreeCADGui as Gui
    except ImportError:
        return 0
    n = 0
    for o in doc.Objects:
        vo = getattr(o, 'ViewObject', None)
        if vo is None or o.TypeId != 'Part::Feature':
            continue
        ten = o.Label.split(' | ')[-1].split('/')[-1].rsplit('-', 1)[0]
        r, g, b = MAU[vai_tro(ten)]
        vo.ShapeColor = (r, g, b)
        vo.Visibility = True
        n += 1
    return n


def main():
    xoay = bool(os.environ.get('KIT_XOAY_KHOP1'))
    goc = float(os.environ.get('KIT_GOC_KHOP1', -90))
    doc, dem = dung_tai_lieu(xoay_khop_1=xoay, goc=goc)
    n_mau = to_mau(doc)
    ra = (FILE_RA_XOAY % goc) if xoay else FILE_RA
    doc.saveAs(os.path.abspath(ra))
    tong = sum(dem.values())
    print('DA DUNG %d mon (%d loai) tu %s' % (tong, len(dem), FILE_STEP))
    for ten in sorted(dem):
        print('   x%-3d %s' % (dem[ten], ten))
    print('TO MAU: %d mon' % n_mau)
    print('DA LUU %s (%.1f MB)' % (ra, os.path.getsize(ra) / 1048576))
    return doc


if os.environ.get('KIT_MAIN'):
    main()
