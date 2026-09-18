"""
Dung tai lieu FreeCAD tu file STEP CUA KIT (ban xuat day du 18/09/2026).

KHAC voi ban truoc: file STEP nay DA LAP SAN - 246 solid deu nam dung tu the lap rap,
khong cai nao o goc toa do. Nen KHONG con lap tay nua (script lap_kit.py cu da bo):
chi doc vao, gom solid thanh mon, xep vao thu muc theo loai, to mau roi luu.

CHAY TU GOC REPO:
    KIT_MAIN=1 freecad.cmd canhtay_moi/script/dung_kit.py        # dung file, khong co mau GUI
    KIT_MAIN=1 DISPLAY=:1 freecad canhtay_moi/script/chup_gui.py # dung + to mau + chup anh
  -> canhtay_moi/mo_hinh/canhtay.FCStd
"""
import math
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
FILE_STEP = 'canhtay_moi/nguon/2. 6 DOF ARM ASSEMBLY.step'
FILE_RA = 'canhtay_moi/mo_hinh/canhtay.FCStd'
FILE_RA_GOC = 'canhtay_moi/mo_hinh/canhtay_nguyen_ban.FCStd'   # ban lap y nhu file STEP xuat ra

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


def vai_tro(ten):
    if ten in VAI_TRO:
        return VAI_TRO[ten]
    return 'oc' if ten.startswith(DAU_OC) else 'khung'


def dung_tai_lieu(dat_lai_khop_1=True, goc=None):
    """Doc STEP -> tai lieu FreeCAD, 1 Part::Feature cho MOI MON (khong phai moi solid).

    dat_lai_khop_1=True (MAC DINH): cum khop 1 duoc doi sang lo giua tam nhom con lai va
    xoay +90 quanh truc dung - day la cach lap da chot. dat_lai_khop_1=False dung lai
    y nguyen cach lap trong file STEP goc (de doi chieu)."""
    import Import
    dk = nap_doc_kit()

    tam = App.newDocument('kit_tam')
    Import.insert(os.path.abspath(FILE_STEP), tam.Name)
    inst = dk.gom_instance(tam)

    m_de, m_khac, d2 = dk.bien_doi_lap(
        inst, dat_lai_khop_1, dk.GOC_XOAY_KHOP_1 if goc is None else goc)
    if d2['dat_lai']:
        print('DAT LAI CUM KHOP 1: %s -> %s, lo giua %s -> %s, doi cho %.2f mm, xoay %+g quanh truc dung'
              % (d2['tam_dang_lap'], d2['tam_chuyen_sang'], d2['lo_cu'], d2['lo_moi'],
                 d2['doi_cho'], d2['goc']))
        print('   goc he truc doi theo truc khop 1 moi (truoc khi doi: %s)'
              % (d2['truc_khop_1_truoc_khi_doi_goc'],))
    else:
        print('DUNG NGUYEN BAN LAP TRONG FILE STEP (khong dat lai khop 1)')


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
        # 2 tam nhom de dung yen tren ban, ca canh tay xoay + doi cho theo m_khac
        hinh.transformShape(m_de if ten == '2. Base' else m_khac)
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
    nguyen_ban = bool(os.environ.get('KIT_NGUYEN_BAN'))
    goc = os.environ.get('KIT_GOC_KHOP1')
    doc, dem = dung_tai_lieu(dat_lai_khop_1=not nguyen_ban,
                             goc=None if goc is None else float(goc))
    n_mau = to_mau(doc)
    ra = FILE_RA_GOC if nguyen_ban else FILE_RA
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
