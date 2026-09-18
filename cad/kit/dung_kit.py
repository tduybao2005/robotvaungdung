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
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
FILE_STEP = 'canhtay/2. 6 DOF ARM ASSEMBLY.step'
FILE_RA = 'cad/kit_canhtay.FCStd'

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


def vai_tro(ten):
    if ten in VAI_TRO:
        return VAI_TRO[ten]
    return 'oc' if ten.startswith(DAU_OC) else 'khung'


def dung_tai_lieu():
    """Doc STEP -> tai lieu FreeCAD, 1 Part::Feature cho MOI MON (khong phai moi solid)."""
    import Import
    # BAY: freecad.cmd dat __name__ = ten file, nen doc_kit.py dung guard KIT_MAIN.
    # Import khi bien do dang bat se chay lai ca main() cua no -> phai tat truoc khi import.
    giu = os.environ.pop('KIT_MAIN', None)
    import doc_kit as dk
    if giu is not None:
        os.environ['KIT_MAIN'] = giu

    tam = App.newDocument('kit_tam')
    Import.insert(os.path.abspath(FILE_STEP), tam.Name)
    inst = dk.gom_instance(tam)

    m, do = dk.he_truc_robot(inst)
    print('HE TRUC ROBOT (do tu hinh hoc, khong chep so cung):')
    print('   truc khop 1 trong file STEP : (%g, %g, %g)' % do['truc_khop_1'])
    print('   goc he robot trong file STEP: (%.3f, %.3f, %.3f)' % do['goc_he_robot'])
    print('   dien tich mat day de        : %.1f mm2' % do['dien_tich_mat_de'])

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
    doc, dem = dung_tai_lieu()
    n_mau = to_mau(doc)
    doc.saveAs(os.path.abspath(FILE_RA))
    tong = sum(dem.values())
    print('DA DUNG %d mon (%d loai) tu %s' % (tong, len(dem), FILE_STEP))
    for ten in sorted(dem):
        print('   x%-3d %s' % (dem[ten], ten))
    print('TO MAU: %d mon' % n_mau)
    print('DA LUU %s (%.1f MB)' % (FILE_RA, os.path.getsize(FILE_RA) / 1048576))
    return doc


if os.environ.get('KIT_MAIN'):
    main()
