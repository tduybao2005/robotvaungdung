"""
Xuat STEP tung chi tiet va STL tung link (mm, frame cua link) tu mo hinh lap rap.
CHAY TU GOC REPO: KHUNG_MAIN=1 freecad.cmd cad/khung_robot/xuat.py  -> cad/xuat/step/*.step, cad/xuat/stl/*.stl
STL xuat bang Part.Shape.exportStl (khong phu thuoc MeshPart - module nay hong tren snap rev 2337, thieu libcurl).
"""
import os
import sys

sys.path.insert(0, os.path.join(os.getcwd(), 'cad', 'khung_robot'))
import FreeCAD as App
import Part
import thong_so as ts
import chi_tiet as ct
# lap_rap.py cung dung guard KHUNG_MAIN -> tam bo bien moi truong khi import de khong dung lai/ghi de .FCStd
_khung_main = os.environ.pop('KHUNG_MAIN', None)
import lap_rap
if _khung_main is not None:
    os.environ['KHUNG_MAIN'] = _khung_main

LINK_XUAT = ['base_link', 'link_1', 'link_4', 'link_5', 'link_6', 'link_9', 'tool0', 'finger_link', 'finger_link_2',
             'ngon_link_1', 'ngon_link_2', 'thanh_link_1', 'thanh_link_2']
STL_DO_LECH = 0.05      # linear deflection (mm) khi luoi hoa


def cac_chi_tiet():
    """{ten: Part.Shape} moi loai chi tiet dung trong lap rap."""
    return {
        'servo': ct.servo(), 'horn': ct.horn(), 'bac_dan': ct.bac_dan(), 'oc': ct.oc(), 'chot': ct.chot(), 'tru_do': ct.tru_do(),
        'canh_u1': ct.canh(ts.SV_CAO - 13, 26, bo_dau=False, lo_giua=False),
        'u_rong_200': ct.u_rong(200), 'u_cup_200': ct.u_cup(200), 'u_6a': ct.u_6a(), 'coi': ct.coi(),
        'cup_2': ct.cup_2(), 'treo_5': ct.treo_5(),
        'de_vuong': ct.de_vuong(), 'chan_de': ct.chan_de(), 'tho_go': ct.tho_go(), 'u_1_day': ct.u_1_day(),
        'de_kim': ct.de_kim(), 'banh_rang_tay_1': ct.banh_rang_tay(1), 'banh_rang_tay_2': ct.banh_rang_tay(-1, 11.25),
        'thanh_theo_1': ct.thanh_theo(1), 'thanh_theo_2': ct.thanh_theo(-1),
        'ngon_thanh_1': ct.ngon_thanh(1), 'ngon_thanh_2': ct.ngon_thanh(-1),
    }


def xuat_step(thu_muc):
    os.makedirs(thu_muc, exist_ok=True)
    for ten, shape in cac_chi_tiet().items():
        shape.exportStep(os.path.join(thu_muc, ten + '.step'))


def _gop_link(container, T=None):
    """
    Compound cac Part::Feature cua link, dua ve frame container (nhan Placement cuc bo).
    De quy vao container phu KHONG phai khop/link (vd. khung_kim trong tool0); dung lai o khop_*, fix_*, link khac.
    """
    T = T or App.Matrix()
    shapes = []
    for o in container.Group:
        if o.TypeId == 'Part::Feature':
            # o.Shape DA mang o.Placement (Shape.Placement == o.Placement) -> chi nhan them T cua container cha
            s = o.Shape.copy()
            s.transformShape(T)
            shapes.append(s)
        elif o.TypeId == 'App::Part' and not (o.Name.startswith(('khop_', 'fix_')) or o.Name in LINK_XUAT):
            shapes.extend(_gop_link(o, T.multiply(o.Placement.toMatrix())).Solids)
    return Part.makeCompound(shapes)


def xuat_stl_link(doc, ob, thu_muc):
    os.makedirs(thu_muc, exist_ok=True)
    for ten in LINK_XUAT:
        comp = _gop_link(ob[ten])
        if not comp.Faces:
            continue
        comp.exportStl(os.path.join(thu_muc, ten + '.stl'), STL_DO_LECH)


def main():
    goc = os.path.join(os.getcwd(), 'cad', 'xuat')
    xuat_step(os.path.join(goc, 'step'))
    doc = App.newDocument('xuat_khung')
    ob = lap_rap.dung_tai_lieu(doc)
    doc.recompute()
    xuat_stl_link(doc, ob, os.path.join(goc, 'stl'))
    print('DA XUAT vao', goc)
    for d in ('step', 'stl'):
        print(' ', d, sorted(os.listdir(os.path.join(goc, d))))
    sys.stdout.flush()


# freecad.cmd <file> dat __name__ = ten file (khong phai '__main__') -> dung bien moi truong
if os.environ.get('KHUNG_MAIN') == '1':
    main()
