"""
Chieu cum da lap (cad/kit_canhtay.FCStd) ra JSON de ve_ban_ve.py ve thanh anh kiem tra.
CHAY: KIT_MAIN=1 freecad.cmd cad/kit/xem_lap.py  -> cad/kit/du_lieu_lap.json
"""
import json
import os
import sys

import FreeCAD as App
import Part

GOC = os.getcwd()
sys.path.insert(0, os.path.join(GOC, 'cad', 'kit'))
_m = os.environ.pop('KIT_MAIN', None)
import doc_kit as dk
if _m is not None:
    os.environ['KIT_MAIN'] = _m


def gom(c, T=None):
    T = T or App.Matrix()
    ra = []
    for o in c.Group:
        if o.TypeId == 'Part::Feature':
            s = o.Shape.copy()
            s.transformShape(T)
            ra.append(s)
        elif o.TypeId == 'App::Part':
            ra.extend(gom(o, T.multiply(o.Placement.toMatrix())))
    return ra


def main():
    doc = App.openDocument(os.path.join(GOC, 'cad/kit_canhtay.FCStd'))
    base = doc.getObject('base_link')
    hop = Part.makeCompound(gom(base))
    bb = hop.BoundBox
    print('CUM DA LAP: %.1f x %.1f x %.1f mm | %d solid' % (bb.XLength, bb.YLength, bb.ZLength, len(hop.Solids)))
    ct = {'ten': 'KIT LAP LAI - canh tay hoan chinh', 'so_luong': 1,
          'so_mon_trong_cum': len(hop.Solids),
          'kich_thuoc': [round(bb.XLength, 2), round(bb.YLength, 2), round(bb.ZLength, 2)],
          'kich_thuoc_toi_uu': sorted([round(bb.XLength, 2), round(bb.YLength, 2),
                                       round(bb.ZLength, 2)], reverse=True),
          'the_tich': round(hop.Volume, 1), 'so_mat': len(hop.Faces), 'lo': [], 'hinh': {}}
    for ten, v in dk.HUONG:
        ct['hinh'][ten] = dk.chieu(hop, v)
        print('  %s: %d duong' % (ten, len(ct['hinh'][ten])))
    with open(os.path.join(GOC, 'cad/kit/du_lieu_lap.json'), 'w') as f:
        json.dump({'nguon': 'cad/kit_canhtay.FCStd', 'chi_tiet': [ct]}, f)
    print('DA GHI cad/kit/du_lieu_lap.json')


if os.environ.get('KIT_MAIN'):
    main()
