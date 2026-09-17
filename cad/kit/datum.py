"""
Phan tich DATUM (moc lap rap) cua tung chi tiet kit: lo tam, vong bat oc, mat phang tua.
CHAY: KIT_MAIN=1 freecad.cmd cad/kit/datum.py     -> in bang, khong ghi file.
Dung de quyet dinh chi tiet nao lap vao dau trong cay khop DH.
"""
import os
import sys
import collections

import FreeCAD as App

sys.path.insert(0, os.path.join(os.getcwd(), 'cad', 'kit'))
# doc_kit.py cung dung guard KIT_MAIN -> tam bo bien moi truong khi import de no khong chay lai stage 1
_kit_main = os.environ.pop('KIT_MAIN', None)
import doc_kit as dk
if _kit_main is not None:
    os.environ['KIT_MAIN'] = _kit_main


def vong_bat_oc(lo):
    """[(dk, tam, truc)] -> list (dk_lo, so_lo, dk_vong, tam_vong, truc) cho nhom >= 3 lo cung dk."""
    nhom = collections.defaultdict(list)
    for d, c, a in lo:
        nhom[d].append((c, a))
    ra = []
    for d, ds in nhom.items():
        if len(ds) < 3:
            continue
        t = App.Vector(sum(c.x for c, _ in ds) / len(ds), sum(c.y for c, _ in ds) / len(ds),
                       sum(c.z for c, _ in ds) / len(ds))
        bk = [c.sub(t).Length for c, _ in ds]
        if max(bk) - min(bk) > 0.3:        # khong phai 1 vong tron
            continue
        ra.append((d, len(ds), round(2 * sum(bk) / len(bk), 2), t, ds[0][1]))
    return sorted(ra, key=lambda x: -x[2])


def lo_chi_tiet(shape):
    ra = []
    for f in shape.Faces:
        s = f.Surface
        if s.TypeId == 'Part::GeomCylinder':
            ra.append((round(s.Radius * 2, 2), s.Center, App.Vector(s.Axis).normalize()))
    gop = []
    for d, c, a in ra:
        if not any(abs(g[0] - d) < 0.05 and c.sub(g[1]).Length < 0.05 for g in gop):
            gop.append((d, c, a))
    return gop


def main():
    doc = App.newDocument('kit')
    __import__('Import').insert(os.path.join(os.getcwd(), dk.FILE_STEP), 'kit')
    nhom = dk.gom_chi_tiet(doc)
    for ten in sorted(nhom):
        if ten == dk.TEN_CUM:
            continue
        s = nhom[ten]['shape']
        bb = s.BoundBox
        lo = lo_chi_tiet(s)
        vong = vong_bat_oc(lo)
        to = sorted(lo, key=lambda x: -x[0])[:3]
        print('\n### %s   (x%d)  bao %.2f x %.2f x %.2f' % (ten, nhom[ten]['so_luong'],
                                                            bb.XLength, bb.YLength, bb.ZLength))
        for d, c, a in to:
            print('   lo lon  Ø%-6g tam (%7.2f %7.2f %7.2f) truc (%.2f %.2f %.2f)'
                  % (d, c.x, c.y, c.z, a.x, a.y, a.z))
        for d, n, dv, t, a in vong:
            print('   VONG OC Ø%-5g x%d  -> vong Ø%-6.2f tam (%7.2f %7.2f %7.2f) truc (%.2f %.2f %.2f)'
                  % (d, n, dv, t.x, t.y, t.z, a.x, a.y, a.z))


if os.environ.get('KIT_MAIN'):
    main()
