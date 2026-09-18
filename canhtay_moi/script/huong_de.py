"""
Do HUONG HANG 3 LO O8 tren tam nhom de ma motor 1 bat len, roi tinh goc khop 1 can
xoay de canh tay VUONG GOC voi hang lo do.

User bao: trong Gazebo huong canh tay dang sai - phai xoay khop 1 chung -90 do quanh
truc Z thi tay moi vuong goc voi hang 3 lo cua de. Script nay do con so that thay vi
uoc luong bang mat.

CHAY: KIT_MAIN=1 freecad.cmd canhtay_moi/script/huong_de.py
"""
import json
import math
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIT_MAIN', None))
import doc_kit as dk

FILE_JSON = 'canhtay_moi/script/huong_de.json'


def hang_lo_de(inst, m):
    """[(khoa, [3 tam lo O8 da doi ve he robot], huong hang lo)] cho ca 2 tam de."""
    ra = []
    for khoa in [k for k in inst if k[1] == '2. Base']:
        s = Part.Compound(list(inst[khoa])).copy()
        s.transformShape(m)
        lo = [p for d, a, p in dk._truc_lo(s) if abs(d - 8) < 0.1]
        if len(lo) != 3:
            continue
        # sap theo truc dai nhat cua cum 3 lo
        c = App.Vector(sum(p.x for p in lo) / 3, sum(p.y for p in lo) / 3,
                       sum(p.z for p in lo) / 3)
        xa = max(lo, key=lambda p: (p - c).Length)
        h = (xa - c); h.z = 0; h.normalize()
        lo = sorted(lo, key=lambda p: (p - c).dot(h))
        ra.append((khoa, lo, h))
    return ra


def main():
    doc = App.newDocument('kit')
    __import__('Import').insert(os.path.join(os.getcwd(), dk.FILE_STEP), 'kit')
    inst = dk.gom_instance(doc)
    m_de, m_khac, so_lieu = dk.bien_doi_lap(inst)
    print('truc khop 1:', so_lieu.get('truc_khop_1'))

    kq = {}
    for khoa, lo, h in hang_lo_de(inst, m_de):
        goc_hang = math.degrees(math.atan2(h.y, h.x)) % 180.0
        print('\nTam de %s' % (khoa,))
        for i, p in enumerate(lo):
            print('   lo %d: (%8.2f, %8.2f, %8.2f)' % (i + 1, p.x, p.y, p.z))
        b = [(lo[i + 1] - lo[i]).Length for i in range(2)]
        print('   buoc lo: %.2f / %.2f mm' % tuple(b))
        print('   huong hang lo: (%.4f, %.4f)  = %.2f do so voi truc +X' %
              (h.x, h.y, goc_hang))
        kq['%s' % (khoa,)] = {'lo': [[p.x, p.y, p.z] for p in lo],
                              'huong': [h.x, h.y], 'goc_hang_do': goc_hang,
                              'buoc_lo': b}
    with open(FILE_JSON, 'w') as f:
        json.dump(kq, f, indent=2)
    print('\nDa ghi', FILE_JSON)
    sys.stdout.flush()


if _CHAY:
    # BAY: freecad.cmd nuot stdout VA nuot ca traceback (van tra exit 0). Ghi thang ra
    # file, va bat loi ghi luon vao do, thi moi biet chuyen gi xay ra.
    with open('canhtay_moi/script/huong_de.txt', 'w') as _f:
        try:
            import contextlib
            with contextlib.redirect_stdout(_f):
                main()
        except Exception:
            import traceback
            traceback.print_exc(file=_f)
