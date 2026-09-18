"""
Phan tich cau truc dong hoc: do thi tiep xuc giua 198 mon + vi tri/huong 6 truc khop.
Ghi ra canhtay_moi/script/do_thi_tiep_xuc.json de khoi phai tinh lai (O(n^2) distToShape).

CHAY: KIT_MAIN=1 freecad.cmd canhtay_moi/script/phan_tich_khop.py
"""
import json
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
# BAY: phai GIU LAI gia tri truoc khi pop, vi guard o cuoi file van can no. Pop trong luc
# import la de doc_kit/dung_kit khong tu chay main() cua chung.
_CHAY = bool(os.environ.pop('KIT_MAIN', None))
import doc_kit as dk
import dung_kit as dg

FILE_JSON = 'canhtay_moi/script/do_thi_tiep_xuc.json'
CHAM = 0.25          # mm - coi la dinh nhau


def do_thi(mon):
    """[(i, j, khoang_cach, [x, y, z] diem cham)] moi cap mon CHAM nhau.

    Diem cham la thu quan trong nhat: canh nao cham SAT MOT TRUC KHOP chinh la canh
    BAC QUA khop do (o bac dan / horn), phai cat de tach 2 link ra."""
    bb = [s.BoundBox for s in mon]
    canh = []
    for i in range(len(mon)):
        for j in range(i + 1, len(mon)):
            a, b = bb[i], bb[j]
            if (a.XMin > b.XMax + CHAM or b.XMin > a.XMax + CHAM or
                    a.YMin > b.YMax + CHAM or b.YMin > a.YMax + CHAM or
                    a.ZMin > b.ZMax + CHAM or b.ZMin > a.ZMax + CHAM):
                continue
            kq = mon[i].distToShape(mon[j])
            if kq[0] < CHAM:
                a, b = kq[1][0]
                p = a.add(b).multiply(0.5)
                canh.append((i, j, round(kq[0], 4),
                             [round(p.x, 2), round(p.y, 2), round(p.z, 2)]))
    return canh


def main():
    doc, _ = dg.dung_tai_lieu()
    obj = [o for o in doc.Objects if o.TypeId == 'Part::Feature']
    ten = [o.Label for o in obj]
    mon = [o.Shape for o in obj]

    print('--- 8 DIA (1. Disk / 1. Disk 1 (edited)): truc + vi tri ---')
    dia = []
    for i, t in enumerate(ten):
        if not (t.startswith('1. Disk-') or t.startswith('1. Disk 1 (edited)-')):
            continue
        lo = sorted(dk._truc_lo(mon[i]), key=lambda x: -x[0])
        d, a, p = lo[0]
        dia.append({'i': i, 'ten': t, 'truc': [round(a.x, 4), round(a.y, 4), round(a.z, 4)],
                    'tam': [round(p.x, 2), round(p.y, 2), round(p.z, 2)]})
        print('  %-24s O%-6g truc (%6.3f,%6.3f,%6.3f)  tam (%7.2f,%7.2f,%7.2f)'
              % (t, d, a.x, a.y, a.z, p.x, p.y, p.z))

    print()
    print('--- 6 SERVO: tam + huong truc ra (theo dia gan nhat) ---')
    servo = []
    for i, t in enumerate(ten):
        if ' | ' not in t or 'Servo 3-' not in t:
            continue
        khop = t.split(' | ')[0]
        gan = min(dia, key=lambda d: mon[i].distToShape(mon[d['i']])[0])
        kc = mon[i].distToShape(mon[gan['i']])[0]
        servo.append({'i': i, 'khop': khop, 'dia': gan['i'], 'kc_dia': round(kc, 3)})
        c = mon[i].BoundBox.Center
        print('  %-20s tam (%7.2f,%7.2f,%7.2f)  dia gan nhat: %-24s cach %.2f mm'
              % (khop, c.x, c.y, c.z, gan['ten'], kc))

    print()
    canh = do_thi(mon)
    print('DO THI TIEP XUC: %d canh giua %d mon' % (len(canh), len(mon)))
    bac = {}
    for i, j, _, _ in canh:
        bac[i] = bac.get(i, 0) + 1
        bac[j] = bac.get(j, 0) + 1
    print('  bac trung binh %.1f, cao nhat %d (%s)'
          % (2 * len(canh) / len(mon), max(bac.values()), ten[max(bac, key=bac.get)][:44]))

    with open(FILE_JSON, 'w') as f:
        json.dump({'ten': ten, 'canh': canh, 'dia': dia, 'servo': servo}, f)
    print('DA GHI %s (%.0f KB)' % (FILE_JSON, os.path.getsize(FILE_JSON) / 1024))
    sys.stdout.flush()


if _CHAY:
    main()
