"""
So vi tri tung chi tiet trong ban lap kit (cad/kit_canhtay.FCStd) voi mo hinh CHUAN
cad/khung_robot/ (da hieu chinh theo robot that). In do lech -> chinh lap_kit.py cho khop.

CHAY: KIT_MAIN=1 freecad.cmd cad/kit/kiem_lap.py
Re hon xem anh rat nhieu: ra so, khong ra hinh.
"""
import os
import sys

import FreeCAD as App

GOC = os.getcwd()
sys.path.insert(0, os.path.join(GOC, 'cad', 'khung_robot'))

# so sanh theo TEN: ten trong ban kit -> ten trong mo hinh chuan
CAP = [('servo_%d' % i, 'servo_%d' % i) for i in range(1, 7)] + \
      [('horn_%d' % i, 'horn_%d' % i) for i in range(1, 6)] + \
      [('de_kim', 'de_kim'), ('banh_rang_1', 'banh_rang_1'), ('banh_rang_2', 'banh_rang_2'),
       ('ngon_1', 'ngon_1'), ('ngon_2', 'ngon_2'), ('theo_1', 'thanh_theo_1'), ('theo_2', 'thanh_theo_2')]


def tam_toan_cuc(doc, ten):
    o = doc.getObject(ten)
    if o is None:
        return None
    s = o.Shape.copy()
    s.Placement = o.getGlobalPlacement().multiply(o.Placement.inverse()).multiply(s.Placement)
    return s.BoundBox.Center


def main():
    import lap_rap
    chuan = App.newDocument('chuan')
    lap_rap.dung_tai_lieu(chuan)
    chuan.recompute()
    kit = App.openDocument(os.path.join(GOC, 'cad/kit_canhtay.FCStd'))
    print('%-12s %-24s %-24s %s' % ('chi tiet', 'KIT (x y z)', 'CHUAN (x y z)', 'lech'))
    tong, n = 0.0, 0
    for tk, tc in CAP:
        a, b = tam_toan_cuc(kit, tk), tam_toan_cuc(chuan, tc)
        if a is None or b is None:
            print('%-12s %s' % (tk, 'THIEU o ' + ('kit' if a is None else 'chuan')))
            continue
        d = a.sub(b).Length
        tong += d
        n += 1
        co = 'OK ' if d < 12 else ('~  ' if d < 30 else 'XX ')
        print('%s%-9s (%6.1f %6.1f %6.1f)  (%6.1f %6.1f %6.1f)  %6.1f mm'
              % (co, tk, a.x, a.y, a.z, b.x, b.y, b.z, d))
    if n:
        print('\nLECH TRUNG BINH: %.1f mm tren %d chi tiet' % (tong / n, n))


if os.environ.get('KIT_MAIN'):
    main()
