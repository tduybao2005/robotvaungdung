"""
Tinh KHOI LUONG + TAM KHOI + TENSOR QUAN TINH cho 7 link, tu hinh hoc that trong CAD.
Khong co so nay thi Gazebo phai dung so dat bua (0.1 kg) -> tay nhun/rung.

CHAY: KIT_MAIN=1 freecad.cmd canhtay_moi/script/tinh_quan_tinh.py
  -> canhtay_moi/script/quan_tinh.json   (xuat_ros2.py doc de ghi vao URDF)

Khoi luong rieng dat theo VAI TRO chi tiet (g/cm3):
  servo 1.15  - than nhua rong, 51.8 cm3 -> ~60 g, dung tam servo 20 kg.cm pho bien
  nhom  2.70  - bracket, dia, ong noi, cum kim
  thep  7.85  - oc, tan, long den
"""
import json
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIT_MAIN', None))
import dung_kit as dg
import xuat_ros2 as xr

FILE_JSON = 'canhtay_moi/script/quan_tinh.json'
KHOI_LUONG_RIENG = {'servo': 1.15e-3, 'oc': 7.85e-3, 'khac': 2.70e-3}   # g/mm3


def mat_do(label):
    ten = xr.ten_ngan(label)
    if 'Servo 3-' in ten:
        return KHOI_LUONG_RIENG['servo']
    if xr.la_oc(label):
        return KHOI_LUONG_RIENG['oc']
    return KHOI_LUONG_RIENG['khac']


_the_tich_loai = {}


def the_tich(o):
    """Shape.Volume tren mon CO REN rat cham - 159 mon thi khong chay xong (da do >20 phut).
    Cac mon cung LOAI co the tich y het nhau, nen chi tinh 1 lan moi loai roi dung lai."""
    loai = xr.ten_ngan(o.Label).split('/')[-1].rsplit('-', 1)[0]
    if loai not in _the_tich_loai:
        _the_tich_loai[loai] = o.Shape.Volume
    return _the_tich_loai[loai]


def quan_tinh_link(ds, goc):
    """(khoi luong kg, tam khoi so voi goc link (mm), tensor quan tinh kg.m2 quanh TAM KHOI).

    XAP XI: moi mon coi la HOP DAC dong chat bang dung hop bao cua no, roi cong lai bang
    dinh ly truc song song. Vi sao khong dung Part.Shape.MatrixOfInertia (chinh xac tuyet doi):
    no cham toi muc khong chay xong tren bo nay - 159/198 mon la oc vit CO REN, da do >20 phut
    chua ra noi mot dong.

    Xap xi nay du cho Gazebo: cai sim can la khoi luong DUNG, tam khoi DUNG va tensor quan
    tinh XAC DINH DUONG, dung bac do lon - ca ba deu dat. Sai so quan tinh cua phep xap xi hop
    chi anh huong dap ung dong luc hoc bac hai, khong lam lech vi tri tinh.
    """
    tong_m = 0.0
    tong_mr = App.Vector(0, 0, 0)
    mon = []
    for o in ds:
        d = mat_do(o.Label)
        m = the_tich(o) * d                    # gram
        bb = o.Shape.BoundBox
        mon.append((m, bb.Center, bb.XLength, bb.YLength, bb.ZLength))
        tong_m += m
        tong_mr = tong_mr.add(App.Vector(bb.Center).multiply(m))
    tam = App.Vector(tong_mr).multiply(1.0 / tong_m)

    I = [[0.0] * 3 for _ in range(3)]
    for m, c, lx, ly, lz in mon:
        rieng = (m * (ly * ly + lz * lz) / 12.0,      # hop dac: Ixx = m(y^2+z^2)/12
                 m * (lx * lx + lz * lz) / 12.0,
                 m * (lx * lx + ly * ly) / 12.0)
        r = App.Vector(c).sub(tam)
        r2 = r.dot(r)
        rv = (r.x, r.y, r.z)
        for a in range(3):
            for b in range(3):
                I[a][b] += ((rieng[a] if a == b else 0.0)
                            + m * ((r2 if a == b else 0.0) - rv[a] * rv[b]))
    he_so = 1e-9                               # g.mm2 -> kg.m2
    return tong_m / 1000.0, tam.sub(goc), [[v * he_so for v in hang] for hang in I]


def main():
    doc, _ = dg.dung_tai_lieu()
    xr.dgr.dong_kim(doc)       # khep kim giong het luc xuat mesh, khong thi quan tinh lech
    link_mon = xr.chia_link(doc)
    goc = xr.goc_link(xr.truc_khop(doc))
    ra = {}
    print('%-10s %8s   %-28s  %s' % ('link', 'kg', 'tam khoi so voi goc link (mm)', 'Ixx, Iyy, Izz (kg.m2)'))
    for link in ['base_link'] + list(xr.CHA):
        m, c, I = quan_tinh_link(link_mon[link], goc[link])
        ra[link] = {'khoi_luong': round(m, 6),
                    'tam_khoi': [round(c.x, 4), round(c.y, 4), round(c.z, 4)],
                    'quan_tinh': [[round(v, 10) for v in h] for h in I]}
        print('%-10s %8.4f   (%7.2f,%7.2f,%7.2f)      %.3e %.3e %.3e'
              % (link, m, c.x, c.y, c.z, I[0][0], I[1][1], I[2][2]))
    print('TONG KHOI LUONG: %.3f kg' % sum(v['khoi_luong'] for v in ra.values()))
    with open(FILE_JSON, 'w') as f:
        json.dump(ra, f, indent=1)
    print('DA GHI %s' % FILE_JSON)
    sys.stdout.flush()


if _CHAY:
    main()
