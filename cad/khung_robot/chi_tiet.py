"""
Dung cac chi tiet co khi (Part.Shape, mm). He truc cuc bo TRUNG macro trong canhtay_khung.xacro.
Moi lo la phep cut that; cac khoi tra ve da removeSplitter().
"""
import math
import FreeCAD as App
import Part
import thong_so as ts

V = App.Vector


def _hop_tam(x, y, z, tam=(0, 0, 0)):
    """Box kich thuoc x y z co TAM tai `tam` (Part.makeBox lay goc tai min)."""
    return Part.makeBox(x, y, z, V(tam[0] - x / 2, tam[1] - y / 2, tam[2] - z / 2))


def _tru_z(r, h, tam_day=(0, 0, 0)):
    """Tru truc z, day tai tam_day, cao h."""
    return Part.makeCylinder(r, h, V(*tam_day), V(0, 0, 1))


def _cat_lo_z(shape, r, xy_list, z0, z1):
    """Cat cac lo tron truc z ban kinh r xuyen tu z0 toi z1 tai cac tam (x, y)."""
    for x, y in xy_list:
        shape = shape.cut(_tru_z(r, z1 - z0 + 0.2, (x, y, z0 - 0.1)))
    return shape


def khoi_lo_horn(shape, cx, cy, z0, z1):
    """Cum lo bat horn: lo tam r1.75 + 4 lo r1.6 tren ban kinh LO_HORN_BK (tai +-x, +-y)."""
    shape = _cat_lo_z(shape, ts.LO_TAM_R, [(cx, cy)], z0, z1)
    bk = ts.LO_HORN_BK
    return _cat_lo_z(shape, ts.LO_R, [(cx + bk, cy), (cx - bk, cy), (cx, cy + bk), (cx, cy - bk)], z0, z1)


def servo():
    """Servo LD-25MG: +z = truc ra (mat truc tai z=0, than z<0), x = chieu dai 40 (tam than x=-10), y = rong 20."""
    than = _hop_tam(ts.SV_DAI, ts.SV_RONG, ts.SV_CAO, (-ts.SV_LECH, 0, -ts.SV_CAO / 2))
    x1 = -ts.SV_LECH - ts.SV_DAI / 2 - ts.TAI_DAI / 2      # -34
    x2 = -ts.SV_LECH + ts.SV_DAI / 2 + ts.TAI_DAI / 2      # +14
    tai = _hop_tam(ts.TAI_DAI, ts.SV_RONG, ts.TAI_DAY, (x1, 0, -ts.TAI_Z)).fuse(
          _hop_tam(ts.TAI_DAI, ts.SV_RONG, ts.TAI_DAY, (x2, 0, -ts.TAI_Z)))
    boss = _tru_z(ts.BOSS_R, ts.BOSS_H)
    s = than.fuse(tai).fuse(boss)
    s = _cat_lo_z(s, ts.LO_R, [(x1, 0), (x2, 0)], -ts.TAI_Z - ts.TAI_DAY, -ts.TAI_Z + ts.TAI_DAY)
    return s.removeSplitter()


def horn():
    """Dia horn r10 day 3.5 (z 0..3.5), lom day r6.2 sau 3 om boss, lo tam + 4 lo vit."""
    d = _tru_z(ts.HORN_R, ts.HORN_H)
    d = d.cut(_tru_z(ts.BOSS_R + 0.2, ts.BOSS_H, (0, 0, -0.1)))
    d = khoi_lo_horn(d, 0, 0, 0, ts.HORN_H)
    return d.removeSplitter()


def bac_dan():
    """Vanh bac dan r8, lo r4, day HORN_H, z 0..3.5."""
    return _tru_z(ts.BAC_DAN_R, ts.HORN_H).cut(_tru_z(4.0, ts.HORN_H + 0.2, (0, 0, -0.1))).removeSplitter()


def oc():
    """Oc M3: dau r2.75 z 0..2, than r1.5 z -6..0."""
    return _tru_z(ts.OC_DAU_R, ts.OC_DAU_H).fuse(_tru_z(ts.OC_THAN_R, ts.OC_THAN_H, (0, 0, -ts.OC_THAN_H))).removeSplitter()


def canh(dai, rong=ts.TAM_RONG, bo_dau=True, bo_cuoi=True, lo_giua=True):
    """
    Canh bracket nhom: tam x 0..dai, y +-rong/2, z +-1 (mat ngoai +z). Dau bo tron (nua dia r=rong/2)
    tai x=0 / x=dai kem cum lo horn; lo_giua: lo r1.6 moi 10 mm doc tam (20..dai-20).
    """
    t = ts.TAM_DAY
    s = Part.makeBox(dai, rong, t, V(0, -rong / 2, -t / 2))
    r = rong / 2
    if bo_dau:
        s = s.fuse(_tru_z(r, t, (0, 0, -t / 2)))
        s = khoi_lo_horn(s, 0, 0, -t / 2, t / 2)
    if bo_cuoi:
        s = s.fuse(_tru_z(r, t, (dai, 0, -t / 2)))
        s = khoi_lo_horn(s, dai, 0, -t / 2, t / 2)
    if lo_giua and dai >= 40:
        xs = [x for x in range(20, int(dai) - 19, 10)]
        s = _cat_lo_z(s, ts.LO_R, [(x, 0) for x in xs], -t / 2, t / 2)
    return s.removeSplitter()


def tam(x, y, lo_xy=()):
    """Tam phang day 2 (z +-1), tam tai goc, lo r1.6 tai cac (x, y)."""
    s = _hop_tam(x, y, ts.TAM_DAY)
    if lo_xy:
        s = _cat_lo_z(s, ts.LO_R, lo_xy, -ts.TAM_DAY / 2, ts.TAM_DAY / 2)
    return s.removeSplitter()
