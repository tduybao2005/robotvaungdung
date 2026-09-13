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


# ===== De =====
def cot_nhom():
    """Cot nhom dinh hinh 20x20 cao Z_MICA, day tai z=0, 4 ranh T (mieng 6 rong, sau 6) doc 4 mat."""
    h = ts.Z_MICA
    c = ts.COT_CANH
    s = Part.makeBox(c, c, h, V(-c / 2, -c / 2, 0))
    ranh = 6.0
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        # hop ranh nam sat mat ngoai, keo dai suot chieu cao
        if dx:
            s = s.cut(Part.makeBox(ranh, ranh, h + 0.2, V(dx * c / 2 - (ranh if dx > 0 else 0), -ranh / 2, -0.1)))
        else:
            s = s.cut(Part.makeBox(ranh, ranh, h + 0.2, V(-ranh / 2, dy * c / 2 - (ranh if dy > 0 else 0), -0.1)))
    return s.removeSplitter()


def mica():
    """Tam mica 200x160x5, tam (0, 30, Z_MICA + 2.5) - da dat dung vi tri trong base_link."""
    return _hop_tam(200, 160, ts.MICA_DAY, (0, 30, ts.Z_MICA + ts.MICA_DAY / 2))


def de_vuong():
    """Tam de vuong den 120x120x3 tam goc (z +-1.5): 4 lo goc (+-50) + 4 lo bat U bracket (+-20)."""
    s = _hop_tam(ts.DE_CANH, ts.DE_CANH, ts.DE_DAY)
    g = ts.DE_CANH / 2 - 10
    lo = [(g, g), (-g, g), (g, -g), (-g, -g), (20, 20), (-20, 20), (20, -20), (-20, -20)]
    return _cat_lo_z(s, ts.LO_R, lo, -ts.DE_DAY / 2, ts.DE_DAY / 2).removeSplitter()


def u_1_day():
    """Day U bracket servo 1: 56x26x2 tam goc, 4 lo."""
    return tam(56, 26, lo_xy=((-20, 8), (20, 8), (-20, -8), (20, -8)))


def tam_kep(day):
    """Khoi kep servo 5: 30 (x) x 40 (y) x day (z), 2 lo r1.6 xuyen z tai (0, +-12)."""
    s = _hop_tam(30, 40, day)
    return _cat_lo_z(s, ts.LO_R, [(0, 12), (0, -12)], -day / 2, day / 2).removeSplitter()


# ===== Gripper (frame F: z = truc ban le, x = huong dau but, y = +X the gioi) =====
def banh_rang(pha_deg=0.0):
    """Banh rang 16 rang: chan r11.5, dinh r14.5, day 4 (z 0..4), lo tam r2. pha_deg xoay rang (banh 2 lech 11.25)."""
    r_chan, r_dinh, n, h = 11.5, 14.5, 16, ts.BANH_RANG_H
    s = _tru_z(r_chan, h)
    for i in range(n):
        goc = pha_deg + i * 360.0 / n
        rang = Part.makeBox(r_dinh - r_chan + 0.5, 2.6, h, V(r_chan - 0.5, -1.3, 0))
        rang.rotate(V(0, 0, 0), V(0, 0, 1), goc)
        s = s.fuse(rang)
    s = s.cut(_tru_z(2.0, h + 0.2, (0, 0, -0.1)))
    return s.removeSplitter()


def chot():
    """Chot ban le r2 dai 14, z -4..10 (xuyen ngon, de kim, banh rang)."""
    return _tru_z(2.0, 14.0, (0, 0, -4.0))


def _thanh_bo(dai, rong, day, lo_r=None):
    """Thanh dep dau bo tron: x 0..dai (tam 2 nua dia tai 0 va dai), y +-rong/2, z +-day/2; lo tai x=0 neu lo_r."""
    s = Part.makeBox(dai, rong, day, V(0, -rong / 2, -day / 2))
    s = s.fuse(_tru_z(rong / 2, day, (0, 0, -day / 2))).fuse(_tru_z(rong / 2, day, (dai, 0, -day / 2)))
    if lo_r:
        s = s.cut(_tru_z(lo_r, day + 0.2, (0, 0, -day / 2 - 0.1)))
    return s


def ngon_kim(phia):
    """
    Ngon kim trong frame F (goc = chot ban le, z = truc ban le, x = huong dau but). phia=+1: ngon nam phia -y
    (vao trong = -y), phia=-1: doi xung. Dot goc 25.5 nghieng NGON_GOC_RAD vao trong, dot ngon 21 song song x
    tai y = -phia*6.5, mat trong co 4 rang kep. Day z +-3.
    """
    day = ts.NGON_DAY
    goc = _thanh_bo(ts.NGON_GOC_DAI, 6.0, day, lo_r=2.0)
    goc.rotate(V(0, 0, 0), V(0, 0, 1), -phia * math.degrees(ts.NGON_GOC_RAD))
    # dau dot goc: (25, -phia*5); dot ngon tu x=25 toi 46 tai y=-phia*6.5, rong 5
    # dot ngon: hop tu x=25 toi 43.5 + nua dia r2.5 tai x=43.5 -> dau ngon bo tron ket thuc tai x=46
    ngon = Part.makeBox(ts.NGON_NGON_DAI - 2.5, 5.0, day, V(25.0, -phia * 6.5 - 2.5, -day / 2))
    ngon = ngon.fuse(_tru_z(2.5, day, (25.0 + ts.NGON_NGON_DAI - 2.5, -phia * 6.5, -day / 2)))
    s = goc.fuse(ngon)
    # rang kep: 4 ranh 1x1 tren mat trong (y = -phia*4) cua dot ngon
    for x in (32.0, 35.0, 38.0, 41.0):
        y_mat = -phia * 4.0
        s = s.cut(Part.makeBox(1.0, 1.0, day + 0.2, V(x, y_mat - (1.0 if phia > 0 else 0.0), -day / 2 - 0.1)))
    return s.removeSplitter()


def but():
    """But bi: than r4 tu z=-140 toi -6, ngoi con r1.5->0.4 tu z=-6 toi 0 (dau ngoi = goc)."""
    than = _tru_z(ts.BUT_R, ts.BUT_DAI, (0, 0, -ts.NGOI_DAI - ts.BUT_DAI))
    co = Part.makeCone(ts.BUT_R, 1.5, 2.0, V(0, 0, -ts.NGOI_DAI - 2.0), V(0, 0, 1))
    ngoi = Part.makeCone(1.5, 0.4, ts.NGOI_DAI, V(0, 0, -ts.NGOI_DAI), V(0, 0, 1))
    return than.fuse(co).fuse(ngoi).removeSplitter()


def de_kim():
    """Tam de kim (frame F, nam mat xy): x -19..19 (38), y +-28 (56), z +-1; 2 lo chot r2 tai (0, +-13), 4 lo goc."""
    s = _hop_tam(38, 56, ts.TAM_DAY)
    s = _cat_lo_z(s, 2.0, [(0, ts.KIM_CACH), (0, -ts.KIM_CACH)], -1, 1)
    return _cat_lo_z(s, ts.LO_R, [(15, 24), (-15, 24), (15, -24), (-15, -24)], -1, 1).removeSplitter()
