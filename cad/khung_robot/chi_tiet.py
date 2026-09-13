"""
Dung cac chi tiet co khi (Part.Shape, mm). He truc cuc bo TRUNG macro trong canhtay_khung.xacro.
Moi lo la phep cut that; cac khoi tra ve da removeSplitter().
Khung v3: U rong / U cup (H-bracket), cup servo 2 va 5, bac dan trang, gripper hinh binh hanh (frame G).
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


def _cat_lo_truc(shape, r, diem, truc, dai):
    """Cat lo tron ban kinh r, truc = V(1,0,0)|V(0,1,0), tai cac diem (tam), xuyen dai."""
    for p in diem:
        shape = shape.cut(Part.makeCylinder(r, dai + 0.2, V(*p) - truc * (dai / 2 + 0.1), truc))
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
    """Bac dan (mau trang o lap rap): dia r8 day BAC_DAN_H, z 0..3, lo vit r1.6."""
    return _tru_z(ts.BAC_DAN_R, ts.BAC_DAN_H).cut(_tru_z(ts.LO_R, ts.BAC_DAN_H + 0.2, (0, 0, -0.1))).removeSplitter()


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


# ===== U rong / U cup / cup servo (frame link, mm; trung canhtay_khung.xacro x1000) =====
def _canh_dat(dai, rong, bo_dau, bo_cuoi, z, lat):
    """canh() dat theo kieu xacro: chay tu x=0 ve -x, mat ngoai +z (lat=False) hoac -z (lat=True), tam z."""
    c = canh(dai, rong=rong, bo_dau=bo_dau, bo_cuoi=bo_cuoi)
    if lat:
        c.rotate(V(0, 0, 0), V(1, 0, 0), 180)
    c.rotate(V(0, 0, 0), V(0, 0, 1), 180)
    c.translate(V(0, 0, z))
    return c


def u_rong(dai):
    """U rong om horn/bac dan khop cha (frame link): 2 canh x 0..-(dai/2-2) tai z=+-NUA_KHE_RONG (dau bo tron tai x=0), day x -dai/2..-dai/2+2 co 4 lo."""
    l = dai / 2 - ts.TAM_DAY
    s = _canh_dat(l, ts.TAM_RONG, True, False, ts.NUA_KHE_RONG, False).fuse(_canh_dat(l, ts.TAM_RONG, True, False, -ts.NUA_KHE_RONG, True))
    day = Part.makeBox(ts.TAM_DAY, ts.TAM_RONG, 2 * ts.NUA_KHE_RONG + ts.TAM_DAY, V(-dai / 2, -ts.TAM_RONG / 2, -ts.NUA_KHE_RONG - ts.TAM_DAY / 2))
    day = _cat_lo_truc(day, ts.LO_R, [(-dai / 2 + 1, 8, 8), (-dai / 2 + 1, -8, 8), (-dai / 2 + 1, 8, -8), (-dai / 2 + 1, -8, -8)], V(1, 0, 0), ts.TAM_DAY)
    return s.fuse(day).removeSplitter()


def u_cup(dai):
    """U cup om servo con (frame link): nap x -dai/2-2..-dai-16 tai z=NAP_X (cua so 40x20 cho dinh servo, 2 lo tai),
    lung x -dai/2-2..-dai tai z=LUNG_X (bo tron, lo bac dan), day x -dai/2-2..-dai/2 co 4 lo."""
    x0 = -dai / 2 - ts.TAM_DAY
    l_lung = dai / 2 - ts.TAM_DAY
    nap = Part.makeBox(l_lung + 18, ts.CUP_RONG, ts.TAM_DAY, V(x0 - l_lung - 18, -ts.CUP_RONG / 2, ts.NAP_X - ts.TAM_DAY / 2))
    nap = nap.cut(Part.makeBox(ts.SV_DAI, ts.SV_RONG, ts.TAM_DAY + 0.2, V(-dai - ts.SV_LECH, -ts.SV_RONG / 2, ts.NAP_X - ts.TAM_DAY / 2 - 0.1)))
    nap = _cat_lo_z(nap, ts.LO_R, [(-dai + 34, 0), (-dai - 14, 0)], ts.NAP_X - 1, ts.NAP_X + 1)
    lung = _canh_dat(l_lung, ts.CUP_RONG, False, True, ts.LUNG_X, True)
    lung.translate(V(x0, 0, 0))
    day = Part.makeBox(ts.TAM_DAY, ts.CUP_RONG, ts.NAP_X - ts.LUNG_X + ts.TAM_DAY, V(x0, -ts.CUP_RONG / 2, ts.LUNG_X - ts.TAM_DAY / 2))
    day = _cat_lo_truc(day, ts.LO_R, [(x0 + 1, 8, 8), (x0 + 1, -8, 8), (x0 + 1, 8, -8), (x0 + 1, -8, -8)], V(1, 0, 0), ts.TAM_DAY)
    return nap.fuse(lung).fuse(day).removeSplitter()


def u_6a():
    """U rong ngan cua link_6: 2 canh x 0..-U6_DAI (bo tron tai x=0), day x -22..-20."""
    s = _canh_dat(ts.U6_DAI, ts.TAM_RONG, True, False, ts.NUA_KHE_RONG, False).fuse(_canh_dat(ts.U6_DAI, ts.TAM_RONG, True, False, -ts.NUA_KHE_RONG, True))
    day = Part.makeBox(ts.TAM_DAY, ts.TAM_RONG, 2 * ts.NUA_KHE_RONG + ts.TAM_DAY, V(-ts.U6_DAI - ts.TAM_DAY, -ts.TAM_RONG / 2, -ts.NUA_KHE_RONG - ts.TAM_DAY / 2))
    return s.fuse(day).removeSplitter()


def cup_2():
    """Cup servo 2 (frame link_1, servo nam ngang truc ra +x): tam ngang x -22.25..17.5 y -18..38 z 3.5..5.5;
    lung x -22.25..-20.25; nap x 15.5..17.5 co cua so (y -10..30, z 5.5..25.5) + 2 lo tai (y=34, -14; z=15.5)."""
    z0 = ts.HORN_H + ts.TAM_DAY
    y0, y1 = -18.0, 38.0
    tam = Part.makeBox(ts.NAP_X - ts.LUNG_X + ts.TAM_DAY, y1 - y0, ts.TAM_DAY, V(ts.LUNG_X - ts.TAM_DAY / 2, y0, ts.HORN_H))
    lung = Part.makeBox(ts.TAM_DAY, y1 - y0, ts.CUP_RONG, V(ts.LUNG_X - ts.TAM_DAY / 2, y0, z0))
    nap = Part.makeBox(ts.TAM_DAY, y1 - y0, ts.CUP_RONG, V(ts.NAP_X - ts.TAM_DAY / 2, y0, z0))
    nap = nap.cut(Part.makeBox(ts.TAM_DAY + 0.2, ts.SV_DAI, ts.SV_RONG, V(ts.NAP_X - ts.TAM_DAY / 2 - 0.1, -ts.SV_LECH, z0)))
    nap = _cat_lo_truc(nap, ts.LO_R, [(ts.NAP_X, 34, ts.D2), (ts.NAP_X, -14, ts.D2)], V(1, 0, 0), ts.TAM_DAY)
    return tam.fuse(lung).fuse(nap).removeSplitter()


def cup_5():
    """Cup servo 5 (frame link_6, servo nam ngang truc ra -x, than z -30..10, y -8..12): tam ngang x -59.75..-22 y -10..-8 z -38..18;
    nap x -59.75..-57.75 y -10..14 co cua so (z -30..10, y -8..12) + 2 lo tai (z=-34, 14; y=2). (-A7 = 2 = do nang servo 5.)"""
    x_nap = -ts.X_NAP_5
    tam = Part.makeBox(-x_nap + ts.TAM_DAY / 2 - (ts.U6_DAI + ts.TAM_DAY), ts.TAM_DAY, ts.CUP_DAI, V(x_nap - ts.TAM_DAY / 2, -ts.SV_RONG / 2 - ts.A7 - ts.TAM_DAY, -38))
    nap = Part.makeBox(ts.TAM_DAY, ts.CUP_RONG, ts.CUP_DAI, V(x_nap - ts.TAM_DAY / 2, -ts.SV_RONG / 2 - ts.A7 - ts.TAM_DAY, -38))
    nap = nap.cut(Part.makeBox(ts.TAM_DAY + 0.2, ts.SV_RONG, ts.SV_DAI, V(x_nap - ts.TAM_DAY / 2 - 0.1, -ts.SV_RONG / 2 - ts.A7, -30)))
    nap = _cat_lo_truc(nap, ts.LO_R, [(x_nap, -ts.A7, -34), (x_nap, -ts.A7, 14)], V(1, 0, 0), ts.TAM_DAY)
    return tam.fuse(nap).removeSplitter()


# ===== Gripper v3 (frame G: goc giua 2 banh rang, x = huong dau but, y = +X the gioi, z = len) =====
def _thanh_bo(dai, rong, day, lo_r=None):
    """Thanh dep dau bo tron: x 0..dai (tam 2 nua dia tai 0 va dai), y +-rong/2, z +-day/2; lo tai x=0 neu lo_r."""
    s = Part.makeBox(dai, rong, day, V(0, -rong / 2, -day / 2))
    s = s.fuse(_tru_z(rong / 2, day, (0, 0, -day / 2))).fuse(_tru_z(rong / 2, day, (dai, 0, -day / 2)))
    if lo_r:
        s = s.cut(_tru_z(lo_r, day + 0.2, (0, 0, -day / 2 - 0.1)))
    return s


def but():
    """But bi: than r4 tu z=-126 toi -6, ngoi con r1.5->0.4 tu z=-6 toi 0 (dau ngoi = goc)."""
    than = _tru_z(ts.BUT_R, ts.BUT_DAI, (0, 0, -ts.NGOI_DAI - ts.BUT_DAI))
    co = Part.makeCone(ts.BUT_R, 1.5, 2.0, V(0, 0, -ts.NGOI_DAI - 2.0), V(0, 0, 1))
    ngoi = Part.makeCone(1.5, 0.4, ts.NGOI_DAI, V(0, 0, -ts.NGOI_DAI), V(0, 0, 1))
    return than.fuse(co).fuse(ngoi).removeSplitter()


def de_kim():
    """De kim + tai gap + chan (1 khoi, frame G): de x -25..45 y +-32 z -2..0 (lo r2 tai B1 (0,+-13), lo r1.5 tai B2 (-6,+-28));
    tai gap x -27..-25 y +-12 z -15..21 (4 lo horn 5 quanh (y 0, z 9) ban kinh 8); chan x -27..-10 y 3..23 z -15..-13 (lo tai servo 6 tai (-14, 13))."""
    de = Part.makeBox(70, 64, ts.TAM_DAY, V(-25, -32, -ts.TAM_DAY))
    de = _cat_lo_z(de, 2.0, [(0, ts.KIM_CACH), (0, -ts.KIM_CACH)], -2, 0)
    de = _cat_lo_z(de, 1.5, [(ts.THEO_DX, ts.KIM_CACH + ts.THEO_DY), (ts.THEO_DX, -(ts.KIM_CACH + ts.THEO_DY))], -2, 0)
    tai = Part.makeBox(ts.TAM_DAY, 24, 36, V(-27, -12, -15))
    tai = _cat_lo_truc(tai, ts.LO_R, [(-26, 8, ts.KIM_CAO), (-26, -8, ts.KIM_CAO), (-26, 0, ts.KIM_CAO + 8), (-26, 0, ts.KIM_CAO - 8)], V(1, 0, 0), ts.TAM_DAY)
    chan = Part.makeBox(17, 20, ts.TAM_DAY, V(-27, 3, -15))
    chan = _cat_lo_z(chan, ts.LO_R, [(-14, ts.KIM_CACH)], -15, -13)
    return de.fuse(tai).fuse(chan).removeSplitter()


def banh_rang_tay(phia, pha_deg=0.0):
    """Banh rang 16 rang (chan r11.5, dinh r14.5, z 0..4, lo tam r2) lien tay quay 6 mm toi P1 = (P1X, phia*P1Y), lo chot r1.5 tai P1."""
    r_chan, r_dinh, n, h = 11.5, 14.5, 16, ts.BANH_RANG_H
    s = _tru_z(r_chan, h)
    for i in range(n):
        rang = Part.makeBox(r_dinh - r_chan + 0.5, 2.6, h, V(r_chan - 0.5, -1.3, 0))
        rang.rotate(V(0, 0, 0), V(0, 0, 1), pha_deg + i * 360.0 / n)
        s = s.fuse(rang)
    tay = _thanh_bo(ts.TAY_DAI, 6.0, h)
    tay.translate(V(0, 0, h / 2))
    tay.rotate(V(0, 0, 0), V(0, 0, 1), phia * math.degrees(ts.TAY_GOC))
    s = s.fuse(tay)
    s = s.cut(_tru_z(2.0, h + 0.2, (0, 0, -0.1)))
    s = _cat_lo_z(s, 1.5, [(ts.P1X, phia * ts.P1Y)], 0, h)
    return s.removeSplitter()


def thanh_theo(phia):
    """Thanh theo (frame goc = B2): thanh 6 mm dau bo tron tu (0,0) toi (P1X, phia*P1Y), z 4..6, lo r1.5 2 dau."""
    t = _thanh_bo(ts.TAY_DAI, 6.0, ts.TAM_DAY)
    t.translate(V(0, 0, 5.0))
    t.rotate(V(0, 0, 0), V(0, 0, 1), phia * math.degrees(ts.TAY_GOC))
    return _cat_lo_z(t, 1.5, [(0, 0), (ts.P1X, phia * ts.P1Y)], 4, 6).removeSplitter()


def ngon_thanh(phia):
    """Thanh ngon (frame goc = P1, huong = G): thanh 6 mm dai NGON_DAI nghieng NGON_GOC vao trong (-phia*y), z 6..8,
    + tai ngan noi P1 -> P2 = (THEO_DX, phia*THEO_DY) (khau thu 4 cua hinh binh hanh); lo r1.5 tai P1 va P2;
    ma kep box MA tai (MA_DX, -phia*MA_DY, KIM_CAO) co 4 ranh 1x1 tren mat trong (phia but)."""
    t = _thanh_bo(ts.NGON_DAI, 6.0, ts.TAM_DAY)
    t.translate(V(0, 0, 7.0))
    t.rotate(V(0, 0, 0), V(0, 0, 1), -phia * math.degrees(ts.NGON_GOC))
    tai = _thanh_bo(math.hypot(ts.THEO_DX, ts.THEO_DY), 6.0, ts.TAM_DAY)
    tai.translate(V(0, 0, 7.0))
    tai.rotate(V(0, 0, 0), V(0, 0, 1), math.degrees(math.atan2(phia * ts.THEO_DY, ts.THEO_DX)))
    t = t.fuse(tai)
    t = _cat_lo_z(t, 1.5, [(0, 0), (ts.THEO_DX, phia * ts.THEO_DY)], 6, 8)
    ma = _hop_tam(ts.MA_X, ts.MA_Y, ts.MA_Z, (ts.MA_DX, -phia * ts.MA_DY, ts.KIM_CAO))
    y_trong = -phia * (ts.MA_DY + ts.MA_Y / 2)      # mat trong (gan but): |y| nho hon
    for x in (ts.MA_DX - 4.5, ts.MA_DX - 1.5, ts.MA_DX + 1.5, ts.MA_DX + 4.5):
        ma = ma.cut(Part.makeBox(1.0, 1.0, ts.MA_Z + 0.2, V(x - 0.5, y_trong - (0.0 if phia > 0 else 1.0), ts.KIM_CAO - ts.MA_Z / 2 - 0.1)))
    return t.fuse(ma).removeSplitter()


def tru_do():
    """Tru do tai truoc servo 6: r2.5, z -10.25..-2 (frame G)."""
    return _tru_z(2.5, 8.25, (0, 0, -10.25))


def chot():
    """Chot r1.5 dai 10, z 0..10."""
    return _tru_z(1.5, 10.0)
