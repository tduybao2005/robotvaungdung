"""Dung mo hinh FreeCAD xe mecanum tu ros2/xe_mecanum/config/thong_so.yaml (qua hinh_hoc.py).
CHAY TU GOC REPO:
    XE_MAIN=1 freecad.cmd mobile_robot/cad/dung_xe.py
  -> mobile_robot/cad/xe_mecanum.FCStd  (cay: xe_mecanum / base_link + banh_1..4 + mica_tren + lidar)
  -> mobile_robot/ros2/xe_mecanum/meshes/{base_link,banh_A,banh_B,mica_tren,ong_dong,lidar}.stl  (mm, he cua link)
Test: freecad.cmd mobile_robot/cad/kiem_tra_xe.py.  To mau + chup anh: chup_xe.py (can GUI).
freecad.cmd dat __name__ = ten file (khong phai '__main__') -> chi chay main() khi XE_MAIN=1.
Motor JGA25-370, ke L, con lan, ban kinh bo goc mica, ong dong, hinh lidar: SO TAM (xem thong_so.yaml) - chi
anh huong hinh dang.
"""
import math
import os
import sys

import FreeCAD as App
import Part

GOC = os.path.join(os.getcwd(), 'mobile_robot')
sys.path.insert(0, os.path.join(GOC, 'ros2', 'xe_mecanum', 'xe_mecanum'))
import hinh_hoc as hh  # noqa: E402

FCSTD = os.path.join(GOC, 'cad', 'xe_mecanum.FCStd')
MESHES = os.path.join(GOC, 'ros2', 'xe_mecanum', 'meshes')
STL_DO_LECH = 0.05      # mm, giong cad/khung_robot/xuat.py
V = App.Vector


def hop(x0, x1, y0, y1, z0, z1):
    """Hop chu nhat cho boi 2 dau moi truc (khong can x0 < x1)."""
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    z0, z1 = sorted((z0, z1))
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def tru_y(r, y0, y1, x=0.0, z=0.0):
    """Tru tron truc // y tu y0 toi y1, tam tai (x, z)."""
    a, b = sorted((y0, y1))
    return Part.makeCylinder(r, b - a, V(x, a, z), V(0, 1, 0))


def hop_bo_goc(doc_x, ngang_y, z0, z1, bo_goc):
    """Hop giua theo x, y, bo tron 4 canh DUNG ban kinh bo_goc (0 = goc vuong)."""
    tam = hop(-doc_x / 2, doc_x / 2, -ngang_y / 2, ngang_y / 2, z0, z1)
    if bo_goc <= 0:
        return tam
    canh_dung = [e for e in tam.Edges if abs(e.Vertexes[0].Point.z - e.Vertexes[1].Point.z) > 1e-6]
    return tam.makeFillet(bo_goc, canh_dung)


def mica(ts):
    """Tam mica, bo tron 4 canh dung o 4 goc ban kinh mica.bo_goc (user 13/10/2026: bo ca 4 goc)."""
    m = ts['mica']
    return hop_bo_goc(m['doc_x'], m['ngang_y'], m['z_duoi'], m['z_duoi'] + m['day'], m['bo_goc'])


def mica_tren(ts):
    """Mica tren trong he link mica_tren (goc = tam mat tren): le 21 / 18.5 mm moi ben so voi mica duoi,
    bo 4 goc nhu mica duoi (kich_thuoc.md 20/10/2026)."""
    doc, ngang = hh.kich_thuoc_mica_tren(ts)
    t = ts['mica_tren']
    return hop_bo_goc(doc, ngang, -t['day'], 0.0, t['bo_goc'])


def ong_dong(ts):
    """4 ong luc giac dong (thu tu banh 1..4) trong he link mica_tren: tu mat tren mica duoi toi mat duoi
    mica tren; 2 mat song song vuong goc x."""
    g = hh.goc_mica_tren(ts)[2]
    z0 = ts['mica']['z_duoi'] + ts['mica']['day'] - g
    z1 = hh.z_mica_tren(ts)[0] - g
    r = ts['ong_dong']['luc_giac'] / math.sqrt(3)
    ds = []
    for x, y in hh.tam_ong_dong(ts).values():
        dinh = [V(x + r * math.cos(math.radians(30 + 60 * i)), y + r * math.sin(math.radians(30 + 60 * i)), z0)
                for i in range(7)]
        ds.append(Part.Face(Part.makePolygon(dinh)).extrude(V(0, 0, z1 - z0)))
    return ds


def lidar(ts):
    """RPLIDAR trong he link lidar (goc = tam mat day): de vuong bo 4 canh dung + dau tron o tren."""
    li = ts['lidar']
    de = hop_bo_goc(li['doc_x'], li['ngang_y'], 0.0, li['de_cao'], li['bo_goc'])
    dau = Part.makeCylinder(li['dau_dk'] / 2, li['cao'] - li['de_cao'], V(0, 0, li['de_cao']))
    return de.fuse(dau).removeSplitter()


def ke_L(ts, so):
    """Ke chu L o banh `so`: goc vuong tai mep mica, chan ngang ap mat duoi mica, chan dung dam
    xuong san; lo cho truc motor tai do cao tam banh."""
    m, k = ts['mica'], ts['ke_L']
    x, y, z = hh.tam_banh(ts, so)
    s = 1 if y > 0 else -1
    mep = s * m['ngang_y'] / 2
    x0, x1 = x - k['rong_x'] / 2, x + k['rong_x'] / 2
    ngang = hop(x0, x1, mep, mep - s * k['chan_ngang'], m['z_duoi'] - k['day'], m['z_duoi'])
    dung = hop(x0, x1, mep, mep - s * k['day'], m['z_duoi'] - k['chan_dung'], m['z_duoi'])
    lo = tru_y(ts['motor']['truc_dk'] / 2 + 0.2, mep + s, mep - s * (k['day'] + 1), x, z)
    return ngang.fuse(dung).removeSplitter().cut(lo)


def motor(ts, so):
    """JGA25-370 cua banh `so` -> (hop_so, than, truc). Hop so ap mat trong chan dung ke L, than
    keo vao giua xe; truc dong tam banh, tu mat hop so toi tam banh."""
    m, mo, k = ts['mica'], ts['motor'], ts['ke_L']
    x, y, z = hh.tam_banh(ts, so)
    s = 1 if y > 0 else -1
    mat = s * (m['ngang_y'] / 2 - k['day'])
    giua = mat - s * mo['hop_so_dai']
    hop_so = tru_y(mo['hop_so_dk'] / 2, mat, giua, x, z)
    than_motor = tru_y(mo['than_dk'] / 2, giua, giua - s * mo['than_dai'], x, z)
    truc = tru_y(mo['truc_dk'] / 2, mat, y, x, z)
    return hop_so, than_motor, truc


def than(ts):
    """Moi khoi cua base_link theo thu tu: mica, roi moi banh (ke_L, hop_so, motor, truc)."""
    ds = [mica(ts)]
    for so in hh.BANH:
        ds.append(ke_L(ts, so))
        ds.extend(motor(ts, so))
    return ds


def banh(ts, loai):
    """Banh mecanum trong he BANH (goc = tam banh, truc = y): may o + 2 dia ben + con lan nghieng
    45 do (hh.con_lan), moi con lan cat theo bao tru ban kinh R, day d."""
    b = ts['banh']
    r, d, rr = b['duong_kinh'] / 2, b['day'], b['con_lan_dk'] / 2
    bao = tru_y(r, -d / 2, d / 2)
    may_o = tru_y(r - 2 * rr, -d / 2, d / 2)
    dia = [tru_y(r - rr, s * d / 2, s * (d / 2 - 1.5)) for s in (1, -1)]
    dai = d / math.cos(math.pi / 4)
    lan = []
    for tam, huong in hh.con_lan(ts, loai):
        h = V(*huong)
        # ban kinh +0.3: con lan nho ra khoi bao roi bi cat -> mat ngoai trung bao, tranh 2 mat
        # tiep xuc nhau (boolean de hong)
        lan.append(Part.makeCylinder(rr + 0.3, dai, V(*tam) - h * (dai / 2), h).common(bao))
    return Part.makeCompound([may_o] + dia + lan)


def dung(doc, ts=None):
    """Dung cay xe_mecanum vao doc, tra ve thong so da dung. Thong so lech -> ValueError."""
    ts = ts or hh.doc()
    loi = hh.kiem_cheo(ts)
    if loi:
        raise ValueError('thong_so.yaml lech: ' + '; '.join(loi))
    goc = doc.addObject('App::Part', 'xe_mecanum')
    base = doc.addObject('App::Part', 'base_link')
    goc.addObject(base)

    def them(cha, ten, shape):
        o = doc.addObject('Part::Feature', ten)
        o.Shape = shape
        cha.addObject(o)

    ds = than(ts)
    them(base, 'mica', ds[0])
    for i, so in enumerate(hh.BANH):
        for j, ten in enumerate(('ke_L', 'hop_so', 'motor', 'truc')):
            them(base, '%s_%d' % (ten, so), ds[1 + 4 * i + j])
    hinh = {l: banh(ts, l) for l in 'AB'}
    for so in hh.BANH:
        p = doc.addObject('App::Part', 'banh_%d' % so)
        p.Placement = App.Placement(V(*hh.tam_banh(ts, so)), App.Rotation())
        goc.addObject(p)
        them(p, 'banh_%d_hinh' % so, hinh[hh.loai(ts, so)])
    # tang tren: link rieng (khop fixed trong URDF), goc link = Placement, shape trong he link
    for ten, vi_tri, cac in (('mica_tren', hh.goc_mica_tren(ts),
                              [('mica_tren_hinh', mica_tren(ts))] +
                              [('ong_dong_%d' % so, o) for so, o in zip(hh.BANH, ong_dong(ts))]),
                             ('lidar', hh.goc_lidar(ts), [('lidar_hinh', lidar(ts))])):
        p = doc.addObject('App::Part', ten)
        p.Placement = App.Placement(V(*vi_tri), App.Rotation())
        goc.addObject(p)
        for ten_hinh, shape in cac:
            them(p, ten_hinh, shape)
    doc.recompute()
    return ts


def xuat_stl(ts, thu_muc=MESHES):
    os.makedirs(thu_muc, exist_ok=True)
    Part.makeCompound(than(ts)).exportStl(os.path.join(thu_muc, 'base_link.stl'), STL_DO_LECH)
    for l in 'AB':
        banh(ts, l).exportStl(os.path.join(thu_muc, 'banh_%s.stl' % l), STL_DO_LECH)
    mica_tren(ts).exportStl(os.path.join(thu_muc, 'mica_tren.stl'), STL_DO_LECH)
    Part.makeCompound(ong_dong(ts)).exportStl(os.path.join(thu_muc, 'ong_dong.stl'), STL_DO_LECH)
    lidar(ts).exportStl(os.path.join(thu_muc, 'lidar.stl'), STL_DO_LECH)


def main():
    doc = App.newDocument('xe_mecanum')
    ts = dung(doc)
    doc.saveAs(FCSTD)
    xuat_stl(ts)
    print('XONG: %s + 6 STL trong %s' % (FCSTD, MESHES))


if os.environ.get('XE_MAIN'):
    main()
