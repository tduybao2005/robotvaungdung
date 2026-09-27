"""Ham hinh hoc dung chung cho canhtay_nhom7. Chay TRONG FreeCAD (can FreeCAD + numpy cua no)."""
import math
import os
import sys

import FreeCAD as App

GOC = '/home/ncd/learnspaces/robot'
sys.path.insert(0, os.path.join(GOC, 'canhtay_moi', 'script'))
os.environ.pop('KIT_MAIN', None)      # import doc_kit khi KIT_MAIN bat se chay lai main() cua no
import doc_kit as dk  # noqa: E402

OC = ('hex nut', 'hex flange', 'pan cross head', 'flat washer')
SAI_LO = 0.25          # mm - hai tam lo cach nhau duoi muc nay coi la trung
M3_TOI_DA = 4.05       # lo <= 4.05 mm deu an oc M3 (O3, O3.8, O4)


def ten_ngan(label):
    return label.split(' | ')[-1]


def la_oc(label):
    return ten_ngan(label).split('/')[-1].startswith(OC)


def mon(doc):
    return [o for o in doc.Objects if o.TypeId == 'Part::Feature']


def tim(doc, ten):
    ds = [o for o in mon(doc) if ten_ngan(o.Label) == ten]
    if len(ds) != 1:
        raise RuntimeError('tim %r ra %d mon' % (ten, len(ds)))
    return ds[0]


def tam_khoi(shape):
    """Trong tam theo the tich (Part.Compound khong co CenterOfMass)."""
    V = sum(s.Volume for s in shape.Solids)
    c = App.Vector()
    for s in shape.Solids:
        c = c + s.CenterOfMass * (s.Volume / V)
    return c


def nhan(*ms):
    """Tich ma tran tren BAN SAO (khong phu thuoc Matrix.multiply co sua tai cho hay khong)."""
    r = App.Matrix()
    for m in ms:
        r = App.Matrix(r).multiply(App.Matrix(m))
    return r


def xoay(diem, huong, goc_do):
    return App.Placement(App.Vector(), App.Rotation(App.Vector(huong), goc_do), App.Vector(diem)).toMatrix()


def tinh_tien(v):
    return App.Matrix(1, 0, 0, v.x, 0, 1, 0, v.y, 0, 0, 1, v.z, 0, 0, 0, 1)


def truc_horn(shape):
    """(diem, huong) cua lo lon nhat O21 tren dia horn = truc khop."""
    d, a, p = sorted(dk._truc_lo(shape), key=lambda x: -x[0])[0]
    if abs(d - 21.0) > 0.5:
        raise RuntimeError('lo lon nhat O%g, mong doi O21' % d)
    return App.Vector(p), App.Vector(a)


def he_servo(servo, horn):
    """Matrix 4x4, cot: a = truc ra (chia ve horn), b = truc dai than (chia ve phia truc ra),
    c = a x b; goc = tam hop bao PCA cua cac dinh. Chi phu thuoc hinh servo + truc horn."""
    import numpy as np
    A = np.array([[q.Point.x, q.Point.y, q.Point.z] for q in servo.Vertexes])
    c0 = A.mean(0)
    _, V = np.linalg.eigh(np.cov((A - c0).T))
    L = (A - c0) @ V
    o = App.Vector(*(c0 + V @ ((L.min(0) + L.max(0)) / 2)))
    p, a = truc_horn(horn)
    if a.dot(p - o) < 0:
        a = a * -1
    e = App.Vector(*V[:, 2])
    b = e - a * e.dot(a)
    b.normalize()
    if b.dot(p - o) < 0:
        b = b * -1
    c = a.cross(b)
    return App.Matrix(a.x, b.x, c.x, o.x, a.y, b.y, c.y, o.y, a.z, b.z, c.z, o.z, 0, 0, 0, 1)


def mat_de(holder, tam_servo):
    """Tam de holder = 2 mat phang lon nhat. Tra (phap tuyen chia RA XA servo, diem tren mat ngoai)."""
    fs = sorted([f for f in holder.Faces if f.Surface.TypeId == 'Part::GeomPlane'],
                key=lambda f: -f.Area)[:2]
    n = App.Vector(fs[0].Surface.Axis)
    n.normalize()
    if n.dot(fs[0].CenterOfMass - tam_servo) < 0:
        n = n * -1
    return n, max(fs, key=lambda f: f.CenterOfMass.dot(n)).CenterOfMass


def xoay_cho_song_song(n_tu, n_toi, tam):
    """(Matrix xoay nho nhat quanh `tam` dua n_tu trung n_toi, goc do)."""
    ax = n_tu.cross(n_toi)
    goc = math.degrees(n_tu.getAngle(n_toi))
    if ax.Length < 1e-12:
        return App.Matrix(), 0.0
    return xoay(tam, ax, goc), goc


def he_mat_phang(n):
    u = App.Vector(1, 0, 0) - n * n.x
    u.normalize()
    return u, n.cross(u)


def lo_tren_mat(shape, n, u, w):
    return [(d, p.dot(u), p.dot(w)) for d, a, p in dk._truc_lo(shape)
            if abs(App.Vector(a).dot(n)) > 0.99]


def khung_uw(shape, u, w):
    xs = [q.Point.dot(u) for q in shape.Vertexes]
    ys = [q.Point.dot(w) for q in shape.Vertexes]
    return min(xs), max(xs), min(ys), max(ys)


def cung_co(d1, d2):
    return (d1 <= M3_TOI_DA and d2 <= M3_TOI_DA) or d1 == d2


def tim_vi_tri_bat(lo_co_dinh, lo_di_dong, khung_di_dong, khung_cam, khung_de):
    """Ung vien tinh tien (du, dw) cho tam de di dong: >= 2 lo trung, KHONG de len khung_cam.
    (du, dw) lam min = trung binh do lech cac cap lo trung. Xep: nhieu lo nhat, roi dien tich
    chong len khung_de lon nhat."""
    thu = {}
    for d5, u5, w5 in lo_di_dong:
        for d4, u4, w4 in lo_co_dinh:
            if cung_co(d5, d4):
                thu[(round(u4 - u5, 1), round(w4 - w5, 1))] = (u4 - u5, w4 - w5)
    ra = {}
    for du, dw in thu.values():
        cap = []
        for d5, u5, w5 in lo_di_dong:
            for d4, u4, w4 in lo_co_dinh:
                if cung_co(d5, d4) and math.hypot(u5 + du - u4, w5 + dw - w4) < SAI_LO:
                    cap.append((u4 - u5, w4 - w5, d5))
                    break
        if len(cap) < 2:
            continue
        du = sum(c[0] for c in cap) / len(cap)
        dw = sum(c[1] for c in cap) / len(cap)
        k = khung_di_dong
        b = (k[0] + du, k[1] + du, k[2] + dw, k[3] + dw)
        if not (b[0] >= khung_cam[1] - 0.05 or b[1] <= khung_cam[0]
                or b[3] <= khung_cam[2] or b[2] >= khung_cam[3]):
            continue
        chong = (max(0.0, min(b[1], khung_de[1]) - max(b[0], khung_de[0])) *
                 max(0.0, min(b[3], khung_de[3]) - max(b[2], khung_de[2])))
        ra[(round(du, 1), round(dw, 1))] = (len(cap), chong, du, dw, sorted(c[2] for c in cap))
    return sorted(ra.values(), key=lambda x: (-x[0], -x[1]))


def lech_truc(q, p, a):
    v = q - p
    return (v - a * v.dot(a)).Length


def truc_gan_nhat(shape, p, a):
    """Diem tren truc cua mat tru // a nam gan duong (p, a) nhat."""
    ung = [q for d, ax, q in dk._truc_lo(shape) if abs(App.Vector(ax).dot(a)) > 0.99]
    if not ung:
        raise RuntimeError('khong co mat tru nao song song truc')
    return min(ung, key=lambda q: lech_truc(q, p, a))


def giao(a, b):
    """The tich giao; chi chay boolean khi hai hinh thuc su cham nhau."""
    if not a.BoundBox.intersect(b.BoundBox) or a.distToShape(b)[0] > 1e-3:
        return 0.0
    return a.common(b).Volume


def khung(e1, e2, o):
    """Matrix 4x4: cot e1, e2 (da tru phan // e1), e3 = e1 x e2; goc o."""
    e1 = App.Vector(e1)
    e1.normalize()
    e2 = App.Vector(e2) - e1 * App.Vector(e2).dot(e1)
    e2.normalize()
    e3 = e1.cross(e2)
    return App.Matrix(e1.x, e2.x, e3.x, o.x, e1.y, e2.y, e3.y, o.y, e1.z, e2.z, e3.z, o.z, 0, 0, 0, 1)


def lo_d(shape, d, huong=None):
    """[(diem, truc)] cac lo duong kinh d (+-0.1 mm); huong: chi lay lo co truc // huong."""
    ra = []
    for dd, a, p in dk._truc_lo(shape):
        a = App.Vector(a)
        if abs(dd - d) < 0.1 and (huong is None or abs(a.dot(huong)) > 0.99):
            ra.append((App.Vector(p), a))
    return ra


def mat_phang_xa_nhat(shape, n, gan, ban_kinh=20.0):
    """Mat phang cua shape co phap tuyen // n, tam cach `gan` < ban_kinh, xa nhat theo +n."""
    fs = [f for f in shape.Faces if f.Surface.TypeId == 'Part::GeomPlane'
          and abs(App.Vector(f.Surface.Axis).dot(n)) > 0.998 and (f.CenterOfMass - gan).Length < ban_kinh]
    if not fs:
        raise RuntimeError('khong co mat phang // %s gan %s' % (n, gan))
    return max(fs, key=lambda f: f.CenterOfMass.dot(n))


def chieu_len_mat(p, n, f):
    """Chieu diem p doc n len mat phang f."""
    return p + n * (f.CenterOfMass - p).dot(n)


def huong_ra(servo, horn):
    """Truc ra cua servo, CHIA VE PHIA HORN (cot a cua he_servo)."""
    M = he_servo(servo, horn)
    return App.Vector(M.A11, M.A21, M.A31)


def gan_nhat(o, ung_vien):
    """Ten mon (trong ung_vien = [(ten, shape)]) gan o nhat; loc bbox +-3 mm cho nhanh."""
    bb = App.BoundBox(o.Shape.BoundBox)
    bb.enlarge(3.0)
    ds = [x for x in ung_vien if bb.intersect(x[1].BoundBox)] or ung_vien
    return min(ds, key=lambda x: o.Shape.distToShape(x[1])[0])[0]


def quet_khop(dong, tinh, p, a, buoc=10, gioi=180, nguong=0.5):
    """Xoay nhom `dong` quanh truc (p, a) tung `buoc` do tu 0 ra hai phia, dung o goc dau tien
    co cap (dong, tinh) giao > nguong mm3. Tra (lo, hi, cham_lo, cham_hi): lo/hi = goc TU DO xa
    nhat (do, chieu tay phai quanh a), cham_* = [ten dong, ten tinh] o buoc bi chan (None neu toi gioi)."""
    def cham(phi):
        M = xoay(p, a, phi)
        for t1, s0 in dong.items():
            s1 = s0.copy()
            s1.transformShape(M)
            for t2, s2 in tinh.items():
                if giao(s1, s2) > nguong:
                    return [t1, t2]
        return None

    c0 = cham(0)
    if c0:
        raise RuntimeError('tu the base da va cham: %s' % c0)
    ra = []
    for dau in (-1, 1):
        g, vc = 0, None
        while abs(g + dau * buoc) <= gioi:
            vc = cham(g + dau * buoc)
            if vc:
                break
            g += dau * buoc
        ra.append((g, vc))
    return ra[0][0], ra[1][0], ra[0][1], ra[1][1]
