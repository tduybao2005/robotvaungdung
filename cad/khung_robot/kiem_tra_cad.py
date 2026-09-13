"""
Kiem tra CAD khung robot. CHAY TU GOC REPO:  freecad.cmd cad/khung_robot/kiem_tra_cad.py
Ket thuc bang os._exit(0) neu dat, os._exit(1) neu that bai (FreeCADCmd khong truyen ma loi cua sys.exit).
Phai flush stdout/stderr truoc os._exit, neu khong se mat output (stdout bi buffer trong freecad.cmd).
"""
import os
import sys
import math
import traceback

sys.path.insert(0, os.path.join(os.getcwd(), 'cad', 'khung_robot'))
import FreeCAD as App
import Part
import thong_so as ts
import chi_tiet as ct


def gan(a, b, tol=1e-6):
    return abs(a - b) <= tol


def gan_v(v, xyz, tol=1e-6):
    return all(abs(a - b) <= tol for a, b in zip((v.x, v.y, v.z), xyz))


def so_lo(shape, r, tol=1e-3):
    """Dem mat tru co ban kinh r (moi lo xuyen = 1 mat tru; mat tru bi chia doi -> dem 0.5 moi mat)."""
    n = 0
    for f in shape.Faces:
        if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - r) < tol:
            n += 1
    return n


def test_thong_so_trung_xacro():
    assert gan(ts.Z_DE, 154.5) and gan(ts.Z_MICA, 149.5)
    assert gan(ts.NUA_KHE_5, 24.5) and gan(ts.NUA_KHE_6, 20.5)
    assert gan(ts.Z_SERVO_6, 150.0)
    # rot() dung quy uoc URDF: rpy=(0,-pi/2,0) dua z -> -x
    z_moi = ts.rot(0, -ts.PI2, 0).multVec(App.Vector(0, 0, 1))
    assert gan_v(z_moi, (-1, 0, 0))
    # dat() = placement URDF: (pi,-pi/2,0) dua x -> +z, z -> +x (servo 2)
    R = ts.rot(math.pi, -ts.PI2, 0)
    assert gan_v(R.multVec(App.Vector(1, 0, 0)), (0, 0, 1))
    assert gan_v(R.multVec(App.Vector(0, 0, 1)), (1, 0, 0))


def test_servo():
    s = ct.servo()
    assert s.isValid() and len(s.Solids) == 1
    bb = s.BoundBox
    assert gan(bb.XMin, -38) and gan(bb.XMax, 18)          # than -30..10, tai nho 8 moi dau
    assert gan(bb.YMin, -10) and gan(bb.YMax, 10)
    assert gan(bb.ZMin, -40.5) and gan(bb.ZMax, 3)         # boss cao 3 tren mat truc
    assert 33000 < s.Volume < 33600                          # 32400 + tai 800 + boss ~339 - 2 lo
    assert so_lo(s, ts.LO_R) >= 2                            # 2 lo tai


def test_horn_va_bac_dan():
    h = ct.horn()
    assert h.isValid() and gan(h.BoundBox.ZMin, 0) and gan(h.BoundBox.ZMax, 3.5)
    assert so_lo(h, ts.LO_TAM_R) >= 1 and so_lo(h, ts.LO_R) >= 4
    assert 400 < h.Volume < 780                              # dia 1099 - lom 355 - lo
    b = ct.bac_dan()
    assert b.isValid() and gan(b.BoundBox.XMax, 8) and so_lo(b, 4.0) >= 1


def test_oc():
    o = ct.oc()
    assert o.isValid() and gan(o.BoundBox.ZMax, 2) and gan(o.BoundBox.ZMin, -6)


def test_canh_200():
    c = ct.canh(200)
    assert c.isValid() and len(c.Solids) == 1
    bb = c.BoundBox
    assert gan(bb.XMin, -15) and gan(bb.XMax, 215) and gan(bb.YMin, -15) and gan(bb.YMax, 15)
    assert gan(bb.ZMin, -1) and gan(bb.ZMax, 1)
    assert 12500 < c.Volume < 13500                          # 200*30*2 + pi*15^2*2 - lo
    assert so_lo(c, ts.LO_TAM_R) >= 2 and so_lo(c, ts.LO_R) >= 8 + 17   # 2 cum horn + 17 lo giua
    c2 = ct.canh(27.5, rong=26, bo_dau=False, lo_giua=False)  # canh U de servo 1
    assert gan(c2.BoundBox.XMin, 0) and gan(c2.BoundBox.XMax, 27.5 + 13)


def test_tam():
    t = ct.tam(55, 30, lo_xy=((-20, 0), (20, 0)))
    assert t.isValid() and gan(t.BoundBox.XLength, 55) and gan(t.BoundBox.ZLength, 2)
    assert so_lo(t, ts.LO_R) >= 2


def test_de():
    c = ct.cot_nhom()
    assert c.isValid() and gan(c.BoundBox.ZMin, 0) and gan(c.BoundBox.ZMax, ts.Z_MICA)
    assert c.Volume < 20 * 20 * ts.Z_MICA * 0.85              # 4 ranh T da cat bot >15 %
    d = ct.de_vuong()
    assert gan(d.BoundBox.XLength, 120) and gan(d.BoundBox.ZLength, 3) and so_lo(d, ts.LO_R) >= 8
    m = ct.mica()
    assert gan(m.BoundBox.ZMin, ts.Z_MICA) and gan(m.BoundBox.ZMax, ts.Z_DE) and gan(m.BoundBox.YMin, -50)
    assert so_lo(ct.u_1_day(), ts.LO_R) >= 4
    k = ct.tam_kep(9.5)
    assert gan(k.BoundBox.ZLength, 9.5) and so_lo(k, ts.LO_R) >= 2


def test_banh_rang_va_chot():
    g = ct.banh_rang()
    assert g.isValid() and len(g.Solids) == 1
    assert gan(g.BoundBox.ZMin, 0) and gan(g.BoundBox.ZMax, 4)
    assert 14.4 < g.BoundBox.XMax < 14.6 and so_lo(g, 2.0) >= 1
    # rang: the tich giua dia chan (r11.5) va dia dinh (r14.5)
    assert math.pi * 11.5**2 * 4 * 0.97 < g.Volume < math.pi * 14.5**2 * 4
    g2 = ct.banh_rang(pha_deg=11.25)
    assert gan(g2.Volume, g.Volume, 1e-3)
    c = ct.chot()
    assert gan(c.BoundBox.ZMin, -4) and gan(c.BoundBox.ZMax, 10)


def test_ngon_kim():
    n1, n2 = ct.ngon_kim(1), ct.ngon_kim(-1)
    for n in (n1, n2):
        assert n.isValid() and len(n.Solids) == 1
        assert gan(n.BoundBox.ZMin, -3) and gan(n.BoundBox.ZMax, 3)
        assert gan(n.BoundBox.XMin, -3) and 45.5 < n.BoundBox.XMax < 46.5     # goc bo r3 toi dau ngon x=46
        assert so_lo(n, 2.0) >= 1                                                # lo chot
    # ngon 1 (phia=+1) nam phia -y, ngon 2 phia +y; doi xung qua y=0
    assert n1.BoundBox.YMin < -8 and n1.BoundBox.YMax < 3.1
    assert n2.BoundBox.YMax > 8 and n2.BoundBox.YMin > -3.1
    assert gan(n1.Volume, n2.Volume, 1e-3)


def test_but_va_de_kim():
    b = ct.but()
    assert b.isValid() and gan(b.BoundBox.ZMax, 0) and gan(b.BoundBox.ZMin, -140)
    assert gan(b.BoundBox.XMax, 4)
    d = ct.de_kim()
    assert gan(d.BoundBox.ZLength, 2) and gan(d.BoundBox.YLength, 56) and so_lo(d, 2.0) >= 2


def chay_tat_ca():
    ok = True
    for ten, ham in sorted(globals().items()):
        if ten.startswith('test_') and callable(ham):
            try:
                ham()
                print('OK   ', ten)
            except Exception:
                ok = False
                print('FAIL ', ten)
                traceback.print_exc()
    print('TAT CA TEST DAT.' if ok else 'CO TEST THAT BAI.')
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0 if ok else 1)


chay_tat_ca()
