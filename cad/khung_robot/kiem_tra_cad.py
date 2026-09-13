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
import lap_rap
import xuat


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
    assert gan(ts.D2, 15.5) and gan(ts.A7, -2)
    assert gan(ts.NUA_KHE_RONG, 24.75) and gan(ts.NAP_X, 16.5) and gan(ts.LUNG_X, -21.25)
    assert gan(ts.X_MAT_SERVO_5, 62.5) and gan(ts.X_NAP_5, 58.75)
    assert gan(ts.P1X, 27.189, 1e-3) and gan(ts.MA_DX, 52.811, 1e-3)
    # rot() dung quy uoc URDF: rpy=(0,-pi/2,0) dua z -> -x
    z_moi = ts.rot(0, -ts.PI2, 0).multVec(App.Vector(0, 0, 1))
    assert gan_v(z_moi, (-1, 0, 0))
    # dat() = placement URDF: (pi,-pi/2,0) dua x -> +z, z -> +x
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
    assert b.isValid() and gan(b.BoundBox.XMax, 8) and gan(b.BoundBox.ZMax, ts.BAC_DAN_H) and so_lo(b, ts.LO_R) >= 1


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


def test_bac_dan_va_u_rong():
    b = ct.bac_dan()
    assert b.isValid() and gan(b.BoundBox.ZMin, 0) and gan(b.BoundBox.ZMax, ts.BAC_DAN_H) and so_lo(b, ts.LO_R) >= 1
    u = ct.u_rong(200)
    assert u.isValid() and len(u.Solids) == 1
    bb = u.BoundBox
    assert gan(bb.XMax, 15) and gan(bb.XMin, -100) and gan(bb.ZMax, 25.75) and gan(bb.ZMin, -25.75) and gan(bb.YMax, 15)
    assert so_lo(u, ts.LO_TAM_R) >= 2                      # lo tam horn/bac dan tren 2 canh
    assert 15000 < u.Volume < 19000                        # 2 canh 98x30x2 + 2 nua dia + day 2x30x51.5 - lo
    c = ct.u_cup(200)
    assert c.isValid() and len(c.Solids) == 1
    bb = c.BoundBox
    assert gan(bb.XMax, -100) and gan(bb.XMin, -218) and gan(bb.ZMax, 17.5) and gan(bb.ZMin, -22.25) and gan(bb.YMax, 12)
    assert so_lo(c, ts.LO_R) >= 2 + 4                      # 2 lo tai servo tren nap + 4 lo day
    # cua so nap: khong co vat lieu tai (x=-190, y=0, z=16.5)
    assert not c.isInside(App.Vector(-190, 0, 16.5), 1e-6, True)
    assert c.isInside(App.Vector(-150, 0, 16.5), 1e-6, True)
    u6 = ct.u_6a()
    assert gan(u6.BoundBox.XMin, -22) and gan(u6.BoundBox.XMax, 15)


def test_cup_2_va_cup_5():
    c2 = ct.cup_2()
    bb = c2.BoundBox
    assert gan(bb.XMin, -22.25) and gan(bb.XMax, 17.5) and gan(bb.YMin, -18) and gan(bb.YMax, 38) and gan(bb.ZMin, 3.5) and gan(bb.ZMax, 29.5)
    assert not c2.isInside(App.Vector(16.5, 10, 15.5), 1e-6, True)      # cua so nap (than servo lo qua)
    assert so_lo(c2, ts.LO_R) >= 2
    c5 = ct.cup_5()
    bb = c5.BoundBox
    assert gan(bb.XMin, -59.75) and gan(bb.XMax, -22) and gan(bb.YMin, -10) and gan(bb.YMax, 14) and gan(bb.ZMin, -38) and gan(bb.ZMax, 18)
    assert not c5.isInside(App.Vector(-58.75, 2, -10), 1e-6, True)      # cua so nap
    assert so_lo(c5, ts.LO_R) >= 2


def test_banh_rang_tay_thanh_theo_ngon_thanh():
    g = ct.banh_rang_tay(1)
    assert g.isValid() and len(g.Solids) == 1 and gan(g.BoundBox.ZMin, 0) and gan(g.BoundBox.ZMax, 4)
    assert so_lo(g, 2.0) >= 1 and so_lo(g, 1.5) >= 1            # lo tam + lo chot P1
    # dau tay quay tai P1 = (27.189, 12.679): co vat lieu tai P1 + 2 mm huong tay
    assert g.isInside(App.Vector(ts.P1X * 0.9, ts.P1Y * 0.9, 2), 1e-6, True)
    assert gan(ct.banh_rang_tay(-1).Volume, g.Volume, 1e-3)
    t = ct.thanh_theo(1)
    assert gan(t.BoundBox.ZMin, 4) and gan(t.BoundBox.ZMax, 6) and so_lo(t, 1.5) >= 2
    n = ct.ngon_thanh(1)
    assert n.isValid() and len(n.Solids) == 1
    bb = n.BoundBox
    assert gan(bb.ZMin, 2) and gan(bb.ZMax, 16)                                       # ma kep z 2..16
    assert abs(bb.XMax - (ts.MA_DX + ts.MA_X / 2)) < 1e-6                             # dau ma kep
    assert abs(bb.YMin - (-ts.MA_DY - ts.MA_Y / 2)) < 1e-6                            # phia=+1: ngon o phia -y (vao trong)
    assert so_lo(n, 1.5) >= 2                                                         # lo P1, P2
    assert n.isInside(App.Vector(ts.THEO_DX / 2, ts.THEO_DY / 2, 7), 1e-6, True)      # tai noi P1 -> P2 co vat lieu
    n2 = ct.ngon_thanh(-1)
    assert abs(n2.BoundBox.YMax - (ts.MA_DY + ts.MA_Y / 2)) < 1e-6 and gan(n2.Volume, n.Volume, 1e-3)


def test_but_de_kim_tru_do_chot():
    b = ct.but()
    assert gan(b.BoundBox.ZMax, 0) and gan(b.BoundBox.ZMin, -126) and gan(b.BoundBox.XMax, 4)
    d = ct.de_kim()
    assert d.isValid() and len(d.Solids) == 1
    bb = d.BoundBox
    assert gan(bb.XMin, -27) and gan(bb.XMax, 45) and gan(bb.YMin, -32) and gan(bb.YMax, 32) and gan(bb.ZMin, -15) and gan(bb.ZMax, 21)
    assert so_lo(d, 2.0) >= 2 and so_lo(d, 1.5) >= 2 and so_lo(d, ts.LO_R) >= 4     # lo B1/B1', lo B2/B2', 4 lo horn 5 tren tai
    assert gan(ct.tru_do().BoundBox.ZLength, 8.25)
    c = ct.chot()
    assert gan(c.BoundBox.ZLength, 10) and gan(c.BoundBox.XMax, 1.5)


def _tai_lieu_lap_rap():
    doc = App.newDocument('kiem_tra_lap_rap')
    ob = lap_rap.dung_tai_lieu(doc)
    doc.recompute()
    return doc, ob


def test_lap_rap_vi_tri_khop_tai_home():
    doc, ob = _tai_lieu_lap_rap()
    g = lambda ten: ob[ten].getGlobalPlacement()
    assert gan_v(g('link_1').Base, (0, 0, 200))
    assert gan_v(g('link_4').Base, (0, 0, 300))
    assert gan_v(g('link_5').Base, (0, -200, 300))
    assert gan_v(g('link_6').Base, (0, -400, 300))
    assert gan_v(g('link_9').Base, (0, -400, 200))
    assert gan_v(g('tool0').Base, (0, -600, 200))
    assert gan_v(g('finger_link').Base, (13, -550, 200))
    assert gan_v(g('finger_link_2').Base, (-13, -550, 200))
    # truc z cua link_4 = X the gioi (truc khop 2); z cua link_9 = -Y (truc khop 5); z cua finger_link = +Z
    assert gan_v(g('link_4').Rotation.multVec(App.Vector(0, 0, 1)), (1, 0, 0))
    assert gan_v(g('link_9').Rotation.multVec(App.Vector(0, 0, 1)), (0, -1, 0))
    assert gan_v(g('finger_link').Rotation.multVec(App.Vector(0, 0, 1)), (0, 0, 1))
    # mat truc ra cac servo dung vi tri (trung ct_servo_* trong URDF, x1000)
    assert gan_v(g('servo_1').Base, (0, 0, 200))
    assert gan_v(g('servo_2').Base, (20.25, 0, 300))
    assert gan_v(g('servo_3').Base, (20.25, -200, 300))
    assert gan_v(g('servo_5').Base, (0, -400, 200))
    assert gan_v(g('servo_6').Base, (13, -550, 185))
    App.closeDocument(doc.Name)


def test_lap_rap_goc_khop_qua_spreadsheet():
    doc, ob = _tai_lieu_lap_rap()
    sheet = doc.getObject('goc_khop')
    sheet.set('q1', '90')
    sheet.set('q6', '57')
    doc.recompute()
    assert gan_v(ob['tool0'].getGlobalPlacement().Base, (600, 0, 200), 1e-6)     # Rz(90): (0,-600) -> (600,0)
    r1 = ob['finger_link'].Placement.Rotation
    r2 = ob['finger_link_2'].Placement.Rotation
    assert gan(abs(r1.Angle), math.radians(57), 1e-9) and gan(abs(r2.Angle), math.radians(57), 1e-9)
    # ngon 1 quay +57 quanh z_F (x_F -> phia +y), ngon 2 quay -57 (x_F -> phia -y): mo doi xung
    assert r1.multVec(App.Vector(1, 0, 0)).y > 0.8 and r2.multVec(App.Vector(1, 0, 0)).y < -0.8
    sheet.set('q1', '0'); sheet.set('q6', '0'); doc.recompute()
    App.closeDocument(doc.Name)


def test_lap_rap_khong_chi_tiet_nao_duoi_mat_ban():
    doc, ob = _tai_lieu_lap_rap()
    for o in doc.Objects:
        if o.TypeId == 'Part::Feature':
            # o.Shape da mang Placement cuc bo -> thay bang Placement toan cuc (khong transformShape them lan nua)
            bb = o.Shape.copy()
            bb.Placement = o.getGlobalPlacement()
            assert bb.BoundBox.ZMin >= -1e-6, (o.Name, bb.BoundBox.ZMin)
    App.closeDocument(doc.Name)


def test_xuat_step_va_stl():
    import shutil
    goc = os.path.join(os.getcwd(), 'cad', 'xuat', '_test')
    shutil.rmtree(goc, ignore_errors=True)
    xuat.xuat_step(os.path.join(goc, 'step'))
    for ten in ('servo', 'horn', 'canh_200', 'banh_rang', 'ngon_kim_1', 'but', 'de_vuong'):
        f = os.path.join(goc, 'step', ten + '.step')
        assert os.path.exists(f) and os.path.getsize(f) > 1000, f
    s = Part.Shape()
    s.read(os.path.join(goc, 'step', 'servo.step'))
    assert s.isValid() and 33000 < s.Volume < 33600
    doc, ob = _tai_lieu_lap_rap()
    xuat.xuat_stl_link(doc, ob, os.path.join(goc, 'stl'))
    import Mesh
    for link in ('base_link', 'link_4', 'finger_link', 'tool0'):
        f = os.path.join(goc, 'stl', link + '.stl')
        assert os.path.exists(f), f
        m = Mesh.Mesh(f)
        assert m.CountFacets > 100, (link, m.CountFacets)
    m4 = Mesh.Mesh(os.path.join(goc, 'stl', 'link_4.stl'))
    bb = m4.BoundBox                    # frame link_4: canh chay x 0..-200 (+-15), z +-24.5
    assert bb.XMin < -210 and bb.XMax > 10 and abs(bb.ZMax - ts.NUA_KHE_4 - 1) < 0.5
    App.closeDocument(doc.Name)
    shutil.rmtree(goc, ignore_errors=True)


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
