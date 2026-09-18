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
    assert gan(ts.Z_KHOP_1, 77.2) and gan(ts.Z_DE, 31.7) and gan(ts.DE_CHAN, 31.7)
    assert gan(ts.THO_DK, 350.0) and gan(ts.THO_DAY, 40.0)
    # do lai tu CAD cua kit 18/09/2026 (canhtay_moi/script/do_bang_dh.py)
    assert gan(ts.DAI_DOT_23, 101.99) and gan(ts.DAI_DOT_34, 130.51) and gan(ts.A3, 10.81)
    assert gan(ts.D2, 15.5) and gan(ts.A7, 24.0)
    assert gan(ts.NUA_KHE_RONG, 26.8) and gan(ts.NAP_X, 16.5) and gan(ts.LUNG_X, -21.25)
    assert gan(ts.U_NAP_X, 26.8) and gan(ts.U_LUNG_X, -26.8)   # 2 chu U BANG CA DO SAU
    assert gan(ts.COI_CAO, 10.3)
    assert gan(ts.X_MAT_SERVO_5, 31.25) and gan(ts.X_TREO_5, 23) and gan(ts.TREO_CAO, 48.5)
    assert gan(ts.P1X, 27.189, 1e-3) and gan(ts.MA_DX, 52.8108, 1e-3)
    assert gan(ts.KIM_LUI, 80) and gan(ts.KIM_TAI, 53.25) and gan(ts.D10, 168.0)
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
    assert gan(bb.XMin, -12.5) and gan(bb.XMax, 212.5) and gan(bb.YMin, -12.5) and gan(bb.YMax, 12.5)
    assert gan(bb.ZMin, -1) and gan(bb.ZMax, 1)
    assert 9800 < c.Volume < 11300                           # 200*25*2 + pi*12.5^2*2 - lo
    assert so_lo(c, ts.LO_TAM_R) >= 2 and so_lo(c, ts.LO_R) >= 8 + 17   # 2 cum horn + 17 lo giua
    c2 = ct.canh(27.5, rong=26, bo_dau=False, lo_giua=False)  # canh U de servo 1
    assert gan(c2.BoundBox.XMin, 0) and gan(c2.BoundBox.XMax, 27.5 + 13)


def test_tam():
    t = ct.tam(55, 30, lo_xy=((-20, 0), (20, 0)))
    assert t.isValid() and gan(t.BoundBox.XLength, 55) and gan(t.BoundBox.ZLength, 2)
    assert so_lo(t, ts.LO_R) >= 2


def test_de():
    """Thot go tron: MAT TREN tai z = 0 (= mat lap de robot), than chim xuong -THO_DAY."""
    t = ct.tho_go()
    assert t.isValid() and len(t.Solids) == 1
    bb = t.BoundBox
    assert gan(bb.ZMin, -ts.THO_DAY) and gan(bb.ZMax, 0)
    assert gan(bb.XLength, ts.THO_DK) and gan(bb.YLength, ts.THO_DK)
    assert gan(t.Volume, math.pi * (ts.THO_DK / 2) ** 2 * ts.THO_DAY, 1e-3)
    assert not hasattr(ct, 'cot_nhom') and not hasattr(ct, 'mica')


def test_bac_dan_va_u_rong():
    b = ct.bac_dan()
    assert b.isValid() and gan(b.BoundBox.ZMin, 0) and gan(b.BoundBox.ZMax, ts.BAC_DAN_H) and so_lo(b, ts.LO_R) >= 1
    u = ct.u_rong(200)
    assert u.isValid() and len(u.Solids) == 1
    bb = u.BoundBox
    assert gan(bb.XMax, 12.5) and gan(bb.XMin, -100) and gan(bb.ZMax, 27.8) and gan(bb.ZMin, -27.8) and gan(bb.YMax, 12.5)
    assert so_lo(u, ts.LO_TAM_R) >= 2                      # lo tam horn/bac dan tren 2 canh
    assert 12000 < u.Volume < 15000                        # 2 canh 98x25x2 + 2 nua dia + day 2x25x55.6 - lo
    c = ct.u_cup(200)
    assert c.isValid() and len(c.Solids) == 1
    bb = c.BoundBox
    assert gan(bb.XMax, -100) and gan(bb.XMin, -212.5) and gan(bb.ZMax, 27.8) and gan(bb.ZMin, -27.8) and gan(bb.YMax, 12.5)
    assert so_lo(c, ts.LO_R) >= 2 + 4                      # 2 lo tai servo tren nap + 4 lo day
    # cua so nap: khong co vat lieu giua (y=0), con ray hep 2 ben (10.5 < |y| < 12.5 voi ban 25)
    assert not c.isInside(App.Vector(-190, 0, ts.U_NAP_X), 1e-6, True)
    assert c.isInside(App.Vector(-190, 11.5, ts.U_NAP_X), 1e-6, True)
    assert c.isInside(App.Vector(-150, 0, ts.U_NAP_X), 1e-6, True)
    u6 = ct.u_6a()
    assert gan(u6.BoundBox.XMin, -22) and gan(u6.BoundBox.XMax, 12.5)
    # 4 lo bat tam treo tren day u_6a (x -22..-20): co vat lieu tai (y=0,z=0), khong co tai (y=8,z=8)
    assert u6.isInside(App.Vector(-21, 0, 0), 1e-6, True)
    assert not u6.isInside(App.Vector(-21, 8, 8), 1e-6, True)


def test_cup_2_va_treo_5():
    c2 = ct.cup_2()
    bb = c2.BoundBox
    assert gan(bb.XMin, -22.25) and gan(bb.XMax, 17.5) and gan(bb.YMin, -18) and gan(bb.YMax, 38) and gan(bb.ZMin, 3.5) and gan(bb.ZMax, 29.5)
    assert not c2.isInside(App.Vector(16.5, 10, 15.5), 1e-6, True)      # cua so nap (than servo lo qua)
    assert so_lo(c2, ts.LO_R) >= 2
    t5 = ct.treo_5()
    assert t5.isValid() and len(t5.Solids) == 1
    bb = t5.BoundBox
    assert gan(bb.XMin, -24) and gan(bb.XMax, -22) and gan(bb.YMin, -36) and gan(bb.YMax, 12.5) and gan(bb.ZMin, -38) and gan(bb.ZMax, 18)
    assert not t5.isInside(App.Vector(-23, -25, -10), 1e-6, True)       # cua so cho than servo 5
    assert t5.isInside(App.Vector(-23, 0, 0), 1e-6, True)               # phan tren van dac
    assert so_lo(t5, ts.LO_R) >= 2 + 4                                  # 2 lo tai servo + 4 lo bat day u_6a
    c = ct.coi()
    assert gan(c.BoundBox.ZLength, ts.COI_CAO) and so_lo(c, ts.LO_R) >= 1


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


def test_de_kim_tru_do_chot():
    d = ct.de_kim()
    assert d.isValid() and len(d.Solids) == 1
    bb = d.BoundBox
    assert gan(bb.XMin, -53.25) and gan(bb.XMax, 45) and gan(bb.YMin, -32) and gan(bb.YMax, 32) and gan(bb.ZMin, -15) and gan(bb.ZMax, 21)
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
    for ten, p in (('link_1', (0, 0, 77.2)),
                   ('link_4', (10.81, 0, 92.7)),
                   ('link_5', (10.81, -101.99, 92.7)),
                   ('link_6', (10.81, -232.5, 92.7)),
                   ('link_8', (10.81, -232.5, 68.7)),
                   ('link_9', (10.81, -232.5, 68.7)),
                   ('tool0', (10.81, -400.5, 68.7)),
                   ('finger_link', (23.81, -320.5, 59.7)),
                   ('finger_link_2', (-2.19, -320.5, 59.7)),
                   ('thanh_link_1', (38.81, -314.5, 59.7)),
                   ('thanh_link_2', (-17.19, -314.5, 59.7)),
                   ('ngon_link_1', (36.4885, -347.689, 59.7)),
                   ('ngon_link_2', (-14.8685, -347.689, 59.7))):
        assert gan_v(g(ten).Base, p, 1e-3), (ten, g(ten).Base, p)
    # truc z cua link_4 = X the gioi (truc khop 2); z cua link_9 = -Y (truc khop 5); z cua finger_link = +Z
    assert gan_v(g('link_4').Rotation.multVec(App.Vector(0, 0, 1)), (1, 0, 0))
    assert gan_v(g('link_9').Rotation.multVec(App.Vector(0, 0, 1)), (0, -1, 0))
    assert gan_v(g('finger_link').Rotation.multVec(App.Vector(0, 0, 1)), (0, 0, 1))
    # mat truc ra cac servo dung vi tri (trung ct_servo_* trong URDF, x1000)
    # motor 3, 4 LAP NGUOC (do tren robot that) -> mat truc o phia x = A3 - SV_CAO/2,
    # trong khi motor 2 van o phia A3 + SV_CAO/2
    for ten, p in (('servo_1', (0, 0, 77.2)),
                   ('servo_2', (31.06, 0, 92.7)),
                   ('servo_3', (-9.44, -101.99, 92.7)),
                   ('servo_4', (-9.44, -232.5, 92.7)),
                   ('servo_5', (10.81, -263.75, 68.7)),
                   ('servo_6', (23.81, -320.5, 54.2))):
        assert gan_v(g(ten).Base, p, 1e-6), (ten, g(ten).Base)
    # servo 2 nam ngang: truc ra +X, chieu dai -Y; servo 5: truc ra -Y, chieu dai +X; servo 6: truc len
    assert gan_v(g('servo_2').Rotation.multVec(App.Vector(0, 0, 1)), (1, 0, 0)) and gan_v(g('servo_2').Rotation.multVec(App.Vector(1, 0, 0)), (0, -1, 0))
    assert gan_v(g('servo_5').Rotation.multVec(App.Vector(0, 0, 1)), (0, -1, 0)) and gan_v(g('servo_5').Rotation.multVec(App.Vector(1, 0, 0)), (1, 0, 0))
    assert gan_v(g('servo_6').Rotation.multVec(App.Vector(0, 0, 1)), (0, 0, 1))
    # Bac dan trang nam NGOAI canh U rong, doi dien horn. Moc tinh tu mat phang tay (x = A3 = 21):
    #   motor 2 lap thuan -> bac dan phia -X: XMax <= 21 - 27.8 = -6.8
    #   motor 3, 4 LAP NGUOC -> bac dan phia +X: XMin >= 21 + 27.8 = 48.8
    for ten in ('bac_dan_2',):
        s = ob[ten].Shape.copy(); s.Placement = ob[ten].getGlobalPlacement()
        assert s.BoundBox.XMax <= ts.A3 - 27.8 + 1e-6, (ten, s.BoundBox.XMax)
    for ten in ('bac_dan_3', 'bac_dan_4'):
        s = ob[ten].Shape.copy(); s.Placement = ob[ten].getGlobalPlacement()
        assert s.BoundBox.XMin >= ts.A3 + 27.8 - 1e-6, (ten, s.BoundBox.XMin)
    # A7 = 0 (CAD): servo 5 KHONG con nam duoi servo 4 - hai than cung do cao, chong nhau theo Y
    s5 = ob['servo_5'].Shape.copy(); s5.Placement = ob['servo_5'].getGlobalPlacement()
    s4 = ob['servo_4'].Shape.copy(); s4.Placement = ob['servo_4'].getGlobalPlacement()
    assert s5.BoundBox.ZMax <= s4.BoundBox.ZMin + 1e-6, (s5.BoundBox.ZMax, s4.BoundBox.ZMin)
    assert min(s5.BoundBox.YMax, s4.BoundBox.YMax) - max(s5.BoundBox.YMin, s4.BoundBox.YMin) > 15
    App.closeDocument(doc.Name)


def test_lap_rap_goc_khop_qua_spreadsheet():
    doc, ob = _tai_lieu_lap_rap()
    sheet = doc.getObject('goc_khop')
    sheet.set('q1', '90'); sheet.set('q6', '57'); doc.recompute()
    assert gan_v(ob['tool0'].getGlobalPlacement().Base, (400.5, 10.81, 68.7), 1e-6)  # Rz(90): (10.81,-400.5) -> (400.5,10.81)
    # thanh ngon giu nguyen huong so voi khung_kim (frame G, con cua tool0; ngon_link dung frame G chu khong phai tool0
    # nhu URDF) -> hinh binh hanh: quay finger +q6 roi ngon -q6 = khong doi huong
    R1 = ob['khung_kim'].getGlobalPlacement().Rotation
    for ten in ('ngon_link_1', 'ngon_link_2'):
        Rn = ob[ten].getGlobalPlacement().Rotation
        assert abs((R1.inverted() * Rn).Angle) < 1e-9, ten
    # P1' = B1 + 30(cos82, sin82) trong G; sau q1=90: G x -> +X the gioi, y -> +Y
    p = ob['ngon_link_1'].getGlobalPlacement().Base
    assert gan_v(p, (324.6752, 53.518, 59.7), 1e-3), p
    # dau xa thanh theo trung chot P2 tren thanh ngon
    p2_theo = ob['thanh_link_1'].getGlobalPlacement().multVec(App.Vector(ts.P1X, ts.P1Y, 0))
    p2_ngon = ob['ngon_link_1'].getGlobalPlacement().multVec(App.Vector(ts.THEO_DX, ts.THEO_DY, 0))
    assert gan_v(p2_theo, (p2_ngon.x, p2_ngon.y, p2_ngon.z), 1e-6)
    sheet.set('q1', '0'); sheet.set('q6', '0'); doc.recompute()
    App.closeDocument(doc.Name)


def test_lap_rap_khong_chi_tiet_nao_duoi_day_thot():
    """Khong chi tiet nao chui xuong duoi DAY thot go (z = -THO_DAY). Goc z = 0 = MAT TREN thot go."""
    doc, ob = _tai_lieu_lap_rap()
    for o in doc.Objects:
        if o.TypeId == 'Part::Feature':
            # o.Shape da mang Placement cuc bo -> thay bang Placement toan cuc (khong transformShape them lan nua)
            bb = o.Shape.copy()
            bb.Placement = o.getGlobalPlacement()
            assert bb.BoundBox.ZMin >= -ts.THO_DAY - 1e-6, (o.Name, bb.BoundBox.ZMin)
    App.closeDocument(doc.Name)


def test_xuat_step_va_stl():
    import shutil
    goc = os.path.join(os.getcwd(), 'cad', 'xuat', '_test')
    shutil.rmtree(goc, ignore_errors=True)
    xuat.xuat_step(os.path.join(goc, 'step'))
    for ten in ('servo', 'horn', 'bac_dan', 'u_rong_200', 'u_cup_200', 'cup_2', 'treo_5', 'coi', 'de_kim',
                'banh_rang_tay_1', 'thanh_theo_1', 'ngon_thanh_1'):
        f = os.path.join(goc, 'step', ten + '.step')
        assert os.path.exists(f) and os.path.getsize(f) > 1000, f
    s = Part.Shape()
    s.read(os.path.join(goc, 'step', 'servo.step'))
    assert s.isValid() and 33000 < s.Volume < 33600
    doc, ob = _tai_lieu_lap_rap()
    xuat.xuat_stl_link(doc, ob, os.path.join(goc, 'stl'))
    import Mesh
    for link in ('base_link', 'link_1', 'link_4', 'link_6', 'tool0', 'finger_link', 'ngon_link_1', 'thanh_link_1'):
        f = os.path.join(goc, 'stl', link + '.stl')
        assert os.path.exists(f), f
        m = Mesh.Mesh(f)
        assert m.CountFacets > 100, (link, m.CountFacets)
    assert not os.path.exists(os.path.join(goc, 'stl', 'link_8.stl'))       # link rong -> khong xuat
    m4 = Mesh.Mesh(os.path.join(goc, 'stl', 'link_4.stl'))
    bb = m4.BoundBox                    # frame link_4: H-bracket dai DAI_DOT, canh U rong z +-25.75,
                                        # dinh oc tai nho tren nap U cup (z = U_NAP_X + 1 + 2 = 29.8)
    assert bb.XMin < -124 and bb.XMax > 12 and abs(bb.ZMax - 29.8) < 0.5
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
