"""
Lap rap khung robot v4 theo chuoi DH bang cay App::Part long nhau.
  khop_i_goc : container offset co dinh cua hang DH (Rx(alpha).Tx(a).Tz(d))  [giong <origin> cua joint URDF]
  link_i     : container quay Rz(q_i), goc lay tu Spreadsheet goc_khop (alias q1..q6, don vi do)
Chi tiet ben trong link dat bang (xyz mm, rpy rad) TRUNG voi canhtay.urdf.xacro (x1000), tru gripper dung frame G
(khung_kim: goc = giua 2 banh rang = tool0 + (KIM_CAO, 0, -KIM_LUI), x_G = huong dau but, z_G = len).
Gripper hinh binh hanh: finger_link (q6) -> khop_ngon_1_goc (tai P1) -> ngon_link_1 (goc = q6_guong = -q6);
tool0/khung_kim -> khop_theo_1_goc (tai B2) -> thanh_link_1 (goc = q6); phia 2 doi dau (mimic nhu URDF).
CHAY TU GOC REPO: KHUNG_MAIN=1 freecad.cmd cad/khung_robot/lap_rap.py  -> luu cad/khung_robot.FCStd
(freecad.cmd dat __name__ = ten file, khong phai '__main__', nen dung bien moi truong KHUNG_MAIN de goi main()).
"""
import os
import sys
import math

sys.path.insert(0, os.path.join(os.getcwd(), 'cad', 'khung_robot'))
import FreeCAD as App
import thong_so as ts
import chi_tiet as ct

PI2 = ts.PI2
MAU = {'den': (0.12, 0.12, 0.12), 'den_nham': (0.2, 0.2, 0.2), 'bac': (0.8, 0.8, 0.82), 'trang': (0.92, 0.92, 0.92),
       'go': (0.72, 0.52, 0.30), 'xanh': (0.15, 0.35, 0.9), 'vang': (0.9, 0.8, 0.2)}


def container(doc, cha, ten, placement=None):
    p = doc.addObject('App::Part', ten)
    p.Placement = placement or App.Placement()
    if cha is not None:
        cha.addObject(p)
    return p


def chi_tiet_vao(doc, cha, ten, shape, xyz=(0, 0, 0), rpy=(0, 0, 0), mau='den'):
    o = doc.addObject('Part::Feature', ten)
    o.Shape = shape
    o.Placement = ts.dat(xyz, rpy)
    cha.addObject(o)
    if App.GuiUp:
        o.ViewObject.ShapeColor = MAU[mau]
    return o


def bang_goc(doc):
    """Spreadsheet goc_khop: A = ten, B = goc (do), alias q1..q6 + q6_guong = -q6."""
    s = doc.addObject('Spreadsheet::Sheet', 'goc_khop')
    for i in range(1, 7):
        s.set(f'A{i}', f'q{i}')
        s.set(f'B{i}', '0')
        s.setAlias(f'B{i}', f'q{i}')
    s.set('A7', 'q6_guong')
    s.set('B7', '=-q6')
    s.setAlias('B7', 'q6_guong')
    return s


def khop_quay(doc, cha, ten_goc, ten_link, xyz, rpy, alias):
    """Tao cap container (offset co dinh, quay Rz(q)); goc quay = goc_khop.<alias> (do)."""
    goc = container(doc, cha, ten_goc, ts.dat(xyz, rpy))
    link = container(doc, goc, ten_link, App.Placement(App.Vector(), App.Rotation(App.Vector(0, 0, 1), 0)))
    link.setExpression('Placement.Rotation.Angle', f'goc_khop.{alias} * 1 deg')
    return goc, link


def dung_tai_lieu(doc):
    ob = {}
    bang_goc(doc)
    # ---------- base_link ----------
    base = container(doc, None, 'base_link')
    ob['base_link'] = base
    chi_tiet_vao(doc, base, 'tho_go', ct.tho_go(), mau='go')
    chi_tiet_vao(doc, base, 'chan_de', ct.chan_de(), (0, 0, ts.DE_CHAN / 2), mau='bac')
    chi_tiet_vao(doc, base, 'de_vuong', ct.de_vuong(), (0, 0, ts.Z_DE + ts.DE_DAY / 2))
    g = ts.DE_CANH / 2 - 10
    for i, (x, y) in enumerate(((g, g), (-g, g), (g, -g), (-g, -g)), 1):
        chi_tiet_vao(doc, base, f'oc_de_{i}', ct.oc(), (x, y, ts.Z_DE + ts.DE_DAY), mau='bac')
    z_u = ts.Z_DE + ts.DE_DAY
    chi_tiet_vao(doc, base, 'u_1_day', ct.u_1_day(), (0, -ts.SV_LECH, z_u + ts.TAM_DAY / 2), (0, 0, PI2))
    dai_u1 = ts.SV_CAO - 13
    chi_tiet_vao(doc, base, 'u_1_canh_1', ct.canh(dai_u1, 26, bo_dau=False, lo_giua=False),
                 (0, -ts.SV_LECH - ts.SV_DAI / 2 - 1, z_u + ts.TAM_DAY), (0, -PI2, PI2))
    chi_tiet_vao(doc, base, 'u_1_canh_2', ct.canh(dai_u1, 26, bo_dau=False, lo_giua=False),
                 (0, -ts.SV_LECH + ts.SV_DAI / 2 + 1, z_u + ts.TAM_DAY), (0, -PI2, -PI2))
    # servo 1 XOAY DOC: than 40 mm nam doc Y (khong con doc X), dau motor van huong len +Z
    ob['servo_1'] = chi_tiet_vao(doc, base, 'servo_1', ct.servo(), (0, 0, ts.Z_KHOP_1), (0, 0, PI2))
    # ---------- khop 1 -> link_1: horn 1 + cup servo 2 + servo 2 nam ngang ----------
    _, l1 = khop_quay(doc, base, 'khop_1_goc', 'link_1', (0, 0, ts.Z_KHOP_1), (0, 0, 0), 'q1')
    ob['link_1'] = l1
    chi_tiet_vao(doc, l1, 'horn_1', ct.horn(), mau='bac')
    chi_tiet_vao(doc, l1, 'cup_2', ct.cup_2(), (ts.A3, 0, 0))
    chi_tiet_vao(doc, l1, 'oc_tai_2a', ct.oc(), (ts.A3 + ts.NAP_X + 1, 34, ts.D2), (0, PI2, 0), mau='bac')
    chi_tiet_vao(doc, l1, 'oc_tai_2b', ct.oc(), (ts.A3 + ts.NAP_X + 1, -14, ts.D2), (0, PI2, 0), mau='bac')
    # servo 2: truc ra +x (X), chieu dai -y (than Y -10..30), rong theo z; mat truc tai x = SV_CAO/2
    ob['servo_2'] = chi_tiet_vao(doc, l1, 'servo_2', ct.servo(), (ts.A3 + ts.SV_CAO / 2, 0, ts.D2), (-PI2, 0, -PI2))
    # ---------- fix_2 (d2), fix_3, khop 2 -> link_4 (H-bracket) ----------
    f2 = container(doc, l1, 'fix_2', ts.dat((0, 0, ts.D2)))
    f3 = container(doc, f2, 'fix_3', ts.dat((ts.A3, 0, 0), (0, 0, PI2)))
    _, l4 = khop_quay(doc, f3, 'khop_2_goc', 'link_4', (0, 0, 0), (PI2, 0, 0), 'q2')
    ob['link_4'] = l4
    _h_bracket(doc, l4, ob, 4, 'servo_3', ts.DAI_DOT_23, lat_cha=False, lat_con=True)
    # ---------- khop 3 -> link_5 (H-bracket) ----------
    _, l5 = khop_quay(doc, l4, 'khop_3_goc', 'link_5', (-ts.DAI_DOT_23, 0, 0), (0, 0, 0), 'q3')
    ob['link_5'] = l5
    _h_bracket(doc, l5, ob, 5, 'servo_4', ts.DAI_DOT_34, lat_cha=True, lat_con=True)
    # ---------- khop 4 -> link_6: horn 4 + bac dan + U rong ngan + tam treo + servo 5 treo NGAY DUOI servo 4 ----------
    _, l6 = khop_quay(doc, l5, 'khop_4_goc', 'link_6', (-ts.DAI_DOT_34, 0, 0), (0, 0, 0), 'q4')
    ob['link_6'] = l6
    chi_tiet_vao(doc, l6, 'horn_4', ct.horn(), (0, 0, -ts.SV_CAO / 2), (math.pi, 0, 0), mau='bac')
    _bac_dan_vao(doc, l6, ob, 4, dao=True)
    chi_tiet_vao(doc, l6, 'u_6a', ct.u_6a())
    chi_tiet_vao(doc, l6, 'treo_5', ct.treo_5())
    x_treo = -ts.X_TREO_5 - ts.TAM_DAY / 2                      # -24: mat truoc tam treo
    for i, (y, z) in enumerate(((8, 8), (8, -8), (-8, 8), (-8, -8)), 1):
        chi_tiet_vao(doc, l6, f'oc_treo_{i}', ct.oc(), (x_treo, y, z), (0, -PI2, 0), mau='bac')
    x_oc_tai = x_treo - ts.TAI_DAY                              # -26.5: mat truoc tai servo 5
    chi_tiet_vao(doc, l6, 'oc_tai_5a', ct.oc(), (x_oc_tai, -ts.A7, -34), (0, -PI2, 0), mau='bac')
    chi_tiet_vao(doc, l6, 'oc_tai_5b', ct.oc(), (x_oc_tai, -ts.A7, 14), (0, -PI2, 0), mau='bac')
    # servo 5: rpy (0,-pi/2,0) -> z_servo = -x link (truc ra = -Y), x_servo = +z link (chieu dai = X, than X -30..10);
    # treo duoi servo 4, tai servo ap mat truoc tam treo
    ob['servo_5'] = chi_tiet_vao(doc, l6, 'servo_5', ct.servo(), (-ts.X_MAT_SERVO_5, -ts.A7, 0), (0, -PI2, 0))
    # ---------- fix_7, fix_8 (a7), khop 5 -> link_9 (horn 5), tool0 ----------
    f7 = container(doc, l6, 'fix_7', ts.dat((0, 0, 0), (0, 0, -PI2)))
    l8 = container(doc, f7, 'link_8', ts.dat((ts.A7, 0, 0)))
    ob['link_8'] = l8
    _, l9 = khop_quay(doc, l8, 'khop_5_goc', 'link_9', (0, 0, 0), (PI2, 0, 0), 'q5')
    ob['link_9'] = l9
    chi_tiet_vao(doc, l9, 'horn_5', ct.horn(), (0, 0, ts.Z_HORN_5), mau='bac')
    t0 = container(doc, l9, 'tool0', ts.dat((0, 0, ts.D10)))
    ob['tool0'] = t0
    _gripper(doc, t0, ob)
    return ob


def _bac_dan_vao(doc, link, ob, so, dao=False):
    """Bac dan trang + oc o phia doi dien horn, nam NGOAI canh U rong.
    dao=True (motor lap nguoc): bac dan sang phia +z, horn sang -z."""
    dau = -1.0 if dao else 1.0
    z = dau * (-ts.NUA_KHE_RONG - ts.TAM_DAY / 2 - ts.BAC_DAN_H)
    rpy = (0, 0, 0) if dao else (math.pi, 0, 0)
    ob[f'bac_dan_{so}'] = chi_tiet_vao(doc, link, f'bac_dan_{so}', ct.bac_dan(), (0, 0, z),
                                       (math.pi, 0, 0) if dao else (0, 0, 0), mau='trang')
    chi_tiet_vao(doc, link, f'oc_bd_{so}', ct.oc(), (0, 0, z), rpy, mau='bac')


def _h_bracket(doc, link, ob, so, servo_ten, dai, lat_cha=False, lat_con=False):
    """link_4 / link_5: horn + bac dan trang (ngoai canh) + U rong + U cup (cung ban 30, cung dai)
    + 4 oc noi day + 2 coi dem + 2 oc tai + servo con tai x = -dai (DAI_DOT_23 hoac DAI_DOT_34).
    lat_cha: horn/bac dan cua MOTOR CHA lap nguoc.  lat_con: than MOTOR CON lap nguoc.
    Hai cai TACH RIENG vi "motor 3 lap nguoc" = than servo_3 (o link_4) VA horn_3 (o link_5)."""
    dau_cha = -1.0 if lat_cha else 1.0
    dau_con = -1.0 if lat_con else 1.0
    chi_tiet_vao(doc, link, f'horn_{so - 2}', ct.horn(), (0, 0, dau_cha * ts.SV_CAO / 2),
                 (math.pi, 0, 0) if lat_cha else (0, 0, 0), mau='bac')
    _bac_dan_vao(doc, link, ob, so - 2, lat_cha)
    chi_tiet_vao(doc, link, f'u_{so}_rong', ct.u_rong(dai))
    chi_tiet_vao(doc, link, f'u_{so}_cup', ct.u_cup(dai))
    for i, (y, z) in enumerate(((8, 8), (-8, 8), (8, -8), (-8, -8)), 1):
        chi_tiet_vao(doc, link, f'oc_day_{so}_{i}', ct.oc(), (-dai / 2 - ts.TAM_DAY, y, z), (0, -PI2, 0), mau='bac')
    # coi() dung tu z = 0 len COI_CAO -> dat tai MAT TREN TAI servo con (z = NAP_X - TAM_DAY/2 = 15.5),
    # dinh coi cham MAT DUOI NAP (z = U_NAP_X - TAM_DAY/2 = 20.25)
    z_coi = ts.NAP_X - ts.TAM_DAY / 2
    for i, x in enumerate((-dai + 34, -dai - ts.TAI_XA), 1):
        chi_tiet_vao(doc, link, f'coi_{so}_{i}', ct.coi(), (x, 0, z_coi), mau='bac')
    chi_tiet_vao(doc, link, f'oc_tai_{so}_1', ct.oc(), (-dai + 34, 0, ts.U_NAP_X + 1), mau='bac')
    chi_tiet_vao(doc, link, f'oc_tai_{so}_2', ct.oc(), (-dai - ts.TAI_XA, 0, ts.U_NAP_X + 1), mau='bac')
    ob[servo_ten] = chi_tiet_vao(doc, link, servo_ten, ct.servo(), (-dai, 0, dau_con * ts.SV_CAO / 2),
                                 (math.pi, 0, 0) if lat_con else (0, 0, math.pi))


def _gripper(doc, t0, ob):
    """tool0 (= tam ma kep): (frame G) de kim, servo 6 treo, tru do, oc tai; 2 banh rang-tay quay (q6, -q6),
    2 thanh theo, 2 thanh ngon (hinh binh hanh). Da BO BUT."""
    # frame G: goc (KIM_CAO, 0, -KIM_LUI) tool0, Ry(-90): x_G = z_tool (huong ra ma kep), z_G = -x_tool (+Z the gioi)
    fk = container(doc, t0, 'khung_kim', ts.dat((ts.KIM_CAO, 0, -ts.KIM_LUI), (0, -PI2, 0)))
    ob['khung_kim'] = fk
    chi_tiet_vao(doc, fk, 'de_kim', ct.de_kim())
    ob['servo_6'] = chi_tiet_vao(doc, fk, 'servo_6', ct.servo(), (0, ts.KIM_CACH, -5.5), (0, 0, math.pi))
    chi_tiet_vao(doc, fk, 'tru_do_6', ct.tru_do(), (34, ts.KIM_CACH, 0), mau='bac')
    for i, (y, z) in enumerate(((8, ts.KIM_CAO), (-8, ts.KIM_CAO), (0, ts.KIM_CAO + 8), (0, ts.KIM_CAO - 8)), 1):
        chi_tiet_vao(doc, fk, f'oc_tai_kim_{i}', ct.oc(), (-ts.KIM_TAI, y, z), (0, -PI2, 0), mau='bac')
    # (phia, finger, ngon, thanh, alias goc finger, alias goc ngon (= -goc finger), alias goc thanh (= goc finger), pha rang)
    for phia, ten_f, ten_n, ten_t, al_f, al_n, al_t, pha in (
            (1, 'finger_link', 'ngon_link_1', 'thanh_link_1', 'q6', 'q6_guong', 'q6', 0.0),
            (-1, 'finger_link_2', 'ngon_link_2', 'thanh_link_2', 'q6_guong', 'q6', 'q6_guong', 11.25)):
        so = 1 if phia > 0 else 2
        _, fl = khop_quay(doc, fk, f'khop_6{"" if phia > 0 else "g"}_goc', ten_f, (0, phia * ts.KIM_CACH, 0), (0, 0, 0), al_f)
        ob[ten_f] = fl
        if phia > 0:
            chi_tiet_vao(doc, fl, 'horn_6', ct.horn(), (0, 0, -5.5), mau='bac')
        chi_tiet_vao(doc, fl, f'banh_rang_{so}', ct.banh_rang_tay(phia, pha), mau='den_nham')
        chi_tiet_vao(doc, fl, f'chot_p1_{so}', ct.chot(), (ts.P1X, phia * ts.P1Y, 0), mau='bac')
        _, nl = khop_quay(doc, fl, f'khop_ngon_{so}_goc', ten_n, (ts.P1X, phia * ts.P1Y, 0), (0, 0, 0), al_n)
        ob[ten_n] = nl
        chi_tiet_vao(doc, nl, f'ngon_{so}', ct.ngon_thanh(phia))
        chi_tiet_vao(doc, nl, f'chot_p2_{so}', ct.chot(), (ts.THEO_DX, phia * ts.THEO_DY, 0), mau='bac')
        _, tl = khop_quay(doc, fk, f'khop_theo_{so}_goc', ten_t, (ts.THEO_DX, phia * (ts.KIM_CACH + ts.THEO_DY), 0), (0, 0, 0), al_t)
        ob[ten_t] = tl
        chi_tiet_vao(doc, tl, f'thanh_theo_{so}', ct.thanh_theo(phia))
        chi_tiet_vao(doc, tl, f'chot_b2_{so}', ct.chot(), (0, 0, -2), mau='bac')


def main():
    doc = App.newDocument('khung_robot')
    dung_tai_lieu(doc)
    doc.recompute()
    duong = os.path.join(os.getcwd(), 'cad', 'khung_robot.FCStd')
    doc.saveAs(duong)
    print('DA LUU', duong, '- so object:', len(doc.Objects))
    sys.stdout.flush()


# freecad.cmd <file> dat __name__ = ten file (khong phai '__main__') -> dung bien moi truong
if os.environ.get('KHUNG_MAIN') == '1':
    main()
