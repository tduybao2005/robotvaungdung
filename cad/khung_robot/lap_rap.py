"""
Lap rap khung robot theo chuoi DH bang cay App::Part long nhau.
  khop_i_goc : container offset co dinh cua hang DH (Rx(alpha).Tx(a).Tz(d))  [giong <origin> cua joint URDF]
  link_i     : container quay Rz(q_i), goc lay tu Spreadsheet goc_khop (alias q1..q6, don vi do)
Chi tiet ben trong link dat bang (xyz mm, rpy rad) TRUNG voi canhtay.urdf.xacro (x1000), tru gripper dung frame F.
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
MAU = {'den': (0.12, 0.12, 0.12), 'den_nham': (0.2, 0.2, 0.2), 'bac': (0.8, 0.8, 0.82),
       'mica': (0.85, 0.92, 1.0), 'xanh': (0.15, 0.35, 0.9), 'vang': (0.9, 0.8, 0.2)}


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
    chi_tiet_vao(doc, base, 'cot_nhom', ct.cot_nhom(), mau='bac')
    chi_tiet_vao(doc, base, 'mica', ct.mica(), mau='mica')
    chi_tiet_vao(doc, base, 'de_vuong', ct.de_vuong(), (0, 0, ts.Z_DE + ts.DE_DAY / 2))
    g = ts.DE_CANH / 2 - 10
    for i, (x, y) in enumerate(((g, g), (-g, g), (g, -g), (-g, -g)), 1):
        chi_tiet_vao(doc, base, f'oc_de_{i}', ct.oc(), (x, y, ts.Z_DE + ts.DE_DAY), mau='bac')
    z_u = ts.Z_DE + ts.DE_DAY
    chi_tiet_vao(doc, base, 'u_1_day', ct.u_1_day(), (-ts.SV_LECH, 0, z_u + ts.TAM_DAY / 2))
    dai_u1 = ts.SV_CAO - 13
    chi_tiet_vao(doc, base, 'u_1_canh_1', ct.canh(dai_u1, 26, bo_dau=False, lo_giua=False),
                 (-ts.SV_LECH - ts.SV_DAI / 2 - 1, 0, z_u + ts.TAM_DAY), (0, -PI2, 0))
    chi_tiet_vao(doc, base, 'u_1_canh_2', ct.canh(dai_u1, 26, bo_dau=False, lo_giua=False),
                 (-ts.SV_LECH + ts.SV_DAI / 2 + 1, 0, z_u + ts.TAM_DAY), (0, -PI2, math.pi))
    ob['servo_1'] = chi_tiet_vao(doc, base, 'servo_1', ct.servo(), (0, 0, 200))
    # ---------- khop 1 -> link_1 ----------
    _, l1 = khop_quay(doc, base, 'khop_1_goc', 'link_1', (0, 0, 200), (0, 0, 0), 'q1')
    ob['link_1'] = l1
    chi_tiet_vao(doc, l1, 'horn_1', ct.horn(), mau='bac')
    chi_tiet_vao(doc, l1, 'tam_ngang_1', ct.tam(55, 30, lo_xy=((-20, 0), (20, 0))), (0, 0, ts.HORN_H + ts.TAM_DAY / 2))
    dai_u1c = 110 - ts.HORN_H - ts.TAM_DAY - ts.TAM_RONG / 2
    y_c = ts.SV_RONG / 2 + ts.TAM_DAY / 2
    chi_tiet_vao(doc, l1, 'u_1_canh_3', ct.canh(dai_u1c, bo_dau=False), (0, y_c, ts.HORN_H + ts.TAM_DAY), (-PI2, -PI2, 0))
    chi_tiet_vao(doc, l1, 'u_1_canh_4', ct.canh(dai_u1c, bo_dau=False), (0, -y_c, ts.HORN_H + ts.TAM_DAY), (PI2, -PI2, 0))
    ob['servo_2'] = chi_tiet_vao(doc, l1, 'servo_2', ct.servo(), (ts.SV_CAO / 2, 0, 100), (math.pi, -PI2, 0))
    # ---------- fix_2, fix_3, khop 2 -> link_4 ----------
    f2 = container(doc, l1, 'fix_2', ts.dat((0, 0, 100)))
    f3 = container(doc, f2, 'fix_3', ts.dat((0, 0, 0), (0, 0, PI2)))
    _, l4 = khop_quay(doc, f3, 'khop_2_goc', 'link_4', (0, 0, 0), (PI2, 0, 0), 'q2')
    ob['link_4'] = l4
    _canh_tay_dai(doc, l4, ob, so=4, nua_khe=ts.NUA_KHE_4, servo_ten='servo_3')
    # ---------- khop 3 -> link_5 ----------
    _, l5 = khop_quay(doc, l4, 'khop_3_goc', 'link_5', (-200, 0, 0), (0, 0, 0), 'q3')
    ob['link_5'] = l5
    _canh_tay_dai(doc, l5, ob, so=5, nua_khe=ts.NUA_KHE_5, servo_ten='servo_4')
    # ---------- khop 4 -> link_6 ----------
    _, l6 = khop_quay(doc, l5, 'khop_4_goc', 'link_6', (-200, 0, 0), (0, 0, 0), 'q4')
    ob['link_6'] = l6
    chi_tiet_vao(doc, l6, 'horn_4', ct.horn(), (0, 0, ts.SV_CAO / 2), mau='bac')
    chi_tiet_vao(doc, l6, 'bac_dan_4', ct.bac_dan(), (0, 0, -ts.SV_CAO / 2 - ts.HORN_H), mau='bac')
    day_kep = ts.NUA_KHE_6 - ts.TAM_DAY / 2 - ts.SV_RONG / 2
    z_kep = (ts.NUA_KHE_6 - ts.TAM_DAY / 2 + ts.SV_RONG / 2) / 2
    chi_tiet_vao(doc, l6, 'kep_servo_5_1', ct.tam_kep(day_kep), (0, -90, z_kep), mau='den_nham')
    chi_tiet_vao(doc, l6, 'kep_servo_5_2', ct.tam_kep(day_kep), (0, -90, -z_kep), mau='den_nham')
    chi_tiet_vao(doc, l6, 'u_6_canh_1', ct.canh(112), (0, 0, ts.NUA_KHE_6), (0, 0, -PI2))
    chi_tiet_vao(doc, l6, 'u_6_canh_2', ct.canh(112), (0, 0, -ts.NUA_KHE_6), (math.pi, 0, -PI2))
    # ---------- fix_7, fix_8, link_8 (servo 5) ----------
    f7 = container(doc, l6, 'fix_7', ts.dat((0, 0, 0), (0, 0, -PI2)))
    l8 = container(doc, f7, 'link_8', ts.dat((100, 0, 0)))
    ob['link_8'] = l8
    ob['servo_5'] = chi_tiet_vao(doc, l8, 'servo_5', ct.servo(), (0, 0, 0), (PI2, 0, 0))
    # ---------- khop 5 -> link_9 ----------
    _, l9 = khop_quay(doc, l8, 'khop_5_goc', 'link_9', (0, 0, 0), (PI2, 0, 0), 'q5')
    ob['link_9'] = l9
    chi_tiet_vao(doc, l9, 'horn_5', ct.horn(), mau='bac')
    chi_tiet_vao(doc, l9, 'tam_ngang_5', ct.tam(30, 30, lo_xy=((0, 0),)), (8, 0, ts.HORN_H + ts.TAM_DAY / 2))
    z_ke = ts.Z_SERVO_6 - ts.SV_LECH - ts.SV_DAI / 2 - ts.TAM_DAY / 2
    chi_tiet_vao(doc, l9, 'ke_servo_6', ct.tam(40, 36, lo_xy=((0, 10), (0, -10))), (ts.X_MAT_SERVO_6 + 20, 0, z_ke))
    dai_u9 = ts.Z_SERVO_6 - ts.SV_LECH - ts.SV_DAI / 2 - ts.TAM_DAY - ts.HORN_H - ts.TAM_DAY
    chi_tiet_vao(doc, l9, 'u_9_canh_1', ct.canh(dai_u9, 20, bo_dau=False, bo_cuoi=False), (14, 12, ts.HORN_H + ts.TAM_DAY), (-PI2, -PI2, 0))
    chi_tiet_vao(doc, l9, 'u_9_canh_2', ct.canh(dai_u9, 20, bo_dau=False, bo_cuoi=False), (14, -12, ts.HORN_H + ts.TAM_DAY), (PI2, -PI2, 0))
    ob['servo_6'] = chi_tiet_vao(doc, l9, 'servo_6', ct.servo(), (ts.X_MAT_SERVO_6, ts.KIM_CACH, ts.Z_SERVO_6), (0, -PI2, 0))
    # ---------- tool0 (dau ngoi but) ----------
    t0 = container(doc, l9, 'tool0', ts.dat((0, 0, 200)))
    ob['tool0'] = t0
    chi_tiet_vao(doc, t0, 'but', ct.but(), mau='xanh')
    # frame F cua gripper: goc (0, 0, -KIM_LUI) tool0, Ry(-90): x_F = z_tool (huong dau but), z_F = -x_tool (+Z the gioi)
    fk = container(doc, t0, 'khung_kim', ts.dat((0, 0, -ts.KIM_LUI), (0, -PI2, 0)))
    chi_tiet_vao(doc, fk, 'de_kim', ct.de_kim(), (1, 0, -5))                       # z_F -6..-4, x_F -18..20
    # ---------- khop 6 -> finger_link (ngon dan dong, phia +y_F = +X the gioi) ----------
    _, fl = khop_quay(doc, fk, 'khop_6_goc', 'finger_link', (0, ts.KIM_CACH, 0), (0, 0, 0), 'q6')
    ob['finger_link'] = fl
    chi_tiet_vao(doc, fl, 'horn_6', ct.horn(), (0, 0, -12.75), mau='bac')          # z_F -12.75..-9.25
    chi_tiet_vao(doc, fl, 'banh_rang_1', ct.banh_rang(), (0, 0, -10), mau='den_nham')
    chi_tiet_vao(doc, fl, 'chot_1', ct.chot(), (0, 0, -6), mau='bac')                # z_F -10..4
    ob['ngon_1'] = chi_tiet_vao(doc, fl, 'ngon_1', ct.ngon_kim(1))
    # ---------- khop 6 guong -> finger_link_2 (mimic -q6) ----------
    _, fl2 = khop_quay(doc, fk, 'khop_6g_goc', 'finger_link_2', (0, -ts.KIM_CACH, 0), (0, 0, 0), 'q6_guong')
    ob['finger_link_2'] = fl2
    chi_tiet_vao(doc, fl2, 'banh_rang_2', ct.banh_rang(pha_deg=11.25), (0, 0, -10), mau='den_nham')
    chi_tiet_vao(doc, fl2, 'chot_2', ct.chot(), (0, 0, -6), mau='bac')
    ob['ngon_2'] = chi_tiet_vao(doc, fl2, 'ngon_2', ct.ngon_kim(-1))
    return ob


def _canh_tay_dai(doc, link, ob, so, nua_khe, servo_ten):
    """link_4 / link_5: horn + bac dan tai goc, 2 canh dai 200 (khong day), servo ke tiep tai x=-200 dat giua truc."""
    chi_tiet_vao(doc, link, f'horn_{so - 2}', ct.horn(), (0, 0, ts.SV_CAO / 2), mau='bac')
    chi_tiet_vao(doc, link, f'bac_dan_{so - 2}', ct.bac_dan(), (0, 0, -ts.SV_CAO / 2 - ts.HORN_H), mau='bac')
    chi_tiet_vao(doc, link, f'u_{so}_canh_1', ct.canh(200), (0, 0, nua_khe), (0, 0, math.pi))
    chi_tiet_vao(doc, link, f'u_{so}_canh_2', ct.canh(200), (0, 0, -nua_khe), (math.pi, 0, math.pi))
    ob[servo_ten] = chi_tiet_vao(doc, link, servo_ten, ct.servo(), (-200, 0, ts.SV_CAO / 2), (0, 0, math.pi))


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
