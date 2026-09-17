"""
Lap CANH TAY HOAN CHINH tu chi tiet THAT cua kit, dat vao cay khop DH da do thuc te.

CHAY TU GOC REPO:  KIT_MAIN=1 freecad.cmd cad/kit/lap_kit.py   -> cad/kit_canhtay.FCStd
Xem:  freecad cad/kit_canhtay.FCStd

VI SAO KHONG DUNG VI TRI TRONG FILE STEP: ban export tu Onshape bi mat phan lon vi tri lap rap
(chi con 2/6 servo, 5 cum roi rac - xem cad/kit/README.md). Nhung HINH HOC tung chi tiet thi du
va chinh xac. Nen ta lay hinh hoc that tu STEP roi dat vao cay khop DH cua cad/khung_robot/
(so do THUC TE tren robot). Ket qua: canh tay lien mach, DUNG dong hoc, va XOAY DUOC.

CACH DAT (nguyen tac may moc, khong uom bang mat):
  moi chi tiet co 1 LO MOC (datum). `dat_theo_lo` dua tam lo do ve goc khop va truc lo trung
  truc khop, roi xoay quanh truc mot goc `xoay` cho dung chieu. Lo moc lay tu cad/kit/datum.py:
    horn  '1. Disk 1 (edited)' : lo Ø6   (lo truc servo)   - vong bat oc Ø12
    servo 'Servo 3'            : lo Ø13.5 (truc ra)
    bracket '5./7. servo bracket': lo Ø25 (o do horn ngoi vao)
"""
import os
import sys

import math

import FreeCAD as App
import Part

GOC = os.getcwd()
sys.path.insert(0, os.path.join(GOC, 'cad', 'khung_robot'))
sys.path.insert(0, os.path.join(GOC, 'cad', 'kit'))
import thong_so as ts
_kit_main = os.environ.pop('KIT_MAIN', None)
import doc_kit as dk
if _kit_main is not None:
    os.environ['KIT_MAIN'] = _kit_main

PI2 = ts.PI2
FILE_RA = 'cad/kit_canhtay.FCStd'
MAU = {'den': (0.13, 0.13, 0.14), 'bac': (0.80, 0.80, 0.82), 'go': (0.72, 0.52, 0.30),
       'tim': (0.30, 0.25, 0.65), 'trang': (0.92, 0.92, 0.92), 'cam': (0.85, 0.45, 0.15)}


# ---------------------------------------------------------------- dat theo lo moc
def _lo_theo_dk(shape, dk_lo, sai=0.15):
    """
    (tam, truc) cua mat tru co duong kinh ~dk_lo; None neu khong co.

    CAN THAN: `GeomCylinder.Center` KHONG phai tam cua lo - no la diem goc tham so cua mat tru,
    nam tuy y tren truc (da do: horn day 3.5 mm bao tam lo o z = -6.70, tuc ngoai chi tiet).
    Phai chieu TRONG TAM MAT (CenterOfMass) len duong truc moi ra diem giua lo.
    """
    tot = None
    for f in shape.Faces:
        s = f.Surface
        if s.TypeId != 'Part::GeomCylinder' or abs(s.Radius * 2 - dk_lo) > sai:
            continue
        if tot is None or f.Area > tot[2]:
            goc = App.Vector(s.Center)
            ax = App.Vector(s.Axis).normalize()
            cm = f.CenterOfMass
            tam = goc.add(App.Vector(ax).multiply(cm.sub(goc).dot(ax)))   # chieu len truc
            tot = (tam, ax, f.Area)
    return None if tot is None else (tot[0], tot[1])


def dat_theo_lo(shape, dk_lo, diem=(0, 0, 0), truc=(0, 0, 1), xoay=0.0, lech_truc=0.0,
                lo_xoay=None, huong_xoay=(1, 0, 0)):
    """
    Copy shape sao cho: tam lo Ø dk_lo -> `diem`, truc lo -> `truc`.

    Dat theo 1 lo van con THUA 1 bac tu do: goc xoay quanh chinh truc do. Khoa no bang cach
    chi them `lo_xoay` = duong kinh mot lo THU HAI; chi tiet se duoc xoay sao cho lo thu hai
    nam ve phia `huong_xoay`. Vi du servo: lo Ø13.5 la truc ra, lo Ø15.84 la dau kia cua than
    -> chi dinh huong_xoay la biet than servo nam ve ben nao.
    `xoay` (rad) cong them sau cung; `lech_truc` day doc theo truc (mm).
    """
    lo = _lo_theo_dk(shape, dk_lo)
    if lo is None:
        return None
    tam, ax = lo
    s = shape.copy()
    dich = App.Vector(*truc).normalize()
    s.translate(tam.multiply(-1))                       # tam lo -> goc
    q = App.Rotation(ax, dich)                          # truc lo -> truc dich
    s.rotate(App.Vector(0, 0, 0), q.Axis, q.Angle if q.Angle else 0)
    if lo_xoay is not None:
        lo2 = _lo_theo_dk(s, lo_xoay)
        if lo2 is not None:
            # thanh phan cua lo2 VUONG GOC voi truc = huong hien tai cua than chi tiet
            v = lo2[0].sub(App.Vector(dich).multiply(lo2[0].dot(dich)))
            m = App.Vector(*huong_xoay)
            m = m.sub(App.Vector(dich).multiply(m.dot(dich)))
            if v.Length > 1e-6 and m.Length > 1e-6:
                v.normalize(); m.normalize()
                g = math.degrees(math.atan2(dich.dot(v.cross(m)), v.dot(m)))
                s.rotate(App.Vector(0, 0, 0), dich, g)
    if abs(xoay) > 1e-12:
        s.rotate(App.Vector(0, 0, 0), dich, math.degrees(xoay))
    s.translate(App.Vector(*diem).add(dich.multiply(lech_truc)))
    return s


def _chuan_hoa(shape, dk_truc, dk_phu):
    """Dua chi tiet ve he quy uoc GIONG ct.servo() cua mo hinh chuan:
    truc lo `dk_truc` -> +z, lo phu `dk_phu` nam ve phia -x. Tra shape moi (goc = tam bbox)."""
    a = _lo_theo_dk(shape, dk_truc)
    if a is None:
        return None
    s = shape.copy()
    s.translate(a[0].multiply(-1))
    q = App.Rotation(a[1], App.Vector(0, 0, 1))
    s.rotate(App.Vector(0, 0, 0), q.Axis, q.Angle if q.Angle else 0)
    b = _lo_theo_dk(s, dk_phu)
    if b is not None:
        v = App.Vector(b[0].x, b[0].y, 0)
        if v.Length > 1e-6:
            v.normalize()
            g = math.degrees(math.atan2(-v.y, -v.x))      # dua lo phu ve -x
            s.rotate(App.Vector(0, 0, 0), App.Vector(0, 0, 1), g)
    c = s.BoundBox.Center
    s.translate(App.Vector(-c.x, -c.y, -c.z))             # goc = tam bbox
    return s


def dat_nhu_chuan(shape, dk_truc, dk_phu, obj_chuan, cha=None):
    """
    Dat chi tiet kit TRUNG voi mot chi tiet cua mo hinh chuan cad/khung_robot/ (da hieu chinh
    theo robot that): lay dung huong quay va tam bbox toan cuc cua no. Khong phai do tay tung so.

    `cha` = container se chua chi tiet. BAT BUOC truyen khi container co Placement khac identity,
    vi ket qua tinh ra la toa do TOAN CUC, ma FreeCAD se nhan them Placement cua container ->
    bi bien doi HAI LAN neu khong go ra truoc.
    """
    if obj_chuan is None:
        return None
    s = _chuan_hoa(shape, dk_truc, dk_phu)
    if s is None:
        return None
    pl = obj_chuan.getGlobalPlacement()
    s.rotate(App.Vector(0, 0, 0), pl.Rotation.Axis, math.degrees(pl.Rotation.Angle))
    sc = obj_chuan.Shape.copy()
    sc.Placement = pl.multiply(obj_chuan.Placement.inverse()).multiply(sc.Placement)
    s.translate(sc.BoundBox.Center)
    if cha is not None:
        s.transformShape(cha.getGlobalPlacement().inverse().toMatrix())
    return s


# Chi tiet kit KHONG co -> lay tu mo hinh chuan cad/khung_robot/ (dung kich thuoc that).
# To MAU KHAC de nhin phat biet mon nao la hang kit, mon nao la do vao.
BU_TU_CHUAN = ('oc_', 'coi_', 'chot_', 'bac_dan', 'u_4_', 'u_5_', 'u_6a', 'cup_2',
               'treo_5', 'u_1_', 'tru_do', 'de_vuong')


def bu_tu_chuan(doc, base, d_chuan):
    """
    Copy moi chi tiet trong BU_TU_CHUAN tu mo hinh chuan sang, giu nguyen toa do toan cuc.
    Vi sao can: file STEP cua kit thieu han oc vit (nam trong "24 dependent files not found"
    cua GrabCAD) va thieu cac chu U bac cau giua cac khop -> khong bu thi canh tay roi tung khuc.
    """
    n = 0
    for o in d_chuan.Objects:
        if o.TypeId != 'Part::Feature' or not o.Name.startswith(BU_TU_CHUAN):
            continue
        sh = o.Shape.copy()
        sh.Placement = o.getGlobalPlacement().multiply(o.Placement.inverse()).multiply(sh.Placement)
        mau = 'bac' if o.Name.startswith(('oc_', 'chot_', 'bac_dan')) else 'cam'
        bo_vao(doc, base, 'bu_' + o.Name, sh, mau)
        n += 1
    return n


# ---------------------------------------------------------------- cay khop
def container(doc, cha, ten, pl=None):
    p = doc.addObject('App::Part', ten)
    p.Placement = pl or App.Placement()
    if cha is not None:
        cha.addObject(p)
    return p


def bo_vao(doc, cha, ten, shape, mau='den'):
    if shape is None:
        print('  !! BO QUA %s (khong tim thay lo moc)' % ten)
        return None
    o = doc.addObject('Part::Feature', ten)
    o.Shape = shape
    cha.addObject(o)
    if App.GuiUp:
        o.ViewObject.ShapeColor = MAU[mau]
    return o


def bang_goc(doc):
    sp = doc.addObject('Spreadsheet::Sheet', 'goc_khop')
    sp.set('A1', 'khop'); sp.set('B1', 'goc (do)')
    for i in range(1, 7):
        sp.set('A%d' % (i + 1), 'q%d' % i)
        sp.set('B%d' % (i + 1), '0')
        sp.setAlias('B%d' % (i + 1), 'q%d' % i)
    doc.recompute()
    return sp


def khop(doc, cha, ten_goc, ten_link, xyz, rpy, alias):
    g = container(doc, cha, ten_goc, ts.dat(xyz, rpy))
    l = container(doc, g, ten_link)
    l.setExpression('Placement.Rotation.Angle', 'goc_khop.%s * 1 deg' % alias)
    return g, l


# ---------------------------------------------------------------- lap
def main():
    doc = App.newDocument('kit_canhtay')
    d_kit = App.newDocument('kit_tam')
    __import__('Import').insert(os.path.join(GOC, dk.FILE_STEP), 'kit_tam')
    nhom = dk.gom_chi_tiet(d_kit)
    P = {k: v['shape'] for k, v in nhom.items()}
    print('Nap %d loai chi tiet tu STEP' % len(P))

    # mo hinh CHUAN (cad/khung_robot/) - lay vi tri servo tu day thay vi do tay
    import lap_rap
    d_chuan = App.newDocument('chuan_tam')
    lap_rap.dung_tai_lieu(d_chuan)
    d_chuan.recompute()
    CH = lambda t: d_chuan.getObject(t)

    bang_goc(doc)
    HORN, SERVO = '1. Disk 1 (edited)', 'Servo 3'
    BRK_M, BRK_T = '5. mid link servo bracket', '7. top link servo bracket'

    # ---------- base_link ----------
    base = container(doc, None, 'base_link')
    bo_vao(doc, base, 'tho_go', Part.makeCylinder(ts.THO_DK / 2, ts.THO_DAY,
                                                  App.Vector(0, 0, -ts.THO_DAY)), 'go')
    # 2 tam de cua kit: lo Ø8 giua -> dat quanh goc, up nam
    for i, gx in enumerate(((0, 0, 0), (0, 0, 0)), 1):
        s = dat_theo_lo(P['2. Base'], 8.0, diem=(0, 0, ts.DE_DAY), truc=(0, 0, 1),
                        xoay=(i - 1) * PI2)
        bo_vao(doc, base, 'de_kit_%d' % i, s)
    # servo 1: truc ra huong LEN, tam truc tai z = Z_KHOP_1
    bo_vao(doc, base, 'servo_1', dat_nhu_chuan(P[SERVO], 13.5, 15.84, CH('servo_1'), base), 'tim')

    # ---------- khop 1 -> link_1 ----------
    _, l1 = khop(doc, base, 'khop_1_goc', 'link_1', (0, 0, ts.Z_KHOP_1), (0, 0, 0), 'q1')
    bo_vao(doc, l1, 'horn_1', dat_theo_lo(P[HORN], 6.0, (0, 0, 0), (0, 0, 1)), 'bac')
    # bo_vao(doc, l1, 'bracket_1', dat_theo_lo(P[BRK_M], 25.0, (0, 0, 0), (0, 0, 1), lo_xoay=8.0, huong_xoay=(-1, 0, 0)), 'den')   # BO: dat bang datum doan, CHUA kiem chung duoc
    bo_vao(doc, l1, 'servo_2', dat_nhu_chuan(P[SERVO], 13.5, 15.84, CH('servo_2'), l1), 'tim')

    # ---------- khop 2 -> link_4 ----------
    f2 = container(doc, l1, 'fix_2', ts.dat((0, 0, ts.D2)))
    f3 = container(doc, f2, 'fix_3', ts.dat((ts.A3, 0, 0), (0, 0, PI2)))
    _, l4 = khop(doc, f3, 'khop_2_goc', 'link_4', (0, 0, 0), (PI2, 0, 0), 'q2')
    bo_vao(doc, l4, 'horn_2', dat_theo_lo(P[HORN], 6.0, (0, 0, 0), (0, 0, 1), lech_truc=22.0), 'bac')
    # bo_vao(doc, l4, 'bracket_2', dat_theo_lo(P[BRK_M], 25.0, (0, 0, 0), (0, 0, 1), lo_xoay=8.0, huong_xoay=(-1, 0, 0)), 'den')   # BO: dat bang datum doan, CHUA kiem chung duoc
    bo_vao(doc, l4, 'servo_3', dat_nhu_chuan(P[SERVO], 13.5, 15.84, CH('servo_3'), l4), 'tim')

    # ---------- khop 3 -> link_5 ----------
    _, l5 = khop(doc, l4, 'khop_3_goc', 'link_5', (-ts.DAI_DOT_23, 0, 0), (0, 0, 0), 'q3')
    bo_vao(doc, l5, 'horn_3', dat_theo_lo(P[HORN], 6.0, (0, 0, 0), (0, 0, 1), lech_truc=-22.0), 'bac')
    # bo_vao(doc, l5, 'bracket_3', dat_theo_lo(P[BRK_T], 25.0, (0, 0, 0), (0, 0, 1), lo_xoay=8.0, huong_xoay=(-1, 0, 0)), 'den')   # BO: dat bang datum doan, CHUA kiem chung duoc
    bo_vao(doc, l5, 'servo_4', dat_nhu_chuan(P[SERVO], 13.5, 15.84, CH('servo_4'), l5), 'tim')

    # ---------- khop 4 -> link_6 ----------
    _, l6 = khop(doc, l5, 'khop_4_goc', 'link_6', (-ts.DAI_DOT_34, 0, 0), (0, 0, 0), 'q4')
    bo_vao(doc, l6, 'horn_4', dat_theo_lo(P[HORN], 6.0, (0, 0, 0), (0, 0, 1), lech_truc=-22.0), 'bac')
    # bo_vao(doc, l6, 'ong_noi', dat_theo_lo(P['1'], 12.0, (0, 0, 0), (0, 0, 1)), 'bac')   # BO: dat bang datum doan, CHUA kiem chung duoc
    # bo_vao(doc, l6, 'flange', dat_theo_lo(P['Flange 2'], 20.0, (0, 0, 0), (0, 0, 1)), 'den')   # BO: dat bang datum doan, CHUA kiem chung duoc
    bo_vao(doc, l6, 'servo_5', dat_nhu_chuan(P[SERVO], 13.5, 15.84, CH('servo_5'), l6), 'tim')

    # ---------- khop 5 -> link_9 -> tool0 (kim gap) ----------
    f7 = container(doc, l6, 'fix_7', ts.dat((0, 0, 0), (0, 0, -PI2)))
    f8 = container(doc, f7, 'fix_8', ts.dat((ts.A7, 0, 0)))
    _, l9 = khop(doc, f8, 'khop_5_goc', 'link_9', (0, 0, 0), (PI2, 0, 0), 'q5')
    bo_vao(doc, l9, 'horn_5', dat_theo_lo(P[HORN], 6.0, (0, 0, 0), (0, 0, 1), lech_truc=ts.Z_HORN_5), 'bac')
    t0 = container(doc, l9, 'tool0', ts.dat((0, 0, ts.D10)))
    bo_vao(doc, t0, 'de_kim', dat_theo_lo(P['9. gripper_new_base 2'], 16.0, (ts.KIM_CAO, 0, -ts.KIM_LUI), (1, 0, 0)), 'den')
    bo_vao(doc, t0, 'servo_6', dat_nhu_chuan(P[SERVO], 13.5, 15.84, CH('servo_6'), t0), 'tim')
    # Kim gap: dat theo mo hinh chuan (dat theo datum lo bi roi rac - da thu, khong an)
    bo_vao(doc, t0, 'banh_rang_1', dat_nhu_chuan(P['3. gear_link'], 25.0, 9.01, CH('banh_rang_1'), t0), 'den')
    bo_vao(doc, t0, 'banh_rang_2', dat_nhu_chuan(P['4. gear link smal hole'], 25.0, 9.01, CH('banh_rang_2'), t0), 'den')
    for i in (1, 2):
        bo_vao(doc, t0, 'ngon_%d' % i, dat_nhu_chuan(P['5. holder'], 15.57, 12.0, CH('ngon_%d' % i), t0), 'den')
        bo_vao(doc, t0, 'theo_%d' % i, dat_nhu_chuan(P['6. link1'], 4.0, 2.0, CH('thanh_theo_%d' % i), t0), 'den')

    nbu = bu_tu_chuan(doc, base, d_chuan)
    print('Bu %d chi tiet tu mo hinh chuan (oc vit + chu U) - to mau CAM/BAC' % nbu)
    doc.recompute()
    doc.saveAs(os.path.join(GOC, FILE_RA))
    App.closeDocument('kit_tam')
    App.closeDocument('chuan_tam')
    n = sum(1 for o in doc.Objects if o.TypeId == 'Part::Feature')
    print('DA LUU %s  (%d chi tiet dat duoc)' % (FILE_RA, n))


if os.environ.get('KIT_MAIN'):
    main()
