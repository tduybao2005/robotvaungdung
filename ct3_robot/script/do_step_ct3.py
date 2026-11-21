"""
Doc 2 file STEP CT3 (CHI DOC - md5 kiem truoc/sau) -> so do + mesh cho 2 goi ROS 2.
CHAY TU GOC REPO:  CT3_MAIN=1 freecad.cmd ct3_robot/script/do_step_ct3.py
Ghi: ct3_robot/do_dac/<goi>.json + ct3_robot/goi_gui_thay/ros2_ws/src/<goi>/meshes/<link>.stl
(STL mm, he truc rieng cua link: goc tren truc khop dan dong no, truc song song he STEP).
KHONG co bang DH: moi khop = 1 diem + 1 huong truc do thang tren STEP; q = 0 = dang trong STEP.
Link = DUNG cac khoi con cua goc STEP (Base_Link/Base, Link_1, ...), khong gom lai.
NGOAI LE DUY NHAT (user 02/10/2026, de giong canhtay_moi / canhtay_nhom7 - 6 khop, khop 5/6 luon gui
0.0): CT3_Robot_1 tach khoi STEP Link_5 (24 mon) thanh link_5 (17 mon: cum servo 'khop 6 (kim kep)',
dia horn khop 5, flange, de kim, tru, gia banh rang) + link_6 (7 mon TACH_LINK_6: dia horn khop 6,
banh rang, 2 ngon kim, 2 thanh noi) - dung bang LINK cua canhtay_moi/script/xuat_ros2.py va
canhtay_nhom7/script/dung_nhom7_h.py. joint_6 (link_5 -> link_6) = truc rang servo 'khop 6 ...'.
BAY: App::Part Link_x cua CT3_Robot_1 co Placement lech toi 3.4 mm + nghieng 0.18 do -> moi hinh
phai lay qua toan_cuc() (getGlobalPlacement), o.Shape chi la toa do cuc bo.
"""
import hashlib
import json
import os
import struct
import sys

import FreeCAD as App
import Import
import Part

_CHAY = bool(os.environ.pop('CT3_MAIN', None))
GOC = '/home/ncd/learnspaces/robot'
THU_MUC_DO = os.path.join(GOC, 'ct3_robot', 'do_dac')
SRC = os.path.join(GOC, 'ct3_robot', 'goi_gui_thay', 'ros2_ws', 'src')
V = App.Vector


def _mat_do_1(nhan):
    """g/mm3 - nhu canhtay_moi/script/tinh_quan_tinh.py: servo 1.15, con lai (nhom) 2.70."""
    return 1.15e-3 if 'Servo 3-' in nhan else 2.70e-3


def _mat_do_2(nhan):
    """g/mm3 - CT3_Robot_2 la khoi don gian, khong co thong tin vat lieu: coi la nhua in PLA."""
    return 1.24e-3


# 7 mon cua khoi STEP Link_5 thanh link_6 (ngoai le - xem docstring); 17 mon con lai la link_5
TACH_LINK_6 = ['1. Disk 1 (edited)-11.step', '3. gear_link-2.step', '4. gear link smal hole-2.step',
               '5. holder-1.step', '5. holder-2.step', '6. link1-1.step', '6. link1-2.step']

# huong = quy uoc chieu duong. Robot 1 giong canhtay_nhom7 (HUONG_QUY_UOC; joint_6 nhom7 ~(-1, 0, 0)).
# Robot 2: khop 3, 4 truc -Y de goc duong = nang mui len.
ROBOT = {
    1: dict(step='CT3_Robot/CT3_Robot_1.STEP', goi='ct3_robot_1', so_khop=6, truc='servo',
            huong={1: (0, 0, 1), 2: (0, 1, 0), 3: (0, 1, 0), 4: (0, 1, 0), 5: (0, 0, 1), 6: (-1, 0, 0)},
            mat_do=_mat_do_1, do_lech=0.8, tcp='hai_ngon', tach=('link_5', 'link_6', TACH_LINK_6)),
    2: dict(step='CT3_Robot/CT3_Robot_2.STEP', goi='ct3_robot_2', so_khop=4, truc='lo_chot',
            huong={1: (0, 0, 1), 2: (0, 0, 1), 3: (0, -1, 0), 4: (0, -1, 0)},
            mat_do=_mat_do_2, do_lech=0.3, tcp='mui'),
}


def md5(duong):
    with open(duong, 'rb') as f:
        return hashlib.md5(f.read()).hexdigest()


def vl(v, n=4):
    return [round(v.x, n), round(v.y, n), round(v.z, n)]


def nap(so):
    """Mo STEP vao 1 document MOI trong bo nho (khong luu, khong ghi gi canh file STEP)."""
    doc = App.newDocument('ct3_%d' % so)
    Import.insert(os.path.join(GOC, ROBOT[so]['step']), doc.Name)
    return doc


def toan_cuc(o):
    s = o.Shape.copy()
    s.Placement = o.getGlobalPlacement()
    return s


def ten_link(nhan):
    t = nhan[:-5] if nhan.lower().endswith('.step') else nhan
    if t.lower() in ('base', 'base_link'):
        return 'base_link'
    if t.lower().startswith('link_') and t[5:].isdigit():
        return 'link_%d' % int(t[5:])
    raise RuntimeError('khoi STEP la: %r' % nhan)


def _goc_cay(doc):
    goc = [o for o in doc.Objects if o.TypeId == 'App::Part'
           and not [p for p in o.InList if p.TypeId == 'App::Part']]
    if len(goc) != 1:
        raise RuntimeError('can dung 1 App::Part goc, thay %s' % [o.Label for o in goc])
    return goc[0]


def _la(o):
    """Moi Part::Feature co khoi dac nam duoi o (ke ca chinh o)."""
    if o.TypeId == 'Part::Feature':
        return [o] if o.Shape.Solids else []
    if o.TypeId == 'App::Part':
        return [x for c in o.Group for x in _la(c)]
    return []


def chia_link(doc, tach=None):
    """{link: [Part::Feature]} theo DUNG cac khoi con cua goc STEP. tach = (link_cu, link_moi, [nhan]):
    chuyen DUNG cac mon do tu link_cu sang link_moi (moi nhan phai co dung 1 lan, thieu/thua -> loi)."""
    ra = {ten_link(c.Label): _la(c) for c in _goc_cay(doc).Group}
    if tach:
        cu, moi, nhan = tach
        if moi in ra or len(set(nhan)) != len(nhan):
            raise RuntimeError('tach %s: %s da co hoac nhan trung' % (cu, moi))
        dem = {n: [o for o in ra[cu] if o.Label == n] for n in nhan}
        sai = {n: len(v) for n, v in dem.items() if len(v) != 1}
        if sai:
            raise RuntimeError('tach %s -> %s: nhan phai co dung 1 lan, sai %s' % (cu, moi, sai))
        ra[moi] = [dem[n][0] for n in nhan]
        ra[cu] = [o for o in ra[cu] if o.Label not in dem]
    return ra


def _truc_tru(s):
    """[(ban kinh, diem tren truc, huong don vi)] cua moi mat tru."""
    return [(f.Surface.Radius, V(f.Surface.Center), V(f.Surface.Axis)) for f in s.Faces
            if 'Cylinder' in type(f.Surface).__name__]


def kc_truc(p, a, q):
    """Khoang cach tu diem q toi duong thang qua p, huong don vi a."""
    w = q - p
    return (w - a * w.dot(a)).Length


def chieu(p, a, q):
    """Chan vuong goc tu q xuong truc (p, a)."""
    return p + a * (q - p).dot(a)


def chuan_huong(a, quy_uoc):
    q = V(*quy_uoc)
    if abs(abs(a.dot(q)) - 1) > 1e-3:
        raise RuntimeError('truc %s lech quy uoc %s - STEP khong nhu da do' % (a, q))
    return V(a) if a.dot(q) > 0 else a * -1


def truc_servo(doc, i):
    """Truc khop i = truc rang ra cua servo 'khop i ... Servo 3-...' (khoi ~85.6 mm3, duy nhat
    trong 9 khoi cua 1 servo). Kiem cheo: tam dia horn o link con nam tren truc (0.000 mm)."""
    g = [o for o in doc.Objects if o.TypeId == 'App::Part' and o.Label.startswith('khop %d ' % i)
         and 'Servo 3-' in o.Label and 'holder' not in o.Label]
    if len(g) != 1:
        raise RuntimeError('khop %d: can 1 cum servo, thay %s' % (i, [o.Label for o in g]))
    rang = [o for o in _la(g[0]) if 80.0 < o.Shape.Volume < 92.0]
    if len(rang) != 1:
        raise RuntimeError('khop %d: can 1 khoi rang servo, thay %d' % (i, len(rang)))
    s = toan_cuc(rang[0])
    return V(s.Solids[0].CenterOfMass), _truc_tru(s)[0][2]


def truc_lo_chot(s_cha, s_con):
    """Truc chung cua cac cap mat tru CUNG ban kinh, DONG TRUC giua 2 khoi lien ke (chot khoi nay
    lot lo khoi kia). Moi cap tim duoc phai cung 1 duong thang."""
    cap = []
    for r1, c1, a1 in _truc_tru(s_cha):
        for r2, c2, a2 in _truc_tru(s_con):
            if abs(r1 - r2) < 0.01 and abs(abs(a1.dot(a2)) - 1) < 1e-6 and kc_truc(c1, a1, c2) < 0.01:
                cap.append((c1, a1))
    if not cap:
        raise RuntimeError('khong thay cap chot-lo dong truc')
    p, a = cap[0]
    for q, b in cap:
        if abs(abs(a.dot(b)) - 1) > 1e-6 or kc_truc(p, a, q) > 0.01:
            raise RuntimeError('cac cap chot-lo khong cung 1 truc')
    return p, a


def quan_tinh(ds, mat_do):
    """(m kg, tam khoi mm the gioi, I kg.m2 quanh tam khoi, truc the gioi). CHINH XAC tu
    Solid.MatrixOfInertia (quanh tam khoi, mat do 1, mm^5) + dinh ly truc song song."""
    tong_m, tong_mr, phan = 0.0, V(0, 0, 0), []
    for o in ds:
        rho = mat_do(o.Label)
        for so in toan_cuc(o).Solids:
            m = so.Volume * rho                                    # gram
            c = V(so.CenterOfMass)
            A = so.MatrixOfInertia.A
            phan.append((m, c, [[A[4 * r + k] * rho for k in range(3)] for r in range(3)]))
            tong_m += m
            tong_mr = tong_mr + c * m
    tam = tong_mr * (1.0 / tong_m)
    I = [[0.0] * 3 for _ in range(3)]
    for m, c, Ic in phan:
        d = c - tam
        dv, d2 = (d.x, d.y, d.z), d.dot(d)
        for r in range(3):
            for k in range(3):
                I[r][k] += Ic[r][k] + m * ((d2 if r == k else 0.0) - dv[r] * dv[k])
    return tong_m / 1000.0, tam, [[v * 1e-9 for v in h] for h in I]     # g.mm2 -> kg.m2


def tcp_hai_ngon(doc):
    """Robot 1: TRUNG DIEM doan hai ngon kim ('5. holder-1' x '5. holder-2') cham nhau. distToShape
    tra 2 dau doan dai 2.75 mm doc truc servo kim; 2 dau cach tam servo kim chenh 0.02 mm nen luat
    'dau xa' cua nhom7 de lat - lay trung diem: doi xung, khong phu thuoc thu tu."""
    F = {o.Label: o for o in doc.Objects if o.TypeId == 'Part::Feature'}
    d, cap, _ = toan_cuc(F['5. holder-1.step']).distToShape(toan_cuc(F['5. holder-2.step']))
    if d > 0.01:
        raise RuntimeError('hai ngon kim khong cham nhau (%.3f mm)' % d)
    tong = V(0, 0, 0)
    for a, b in cap:
        tong = tong + (a + b) * 0.5
    return tong * (1.0 / len(cap))


def tcp_mui(s, p, a):
    """Robot 2: dinh mui Link_4 = dinh xa truc khop cuoi nhat (mui nhon: 1 dinh)."""
    xa = max(kc_truc(p, a, v.Point) for v in s.Vertexes)
    mui = [v.Point for v in s.Vertexes if kc_truc(p, a, v.Point) > xa - 0.01]
    tong = V(0, 0, 0)
    for q in mui:
        tong = tong + q
    return tong * (1.0 / len(mui))


def ghi_stl(duong, hinh, goc, do_lech):
    """1 STL nhi phan (mm) trong he truc rieng cua link (tru goc). Tra ve so tam giac.
    Khong dung exportStl(): khong nhan do min (xem canhtay_moi/script/xuat_ros2.py)."""
    h = hinh.copy()
    h.translate(V(-goc.x, -goc.y, -goc.z))
    diem, mat = h.tessellate(do_lech)
    with open(duong, 'wb') as f:
        f.write(b'ct3 - sinh tu ct3_robot/script/do_step_ct3.py'.ljust(80, b' '))
        f.write(struct.pack('<I', len(mat)))
        for i, j, k in mat:
            p, q, r = diem[i], diem[j], diem[k]
            n = (q - p).cross(r - p)
            if n.Length > 1e-12:
                n.normalize()
            f.write(struct.pack('<12fH', n.x, n.y, n.z, p.x, p.y, p.z, q.x, q.y, q.z, r.x, r.y, r.z, 0))
    return len(mat)


def do_robot(so, ghi=True):
    cf = ROBOT[so]
    duong_step = os.path.join(GOC, cf['step'])
    md5_truoc = md5(duong_step)
    doc = nap(so)
    try:
        link_mon = chia_link(doc, cf.get('tach'))
        ten = ['base_link'] + ['link_%d' % i for i in range(1, cf['so_khop'] + 1)]
        if sorted(link_mon) != sorted(ten):
            raise RuntimeError('STEP co %s, can %s' % (sorted(link_mon), ten))
        hinh = {l: Part.Compound([toan_cuc(o) for o in link_mon[l]]) for l in ten}
        qt = {l: quan_tinh(link_mon[l], cf['mat_do']) for l in ten}
        khop = []
        for i in range(1, cf['so_khop'] + 1):
            cha, con = ten[i - 1], ten[i]
            p, a = truc_servo(doc, i) if cf['truc'] == 'servo' else truc_lo_chot(hinh[cha], hinh[con])
            a = chuan_huong(a, cf['huong'][i])
            p = chieu(p, a, qt[con][1])                  # diem tren truc gan tam khoi link con nhat
            khop.append(dict(ten='joint_%d' % i, cha=cha, con=con, diem_mm=vl(p), huong=vl(a, 6)))
        if cf['tcp'] == 'hai_ngon':
            tcp = tcp_hai_ngon(doc)
        else:
            tcp = tcp_mui(hinh[ten[-1]], V(*khop[-1]['diem_mm']), V(*khop[-1]['huong']))
        goc = {'base_link': V(0, 0, 0)}
        goc.update({k['con']: V(*k['diem_mm']) for k in khop})
        bb = {l: hinh[l].optimalBoundingBox(False, False) for l in ten}
        tam_giac = None
        if ghi:
            thu_muc = os.path.join(SRC, cf['goi'], 'meshes')
            os.makedirs(thu_muc, exist_ok=True)
            tam_giac = {l: ghi_stl(os.path.join(thu_muc, l + '.stl'), hinh[l], goc[l], cf['do_lech'])
                        for l in ten}
        bao = dict(
            robot=so, goi=cf['goi'], step=cf['step'], step_md5=md5_truoc, link=ten,
            mon={l: sorted(o.Label for o in link_mon[l]) for l in ten},
            khop=khop, tcp_mm=vl(tcp), tcp_link=ten[-1],
            quan_tinh={l: dict(khoi_luong_kg=round(qt[l][0], 6), tam_khoi_mm=vl(qt[l][1]),
                               I_kg_m2=[[round(v, 12) for v in h] for h in qt[l][2]]) for l in ten},
            bbox_mm={l: [round(v, 4) for v in (b.XMin, b.YMin, b.ZMin, b.XMax, b.YMax, b.ZMax)]
                     for l, b in bb.items()},
            do_lech_mm=cf['do_lech'], tam_giac=tam_giac)
    finally:
        App.closeDocument(doc.Name)
    if md5(duong_step) != md5_truoc:
        raise RuntimeError('FILE STEP BI DOI: %s' % duong_step)
    if ghi:
        os.makedirs(THU_MUC_DO, exist_ok=True)
        with open(os.path.join(THU_MUC_DO, cf['goi'] + '.json'), 'w', encoding='utf-8') as f:
            json.dump(bao, f, indent=2, ensure_ascii=False)
    return bao


def main():
    for so in (1, 2):
        b = do_robot(so)
        for k in b['khop']:
            print('KHOP %s %s %s->%s qua %s huong %s' % (b['goi'], k['ten'], k['cha'], k['con'],
                                                        k['diem_mm'], k['huong']))
        print('TCP %s %s mm' % (b['goi'], b['tcp_mm']))
        print('KHOI LUONG %s %.4f kg' % (b['goi'], sum(v['khoi_luong_kg'] for v in b['quan_tinh'].values())))
        print('STL %s %s' % (b['goi'], b['tam_giac']))
        print('DA GHI %s' % os.path.join(THU_MUC_DO, b['goi'] + '.json'))
    sys.stdout.flush()


if _CHAY:
    main()
