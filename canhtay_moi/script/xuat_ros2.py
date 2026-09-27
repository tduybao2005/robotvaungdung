"""
Dua canh tay tu FreeCAD sang ROS2: tach 198 mon thanh 7 link dong hoc, xuat 1 file STL
cho moi link (trong he truc RIENG cua link do), roi sinh URDF mesh.

CHAY TU GOC REPO:  KIT_MAIN=1 freecad.cmd canhtay_moi/script/xuat_ros2.py
  -> canhtay_moi/ros2/canhtay_kit/meshes/*.stl
  -> canhtay_moi/ros2/canhtay_kit/urdf/canhtay.urdf.xacro

CACH TACH LINK (doc ra tu do thi tiep xuc, xem GHI_CHU_KY_THUAT.md):
  Moi horn servo BAT VAO PHIA XA cua khop no (do duoc: H1->bracket 18 qua 1 oc,
  H2->bracket 23 qua 1 oc, H6->gear_link qua 2 oc, con H3/H4/H5 cham truc tiep).
  Dua tren do chia 39 mon KET CAU vao 7 link; 159 oc/tan/long den thi gan theo mon
  ket cau gan nhat ma no cham.

HE TRUC LINK: goc = diem tren TRUC KHOP dan dong link do, huong truc = TRUNG he the gioi.
Nho vay moi joint trong URDF chi la 1 phep TINH TIEN (rpy = 0) va q = 0 tai dung tu the
trong file CAD - khong phai suy bang DH. Chuyen sang DH la viec rieng, lam sau.
"""
import json
import math
import os
import struct
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIT_MAIN', None))
import doc_kit as dk
import dung_kit as dg
import dong_gripper as dgr

THU_MUC_MESH = 'canhtay_moi/ros2/canhtay_kit/meshes'
FILE_URDF = 'canhtay_moi/ros2/canhtay_kit/urdf/canhtay.urdf.xacro'
FILE_QUAN_TINH = 'canhtay_moi/script/quan_tinh.json'
# mm - do lech khi luoi hoa. Part.Shape.exportStl() dung mac dinh RAT min: ca bo ra 1.5 GB
# (159/198 mon la oc vit CO REN, ren an het tam giac). Tu tessellate + ghi STL nhi phan de
# kiem soat: chi tiet KET CAU min, oc vit tho (o ty le nhin trong RViz khong ai thay ren).
DO_LECH_KET_CAU = 0.8
DO_LECH_OC_VIT = 2.5

# 39 mon KET CAU -> link. Khoa la nhan trong tai lieu FreeCAD (bo tien to 'khop N (...) | ').
# Thu tu trong danh sach khong quan trong; kiem_tra_kit kiem du 39 mon va moi link lien khoi.
KHUNG_XUONG = {
    'base_link': ['2. Base-1', '2. Base-2',
                  'Servo assembly 1-1/4. intermidiate servo holder- independent-1',
                  'Servo assembly 1-1/Servo 3-1'],
    'link_1': ['1. Disk-1',
               'Servo assembly 1-2/4. intermidiate servo holder- independent-1',
               'Servo assembly 1-2/Servo 3-1'],
    'link_2': ['1. Disk 1 (edited)-1', '1. Disk 1 (edited)-4',
               '5. mid link servo bracket-2', '5. mid link servo bracket-3'],
    'link_3': ['Servo assembly 1-3/4. intermidiate servo holder- independent-1',
               'Servo assembly 1-3/Servo 3-1',
               'Servo assembly 1-5/4. intermidiate servo holder- independent-1',
               'Servo assembly 1-5/Servo 3-1',
               '3. Angle bracket-1', '3. Angle bracket-2',
               '1. Disk 1 (edited)-5', '1. Disk 1 (edited)-8', '1-1'],
    'link_4': ['1. Disk 1 (edited)-9', '7. top link servo bracket-1', 'Servo 3-2'],
    'link_5': ['1. Disk 1 (edited)-10', 'Flange 2-1', '9. gripper_new_base 2-1',
               '1. cylinder-1', '1. cylinder-2', 'Servo 3-3',
               '8. gear link holder-1', '8. gear link holder-2', '8. gear link holder-3'],
    'link_6': ['1. Disk 1 (edited)-11', '3. gear_link-2', '4. gear link smal hole-2',
               '5. holder-1', '5. holder-2', '6. link1-1', '6. link1-2'],
}
CHA = {'link_1': 'base_link', 'link_2': 'link_1', 'link_3': 'link_2',
       'link_4': 'link_3', 'link_5': 'link_4', 'link_6': 'link_5'}
KHOP_CUA_LINK = {'link_1': 'khop 1 (xoay than)', 'link_2': 'khop 2 (vai)',
                 'link_3': 'khop 3 (khuyu)', 'link_4': 'khop 4 (co tay 1)',
                 'link_5': 'khop 5 (co tay 2)', 'link_6': 'khop 6 (kim kep)'}
# dia horn dan dong tung link (do: moi dia nay cham dung servo cua khop tuong ung)
HORN_CUA_LINK = {'link_1': '1. Disk-1', 'link_2': '1. Disk 1 (edited)-1',
                 'link_3': '1. Disk 1 (edited)-4', 'link_4': '1. Disk 1 (edited)-9',
                 'link_5': '1. Disk 1 (edited)-10', 'link_6': '1. Disk 1 (edited)-11'}
OC = ('hex nut', 'hex flange', 'pan cross head', 'flat washer')
MAU = {'base_link': (0.55, 0.57, 0.60), 'link_1': (0.78, 0.80, 0.83),
       'link_2': (0.90, 0.45, 0.10), 'link_3': (0.78, 0.80, 0.83),
       'link_4': (0.90, 0.45, 0.10), 'link_5': (0.78, 0.80, 0.83),
       'link_6': (0.20, 0.55, 0.85)}


def ten_ngan(label):
    """'khop 3 (khuyu) | Servo assembly 1-3/Servo 3-1' -> 'Servo assembly 1-3/Servo 3-1'."""
    return label.split(' | ')[-1]


def la_oc(label):
    return ten_ngan(label).split('/')[-1].startswith(OC)


def chia_link(doc):
    """{ten_link: [Part::Feature]} - 39 mon ket cau theo bang, 159 oc vit theo mon gan nhat."""
    obj = [o for o in doc.Objects if o.TypeId == 'Part::Feature']
    theo_ten = {}
    for o in obj:
        theo_ten.setdefault(ten_ngan(o.Label), []).append(o)

    link = {k: [] for k in KHUNG_XUONG}
    cua_mon = {}
    for k, ds in KHUNG_XUONG.items():
        for t in ds:
            if t not in theo_ten:
                raise RuntimeError('khong tim thay chi tiet %r trong tai lieu' % t)
            for o in theo_ten[t]:
                link[k].append(o)
                cua_mon[o.Name] = k

    con = [o for o in obj if o.Name not in cua_mon]
    thieu = [o for o in con if not la_oc(o.Label)]
    if thieu:
        raise RuntimeError('con %d mon KET CAU chua gan link: %s'
                           % (len(thieu), [ten_ngan(o.Label) for o in thieu]))
    # oc vit: gan theo mon KET CAU gan nhat (chi xet cac mon bbox cham nhau cho nhanh)
    xuong = [o for o in obj if o.Name in cua_mon]
    for o in con:
        bb = o.Shape.BoundBox
        ung_vien = [x for x in xuong if x.Shape.BoundBox.intersect(
            App.BoundBox(bb.XMin - 3, bb.YMin - 3, bb.ZMin - 3,
                         bb.XMax + 3, bb.YMax + 3, bb.ZMax + 3))]
        if not ung_vien:
            ung_vien = xuong
        gan = min(ung_vien, key=lambda x: o.Shape.distToShape(x.Shape)[0])
        link[cua_mon[gan.Name]].append(o)
    return link


def truc_khop(doc):
    """{ten_link: (diem tren truc, huong truc)} - truc quay dan dong link do.

    Truc lay tu LO LON NHAT cua dia horn (O21). Anh xa horn <-> khop doc ra tu do thi
    tiep xuc (moi horn cham dung 1 servo); o day ghim thanh bang va KIEM LAI bang hinh hoc:
    horn phai cach servo cua khop do duoi 1 mm."""
    theo_ten = {ten_ngan(o.Label): o for o in doc.Objects if o.TypeId == 'Part::Feature'}
    servo = {o.Label.split(' | ')[0]: o for o in doc.Objects
             if o.TypeId == 'Part::Feature' and ' | ' in o.Label and 'Servo 3-' in o.Label}
    ra = {}
    for link, ten_horn in HORN_CUA_LINK.items():
        o = theo_ten.get(ten_horn)
        if o is None:
            raise RuntimeError('khong tim thay horn %r' % ten_horn)
        khop = KHOP_CUA_LINK[link]
        kc = o.Shape.distToShape(servo[khop].Shape)[0]
        if kc > 1.0:
            raise RuntimeError('horn %s cach servo %s toi %.2f mm - gan sai khop?'
                               % (ten_horn, khop, kc))
        d, a, p = sorted(dk._truc_lo(o.Shape), key=lambda x: -x[0])[0]
        if abs(d - 21.0) > 0.5:
            raise RuntimeError('lo lon nhat cua %s la O%g, mong doi O21' % (ten_horn, d))
        ra[link] = (p, App.Vector(a))
    return ra


def goc_link(truc):
    """{ten_link: App.Vector} - goc he truc cua moi link (= diem tren truc khop dan dong no).
    base_link lay goc the gioi (da la tam de, tren truc khop 1)."""
    ra = {'base_link': App.Vector(0, 0, 0)}
    for link, (p, _) in truc.items():
        ra[link] = App.Vector(p)
    return ra


def ghi_stl_nhi_phan(duong, cap_hinh):
    """cap_hinh = [(shape, dung_sai)] -> 1 file STL nhi phan. Tra ve so tam giac.

    Khong dung Part.Shape.exportStl(): no khong nhan tham so do min, ra file to gap ~100 lan
    (ca bo 1.5 GB). Cho phep moi nhom 1 do min rieng de oc vit khong an het tam giac.
    """
    tam_giac = []
    for shape, dung_sai in cap_hinh:
        if shape is None:
            continue
        diem, mat = shape.tessellate(dung_sai)
        for a, b, c in mat:
            tam_giac.append((diem[a], diem[b], diem[c]))
    with open(duong, 'wb') as f:
        f.write(b'canhtay kit - sinh tu canhtay_moi/script/xuat_ros2.py'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tam_giac)))
        for p, q, r in tam_giac:
            n = q.sub(p).cross(r.sub(p))
            if n.Length > 1e-12:
                n.normalize()
            f.write(struct.pack('<12fH', n.x, n.y, n.z, p.x, p.y, p.z,
                                q.x, q.y, q.z, r.x, r.y, r.z, 0))
    return len(tam_giac)


def _cum(ds, loc, goc_link):
    """Gom cac mon thoa `loc` roi DOI ve he truc rieng cua link.

    BAY: App.Vector.multiply() SUA NGAY tren vector goc roi tra ve chinh no. Ham nay
    duoc goi 2 lan moi link (ket cau + oc vit), nen dung goc_link.multiply(-1) se lat dau
    2 lan -> nhom thu hai bi dich sai 2*goc. Phai tao vector moi.
    """
    hinh = [o.Shape for o in ds if loc(o.Label)]
    if not hinh:
        return None
    h = Part.Compound(hinh).copy()
    h.translate(App.Vector(-goc_link.x, -goc_link.y, -goc_link.z))
    return h


def xuat_stl(link_mon, goc, thu_muc):
    """1 STL cho moi link, trong HE TRUC RIENG cua link (da tru goc). Don vi mm."""
    os.makedirs(thu_muc, exist_ok=True)
    ra = {}
    for link, ds in sorted(link_mon.items()):
        duong = os.path.join(thu_muc, '%s.stl' % link)
        n = ghi_stl_nhi_phan(duong, [
            (_cum(ds, lambda t: not la_oc(t), goc[link]), DO_LECH_KET_CAU),
            (_cum(ds, la_oc, goc[link]), DO_LECH_OC_VIT)])
        ra[link] = (len(ds), os.path.getsize(duong), n)
        print('STL %-10s %3d mon  %7d tam giac  %6.0f KB'
              % (link, len(ds), n, ra[link][1] / 1024))
    print('    TONG %.1f MB' % (sum(v[1] for v in ra.values()) / 1048576))
    return ra


# Goc (DO) cua tung khop tai DIEM BASE cua robot that, do tren tu the CAD goc.
# Dua vao <origin rpy> cua moi joint de q = 0 cua URDF CHINH LA base, thay vi la tu the
# gap ma nha san xuat luu san trong file CAD. Nho vay:
#   - Gazebo spawn ra dung hinh dang robot that
#   - phep quy goc <-> xung tro lai dang don gian base_us + q * us_moi_do
# Tung con so den tu dau: xem canhtay_kit/tu_the.py.
GOC_BASE = {1: -75.53, 2: -43.20, 3: 11.42, 4: -31.37, 5: 5.55, 6: 0.0}

# Gioi han THAT cua tung khop (DO, he goc URDF), quy tu canhtay_moi/thong_so_motor.md.
#
#   goc = (xung - base_us) / us_moi_do,  lay tai hai dau tam xung servo 500..2500 us.
#
# Khop 2 KHONG lay 500 lam can duoi ma lay 675: duoi 675 canh tay DUNG THOT GO - tran co
# khi, khong phai tran servo (user do: "675 khi khop 3 o 2175, khong thi dung som hon").
# Khop 3: ve VAT LY thi can duoi dung bang 0 - base cua no CHINH LA day tam xung (500 us),
# khuyu khong duoi nguoc xuong duoi duoc nua. NHUNG de dung 0.0 thi Gazebo/DART KHOA CUNG
# khop lai, khong nhuc nhich o bat ky lenh nao va KHONG BAO LOI GI - vi khop spawn dung
# ngay tren gioi han. Da mat cong truy: khop 1,2,4,5 chay binh thuong, rieng khop 3 dung im.
# Nen chua 1 do khe. Khong anh huong robot that: goc_sang_xung() van kep xung o 500 us.
# Khop 5, 6 chua do he so us/do nen de rong +-180; thu hep som se chan chinh viec do tiep.
#
# LUU Y he qua: tu the tu_the.DUOI_THANG can khop 2 = +90 do, NGOAI tam that (+21 do).
# Robot that khong duoi thang ngang duoc - user da ghi "motor 2: 90 do: khong the".
# LUU Y: day la gioi han theo GOC URDF (goc tho cua <axis>), KHONG phai goc nguoi dung.
# Hai he lech nhau dau o khop 1..4 - xem dong_hoc.DAU. Tam THAT theo goc nguoi dung la
#   1: (-69.0, 101.4)   2: (-130.0, 21.1)   3: (-1.0, 178.9)   4: (-114.2, 53.1)
# doi dau va doi cho hai dau thi ra bang duoi.
GIOI_HAN_KHOP = {1: (-69.0, 101.4), 2: (-21.1, 130.0), 3: (-178.9, 1.0),
                 4: (-53.1, 114.2), 5: (-180.0, 180.0), 6: (-180.0, 180.0)}

# ---------------------------------------------------------------------------
# HUONG TRUC Z - theo dung quy uoc user dung tu mo hinh cu (chot 20/09/2026)
#
#   khop 1     : chia LEN
#   khop 2,3,4 : dung DOI DIEN canh tay (mui gripper chia ve minh) thi chia sang PHAI
#   khop 5     : chia VE TRUOC, ve phia dau gripper
#
# Truc do TU CAD von da dung o khop 1, 4, 5, 6; rieng khop 2 va 3 nguoc, nen chi lat hai
# khop do. Da do lai bang chinh bang DH cua robot cu (canhtay/dong_hoc_v2.py DH_ROWS).
#
# CHIEU QUAY thi KHONG nam o day ma o dong_hoc.DAU - y het cach mo hinh cu lam voi
# DAU_KHOP. Nho vay mui ten ve giong robot cu MA '+' van la nang tay len / cung chieu kim
# dong ho. Gop dau vao mui ten thi mat mot trong hai, da thu va da bo.
#
# KHONG co gi trong mo hinh vat ly doi: mesh, vi tri, quan tinh, tu the base y nguyen, vi
# R(-truc, -goc) == R(+truc, +goc) nen <origin rpy> ra bit giong het.
LAT_TRUC = {2, 3}
# ---------------------------------------------------------------------------


def _rpy_quanh_truc(truc, goc_do):
    """rpy (chuan URDF: R = Rz(y).Ry(p).Rx(r)) cua phep quay `goc_do` quanh `truc`."""
    k = [truc.x, truc.y, truc.z]
    n = math.sqrt(sum(x * x for x in k))
    k = [x / n for x in k]
    c, s, C = math.cos(math.radians(goc_do)), math.sin(math.radians(goc_do)), None
    C = 1 - c
    R = [[k[0]*k[0]*C + c,      k[0]*k[1]*C - k[2]*s, k[0]*k[2]*C + k[1]*s],
         [k[1]*k[0]*C + k[2]*s, k[1]*k[1]*C + c,      k[1]*k[2]*C - k[0]*s],
         [k[2]*k[0]*C - k[1]*s, k[2]*k[1]*C + k[0]*s, k[2]*k[2]*C + c]]
    p = math.atan2(-R[2][0], math.hypot(R[0][0], R[1][0]))
    return (math.atan2(R[2][1], R[2][2]), p, math.atan2(R[1][0], R[0][0]))


def sinh_urdf(truc, goc, quan_tinh):
    """URDF mesh: moi link 1 mesh, moi joint 1 phep tinh tien + 1 truc quay."""
    d = ['<?xml version="1.0"?>',
         '<!--',
         '  Canh tay 6 DOF dung TU FILE CAD THAT cua kit (canhtay_moi/mo_hinh/canhtay.FCStd).',
         '  Sinh tu dong boi canhtay_moi/script/xuat_ros2.py - DUNG SUA TAY, chay lai script.',
         '',
         '  Khac canhtay.urdf.xacro: file kia dung hinh khoi co ban sinh tu bang DH; file nay',
         '  dung MESH tu chinh file CAD cua nha san xuat, nen hinh dang dung y that.',
         '',
         '  He truc: goc moi link nam TREN TRUC KHOP dan dong no. Moi joint la 1 phep TINH TIEN',
         '  cong 1 phep QUAY SAN bang goc base (xuat_ros2.GOC_BASE), nen q = 0 cho ra dung',
         '  DIEM BASE cua robot that chu khong phai tu the gap luu trong file CAD.',
         '  Day KHONG phai bang DH - chuyen sang DH lam sau.',
         '',
         '  CHUA MO HINH HOA: co cau ngon kim (hinh binh hanh 4 khau) dang gop chung thanh 1',
         '  khoi cung trong link_6, nen q6 xoay ca cum ngon quanh truc servo 6 - chi dung tai q6 = 0.',
         '-->',
         '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="canhtay_kit">',
         '',
         '  <xacro:arg name="use_gazebo" default="false"/>',
         '  <xacro:property name="mesh" value="package://canhtay_kit/meshes"/>',
         '  <!-- gioi han khop = tam THAT do tren robot, xem GIOI_HAN_KHOP trong xuat_ros2.py -->',
         '',
         '  <xacro:macro name="than" params="ten mau_r mau_g mau_b m cx cy cz ixx ixy ixz iyy iyz izz">',
         '    <link name="${ten}">',
         '      <visual>',
         '        <geometry><mesh filename="${mesh}/${ten}.stl" scale="0.001 0.001 0.001"/></geometry>',
         '        <material name="mau_${ten}"><color rgba="${mau_r} ${mau_g} ${mau_b} 1"/></material>',
         '      </visual>',
         '      <collision>',
         '        <geometry><mesh filename="${mesh}/${ten}.stl" scale="0.001 0.001 0.001"/></geometry>',
         '      </collision>',
         '      <inertial>',
         '        <mass value="${m}"/><origin xyz="${cx} ${cy} ${cz}"/>',
         '        <inertia ixx="${ixx}" ixy="${ixy}" ixz="${ixz}" iyy="${iyy}" iyz="${iyz}" izz="${izz}"/>',
         '      </inertial>',
         '    </link>',
         '  </xacro:macro>',
         '',
         '  <link name="world"/>',
         '  <joint name="world_fixed" type="fixed"><parent link="world"/><child link="base_link"/></joint>',
         '']
    for link in ['base_link'] + list(CHA):
        r, g, b = MAU[link]
        q = quan_tinh.get(link)
        if q is None:
            raise RuntimeError('thieu quan tinh cho %s - chay tinh_quan_tinh.py truoc' % link)
        c = [v / 1000.0 for v in q['tam_khoi']]          # mm -> m
        I = q['quan_tinh']
        d.append('  <xacro:than ten="%s" mau_r="%g" mau_g="%g" mau_b="%g" m="%.5f"'
                 ' cx="%.6f" cy="%.6f" cz="%.6f"'
                 ' ixx="%.9f" ixy="%.9f" ixz="%.9f" iyy="%.9f" iyz="%.9f" izz="%.9f"/>'
                 % (link, r, g, b, q['khoi_luong'], c[0], c[1], c[2],
                    I[0][0], I[0][1], I[0][2], I[1][1], I[1][2], I[2][2]))
    d.append('')
    for i, link in enumerate(CHA, 1):
        cha = CHA[link]
        v = goc[link].sub(goc[cha])
        _, a = truc[link]
        g_base = GOC_BASE[i]
        if i in LAT_TRUC:
            # Lat truc do tu CAD -> phai doi dau luon goc base thi tu the base moi GIU
            # NGUYEN. R(-truc, -goc) == R(+truc, +goc) nen rpy in ra khong doi mot so nao.
            a, g_base = a.negative(), -g_base
        r, pi_, y = _rpy_quanh_truc(a, g_base)
        d += ['  <!-- %s: %s   (rpy = quay san %.2f do ve DIEM BASE) -->'
              % (KHOP_CUA_LINK[link], link, g_base),
              '  <joint name="joint_%d" type="revolute">' % i,
              '    <parent link="%s"/><child link="%s"/>' % (cha, link),
              '    <origin xyz="%.6f %.6f %.6f" rpy="%.9f %.9f %.9f"/>'
              % (v.x / 1000, v.y / 1000, v.z / 1000, r, pi_, y),
              '    <axis xyz="%.6f %.6f %.6f"/>' % (a.x, a.y, a.z),
              '    <limit lower="%.6f" upper="%.6f" effort="5" velocity="2"/>'
              % (math.radians(GIOI_HAN_KHOP[i][0]), math.radians(GIOI_HAN_KHOP[i][1])),
              '  </joint>', '']
    d += ['  <xacro:if value="$(arg use_gazebo)">',
          '    <xacro:include filename="$(find canhtay_kit)/urdf/ros2_control.xacro"/>',
          '    <xacro:include filename="$(find canhtay_kit)/urdf/tcp_native.xacro"/>',
          '  </xacro:if>',
          '</robot>']
    return '\n'.join(d) + '\n'


def main():
    doc, _ = dg.dung_tai_lieu()
    # Khep kim TRUOC khi chia link: mesh link_6 phai la tu the hai ngon CHAM NHAU, vi do
    # thuc te tren robot that cho thay TCP nam o diem cham chu khong o giua khe ho.
    _, so_oc = dgr.dong_kim(doc)
    print('KHEP KIM: quay banh rang %.4f do -> khe ho %.4f mm (%d oc di theo)'
          % (dgr.GOC_DONG, dgr.khe_ho(doc), sum(so_oc.values())))
    print()
    link_mon = chia_link(doc)
    print('CHIA LINK:')
    for k in ['base_link'] + list(CHA):
        ds = link_mon[k]
        n_x = sum(1 for o in ds if not la_oc(o.Label))
        print('  %-10s %3d mon (%2d ket cau + %3d oc vit)' % (k, len(ds), n_x, len(ds) - n_x))
    tong = sum(len(v) for v in link_mon.values())
    print('  TONG %d mon' % tong)

    truc = truc_khop(doc)
    goc = goc_link(truc)
    print()
    print('TRUC 6 KHOP (he robot, mm):')
    for link in CHA:
        p, a = truc[link]
        print('  %-8s %-20s qua (%7.2f,%7.2f,%7.2f)  huong (%6.3f,%6.3f,%6.3f)'
              % (link, KHOP_CUA_LINK[link], p.x, p.y, p.z, a.x, a.y, a.z))
    print()
    if os.environ.get('CHI_URDF'):
        print('CHI_URDF=1 -> bo qua buoc xuat mesh (mesh cu van dung: hinh hoc link khong doi)')
    else:
        xuat_stl(link_mon, goc, THU_MUC_MESH)
    with open(FILE_URDF, 'w') as f:
        f.write(sinh_urdf(truc, goc, json.load(open(FILE_QUAN_TINH))))
    print('DA GHI %s' % FILE_URDF)
    sys.stdout.flush()


if _CHAY:
    main()
