"""
Dua canhtay_nhom7_h.FCStd sang ROS 2: chia 7 link (dung_nhom7_h.LINK), xuat STL moi link trong
he truc rieng, tinh quan tinh, sinh URDF + config/khop.json cho goi canhtay_nhom7.
KHONG co bang DH: moi joint = 1 phep tinh tien + 1 truc quay, q = 0 = tu the trong FreeCAD.
CHAY TU GOC REPO:  NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/xuat_ros2_nhom7.py
"""
import json
import math
import os
import sys

import FreeCAD as App

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('NHOM7_MAIN', None))
import hinh_hoc as hh
import dung_nhom7_h as d7
import xuat_ros2 as xr
import tinh_quan_tinh as tq

GOI = os.path.join(hh.GOC, 'canhtay_nhom7/ros2/canhtay_nhom7')
FILE_URDF = os.path.join(GOI, 'urdf', 'canhtay.urdf.xacro')
THU_MUC_MESH = os.path.join(GOI, 'meshes')
FILE_KHOP = os.path.join(GOI, 'config', 'khop.json')
# User 26/09/2026: moi khop lay base = 0 va cho xoay +-90 do (khong dung tam do cu cua canhtay_moi).
# Tam hinh hoc (quet va cham trong dung_nhom7_h) chi ghi vao khop.json 'tam_hinh_hoc_do' de canh bao:
# Gazebo khong kiem tu va cham nen sim quay du +-90, robot that khop 4 dam cang U som hon.
GIOI_HAN = {i: (-90.0, 90.0) for i in range(1, 7)}
MACRO_THAN = [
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
    '  </xacro:macro>', '']


def chia_link(doc):
    """{link: [Part::Feature]} - ket cau theo d7.LINK, oc vit theo mon ket cau gan nhat."""
    obj = hh.mon(doc)
    theo_ten = {hh.ten_ngan(o.Label): o for o in obj}
    link, cua = {k: [] for k in d7.LINK}, {}
    for k, ds in d7.LINK.items():
        for t in ds:
            if t not in theo_ten:
                raise RuntimeError('khong tim thay %r' % t)
            link[k].append(theo_ten[t])
            cua[theo_ten[t].Name] = k
    con = [o for o in obj if o.Name not in cua]
    thieu = [hh.ten_ngan(o.Label) for o in con if not hh.la_oc(o.Label)]
    if thieu:
        raise RuntimeError('mon ket cau chua gan link: %s' % thieu)
    xuong = [(o.Name, o.Shape) for o in obj if o.Name in cua]
    for o in con:
        link[cua[hh.gan_nhat(o, xuong)]].append(o)
    return link


def sinh_urdf(truc, goc, qt, gioi, tcp_m):
    d = ['<?xml version="1.0"?>', '<!--',
         '  Canh tay nhom7 (chu H khop 3-4, motor 2/3 lat) - SINH TU DONG boi',
         '  canhtay_nhom7/script/xuat_ros2_nhom7.py tu mo_hinh/canhtay_nhom7_h.FCStd. DUNG SUA TAY.',
         '  Goc moi link nam tren truc khop dan dong no, huong truc = he the gioi cua file CAD,',
         '  nen moi joint chi la 1 phep TINH TIEN (rpy = 0) va q = 0 la dung tu the trong FreeCAD.',
         '  Khong co bang DH (user: do robot that roi moi lam DH).',
         '  Gioi han moi khop +-90 do quanh base (user chot); tam va cham hinh hoc xem config/khop.json.',
         '-->',
         '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="canhtay_nhom7">', '',
         '  <xacro:arg name="use_gazebo" default="false"/>',
         '  <xacro:property name="mesh" value="package://canhtay_nhom7/meshes"/>', ''] + MACRO_THAN
    d += ['  <link name="world"/>',
          '  <joint name="world_fixed" type="fixed"><parent link="world"/><child link="base_link"/></joint>', '']
    for link in ['base_link'] + list(xr.CHA):
        r, g, b = xr.MAU[link]
        q = qt[link]
        c = [v / 1000.0 for v in q['tam_khoi']]
        I = q['quan_tinh']
        d.append('  <xacro:than ten="%s" mau_r="%g" mau_g="%g" mau_b="%g" m="%.5f"'
                 ' cx="%.6f" cy="%.6f" cz="%.6f"'
                 ' ixx="%.9f" ixy="%.9f" ixz="%.9f" iyy="%.9f" iyz="%.9f" izz="%.9f"/>'
                 % (link, r, g, b, q['khoi_luong'], c[0], c[1], c[2],
                    I[0][0], I[0][1], I[0][2], I[1][1], I[1][2], I[2][2]))
    d.append('')
    for i, link in enumerate(xr.CHA, 1):
        cha = xr.CHA[link]
        v = goc[link] - goc[cha]
        a = truc[link][1]
        lo, hi = gioi[i]
        d += ['  <!-- %s: %s -->' % (xr.KHOP_CUA_LINK[link], link),
              '  <joint name="joint_%d" type="revolute">' % i,
              '    <parent link="%s"/><child link="%s"/>' % (cha, link),
              '    <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>' % (v.x / 1000, v.y / 1000, v.z / 1000),
              '    <axis xyz="%.6f %.6f %.6f"/>' % (a.x, a.y, a.z),
              '    <limit lower="%.6f" upper="%.6f" effort="5" velocity="2"/>'
              % (math.radians(lo), math.radians(hi)),
              '  </joint>', '']
    d += ['  <!-- diem cuoi: noi hai ngon kim cham nhau (dung_nhom7_h.diem_tcp). revolute 0..0 chu',
          '       khong fixed: fixed bi Gazebo gop (lump) vao link_6, PosePublisher khong thay. -->',
          '  <link name="tcp">',
          '    <visual><geometry><sphere radius="0.006"/></geometry>',
          '      <material name="do_tcp"><color rgba="1 0 0 1"/></material></visual>',
          '    <inertial><mass value="0.000001"/>',
          '      <inertia ixx="1e-12" ixy="0" ixz="0" iyy="1e-12" iyz="0" izz="1e-12"/></inertial>',
          '  </link>',
          '  <joint name="tcp_joint" type="revolute">',
          '    <parent link="link_6"/><child link="tcp"/>',
          '    <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>' % (tcp_m.x, tcp_m.y, tcp_m.z),
          '    <axis xyz="0 0 1"/><limit lower="0" upper="0" effort="0" velocity="0"/>',
          '  </joint>', '',
          '  <xacro:if value="$(arg use_gazebo)">',
          '    <xacro:include filename="$(find canhtay_nhom7)/urdf/ros2_control.xacro"/>',
          '    <xacro:include filename="$(find canhtay_nhom7)/urdf/tcp_gazebo.xacro"/>',
          '  </xacro:if>', '</robot>']
    return '\n'.join(d) + '\n'


def main():
    doc = App.openDocument(d7.FILE_RA)
    with open(d7.FILE_BAO_CAO) as f:
        bao = json.load(f)
    link_mon = chia_link(doc)
    tho = xr.truc_khop(doc)
    truc = {}
    for i, link in enumerate(xr.CHA, 1):
        p, a = tho[link]
        truc[link] = (p, a if a.dot(d7.HUONG_QUY_UOC[i]) > 0 else a * -1)
    goc = xr.goc_link(truc)
    xr.xuat_stl(link_mon, goc, THU_MUC_MESH)
    qt = {}
    for link in ['base_link'] + list(xr.CHA):
        m, c, I = tq.quan_tinh_link(link_mon[link], goc[link])
        qt[link] = {'khoi_luong': round(m, 6), 'tam_khoi': [round(c.x, 4), round(c.y, 4), round(c.z, 4)],
                    'quan_tinh': [[round(v, 10) for v in h] for h in I]}
    tcp = d7.diem_tcp(doc)
    tcp_m = (tcp - goc['link_6']) * 0.001
    gioi = GIOI_HAN
    os.makedirs(os.path.dirname(FILE_URDF), exist_ok=True)
    os.makedirs(os.path.dirname(FILE_KHOP), exist_ok=True)
    with open(FILE_URDF, 'w') as f:
        f.write(sinh_urdf(truc, goc, qt, gioi, tcp_m))
    khop = {
        'truc_mm': {'joint_%d' % i: d7.vl(truc[l][0]) + d7.vl(truc[l][1]) for i, l in enumerate(xr.CHA, 1)},
        'gioi_han_do': {str(i): [round(gioi[i][0], 3), round(gioi[i][1], 3)] for i in range(1, 7)},
        'tam_hinh_hoc_do': bao['gioi_han_hinh_hoc'],
        'tcp_mm': d7.vl(tcp), 'tcp_link6_m': [round(tcp_m.x, 6), round(tcp_m.y, 6), round(tcp_m.z, 6)],
        'khoi_luong_kg': {k: v['khoi_luong'] for k, v in qt.items()},
    }
    with open(FILE_KHOP, 'w') as f:
        json.dump(khop, f, indent=2)
    for i, l in enumerate(xr.CHA, 1):
        print('KHOP %d qua %s huong %s gioi han %s' % (i, d7.vl(truc[l][0]), d7.vl(truc[l][1]), gioi[i]))
    print('TCP %s mm (link_6: %s m)' % (d7.vl(tcp), khop['tcp_link6_m']))
    print('DA GHI %s + %s' % (FILE_URDF, FILE_KHOP))
    sys.stdout.flush()


if _CHAY:
    main()
