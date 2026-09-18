"""
Kiem chung canh tay mesh (canhtay.urdf.xacro) DUNG BANG thiet ke trong FreeCAD.

Y tuong: doc 7 file STL, dat lai theo dung origin cua tung joint o q = 0, roi so
bao (bounding box) cua ca cum voi so do TRUC TIEP tu file CAD. Trung nhau nghia la
mo hinh ROS2 khong bi lech / thieu / thua mon nao so voi FreeCAD.
"""
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro

GOI = 'canhtay_kit'
# Bao cua ca bo lap rap do TRUC TIEP tu canhtay_moi/mo_hinh/canhtay.FCStd (mm), he robot.
# Sinh boi canhtay_moi/script/doc_kit.py -> muc '0. TOAN BO CANH TAY (cum lap rap)'.
CAD_BAO = np.array([171.57, 314.33, 261.95])
# 6 truc khop do tu dia horn trong FreeCAD (mm + huong don vi) - xuat_ros2.py in ra.
CAD_TRUC = {
    'joint_1': ((0.00, 0.00, 77.20), (0.000, 0.000, 1.000)),
    'joint_2': ((33.43, -19.80, 92.60), (0.968, -0.250, 0.000)),
    'joint_3': ((-31.94, -75.02, 166.94), (0.968, -0.250, 0.000)),
    'joint_4': ((-5.15, 28.77, 241.40), (-0.972, 0.232, 0.027)),
    'joint_5': ((43.84, 85.25, 245.56), (0.233, 0.969, 0.077)),
    'joint_6': ((62.66, 109.33, 252.34), (-0.118, -0.050, 0.992)),
}


def _thu_muc():
    for goc in os.environ.get('AMENT_PREFIX_PATH', '').split(':'):
        d = os.path.join(goc, 'share', GOI)
        if os.path.isdir(os.path.join(d, 'meshes')):
            return d
    pytest.skip('chua colcon build canhtay_arm')


def _urdf():
    d = _thu_muc()
    return ET.fromstring(xacro.process_file(os.path.join(d, 'urdf', 'canhtay.urdf.xacro')).toxml())


def _doc_stl(duong):
    """STL nhi phan -> (n, 3) dinh, don vi mm."""
    with open(duong, 'rb') as f:
        f.read(80)
        n = struct.unpack('<I', f.read(4))[0]
        raw = f.read(n * 50)
    v = np.frombuffer(bytearray(raw), dtype=np.uint8).reshape(n, 50)[:, 12:48].copy()
    return v.view('<f4').reshape(n * 3, 3).astype(float)


def _goc_link():
    """{ten_link: goc (mm) trong he the gioi} bang cach cong don origin cac joint o q = 0."""
    r = _urdf()
    cha = {}
    for j in r.findall('joint'):
        o = j.find('origin')                      # world_fixed khong co <origin>
        t = '0 0 0' if o is None else o.get('xyz', '0 0 0')
        xyz = np.array([float(x) for x in t.split()]) * 1000
        cha[j.find('child').get('link')] = (j.find('parent').get('link'), xyz)
    goc = {'world': np.zeros(3)}
    for _ in range(len(cha) + 1):
        for con, (me, xyz) in cha.items():
            if me in goc and con not in goc:
                goc[con] = goc[me] + xyz
    return goc


def test_truc_khop_dung_nhu_trong_freecad():
    """6 joint phai dung vi tri + huong truc da do tu dia horn trong FreeCAD."""
    r = _urdf()
    goc = _goc_link()
    for j in r.findall('joint'):
        ten = j.get('name')
        if ten not in CAD_TRUC:
            continue
        p_cad, a_cad = CAD_TRUC[ten]
        me = j.find('parent').get('link')
        xyz = np.array([float(x) for x in j.find('origin').get('xyz').split()]) * 1000
        p = goc[me] + xyz
        assert np.allclose(p, p_cad, atol=0.02), (ten, p, p_cad)
        a = np.array([float(x) for x in j.find('axis').get('xyz').split()])
        assert np.allclose(a, a_cad, atol=0.002), (ten, a, a_cad)


def _R_rpy(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (np.cos(r), np.sin(r), np.cos(p),
                              np.sin(p), np.cos(y), np.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def test_rpy_cua_joint_la_phep_quay_QUANH_CHINH_TRUC_KHOP():
    """<origin rpy> nuong san goc base vao URDF, nen q = 0 ra DIEM BASE chu khong phai
    tu the gap cua file CAD.

    Phep quay do BAT BUOC phai quanh dung truc cua khop ay: neu khong, truc khai bao
    trong <axis> se khong con la truc that sau khi ap origin, va moi goc khop deu lech.
    """
    r = _urdf()
    for j in r.findall('joint'):
        if j.get('name') not in CAD_TRUC:
            continue
        rpy = np.array([float(x) for x in j.find('origin').get('rpy').split()])
        a = np.array([float(x) for x in j.find('axis').get('xyz').split()])
        R = _R_rpy(rpy)
        assert np.allclose(R @ a, a, atol=1e-5), (j.get("name"), R @ a, a)   # 1e-5: axis trong file lam tron 6 chu so
        goc = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
        assert goc < 90.0, (j.get('name'), goc)   # goc base deu nho hon 90 do


def test_gop_7_link_lai_dung_bang_ban_lap_trong_freecad():
    """Bao cua ca cum phai trung so do tu FreeCAD.

    _goc_link() cong don RIENG xyz, bo qua rpy - co y: xyz la vector giua 2 truc khop do
    trong he THAN cua link cha, ma o TU THE CAD moi he than deu trung he the gioi. Nen
    phep cong don nay van tai dung tu the CAD, du q = 0 cua URDF gio la DIEM BASE.
    Mesh cung van duoc ve trong he CAD, nen hai thu khop nhau.
    """
    d = _thu_muc()
    goc = _goc_link()
    diem = []
    for ten, g in goc.items():
        p = os.path.join(d, 'meshes', '%s.stl' % ten)
        if os.path.exists(p):
            diem.append(_doc_stl(p) + g)
    assert len(diem) == 7, len(diem)
    v = np.vstack(diem)
    bao = v.max(axis=0) - v.min(axis=0)
    # sai so luoi 0.8 mm -> bao co the lech toi ~1 mm moi chieu
    assert np.allclose(bao, CAD_BAO, atol=1.5), (bao, CAD_BAO)
    assert abs(v[:, 2].min()) < 1.0, v[:, 2].min()      # mat day de van o z = 0


def test_moi_link_co_mesh_va_khong_link_nao_rong():
    d = _thu_muc()
    r = _urdf()
    ten = [l.get('name') for l in r.findall('link') if l.get('name') != 'world']
    assert ten == ['base_link'] + ['link_%d' % i for i in range(1, 7)], ten
    for t in ten:
        p = os.path.join(d, 'meshes', '%s.stl' % t)
        assert os.path.exists(p), p
        assert len(_doc_stl(p)) > 3000, (t, len(_doc_stl(p)))
