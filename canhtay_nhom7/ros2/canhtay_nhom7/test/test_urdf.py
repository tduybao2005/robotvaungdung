"""URDF nhom7 khop voi FreeCAD (config/khop.json do xuat_ros2_nhom7.py sinh)."""
import json
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

GOI = 'canhtay_nhom7'
KHOP = ['joint_%d' % i for i in range(1, 7)]


def _share():
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory(GOI)
    except Exception:
        pytest.skip('chua colcon build canhtay_nhom7')


def _urdf(gz):
    f = os.path.join(_share(), 'urdf', 'canhtay.urdf.xacro')
    return ET.fromstring(xacro.process_file(f, mappings={'use_gazebo': 'true' if gz else 'false'}).toxml())


def _khop():
    with open(os.path.join(_share(), 'config', 'khop.json')) as f:
        return json.load(f)


def _joint(r):
    return {e.get('name'): e for e in r.findall('joint')}


def test_du_6_khop_quay_va_tcp_khong_lump():
    j = _joint(_urdf(False))
    assert all(j[k].get('type') == 'revolute' for k in KHOP)
    lim = j['tcp_joint'].find('limit')
    assert j['tcp_joint'].get('type') == 'revolute'
    assert float(lim.get('lower')) == 0.0 == float(lim.get('upper'))


def test_goc_link_nam_tren_truc_khop_cad():
    j, k = _joint(_urdf(False)), _khop()
    tong = np.zeros(3)
    for ten in KHOP:
        o = j[ten].find('origin')
        assert o.get('rpy') == '0 0 0'
        tong += np.array([float(x) for x in o.get('xyz').split()])
        # moi origin in %.6f (sai +-5e-7 m) -> cong 6 bac toi 3e-6
        assert np.allclose(tong, np.array(k['truc_mm'][ten][:3]) / 1000.0, atol=5e-6), ten


def test_huong_truc_theo_quy_uoc():
    j = _joint(_urdf(False))
    # dung_nhom7_h.HUONG_QUY_UOC sau khi dung cang tay: 1 +Z, 2-3-4 +Y, 5 +Z (ra dau kim), 6 -X
    quy = {1: (2, 1), 2: (1, 1), 3: (1, 1), 4: (1, 1), 5: (2, 1), 6: (0, -1)}   # (thanh phan, dau)
    for i, (c, dau) in quy.items():
        a = [float(x) for x in j['joint_%d' % i].find('axis').get('xyz').split()]
        assert dau * a[c] > 0.9, (i, a)


def test_gioi_han_theo_khop_json_va_0_nam_trong():
    j, k = _joint(_urdf(False)), _khop()
    for i in range(1, 7):
        lim = j['joint_%d' % i].find('limit')
        lo, hi = float(lim.get('lower')), float(lim.get('upper'))
        assert np.allclose([lo, hi], np.radians(k['gioi_han_do'][str(i)]), atol=1e-6), i
        assert lo < 0.0 < hi, i


def test_tcp_tai_base_trung_cad():
    j, k = _joint(_urdf(False)), _khop()
    p = sum(np.array([float(x) for x in j[t].find('origin').get('xyz').split()]) for t in KHOP)
    p = p + np.array([float(x) for x in j['tcp_joint'].find('origin').get('xyz').split()])
    assert np.allclose(p, np.array(k['tcp_mm']) / 1000.0, atol=5e-6), p


def test_mesh_du_7_file():
    for l in ['base_link'] + ['link_%d' % i for i in range(1, 7)]:
        assert os.path.getsize(os.path.join(_share(), 'meshes', l + '.stl')) > 1000, l


def test_ros2_control_6_khop_deu_co_lenh_vi_tri_va_plugin_pose():
    r = _urdf(True)
    rc = r.find('ros2_control')
    ds = rc.findall('joint')
    assert [e.get('name') for e in ds] == KHOP
    assert all(e.find('command_interface').get('name') == 'position' for e in ds)
    assert any(p.get('filename') == 'gz-sim-pose-publisher-system' for p in r.iter('plugin'))


def test_controller_6_khop_tu_choi_lenh_thieu():
    with open(os.path.join(_share(), 'config', 'controllers.yaml')) as f:
        p = yaml.safe_load(f)['arm_controller']['ros__parameters']
    assert p['joints'] == KHOP and p['allow_partial_joints_goal'] is False
