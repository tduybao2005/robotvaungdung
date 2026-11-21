"""URDF ct3_robot_1 khop so do tren STEP (config/khop.json do ct3_robot/script/tao_goi.py sinh) va mesh
dung hinh STEP - 'dung giong STEP'."""
import json
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

GOI = 'ct3_robot_1'
NUA_PI = '1.570796'


def _share():
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory(GOI)
    except Exception:
        pytest.skip('chua colcon build ' + GOI)


def _urdf(gz):
    f = os.path.join(_share(), 'urdf', 'canhtay.urdf.xacro')
    return ET.fromstring(xacro.process_file(f, mappings={'use_gazebo': 'true' if gz else 'false'}).toxml())


def _khop():
    with open(os.path.join(_share(), 'config', 'khop.json')) as f:
        return json.load(f)


def _joint(r):
    return {e.get('name'): e for e in r.findall('joint')}


def _xyz(e):
    return np.array([float(x) for x in e.get('xyz').split()])


def _doc_stl(duong):
    """STL nhi phan -> (n, 3) dinh, mm."""
    with open(duong, 'rb') as f:
        raw = f.read()
    n = int(np.frombuffer(raw, dtype='<u4', count=1, offset=80)[0])
    assert len(raw) == 84 + 50 * n, duong
    v = np.frombuffer(raw, dtype=np.uint8, count=50 * n, offset=84).reshape(n, 50)[:, 12:48].copy()
    return v.view('<f4').reshape(n * 3, 3).astype(float)


def _rod(a, goc):
    a = np.asarray(a, dtype=float) / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(goc) * K + (1 - np.cos(goc)) * K @ K


def _goc_link_mm(k):
    g = {'base_link': np.zeros(3)}
    for t in k['khop']:
        g[k['khop_cha_con'][t][1]] = np.array(k['truc_mm'][t][:3])
    return g


def test_du_khop_quay_va_tcp_khong_lump():
    j, k = _joint(_urdf(False)), _khop()
    assert sorted(t for t, e in j.items() if e.get('type') == 'revolute' and t != 'tcp_joint') == k['khop']
    lim = j['tcp_joint'].find('limit')
    assert j['tcp_joint'].get('type') == 'revolute' and lim.get('lower') == '0' == lim.get('upper')
    assert j['tcp_joint'].find('parent').get('link') == k['tcp_link']


def test_goc_link_nam_tren_truc_khop_step():
    j, k = _joint(_urdf(False)), _khop()
    tong = np.zeros(3)
    for t in k['khop']:
        o = j[t].find('origin')
        assert o.get('rpy') == '0 0 0'
        tong += _xyz(o)
        assert np.allclose(tong, np.array(k['truc_mm'][t][:3]) / 1000.0, atol=5e-6), t


def test_huong_truc_bang_khop_json():
    j, k = _joint(_urdf(False)), _khop()
    for t in k['khop']:
        assert np.allclose(_xyz(j[t].find('axis')), k['truc_mm'][t][3:], atol=1e-6), t


def test_gioi_han_pm90_moi_khop():
    j, k = _joint(_urdf(False)), _khop()
    for t in k['khop']:
        lim = j[t].find('limit')
        assert (lim.get('lower'), lim.get('upper')) == ('-' + NUA_PI, NUA_PI), t
        assert k['gioi_han_do'][t] == [-90.0, 90.0]


def test_tcp_tai_base_trung_step():
    j, k = _joint(_urdf(False)), _khop()
    p = sum(_xyz(j[t].find('origin')) for t in k['khop']) + _xyz(j['tcp_joint'].find('origin'))
    assert np.allclose(p, np.array(k['tcp_mm']) / 1000.0, atol=5e-6), p


def test_mesh_dung_hinh_step():
    """STL (mm, he link) + goc link = dung hop bao cua khoi STEP (sai <= do min luoi)."""
    k = _khop()
    g, dl = _goc_link_mm(k), k['do_lech_mm'] + 0.05
    for link, bb in k['bbox_step_mm'].items():
        P = _doc_stl(os.path.join(_share(), 'meshes', link + '.stl')) + g[link]
        lo, hi, b0, b1 = P.min(0), P.max(0), np.array(bb[:3]), np.array(bb[3:])
        assert np.all(lo >= b0 - 0.05) and np.all(hi <= b1 + 0.05), link
        assert np.all(lo <= b0 + dl) and np.all(hi >= b1 - dl), link


def test_dap_an_khop_json_trung_urdf_va_vi_du_duoi_de_z_am():
    """Dap an diem cuoi ma kiem_gioi_han dung (xoay tu khop cuoi ve khop dau quanh truc trong
    khop.json) = dong hoc theo URDF (chuoi origin + axis) o moi tu the thu; tu the vi du 'duoi_de'
    dua dau tay xuong DUOI mat de (z < -50 mm) - CT3 khong co san, lenh nay phai di nguyen."""
    from ct3_robot_1.kiem_gioi_han import dap_an_tcp
    j, k = _joint(_urdf(False)), _khop()

    def urdf_fk(q):
        R, p = np.eye(3), np.zeros(3)
        for t in k['khop']:
            p = p + R @ _xyz(j[t].find('origin'))
            R = R @ _rod(_xyz(j[t].find('axis')), q[t])
        return p + R @ _xyz(j['tcp_joint'].find('origin'))

    rng = np.random.default_rng(3)
    thu = [dict(zip(k['khop'], k['vi_du']['duoi_de']))] + \
          [dict(zip(k['khop'], rng.uniform(-1.5708, 1.5708, len(k['khop'])))) for _ in range(20)]
    for q in thu:                         # URDF ghi origin %.6f m -> sai so lam tron ~1e-6 m
        assert np.allclose(dap_an_tcp(k, q), urdf_fk(q), atol=5e-6), q
    assert urdf_fk(thu[0])[2] < -0.05, urdf_fk(thu[0])
    assert all(-1.570796 <= v <= 1.570796 for v in k['vi_du']['duoi_de'])


def test_ros2_control_moi_khop_lenh_vi_tri_va_plugin_pose():
    r, k = _urdf(True), _khop()
    ds = r.find('ros2_control').findall('joint')
    assert [e.get('name') for e in ds] == k['khop']
    assert all(e.find('command_interface').get('name') == 'position' for e in ds)
    assert any(p.get('filename') == 'gz-sim-pose-publisher-system' for p in r.iter('plugin'))


def test_controller_moi_khop_tu_choi_lenh_thieu():
    with open(os.path.join(_share(), 'config', 'controllers.yaml')) as f:
        p = yaml.safe_load(f)['arm_controller']['ros__parameters']
    assert p['joints'] == _khop()['khop'] and p['allow_partial_joints_goal'] is False


def test_diem_cuoi_lay_tu_plugin_khong_qua_dong_hoc():
    from ct3_robot_1 import tcp_gazebo
    assert tcp_gazebo.TOPIC_GAZEBO == '/model/%s/pose' % GOI
    with open(tcp_gazebo.__file__) as f:
        nguon = f.read()
    assert 'cong_lenh' not in nguon and 'khung(' not in nguon and 'rodrigues' not in nguon
