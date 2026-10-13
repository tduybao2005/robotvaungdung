"""URDF xe mecanum khop thong_so.yaml + hinh_hoc. Can colcon build (xacro dung $(find xe_mecanum))."""
import os
import xml.etree.ElementTree as ET

import pytest
import xacro

from xe_mecanum import hinh_hoc as hh

TS = hh.doc()
KHOP = ['khop_banh_%d' % i for i in range(1, 5)]


def _share():
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')


def _urdf(gz=False, ten='robot1'):
    f = os.path.join(_share(), 'urdf', 'xe_mecanum.urdf.xacro')
    return ET.fromstring(xacro.process_file(
        f, mappings={'use_gazebo': 'true' if gz else 'false', 'ten': ten}).toxml())


def _so(s):
    return [float(v) for v in s.split()]


def test_4_khop_banh_lien_tuc_dung_tam_va_truc():
    j = {e.get('name'): e for e in _urdf().findall('joint')}
    assert sorted(j) == KHOP
    for so in hh.BANH:
        e = j['khop_banh_%d' % so]
        assert e.get('type') == 'continuous'
        assert e.find('parent').get('link') == 'base_link'
        assert e.find('child').get('link') == 'banh_%d' % so
        assert _so(e.find('origin').get('xyz')) == pytest.approx([v / 1000 for v in hh.tam_banh(TS, so)])
        assert _so(e.find('axis').get('xyz')) == pytest.approx(hh.truc_khop(so))


def test_banh_dung_mesh_loai_va_va_cham_cau():
    links = {e.get('name'): e for e in _urdf().findall('link')}
    for so in hh.BANH:
        l = links['banh_%d' % so]
        assert l.find('visual/geometry/mesh').get('filename').endswith('banh_%s.stl' % hh.loai(TS, so))
        assert float(l.find('collision/geometry/sphere').get('radius')) == pytest.approx(0.024)


def test_ma_sat_banh_theo_loai():
    gz = {e.get('reference'): e for e in _urdf().findall('gazebo') if e.get('reference')}
    for so in hh.BANH:
        e = gz['banh_%d' % so]
        assert float(e.find('mu1').text) == 1.0 and float(e.find('mu2').text) == 0.0
        assert tuple(_so(e.find('fdir1').text)) == hh.fdir1(hh.loai(TS, so))


def test_khoi_luong_tong_400g_va_quan_tinh_duong():
    tong = 0.0
    for l in _urdf().findall('link'):
        i = l.find('inertial')
        tong += float(i.find('mass').get('value'))
        q = i.find('inertia')
        for k in ('ixx', 'iyy', 'izz'):
            assert float(q.get(k)) > 0, (l.get('name'), k)
    assert tong == pytest.approx(TS['khoi_luong_g']['ca_xe'] / 1000)


def test_va_cham_than_la_hop_mica():
    b = {e.get('name'): e for e in _urdf().findall('link')}['base_link']
    assert _so(b.find('collision/geometry/box').get('size')) == pytest.approx([0.177, 0.1285, 0.005])
    assert _so(b.find('collision/origin').get('xyz')) == pytest.approx([0, 0, 0.0465])


def test_mesh_da_xuat_tu_freecad():
    for ten in ('base_link', 'banh_A', 'banh_B'):
        assert os.path.getsize(os.path.join(_share(), 'meshes', ten + '.stl')) > 10000, ten


def test_plugin_gazebo_moi_xe_rieng():
    r = _urdf(gz=True, ten='robot9')
    assert r.find('ros2_control') is None
    pl = list(r.iter('plugin'))
    jc = [p.find('joint_name').text for p in pl if p.get('filename') == 'gz-sim-joint-controller-system']
    assert jc == KHOP
    js = next(p for p in pl if p.get('filename') == 'gz-sim-joint-state-publisher-system')
    assert js.find('topic').text == '/robot9/joint_states'
    od = next(p for p in pl if p.get('filename') == 'gz-sim-odometry-publisher-system')
    assert {k: od.find(k).text for k in ('odom_frame', 'robot_base_frame', 'odom_topic', 'tf_topic')} == {
        'odom_frame': 'robot9/odom', 'robot_base_frame': 'robot9/base_link',
        'odom_topic': '/robot9/odom', 'tf_topic': '/robot9/tf_odom'}
