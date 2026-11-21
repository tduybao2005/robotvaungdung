"""Launch thu HAI tren Pi (08/11/2026): phan cua cac ban, KHONG Nav2, laptop khong chay gi - Pi tu dinh vi bang
lidar (rf2o + map_server + AMCL + tu_dinh_vi + toa_do_xe) va doi_xung nhan /xe_that/vrobot."""
import importlib.util
import os

import pytest
import yaml


def _share(goi):
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory(goi)
    except Exception:
        pytest.skip('chua colcon build %s' % goi)


def _nap(ten='vrobot.launch.py'):
    f = os.path.join(_share('xe_that'), 'launch', ten)
    spec = importlib.util.spec_from_file_location(ten.replace('.', '_'), f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _chu(c, x):
    if isinstance(x, str):
        return x
    return x.perform(c) if hasattr(x, 'perform') else ''.join(_chu(c, t) for t in x)


def _phang(ds):
    from launch.actions import GroupAction
    ra = []
    for a in ds:
        ra += _phang(a.get_sub_entities()) if isinstance(a, GroupAction) else [a]
    return ra


def _cac_node():
    from launch import LaunchContext
    m = _nap()
    ban_do = os.path.join(_share('xe_mecanum'), 'ban_do', 'phong_lop.yaml')
    return LaunchContext(), m.cac_node('xe_that', ban_do, os.path.join(_share('xe_that'), 'launch')), ban_do


def test_tham_so_mac_dinh():
    a = {x.name: x for x in _nap().generate_launch_description().get_launch_arguments()}
    assert set(a) == {'ten', 'ban_do'}
    assert ''.join(t.text for t in a['ten'].default_value) == 'xe_that'
    assert ''.join(t.text for t in a['ban_do'].default_value).endswith(os.path.join('ban_do', 'phong_lop.yaml'))


def test_lidar_launch_co_tham_so_ra():
    a = {x.name: x for x in _nap('lidar.launch.py').generate_launch_description().get_launch_arguments()}
    assert ''.join(t.text for t in a['ra'].default_value) == 'scan_pi'      # che do thay: laptop chep sang scan


def test_include_lidar_ra_scan_va_motor_het_han():
    from launch.actions import IncludeLaunchDescription
    c, ds, _ = _cac_node()
    inc = {os.path.basename(_chu(c, a.launch_description_source._LaunchDescriptionSource__location)):
           {_chu(c, k): _chu(c, v) for k, v in a.launch_arguments}
           for a in _phang(ds) if isinstance(a, IncludeLaunchDescription)}
    assert set(inc) == {'lidar.launch.py', 'xe_that.launch.py'}
    assert inc['lidar.launch.py']['ra'] == 'scan' and inc['lidar.launch.py']['goc_bo_sau_do'] == '0'
    assert inc['xe_that.launch.py']['het_han'] == '0.5'


def test_chi_dinh_vi_va_doi_xung_khong_nav2():
    c, ds, ban_do = _cac_node()
    node = {n.node_executable: n for n in _phang(ds) if hasattr(n, 'node_executable')}
    assert set(node) == {'static_transform_publisher', 'rf2o_laser_odometry_node', 'map_server', 'amcl',
                         'lifecycle_manager', 'tu_dinh_vi', 'toa_do_xe', 'doi_xung'}
    for khong in ('bt_navigator', 'controller_server', 'planner_server', 'kiem_dich', 'rviz2'):
        assert khong not in node
    ms = node['map_server']._Node__parameters
    # launch_ros giu chuoi dang yaml ('...\n...\n') -> yaml.safe_load
    assert any(isinstance(p, dict) and any(_chu(c, k) == 'yaml_filename' and yaml.safe_load(_chu(c, v)) == ban_do
                                           for k, v in p.items()) for p in ms)
    lm = node['lifecycle_manager']._Node__parameters[0]
    lm = {_chu(c, k): v for k, v in lm.items()}
    assert [yaml.safe_load(_chu(c, x)) for x in lm['node_names']] == ['map_server', 'amcl']
    dx = {_chu(c, k): v for k, v in node['doi_xung']._Node__parameters[0].items()}
    v = dx['xung_toi_thieu']
    assert float(v if isinstance(v, float) else yaml.safe_load(_chu(c, v))) == pytest.approx(0.2)      # xe that: nhip + gui lai vrobot


def test_tf_lidar_trung_urdf():
    xacro = pytest.importorskip('xacro')
    import xml.etree.ElementTree as ET
    from xe_mecanum import hinh_hoc as hh
    ts = hh.doc(os.path.join(_share('xe_mecanum'), 'config', 'thong_so.yaml'))
    a = _nap().tf_lidar(ts)
    xyz = [float(a[a.index(k) + 1]) for k in ('--x', '--y', '--z')]
    urdf = ET.fromstring(xacro.process_file(os.path.join(_share('xe_mecanum'), 'urdf', 'xe.urdf.xacro')).toxml())
    tong = [0.0, 0.0, 0.0]
    for khop in ('khop_lidar', 'khop_lidar_quet'):
        j = next((j for j in urdf.iter('joint') if j.get('name') == khop), None)
        if j is None:                                   # ten khop lidar co the khac: lay khop co con = 'lidar'
            j = next(j for j in urdf.iter('joint') if j.find('child').get('link') == 'lidar')
        o = j.find('origin')
        assert o.get('rpy', '0 0 0').split() == ['0', '0', '0']
        tong = [t + float(v) for t, v in zip(tong, o.get('xyz').split())]
    assert xyz == pytest.approx(tong, abs=1e-6)


def test_thieu_goi_ra_cach_co():
    m = _nap()
    assert m.thieu_goi(lambda g: True) == []
    thieu = dict(m.thieu_goi(lambda g: g not in ('nav2_amcl', 'rf2o_laser_odometry')))
    assert thieu == {'nav2_amcl': 'sudo apt install ros-jazzy-nav2-amcl', 'rf2o_laser_odometry': './dong_bo_pi.py xe1 / xe7'}


def _tao(monkeypatch, trung=(), dang='', thieu=()):
    from launch import LaunchContext
    m = _nap()
    monkeypatch.setenv('ROS_DOMAIN_ID', '213')
    monkeypatch.setattr(m, 'thieu_goi', lambda: list(thieu))
    monkeypatch.setattr(m, '_ps', lambda: dang)
    monkeypatch.setattr(m, '_iw', lambda: '')
    monkeypatch.setattr(m, '_node_trong_domain', lambda: list(trung))
    c = LaunchContext()
    c.launch_configurations.update(ten='xe_that', ban_do=os.path.join(_share('xe_mecanum'), 'ban_do', 'phong_lop.yaml'))
    return m._tao(c)


def test_tu_choi_khi_trung(monkeypatch):
    with pytest.raises(RuntimeError, match='nav2_amcl -> sudo apt install'):
        _tao(monkeypatch, thieu=[('nav2_amcl', 'sudo apt install ros-jazzy-nav2-amcl')])
    with pytest.raises(RuntimeError, match='dang chay'):
        _tao(monkeypatch, dang='123 /home/pi/xe_ws/install/xe_that/lib/xe_that/nut_xe_that\n')
    with pytest.raises(RuntimeError, match='dieu_khien.launch.py'):
        _tao(monkeypatch, trung=['/amcl', '/xe_that/doi_xung'])
    assert len(_tao(monkeypatch)) > 5
