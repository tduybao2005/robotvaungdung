"""dieu_khien.launch.py: MOT launch tren laptop thay (07/11/2026) = dan_duong xe that (Nav2 + RViz + kiem_dich) +
cua so chon_diem, tu dat domain theo xe. Thieu goi thi in dung mot lenh apt; domain da co Nav2 (may khac) thi dung."""
import importlib.util
import os

import pytest

from xe_mecanum import dieu_khien as dk


def _share():
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')


def test_domain_theo_xe():
    assert dk.domain_cua('xe7', '') == 60
    assert dk.domain_cua('xe1', '') == 58                       # 10/11/2026 user: them lai xe1
    assert dk.domain_cua('xe7', '213') == 213                   # thu o domain rieng
    for la in ('xe9', 'nha'):
        with pytest.raises(ValueError, match='chi: xe1, xe7$'):
            dk.domain_cua(la, '')


def test_goi_thieu_ra_lenh_apt():
    assert dk.goi_thieu(lambda g: True, lambda m: True) == []
    thieu = dk.goi_thieu(lambda g: g != 'nav2_bringup', lambda m: m != 'matplotlib')
    assert thieu == ['ros-jazzy-nav2-bringup', 'python3-matplotlib']
    assert dk.lenh_apt(thieu) == 'sudo apt install ros-jazzy-nav2-bringup python3-matplotlib'
    het = dk.goi_thieu(lambda g: False, lambda m: False)
    assert len(het) == len(set(het))
    assert {'ros-jazzy-navigation2', 'ros-jazzy-nav2-bringup', 'ros-jazzy-joint-state-publisher', 'ros-jazzy-xacro',
            'python3-scipy', 'python3-pil', 'python3-matplotlib', 'python3-yaml'} <= set(het)


def test_moi_truong_mang_mo_subnet():
    # may thay dat LOCALHOST (hoc ROS 1 may) thi khong thay Pi qua Wi-Fi
    assert dk.moi_truong_mang({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}) == {
        'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}
    assert dk.moi_truong_mang({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'OFF'}) == {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}
    assert dk.moi_truong_mang({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}) == {}
    assert dk.moi_truong_mang({}) == {}
    assert dk.moi_truong_mang({'ROS_LOCALHOST_ONLY': '1'}) == {'ROS_LOCALHOST_ONLY': '0'}


def test_nav2_dang_chay_thi_bao():
    # laptop user va laptop thay cung chay dan_duong o domain 60 (07/11/2026): hai Nav2 cung lai mot xe
    ten = ['/xe_that/doi_xung', '/amcl', '/bt_navigator', '/talker', '/xe_that/toa_do_xe', '/controller_server',
           '/launch_ros_123', '/app_xe']
    assert dk.nav2_dang_chay(ten) == ['/xe_that/doi_xung', '/amcl', '/bt_navigator', '/controller_server']
    assert dk.nav2_dang_chay(['/xe_that/nut_xe_that', '/xe_that/loc_lidar', '/xe_that/sllidar_node']) == []


def test_canh_bao_tiet_kiem():
    c = dk.canh_bao_tiet_kiem('X7.6 Robotic Vision', 'default')
    assert 'nmcli connection modify "X7.6 Robotic Vision" 802-11-wireless.powersave 2' in c
    assert dk.canh_bao_tiet_kiem('X7.6 Robotic Vision', 'enable')
    assert dk.canh_bao_tiet_kiem('X7.6 Robotic Vision', 'disable') is None
    assert dk.canh_bao_tiet_kiem('X7.6 Robotic Vision', '2 (disable)') is None
    assert dk.canh_bao_tiet_kiem('', '') is None                # khong co Wi-Fi (cap mang): im


def _nap():
    f = os.path.join(_share(), 'launch', 'dieu_khien.launch.py')
    spec = importlib.util.spec_from_file_location('dieu_khien_launch', f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_dieu_khien_du_tham_so():
    a = {x.name: x for x in _nap().generate_launch_description().get_launch_arguments()}
    assert {'xe', 'domain', 'ban_do', 'rviz', 'chon_diem'} <= set(a)
    chu = {k: ''.join(getattr(t, 'text', '') for t in v.default_value) for k, v in a.items()}
    assert chu['xe'] == 'xe7' and chu['domain'] == '' and chu['rviz'] == 'true' and chu['chon_diem'] == 'true'
    assert chu['ban_do'] == os.path.join(_share(), 'ban_do', 'phong_lop.yaml')


def _tao(monkeypatch, ten_node=(), thieu=(), **lc):
    from launch import LaunchContext
    m = _nap()
    monkeypatch.setattr(dk, 'goi_thieu_tren_may', lambda: list(thieu))
    monkeypatch.setattr(dk, 'ten_node_trong_domain', lambda domain, cho=dk.CHO_DO_S, env_them=None: list(ten_node))
    monkeypatch.setattr(dk, 'wifi_dang_dung', lambda: ('', ''))
    for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_LOCALHOST_ONLY'):
        monkeypatch.delenv(k, raising=False)
    c = LaunchContext()
    c.launch_configurations.update(dict(dict(xe='xe7', domain='', rviz='false', chon_diem='true',
                                             ban_do=os.path.join(_share(), 'ban_do', 'phong_lop.yaml')), **lc))
    return c, m._tao(c)


def test_dieu_khien_dat_domain_va_mo_dan_duong(monkeypatch):
    from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
    c, ds = _tao(monkeypatch)

    def chu(x):
        return x if isinstance(x, str) else ''.join(t.perform(c) for t in x)
    env = {chu(a.name): chu(a.value) for a in ds if isinstance(a, SetEnvironmentVariable)}
    assert env['ROS_DOMAIN_ID'] == '60'
    inc = [a for a in ds if isinstance(a, IncludeLaunchDescription)]
    assert len(inc) == 1
    assert chu(inc[0].launch_description_source._LaunchDescriptionSource__location).endswith('dan_duong.launch.py')
    ts = {chu(k): chu(v) for k, v in inc[0].launch_arguments}
    assert ts['ten'] == 'xe_that' and ts['sim'] == 'false' and ts['ban_do'].endswith('phong_lop.yaml')
    chon = [a for a in ds if getattr(a, 'node_executable', None) == 'chon_diem']
    assert len(chon) == 1
    _, ds = _tao(monkeypatch, chon_diem='false', xe='xe7')
    assert not [a for a in ds if getattr(a, 'node_executable', None) == 'chon_diem']
    c, ds = _tao(monkeypatch, xe='xe1')                         # xe1 (rospi): domain 58, cung namespace xe_that
    env = {chu(a.name): chu(a.value) for a in ds if isinstance(a, SetEnvironmentVariable)}
    assert env['ROS_DOMAIN_ID'] == '58'


def test_dieu_khien_tu_choi(monkeypatch):
    with pytest.raises(RuntimeError, match='sudo apt install ros-jazzy-nav2-bringup'):
        _tao(monkeypatch, thieu=['ros-jazzy-nav2-bringup'])
    with pytest.raises(RuntimeError, match='domain 213 da co Nav2'):
        _tao(monkeypatch, ten_node=['/bt_navigator', '/amcl'], domain='213')
    with pytest.raises(ValueError, match='chi: xe1, xe7$'):
        _tao(monkeypatch, xe='xe9')


def test_thu_muc_hien_tai_bi_xoa_thi_ve_home(monkeypatch, tmp_path):
    # xe7 08/11/2026: terminal dung trong ~/Desktop/xe_mecanum_ws cu (giai nen / dong goi lai xoa thu muc) ->
    # bt_navigator 'cannot get current path' chet, 2D Goal Pose khong chay. Launch phai ve HOME truoc khi bat node
    cu = os.getcwd()
    xoa = tmp_path / 'xe_mecanum_ws'
    xoa.mkdir()
    monkeypatch.setenv('HOME', str(tmp_path))
    try:
        os.chdir(xoa)
        xoa.rmdir()
        assert dk.ve_home_neu_mat_thu_muc() == str(tmp_path)
        assert os.getcwd() == str(tmp_path)
        assert dk.ve_home_neu_mat_thu_muc() is None                 # thu muc con: khong doi
    finally:
        os.chdir(cu)
