"""launch/ban_do.launch.py (ve ban do) va launch/dan_duong.launch.py (chi diem cho xe di): nap duoc, du tham so,
node chung (rf2o, doi_xung, tat TF that cua pose_xe khi mo phong). Can colcon build."""
import importlib.util
import os

import pytest


def _share():
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')


def _nap(ten):
    f = os.path.join(_share(), 'launch', ten)
    spec = importlib.util.spec_from_file_location(ten.replace('.', '_'), f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m.generate_launch_description()


def test_ban_do_du_tham_so():
    a = {x.name: x for x in _nap('ban_do.launch.py').get_launch_arguments()}
    assert {'ten', 'sim', 'rviz'} <= set(a) and a['ten'].default_value is None


def test_dan_duong_du_tham_so():
    a = {x.name: x for x in _nap('dan_duong.launch.py').get_launch_arguments()}
    assert {'ten', 'ban_do', 'x', 'y', 'yaw', 'sim', 'rviz', 'nav2_xe_that'} <= set(a)
    assert a['nav2_xe_that'].default_value[0].text == ''      # trong = theo sim; true: thu cau hinh xe that tren Gazebo
    assert a['ten'].default_value is None and a['ban_do'].default_value is None


@pytest.mark.parametrize('sim', [True, False])
def test_node_lidar_chung(sim):
    _share()
    from launch.actions import ExecuteProcess
    from xe_mecanum.nav_xe import cac_node_lidar
    ds = cac_node_lidar('xe1', sim)
    node = sorted((n.node_package, n.node_executable) for n in ds if hasattr(n, 'node_executable'))
    # xe that: TF base_link -> lidar_quet tu URDF (xe Gazebo da co robot_state_publisher cua sinh_xe.py)
    urdf = [] if sim else [('joint_state_publisher', 'joint_state_publisher'),
                           ('robot_state_publisher', 'robot_state_publisher'), ('xe_mecanum', 'lidar_xe')]
    assert node == sorted([('rf2o_laser_odometry', 'rf2o_laser_odometry_node'), ('xe_mecanum', 'doi_xung'),
                           ('xe_mecanum', 'toa_do_xe')] + urdf)
    if not sim:
        # Wi-Fi truong 29/10/2026: chi lidar_xe doc lan quet cua Pi (/xe1/scan_pi), cac node khac doc ban chep /xe1/scan
        chep = next(n for n in ds if getattr(n, 'node_executable', None) == 'lidar_xe')
        doi = [tuple(''.join(t.perform(None) for t in x) for x in r) for r in chep._Node__remappings]
        assert doi == [('scan_gz', 'scan_pi')]
    tat = [e for e in ds if isinstance(e, ExecuteProcess) and not hasattr(e, 'node_executable')]
    # mo phong: pose_xe dang phat TF world -> xe1/base_link -> phai tat; xe that khong co pose_xe
    assert len(tat) == (1 if sim else 0)
    if sim:
        lenh = ' '.join(t.text for c in tat[0].cmd for t in c)
        assert '/xe1/pose_xe' in lenh and 'tf_that' in lenh and 'false' in lenh


def test_xe_that_chi_chay_xung_dan_duong():
    # user 27/10/2026: xe that chi chay ~0.2 -> doi_xung nang lenh nho len dung xung_dan_duong; mo phong giu nguyen
    _share()
    from xe_mecanum import hinh_hoc as hh
    from xe_mecanum.nav_xe import tham_so_doi_xung
    ts = hh.doc()
    assert tham_so_doi_xung(True, ts) == {}
    assert tham_so_doi_xung(False, ts) == {'xung_toi_thieu': pytest.approx(0.2)}


def test_ban_do_chi_con_phong_lop_trong_share():
    # user 07/11/2026: chi giu ban do lop phong_lop (quet sang 07/11); phong_thu (Gazebo) chuyen vao test/du_lieu
    import yaml
    d = os.path.join(_share(), 'ban_do')
    assert sorted(os.listdir(d)) == ['phong_lop.pgm', 'phong_lop.yaml']
    with open(os.path.join(d, 'phong_lop.yaml')) as g:
        y = yaml.safe_load(g)
    assert y['image'] == 'phong_lop.pgm' and y['resolution'] == pytest.approx(0.05) and y['mode'] == 'trinary'
    with open(os.path.join(d, y['image']), 'rb') as g:
        assert g.read(2) == b'P5'
