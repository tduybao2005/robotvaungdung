"""The gioi worlds/world.sdf + 2 file launch nap duoc. Can colcon build."""
import importlib.util
import os
import xml.etree.ElementTree as ET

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


def _tham_so(ten):
    return {a.name for a in _nap(ten).get_launch_arguments()}


def test_the_gioi_co_san_trong_luc_va_chua_co_xe():
    w = ET.parse(os.path.join(_share(), 'worlds', 'world.sdf')).getroot().find('world')
    assert [float(v) for v in w.find('gravity').text.split()] == [0.0, 0.0, -9.8]
    assert [m.get('name') for m in w.findall('model')] == ['san']        # xe sinh sau
    assert float(w.find('model/link/collision/surface/friction/ode/mu').text) >= 1.0
    assert w.find('gui/plugin/camera_pose').text.split()[:3] == ['0.45', '-0.45', '0.30']
    ten_plugin = [p.get('filename') for p in w.findall('plugin')]
    assert 'gz-sim-physics-system' in ten_plugin and 'gz-sim-user-commands-system' in ten_plugin


def test_2_file_launch_nap_duoc():
    from launch import LaunchDescription
    for ten in ('the_gioi.launch.py', 'cau_xe.launch.py'):
        assert isinstance(_nap(ten), LaunchDescription), ten


def test_cau_xe_co_du_tham_so():
    assert {'ten', 'the_gioi'} <= _tham_so('cau_xe.launch.py')


def test_the_gioi_tu_noi_ros_cho_xe_moi_va_chi_nghe_localhost():
    # user 17/10/2026: sinh/xoa xe bang lenh co san cua ros_gz_sim; quan_ly_xe chay cung the gioi tu bat/tat
    # node ROS cua tung xe. Gazebo chi nghe localhost -> may khac khong sinh/xoa duoc.
    from launch.actions import SetEnvironmentVariable
    ld = _nap('the_gioi.launch.py')
    assert {'headless', 'the_gioi'} <= {a.name for a in ld.get_launch_arguments()}
    assert 'quan_ly_xe' in [getattr(e, 'node_executable', None) for e in ld.entities]
    env = {e.name[0].text: e.value[0].text for e in ld.entities if isinstance(e, SetEnvironmentVariable)}
    assert env.get('GZ_IP') == '127.0.0.1'


def test_khong_con_xe_ten_dinh_san():
    # gop y cua thay 14/10/2026: ten xe dat luc spawn -> cau_xe.launch.py bat buoc ten, khong co gazebo.launch.py
    a = {x.name: x for x in _nap('cau_xe.launch.py').get_launch_arguments()}
    assert a['ten'].default_value is None
    assert not os.path.exists(os.path.join(_share(), 'launch', 'gazebo.launch.py'))
