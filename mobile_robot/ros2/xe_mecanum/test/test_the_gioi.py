"""The gioi san_phang.sdf + 3 file launch nap duoc. Can colcon build."""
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
    w = ET.parse(os.path.join(_share(), 'worlds', 'san_phang.sdf')).getroot().find('world')
    assert [float(v) for v in w.find('gravity').text.split()] == [0.0, 0.0, -9.8]
    assert [m.get('name') for m in w.findall('model')] == ['san']        # xe sinh sau
    assert float(w.find('model/link/collision/surface/friction/ode/mu').text) >= 1.0
    assert w.find('gui/plugin/camera_pose').text.split()[:3] == ['0.45', '-0.45', '0.30']
    ten_plugin = [p.get('filename') for p in w.findall('plugin')]
    assert 'gz-sim-physics-system' in ten_plugin and 'gz-sim-user-commands-system' in ten_plugin


def test_3_file_launch_nap_duoc():
    from launch import LaunchDescription
    for ten in ('the_gioi.launch.py', 'sinh_xe.launch.py', 'gazebo.launch.py'):
        assert isinstance(_nap(ten), LaunchDescription), ten


def test_sinh_xe_co_du_tham_so():
    assert {'ten', 'x', 'y', 'theta', 'ma_sat_theo_than'} <= _tham_so('sinh_xe.launch.py')


def test_gazebo_launch_co_tham_so_doi_xe():
    assert {'headless', 'doi_xe'} <= _tham_so('gazebo.launch.py')
