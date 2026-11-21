"""chay_xe.launch.py: MOT launch tren Pi bat lidar + motor (07/11/2026). Kiem truoc: thieu ROS_DOMAIN_ID thi dung;
node Pi dang chay (launch lan 2, ~/chay_xe.sh dang chay) thi dung - hai node cung gianh GPIO va cong lidar."""
import importlib.util
import os

import pytest

from xe_that.kiem_pi import canh_bao_wifi, loi_domain, node_dang_chay

GOC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..')
PS = '''1234 /usr/bin/python3 /home/pi/xe_ws/install/xe_that/lib/xe_that/nut_xe_that --ros-args -r __ns:=/xe_that
1300 vim nut_xe_that.py
1301 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch xe_that xe_that.launch.py het_han:=0.5
1302 /home/pi/xe_ws/install/sllidar_ros2/lib/sllidar_ros2/sllidar_node --ros-args -r __node:=sllidar_node
1303 /usr/bin/python3 /home/pi/xe_ws/install/xe_that/lib/xe_that/loc_lidar --ros-args -r __ns:=/xe_that
1304 tail -f /home/pi/xe_ws/install/xe_that/lib/xe_that/nut_xe_that
'''


def test_loi_domain():
    assert loi_domain({}) and 'ROS_DOMAIN_ID' in loi_domain({})
    assert loi_domain({'ROS_DOMAIN_ID': ''})
    assert loi_domain({'ROS_DOMAIN_ID': 'abc'})
    assert loi_domain({'ROS_DOMAIN_ID': '60'}) is None
    assert loi_domain({'ROS_DOMAIN_ID': '58'}) is None


def test_node_dang_chay_loc_dung_tien_trinh():
    ra = node_dang_chay(PS, 9999)
    assert [d.split()[0] for d in ra] == ['1234', '1302', '1303']      # vim, launch, tail: khong tinh
    assert [d.split()[0] for d in node_dang_chay(PS, 1234)] == ['1302', '1303']   # chinh minh: khong tinh
    assert node_dang_chay('', 1) == []
    assert node_dang_chay('1301 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch xe_that chay_xe.launch.py\n', 1) == []


def test_canh_bao_wifi():
    assert 'tat-tiet-kiem-wifi' in canh_bao_wifi('Power save: on\n')
    assert canh_bao_wifi('Power save: off\n') is None
    assert canh_bao_wifi('') is None                            # khong co iw / wlan0: im


def _nap():
    f = os.path.join(GOC, 'launch', 'chay_xe.launch.py')
    spec = importlib.util.spec_from_file_location('chay_xe_launch', f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_chay_xe_launch_du_tham_so():
    a = {x.name: x for x in _nap().generate_launch_description().get_launch_arguments()}
    assert {'ten', 'gia_lap'} <= set(a)
    assert a['ten'].default_value[0].text == 'xe_that' and a['gia_lap'].default_value[0].text == 'false'


def _tao(m, monkeypatch, ps='', iw='Power save: off\n', domain='60', co_lidar=True, gia_lap='true'):
    from launch import LaunchContext
    if domain is None:
        monkeypatch.delenv('ROS_DOMAIN_ID', raising=False)
    else:
        monkeypatch.setenv('ROS_DOMAIN_ID', domain)
    monkeypatch.setattr(m, '_ps', lambda: ps)
    monkeypatch.setattr(m, '_iw', lambda: iw)
    monkeypatch.setattr(m, '_co_goi', lambda ten: co_lidar or ten != 'sllidar_ros2')
    c = LaunchContext()
    c.launch_configurations.update(ten='xe_that', gia_lap=gia_lap)
    return c, m._tao(c)


def test_chay_xe_bat_lidar_ca_vong_va_motor_het_han(monkeypatch):
    pytest.importorskip('ament_index_python')
    from ament_index_python.packages import get_package_share_directory
    try:
        get_package_share_directory('xe_that')
    except Exception:
        pytest.skip('chua colcon build xe_that')
    from launch.actions import IncludeLaunchDescription
    m = _nap()
    c, ds = _tao(m, monkeypatch)
    def chu(x):
        return x if isinstance(x, str) else ''.join(s.perform(c) for s in x)
    inc = {os.path.basename(chu(a.launch_description_source._LaunchDescriptionSource__location)):
           {chu(k): chu(v) for k, v in a.launch_arguments}
           for a in ds if isinstance(a, IncludeLaunchDescription)}
    assert inc['lidar.launch.py'] == {'ten': 'xe_that', 'goc_bo_sau_do': '0'}
    assert inc['xe_that.launch.py'] == {'ten': 'xe_that', 'gia_lap': 'true', 'het_han': '0.5'}


def test_chay_xe_tu_choi_khi_dang_chay_hoac_thieu_domain(monkeypatch):
    m = _nap()
    with pytest.raises(RuntimeError, match='chay_xe.sh tat'):
        _tao(m, monkeypatch, ps=PS)
    with pytest.raises(RuntimeError, match='ROS_DOMAIN_ID'):
        _tao(m, monkeypatch, domain=None)


def test_thieu_sllidar_gia_lap_thi_bo_lidar_xe_that_thi_dung(monkeypatch):
    # laptop thu gia_lap:=true khong co sllidar_ros2 (chi build tren Pi): van chay motor gia; Pi thieu goi thi bao ro
    pytest.importorskip('ament_index_python')
    from launch.actions import IncludeLaunchDescription, LogInfo
    m = _nap()
    _, ds = _tao(m, monkeypatch, co_lidar=False)
    assert sum(isinstance(a, IncludeLaunchDescription) for a in ds) == 1
    assert any(isinstance(a, LogInfo) for a in ds)
    with pytest.raises(RuntimeError, match='sllidar_ros2'):
        _tao(m, monkeypatch, co_lidar=False, gia_lap='false')
