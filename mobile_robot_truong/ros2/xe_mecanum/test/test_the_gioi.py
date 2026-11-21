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


def _the_gioi(file):
    return ET.parse(os.path.join(_share(), 'worlds', file)).getroot().find('world')


@pytest.mark.parametrize('file', ['world.sdf', 'phong_thu.sdf'])
def test_the_gioi_chay_cam_bien_lidar(file):
    # gpu_lidar cua xe (RPLIDAR C1) chi chay khi world co he Sensors, render bang ogre2
    p = {e.get('filename'): e for e in _the_gioi(file).findall('plugin')}
    assert p['gz-sim-sensors-system'].find('render_engine').text == 'ogre2'
    assert {'gz-sim-physics-system', 'gz-sim-user-commands-system', 'gz-sim-scene-broadcaster-system'} <= set(p)


def test_headless_van_render_duoc_lidar():
    # server-only khong co cua so -> phai --headless-rendering (EGL) thi gpu_lidar moi co hinh
    from launch import LaunchContext
    from launch.actions import IncludeLaunchDescription
    from launch.utilities import perform_substitutions
    inc = next(e for e in _nap('the_gioi.launch.py').entities if isinstance(e, IncludeLaunchDescription))
    for headless, co in (('true', True), ('false', False)):
        ctx = LaunchContext()
        ctx.launch_configurations.update({'headless': headless, 'the_gioi': 'w.sdf'})
        gz_args = perform_substitutions(ctx, dict(inc.launch_arguments)['gz_args'])
        assert ('--headless-rendering' in gz_args) == co and ('-s' in gz_args.split()) == co
        assert gz_args.split()[-1] == 'w.sdf' and '-r' in gz_args.split()


def _vat(w):
    """Moi model tinh tru san -> (ten, cx, cy, nua_x, nua_y): hop chu nhat bao quanh (yaw 0) tren mat san."""
    ds = []
    for m in w.findall('model'):
        if m.get('name') == 'san':
            continue
        assert m.find('static').text == 'true', m.get('name')
        x, y, _, ro, pi, ya = [float(v) for v in m.find('pose').text.split()]
        assert (ro, pi, ya) == (0.0, 0.0, 0.0), m.get('name')
        g = m.find('link/collision/geometry')
        if g.find('box') is not None:
            sx, sy, _ = [float(v) for v in g.find('box/size').text.split()]
            ds.append((m.get('name'), x, y, sx / 2, sy / 2))
        else:
            r = float(g.find('cylinder/radius').text)
            ds.append((m.get('name'), x, y, r, r))
    return ds


def _tia(vat, goc):
    """Khoang cach tu (0, 0) theo goc `goc` toi vat gan nhat (phuong phap slab), khong cham -> inf."""
    import math
    dx, dy = math.cos(goc), math.sin(goc)
    gan = math.inf
    for _, cx, cy, hx, hy in vat:
        t0, t1 = 0.0, math.inf
        for o, d, lo, hi in ((0.0, dx, cx - hx, cx + hx), (0.0, dy, cy - hy, cy + hy)):
            if abs(d) < 1e-12:
                if not lo <= o <= hi:
                    t0, t1 = 1.0, 0.0
                continue
            a, b = sorted(((lo - o) / d, (hi - o) / d))
            t0, t1 = max(t0, a), min(t1, b)
        if t0 <= t1:
            gan = min(gan, t0)
    return gan


def test_phong_thu_kin_co_vat_can_cho_slam():
    # phong thu SLAM / Nav2 (user 20/10/2026: lam tren mo phong truoc): kin 4 phia, them vat can de quet co
    # dac diem; cho sinh xe (0, 0) trong
    import math
    w = _the_gioi('phong_thu.sdf')
    assert w.get('name') == 'phong_thu'
    assert float(w.find("model[@name='san']/link/collision/surface/friction/ode/mu").text) >= 1.0
    vat = _vat(w)
    tuong = [v for v in vat if v[0].startswith('tuong_')]
    assert len(tuong) == 4 and len(vat) - len(tuong) >= 3
    xa = [_tia(vat, 2 * math.pi * k / 72) for k in range(72)]
    assert max(xa) < 3.0                                       # tia nao cung cham: phong kin, lidar 12 m thay het
    assert min(xa) > 0.4                                       # cho sinh xe (0, 0) trong
