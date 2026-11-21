"""URDF -> SDF + gz:expressed_in. Can colcon build ($(find xe_mecanum)) va sdformat14."""
import os
import xml.etree.ElementTree as ET

import pytest
import xacro

from xe_mecanum import hinh_hoc as hh
from xe_mecanum.sdf_gazebo import GZ_NS, urdf_sang_sdf

TS = hh.doc()
EXPR = '{%s}expressed_in' % GZ_NS


def _urdf(ten='xe1'):
    from ament_index_python.packages import get_package_share_directory
    try:
        pkg = get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')
    return xacro.process_file(os.path.join(pkg, 'urdf', 'xe.urdf.xacro'), mappings={'use_gazebo': 'true'}).toxml()


def _links(sdf):
    return {l.get('name'): l for l in ET.fromstring(sdf).find('model').findall('link')}


def test_fdir1_banh_gan_expressed_in_base_link():
    links = _links(urdf_sang_sdf(_urdf()))
    for so in hh.BANH:
        ode = links['banh_%d' % so].find('collision/surface/friction/ode')
        f = ode.find('fdir1')
        assert f.get(EXPR) == 'base_link', so
        assert tuple(float(v) for v in f.text.split()) == hh.fdir1(hh.loai(TS, so))
        assert float(ode.find('mu').text) == 1.0 and float(ode.find('mu2').text) == 0.0


def test_tien_to_gz_nguyen_van():
    # Gazebo tim dung chuoi "gz:expressed_in" - ElementTree ma dat tien to ns0 la mat tac dung
    sdf = urdf_sang_sdf(_urdf())
    assert sdf.count('gz:expressed_in="base_link"') == 4
    assert 'xmlns:gz="%s"' % GZ_NS in sdf and 'ns0:' not in sdf


def test_khong_dung_vao_base_link():
    for f in _links(urdf_sang_sdf(_urdf()))['base_link'].iter('fdir1'):
        assert f.get(EXPR) is None


def test_doi_chung_giu_nguyen_fdir1():
    links = _links(urdf_sang_sdf(_urdf(), ma_sat_theo_than=False))
    assert links['banh_1'].find('collision/surface/friction/ode/fdir1').get(EXPR) is None


def test_sdf_doc_lai_duoc_va_giu_plugin_khop_mesh():
    import sdformat14
    sdf = urdf_sang_sdf(_urdf())
    sdformat14.Root().load_sdf_string(sdf)          # SDF hong -> nem exception
    m = ET.fromstring(sdf).find('model')
    ten = [p.get('filename') for p in m.findall('plugin')]
    assert ten.count('gz-sim-apply-joint-force-system') == 4
    assert 'gz-sim-joint-controller-system' not in ten
    for j in m.findall('joint'):
        if j.get('name').startswith('khop_banh_'):          # giam chan back-EMF phai sang duoc SDF
            assert float(j.find('axis/dynamics/damping').text) == pytest.approx(hh.giam_chan_khop(TS))
    assert 'gz-sim-joint-state-publisher-system' in ten and 'gz-sim-odometry-publisher-system' in ten
    assert 'gz-sim-pose-publisher-system' in ten
    assert sorted(j.get('name') for j in m.findall('joint')) == ['khop_banh_%d' % i for i in range(1, 5)]
    uri = [u.text for u in m.iter('uri')]
    assert any(u.endswith('xe_mecanum/meshes/banh_A.stl') for u in uri), uri


def test_sdf_chi_co_than_va_4_banh():
    m = ET.fromstring(urdf_sang_sdf(_urdf())).find('model')
    assert [l.get('name') for l in m.findall('link')] == ['base_link'] + ['banh_%d' % i for i in range(1, 5)]



def _pose(e):
    p = e.find('pose')
    return [float(v) for v in p.text.split()][:3] if p is not None else [0.0, 0.0, 0.0]


def test_sdf_gop_tang_tren_vao_base_link():
    # khop fixed khong preserveFixedJoint -> sdformat gop mica_tren + lidar vao base_link: khoi luong, trong tam
    # = tong co trong so cua 3 link URDF; va cham / hinh ve di theo
    u = ET.fromstring(_urdf())
    lk = {l.get('name'): l for l in u.findall('link')}
    goc = {j.find('child').get('link'): [float(v) for v in j.find('origin').get('xyz').split()]
           for j in u.findall('joint') if j.get('type') == 'fixed'}
    tong, mo = 0.0, [0.0, 0.0, 0.0]
    for ten in ('base_link', 'mica_tren', 'lidar'):
        i = lk[ten].find('inertial')
        m = float(i.find('mass').get('value'))
        c = [a + float(b) for a, b in zip(goc.get(ten, [0, 0, 0]), i.find('origin').get('xyz').split())]
        tong += m
        mo = [s + m * v for s, v in zip(mo, c)]
    b = _links(urdf_sang_sdf(_urdf()))['base_link']
    assert float(b.find('inertial/mass').text) == pytest.approx(tong)
    assert tong == pytest.approx(hh.tong_khoi_luong_kg(TS) - 4 * hh.khoi_luong_kg(TS)[1])
    assert _pose(b.find('inertial')) == pytest.approx([v / tong for v in mo], abs=1e-9)
    assert len(b.findall('collision')) == 1 + 5 + 1
    # thu tu visual sau khi gop do sdformat quyet, khong co nghia; moi visual giu mau rieng (sdformat nhan mau
    # URDF x 1.25 roi cat ve 1 - than xe cu cung vay)
    mau = {v.find('geometry/mesh/uri').text.rsplit('/', 1)[1]: [float(x) for x in v.find('material/diffuse').text.split()]
           for v in b.findall('visual')}
    assert sorted(mau) == ['base_link.stl', 'lidar.stl', 'mica_tren.stl', 'ong_dong.stl']
    assert mau['mica_tren.stl'] == mau['base_link.stl']
    assert max(mau['lidar.stl'][:3]) < 0.2                                  # lidar den
    r, g, bl = mau['ong_dong.stl'][:3]
    assert r > g > bl + 0.3                                                 # mau dong

def test_lidar_c1_la_cam_bien_quet_that_tren_base_link():
    # user 20/10/2026: lidar phai co chuc nang (RPLIDAR C1). sdformat gop link lidar vao base_link -> cam bien
    # nam o base_link, pose = goc_mat_quet; topic de MAC DINH (co ten model) de moi xe mot topic
    import math
    b = _links(urdf_sang_sdf(_urdf()))['base_link']
    (s,) = b.findall('sensor')
    assert (s.get('name'), s.get('type')) == ('lidar_c1', 'gpu_lidar')
    assert [float(v) for v in s.find('pose').text.split()] == pytest.approx(
        [v / 1000 for v in hh.goc_mat_quet(TS)] + [0, 0, 0])
    assert s.find('topic') is None or s.find('topic').text == '__default__'
    q = hh.quet_lidar(TS)
    assert float(s.find('update_rate').text) == q['tan_so_hz']
    h = s.find('lidar/scan/horizontal')
    assert int(h.find('samples').text) == q['so_diem']
    assert float(h.find('min_angle').text) == pytest.approx(-math.pi)
    assert float(h.find('max_angle').text) == pytest.approx(q['goc_max'])
    r = s.find('lidar/range')
    assert (float(r.find('min').text), float(r.find('max').text)) == pytest.approx((0.05, 12.0))
    n = s.find('lidar/noise')
    assert n.find('type').text == 'gaussian' and float(n.find('stddev').text) == pytest.approx(q['nhieu_m'])


def test_file_sdf_cua_goi_khop_urdf_hien_tai():
    # Lenh sinh co san (ros_gz_sim gz_spawn_model.launch.py file:=...) doc file nay. URDF khong mang duoc
    # gz:expressed_in (sdformat bo khi doc URDF, thu 17/10/2026) nen phai la SDF sinh tu URDF.
    # Sua xe.urdf.xacro ma quen sinh lai -> test nay do:  python3 -m xe_mecanum.sdf_gazebo
    from xe_mecanum.sdf_gazebo import FILE_SDF, sdf_cua_goi
    nguon = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'urdf', os.path.basename(FILE_SDF))
    with open(nguon) as f:
        assert f.read() == sdf_cua_goi(), 'chay lai: python3 -m xe_mecanum.sdf_gazebo'


def test_file_sdf_co_ma_sat_mecanum_va_khong_gan_ten():
    from xe_mecanum.sdf_gazebo import sdf_cua_goi
    s = sdf_cua_goi()
    assert s.count('gz:expressed_in="base_link"') == 4
    assert 'xe1' not in s and 'xe9' not in s
