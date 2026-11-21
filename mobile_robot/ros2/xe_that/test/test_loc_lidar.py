"""loc_lidar (Pi, ngay sau driver RPLIDAR C1): xoay lan quet ve he xe, bo goc phia sau xe, bo tia sat lidar.
Luoi goc giong driver sllidar_ros2 do 27/10/2026: 720 tia, -pi..pi. Can source ROS (rclpy, sensor_msgs)."""
import importlib.util
import math
import os

import pytest

from xe_that import loc_lidar as ll

N = 720
AMIN, AMAX = -math.pi, math.pi
INC = (AMAX - AMIN) / (N - 1)                     # nhu sllidar_node.cpp: (max - min) / (node_count - 1)
RMIN = 0.05


def goc(j):
    return AMIN + j * INC


def tia_gan_nhat(a):
    return min(range(N), key=lambda j: abs(math.remainder(goc(j) - a, 2 * math.pi)))


def loc(r, quay=0.0, sau=0.0, gan=0.0, gan_sau=0.0):
    return ll.loc_quet(r, AMIN, INC, RMIN, quay, sau, gan, gan_sau)


def test_khong_xoay_khong_bo_thi_giu_nguyen():
    r = [1.0 + j / N for j in range(N)]
    assert loc(r) == r


def test_xoay_180_doi_phia_day_cap_ra_sau_xe():
    # +x cua scan_tho = phia day cap C1; lidar_quay_do 180 (day cap chay ve sau xe) -> vat o +x scan_tho nam SAU xe
    r = [5.0] * N
    r[tia_gan_nhat(0.0)] = 1.0                     # vat o phia day cap
    r[tia_gan_nhat(math.pi / 2)] = 2.0             # vat o +y scan_tho
    moi = loc(r, quay=180.0)
    assert len(moi) == N
    j1 = [j for j, x in enumerate(moi) if x == 1.0]
    j2 = [j for j, x in enumerate(moi) if x == 2.0]
    assert len(j1) == len(j2) == 1
    # sai toi da 1 tia: nua tia do chon tia gan nhat + nua tia do dich mang (luoi -pi..pi co 2 tia cung huong)
    assert abs(math.remainder(goc(j1[0]) - math.pi, 2 * math.pi)) <= INC + 1e-9
    assert abs(math.remainder(goc(j2[0]) + math.pi / 2, 2 * math.pi)) <= INC + 1e-9


def test_bo_90_do_phia_sau_xe():
    r = [3.0] * N
    moi = loc(r, sau=90.0)
    for j, x in enumerate(moi):
        lech_sau = abs(math.remainder(goc(j) - math.pi, 2 * math.pi))
        if lech_sau <= math.radians(45):
            assert math.isnan(x)
        else:
            assert x == 3.0
    bo = sum(math.isnan(x) for x in moi)
    assert bo == pytest.approx(N / 4, abs=3)        # 90 / 360 so tia


def test_goc_sau_tinh_sau_khi_xoay():
    # goc sau tinh theo HE XE (sau khi xoay): vat truoc xe giu, vat sau xe bo
    r = [4.0] * N
    r[tia_gan_nhat(0.0)] = 1.0                     # +x scan_tho = phia day cap = SAU xe khi quay 180
    r[tia_gan_nhat(math.pi)] = 1.5                 # -x scan_tho = doi dien day cap = TRUOC xe
    moi = loc(r, quay=180.0, sau=90.0)
    assert 1.5 in moi and 1.0 not in moi
    assert abs(math.remainder(goc(moi.index(1.5)), 2 * math.pi)) <= INC + 1e-9
    assert math.isnan(moi[tia_gan_nhat(math.pi)])


def test_goc_sau_0_thi_khong_bo_tia_nao():
    r = [2.0] * N
    assert not any(math.isnan(x) for x in loc(r, sau=0.0))


def test_bo_tia_gan_va_duoi_range_min():
    r = [2.0] * N
    r[100], r[200], r[300] = 0.03, 0.08, 0.12      # 0.03 < range_min; 0.08 < bo_gan 0.10
    moi = loc(r, gan=0.10)
    assert math.isnan(moi[100]) and math.isnan(moi[200]) and moi[300] == 0.12
    moi = loc(r, gan=0.0)                          # bo_gan 0 -> van bo tia duoi range_min cua driver
    assert math.isnan(moi[100]) and moi[200] == 0.08


def test_nua_sau_bo_tia_gan_giu_tia_xa():
    # user 06/11/2026: quet ca 360 do, day cap dinh nua sau -> nua sau chi bo tia < 0.20 m, xa hon van lay
    r = [2.0] * N
    sau, sau_gan, truoc_gan = tia_gan_nhat(math.pi), tia_gan_nhat(math.radians(150)), tia_gan_nhat(math.radians(30))
    r[sau], r[sau_gan], r[truoc_gan] = 0.21, 0.15, 0.15
    moi = loc(r, gan=0.10, gan_sau=0.20)
    assert moi[sau] == 0.21                        # nua sau, xa hon nguong: giu
    assert math.isnan(moi[sau_gan])                # nua sau, gan hon nguong: bo
    assert moi[truoc_gan] == 0.15                  # nua TRUOC khong ap nguong nay, chi bo_gan_m


def test_nguong_nua_sau_tinh_sau_khi_xoay():
    # tia sat +x scan_tho (phia day cap) nam SAU xe khi quay 180 -> bi bo; tia sat -x scan_tho nam TRUOC xe -> giu
    r = [2.0] * N
    r[tia_gan_nhat(0.0)], r[tia_gan_nhat(math.pi)] = 0.15, 0.16
    moi = loc(r, quay=180.0, gan=0.10, gan_sau=0.20)
    assert 0.15 not in moi and 0.16 in moi


def test_nguong_nua_sau_0_thi_khong_bo_them():
    r = [0.15] * N
    assert loc(r, gan=0.10, gan_sau=0.0) == r


def test_giu_inf_nan_cua_driver():
    r = [2.0] * N
    r[10], r[20], r[30] = math.inf, math.nan, -math.inf
    moi = loc(r, gan=0.10)
    assert moi[10] == math.inf and math.isnan(moi[20]) and math.isnan(moi[30])


def test_launch_lidar_du_tham_so():
    f = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'launch', 'lidar.launch.py')
    spec = importlib.util.spec_from_file_location('lidar_launch', f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    ld = m.generate_launch_description()
    a = {x.name: x for x in ld.get_launch_arguments()}
    assert {'ten', 'cong', 'lidar_quay_do', 'goc_bo_sau_do', 'bo_gan_m', 'bo_gan_sau_m'} <= set(a)
    mac_dinh = {k: ''.join(t.perform(None) for t in a[k].default_value) for k in a}
    assert mac_dinh['ten'] == 'xe_that' and mac_dinh['cong'] == '/dev/ttyUSB0'
    assert float(mac_dinh['lidar_quay_do']) == 180 and float(mac_dinh['goc_bo_sau_do']) == 90
    assert float(mac_dinh['bo_gan_sau_m']) == 0.20
    node = sorted((n.node_package, n.node_executable) for n in ld.entities if hasattr(n, 'node_executable'))
    assert node == [('sllidar_ros2', 'sllidar_node'), ('xe_that', 'loc_lidar')]
    # Wi-Fi truong 29/10/2026: Pi phat scan_pi, laptop (lidar_xe) chep MOT ban sang scan cho Nav2
    loc = next(n for n in ld.entities if getattr(n, 'node_executable', None) == 'loc_lidar')
    # 08/11/2026: tham so ra (mac dinh scan_pi); vrobot.launch.py (Pi tu dinh vi) dat ra:=scan
    from launch import LaunchContext
    c = LaunchContext()
    c.launch_configurations['ra'] = mac_dinh['ra']
    assert mac_dinh['ra'] == 'scan_pi'
    assert [tuple(''.join(t.perform(c) for t in x) for x in r) for r in loc._Node__remappings] == [('scan', 'scan_pi')]


def test_fastdds_pi_chi_gui_cung_mang_con():
    # Wi-Fi truong 29/10/2026: laptop khai ca dia chi Docker / Tailscale -> Pi gui moi lan quet 3 lan (tcpdump).
    # netmask_filter ON + ignore_non_matching_locators o ca participant, writer, reader (Fast DDS 2.14 bat buoc).
    import xml.etree.ElementTree as ET
    goc = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..')
    ns = {'d': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
    p = ET.parse(os.path.join(goc, 'config', 'fastdds_pi.xml')).getroot().find('d:profiles', ns)
    assert p.find('d:participant/d:rtps/d:netmask_filter', ns).text == 'ON'
    for duong in ('d:participant/d:rtps', 'd:data_writer', 'd:data_reader'):
        e = p.find(duong, ns)
        assert e.find('d:ignore_non_matching_locators', ns).text == 'true'
        assert (e if duong != 'd:participant/d:rtps' else p.find('d:participant', ns)).get('is_default_profile') == 'true'
    # ca 2 launch tren Pi dat bien moi truong toi file nay
    from launch.actions import SetEnvironmentVariable
    for ten in ('lidar.launch.py', 'xe_that.launch.py'):
        spec = importlib.util.spec_from_file_location(ten.replace('.', '_'), os.path.join(goc, 'launch', ten))
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)
        env = [e for e in m.generate_launch_description().entities if isinstance(e, SetEnvironmentVariable)]
        gt = {''.join(t.perform(None) for t in e.name): ''.join(t.perform(None) for t in e.value) for e in env}
        assert os.path.samefile(gt['FASTRTPS_DEFAULT_PROFILES_FILE'], os.path.join(goc, 'config', 'fastdds_pi.xml'))


def test_node_bo_cuong_do_cho_nhe_wifi():
    # Wi-Fi truong 29/10/2026: lan quet 6 KB rot manh -> bo intensities (khong node nao dung), con ranges ~3 KB
    import types
    from sensor_msgs.msg import LaserScan
    from xe_that.loc_lidar import LocLidar
    ra = []
    for bo, so in ((True, 0), (False, N)):
        ts = {'lidar_quay_do': 180.0, 'goc_bo_sau_do': 0.0, 'bo_gan_m': 0.10, 'bo_gan_sau_m': 0.20, 'bo_cuong_do': bo}
        g = types.SimpleNamespace(khung='xe_that/lidar_quet', pub=types.SimpleNamespace(publish=ra.append),
                                  get_parameter=lambda p: types.SimpleNamespace(value=ts[p]))
        m = LaserScan()
        m.angle_min, m.angle_increment, m.range_min = AMIN, INC, 0.05
        m.ranges, m.intensities = [1.0] * N, [47.0] * N
        LocLidar._nhan(g, m)
        assert len(ra[-1].ranges) == N and len(ra[-1].intensities) == so
        assert ra[-1].header.frame_id == 'xe_that/lidar_quet'
