"""Cau hinh CO SAN dung chung cho moi xe (config/slam.yaml, config/nav2.yaml, rviz/xe.rviz viet TEN thay ten xe):
thay ten dung, dinh vi CHI bang lidar (odometry rf2o, khong /<ten>/odom cua Gazebo), lenh ra Twist cho doi_xung,
van toc toi da khop xung 0.2. Khong can build."""
import math
import os

import pytest
import yaml

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.cau_hinh import file_theo_xe, nav2_theo_xe, thay_ten
from xe_mecanum.nut_xe import doc_topic

GOI = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..')
TS = hh.doc()
TOPIC = doc_topic(os.path.join(GOI, 'config', 'topic.yaml'))


def _doc(f):
    with open(f) as g:
        return yaml.safe_load(g)


def _moi_cap(d, duong=()):
    """Moi (duong dan khoa, gia tri la) trong dict long nhau."""
    if isinstance(d, dict):
        for k, v in d.items():
            yield from _moi_cap(v, duong + (k,))
    elif isinstance(d, list) and any(isinstance(v, dict) for v in d):
        for i, v in enumerate(d):
            yield from _moi_cap(v, duong + (i,))
    else:
        yield duong, d


def test_thay_ten_chi_thay_ca_tu_TEN():
    assert thay_ten('frame: TEN/map\ntopic: /TEN/scan\nATTEN: TENS', 'xe1') == 'frame: xe1/map\ntopic: /xe1/scan\nATTEN: TENS'


@pytest.mark.parametrize('file', ['config/slam.yaml', 'config/nav2.yaml', 'rviz/xe.rviz'])
def test_file_theo_xe_khong_con_TEN(file, tmp_path):
    ra = file_theo_xe(os.path.join(GOI, file), 'xe1', str(tmp_path))
    with open(ra) as f:
        s = f.read()
    assert 'TEN' not in s.replace('ATTEN', '') and 'xe1/' in s
    yaml.safe_load(s)


def _nav2(tmp_path, **k):
    return _doc(nav2_theo_xe(os.path.join(GOI, 'config', 'nav2.yaml'), 'xe1', thu_muc=str(tmp_path), **k))


def test_nav2_moi_khung_theo_ten_xe(tmp_path):
    for duong, v in _moi_cap(_nav2(tmp_path)):
        k = duong[-1]
        if k in ('global_frame', 'robot_base_frame', 'local_frame', 'base_frame', 'fixed_frame', 'route_frame') \
                or k.endswith('frame_id'):
            assert str(v).startswith('xe1/'), (duong, v)


def test_nav2_chi_dinh_vi_bang_lidar(tmp_path):
    # user 20/10/2026: chi bang lidar, khong encoder -> moi odometry la rf2o; khong node nao doc /xe1/odom (Gazebo)
    n = _nav2(tmp_path)
    p = {k: v['ros__parameters'] for k, v in n.items() if 'ros__parameters' in v}
    assert p['bt_navigator']['odom_topic'] == '/xe1/odom_lidar'
    assert p['controller_server']['odom_topic'] == '/xe1/odom_lidar'
    assert p['velocity_smoother']['odom_topic'] == '/xe1/odom_lidar'
    assert p['amcl']['odom_frame_id'] == 'xe1/odom' and p['amcl']['scan_topic'] == '/xe1/scan'
    for duong, v in _moi_cap(n):
        assert v not in ('/xe1/odom', 'odom', '/odom'), duong
        if duong[-1] == 'topic' and 'scan' in duong:
            assert v == '/xe1/scan', duong


def test_nav2_cho_xe_mecanum_va_ra_lenh_cho_doi_xung(tmp_path):
    p = {k: v['ros__parameters'] for k, v in _nav2(tmp_path).items() if 'ros__parameters' in v}
    assert p['amcl']['robot_model_type'] == 'nav2_amcl::OmniMotionModel'
    m = p['controller_server']['FollowPath']
    assert m['motion_model'] == 'Omni' and 'PreferForwardCritic' not in m['critics']
    assert p['collision_monitor']['cmd_vel_out_topic'] == '/xe1/' + TOPIC['dan_duong']['vel_lenh']
    assert p['collision_monitor']['scan']['min_height'] < hh.goc_mat_quet(TS)[2] / 1000   # khong bo diem quet


def test_nav2_van_toc_toi_da_khop_xung_dan_duong(tmp_path):
    # doi_xung cat banh nhanh nhat ve xung_dan_duong: Nav2 khong duoc doi nhanh hon muc do theo tung truc
    p = {k: v['ros__parameters'] for k, v in _nav2(tmp_path).items() if 'ros__parameters' in v}
    vmax = [hh.xung_dan_duong(TS) * v for v in dh.DongHoc(TS).vr_100(hh.phi_toi_da_rad_s(TS))]
    m, s = p['controller_server']['FollowPath'], p['velocity_smoother']
    assert s['max_velocity'] == [m['vx_max'], m['vy_max'], m['wz_max']]
    assert s['min_velocity'] == [m['vx_min'], -m['vy_max'], -m['wz_max']]
    assert m['vx_max'] <= vmax[0] and m['vy_max'] <= vmax[1] and m['wz_max'] <= vmax[2]
    assert -m['vx_min'] <= vmax[0]


def test_nav2_mac_dinh_cho_tu_dinh_vi(tmp_path):
    # user + thay 27/10/2026: xe dat o dau cung duoc -> AMCL khong dat san vi tri, cho /initialpose cua tu_dinh_vi
    assert _nav2(tmp_path)['amcl']['ros__parameters']['set_initial_pose'] is False


def test_nav2_dat_cho_xe_bat_dau(tmp_path):
    a = _nav2(tmp_path, x=1.5, y=-0.25, yaw=math.pi / 2)['amcl']['ros__parameters']
    assert a['set_initial_pose'] is True
    assert a['initial_pose'] == pytest.approx({'x': 1.5, 'y': -0.25, 'z': 0.0, 'yaw': math.pi / 2})


def test_slam_khung_va_lidar(tmp_path):
    p = _doc(file_theo_xe(os.path.join(GOI, 'config', 'slam.yaml'), 'xe1', str(tmp_path)))['slam_toolbox']['ros__parameters']
    assert (p['odom_frame'], p['map_frame'], p['base_frame']) == ('xe1/odom', 'xe1/map', 'xe1/base_link')
    assert p['scan_topic'] == '/xe1/scan' and p['mode'] == 'mapping'
    assert p['max_laser_range'] == pytest.approx(TS['lidar']['tam_xa'] / 1000)


def test_rviz_theo_xe(tmp_path):
    r = _doc(file_theo_xe(os.path.join(GOI, 'rviz', 'xe.rviz'), 'xe1', str(tmp_path)))
    assert r['Visualization Manager']['Global Options']['Fixed Frame'] == 'xe1/map'
    gia = [v for _, v in _moi_cap(r)]
    assert '/xe1/scan' in gia and '/xe1/robot_description' in gia


def test_rf2o_chi_doc_lidar_phat_odom_lidar():
    from xe_mecanum.cau_hinh import tham_so_rf2o
    p = tham_so_rf2o('xe1', TS)
    assert p['laser_scan_topic'] == '/xe1/' + TOPIC['dan_duong']['quet']
    assert p['odom_topic'] == '/xe1/odom_lidar'                 # KHONG ghi de /xe1/odom (Gazebo do, de so sanh)
    assert (p['base_frame_id'], p['odom_frame_id'], p['publish_tf']) == ('xe1/base_link', 'xe1/odom', True)
    assert p['init_pose_from_topic'] == '' and p['freq'] == hh.quet_lidar(TS)['tan_so_hz']


def test_nav2_collision_monitor_chiu_duoc_lidar_tre(tmp_path):
    # xe that: lan quet qua Wi-Fi tre 0.2-0.8 s, TF rf2o tre theo. Bu dich xe (base_shift_correction) tra TF o thoi
    # diem hien tai -> luon loi "extrapolation into the future" -> coi nguon hong, dung xe (truong 07/11/2026)
    cm = _nav2(tmp_path)['collision_monitor']['ros__parameters']
    assert cm['base_shift_correction'] is False
    assert cm['source_timeout'] >= 1.0


def test_nav2_xoay_tai_cho_toc_do_co_dinh(tmp_path):
    # xe7 o truong 07/11/2026: MPPI chi xin xoay 0.04-0.05 rad/s khi chinh huong o dich -> xe that (nhap xung 0.2)
    # dung yen 40 s roi bi "xoay cuu" 90 do (xoay qua toi 132 do). RotationShim xoay tai cho o toc do co dinh, toi
    # ca huong dich; nhanh qua thi tre lidar ~0.3 s lam qua vung dich +-yaw_goal_tolerance
    p = {k: v['ros__parameters'] for k, v in _nav2(tmp_path).items() if 'ros__parameters' in v}
    c = p['controller_server']
    f = c['FollowPath']
    assert f['plugin'] == 'nav2_rotation_shim_controller::RotationShimController'
    assert f['primary_controller'] == 'nav2_mppi_controller::MPPIController'
    assert f['rotate_to_goal_heading'] is True
    tre_s = 0.3
    assert f['rotate_to_heading_angular_vel'] * tre_s < c['general_goal_checker']['yaw_goal_tolerance']
    assert f['rotate_to_heading_angular_vel'] <= f['wz_max']
    # xoay tai cho cung tinh la tien trien (khong thi 10 s khong di 0.2 m -> xoay cuu)
    pc = c['progress_checker']
    assert pc['plugin'] == 'nav2_controller::PoseProgressChecker' and pc['required_movement_angle'] > 0


def test_nav2_mppi_chi_lo_vi_tri_huong_dich_de_rotation_shim(tmp_path):
    # xe7 07/11/2026: dich 0.3 m + xoay 45 do -> GoalAngleCritic (doi xoay) chong TwirlingCritic (phat xoay), MPPI
    # chi xin 0.01-0.03 m/s, 47 s moi duoc nua duong. Huong dich: RotationShim xoay o cuoi (rotate_to_goal_heading)
    f = _nav2(tmp_path)['controller_server']['ros__parameters']['FollowPath']
    assert f['GoalAngleCritic']['enabled'] is False and f['rotate_to_goal_heading'] is True


def test_nav2_mppi_open_loop(tmp_path):
    # xe7 07/11/2026: nhap xung -> xe di cham, odom bao cham; MPPI gioi han gia toc tu toc do odom (ax_max x model_dt
    # = 0.05 m/s moi nhip) nen chi xin 0.02-0.04 m/s, 0.25 m mat 38 s. open_loop: lay lenh vua gui lam toc do hien tai
    assert _nav2(tmp_path)['controller_server']['ros__parameters']['FollowPath']['open_loop'] is True


def test_nav2_dieu_khien_chiu_duoc_lidar_tre(tmp_path):
    # xe7 07/11/2026: lidar qua Wi-Fi tre 0.12-0.44 s; RotationShim tra map -> base_link voi transform_tolerance 0.1 s
    # -> 100 lan "extrapolation into the future", gan dich khong ra lenh -> "Failed to make progress"
    f = _nav2(tmp_path)['controller_server']['ros__parameters']['FollowPath']
    assert f['transform_tolerance'] >= 0.5


def test_nav2_xe_that_khong_di_ngang(tmp_path):
    # xe7 07/11/2026: di xeo / vua di vua quay -> 2 banh chi 0.1, motor dung yen. Xe that chi tien, lui, xoay tai cho
    # (vy = 0); xe Gazebo van di ngang duoc
    for xe_that, vy in ((True, 0.0), (False, 0.2)):
        p = {k: v['ros__parameters'] for k, v in _nav2(tmp_path, xe_that=xe_that).items() if 'ros__parameters' in v}
        m, s = p['controller_server']['FollowPath'], p['velocity_smoother']
        assert m['vy_max'] == vy and s['max_velocity'][1] == vy and s['min_velocity'][1] == -vy
        assert m['motion_model'] == ('DiffDrive' if xe_that else 'Omni')


def test_nav2_lech_huong_thi_xoay_tai_cho_truoc(tmp_path):
    # lech duong > ~20 do thi RotationShim xoay tai cho. 07/11/2026: nhanh nay gan nhu khong chay - RotationShim doi
    # diem tren duong sang base_link o gio "bay gio", TF lidar luon tre 1 lan quet -> Extrapolation Error, bo qua
    # (Gazebo cung vay). Xe that: MPPI tu xoay ve huong duong (test_nav2_xe_that_mppi_tu_xoay_ve_huong_duong)
    f = _nav2(tmp_path)['controller_server']['ros__parameters']['FollowPath']
    assert f['angular_dist_threshold'] <= 0.35                       # ~20 do
    assert 0 < f['angular_disengage_threshold'] < f['angular_dist_threshold']


def test_nav2_xe_that_lui_cham_uu_tien_di_toi(tmp_path):
    # xe7 07/11/2026: dau xe nguoc duong ~140 do, MPPI lui thang 1.3 m lech duong. Xe that chi lui cham (luon nhap
    # xung, doi_xung.XUNG_LIEN) va PreferForwardCritic: muon di ve phia sau thi quay dau
    from xe_mecanum.doi_xung import XUNG_LIEN
    p = {k: v['ros__parameters'] for k, v in _nav2(tmp_path, xe_that=True).items() if 'ros__parameters' in v}
    m, s = p['controller_server']['FollowPath'], p['velocity_smoother']
    assert -0.05 <= m['vx_min'] < 0 and -m['vx_min'] < XUNG_LIEN
    assert 'PreferForwardCritic' in m['critics'] and m['PreferForwardCritic']['enabled'] is True
    assert s['min_velocity'] == [m['vx_min'], -m['vy_max'], -m['wz_max']]


def test_nav2_xe_that_mppi_tu_xoay_ve_huong_duong(tmp_path):
    # xe7 + Gazebo 07/11/2026: RotationShim khong xoay ve huong duong (TF tre) -> MPPI lui thang. Xe that (DiffDrive):
    # bo TwirlingCritic (phat xoay, MPPI chi dam xin ~0.05 rad/s), PathAngleCritic phat lech duong > 20 do
    p = _nav2(tmp_path, xe_that=True)['controller_server']['ros__parameters']['FollowPath']
    assert 'TwirlingCritic' not in p['critics'] and 'PathAngleCritic' in p['critics']
    assert p['PathAngleCritic']['max_angle_to_furthest'] <= 0.35 and p['PathAngleCritic']['mode'] == 0
    assert 'TwirlingCritic' in _nav2(tmp_path)['controller_server']['ros__parameters']['FollowPath']['critics']


def test_nav2_xe_that_gan_dich_van_xoay_ve_duong(tmp_path):
    # xe7 07/11/2026 (lop8): cach dich 0.28 m, dich ngang hong xe; trong 0.5 m PathAngle / PreferForward tat -> MPPI
    # ra 0 suot 40 s roi xoay cuu. Xe that giu hai critic toi khi cach dich 0.1 m (con lai RotationShim + GoalCritic)
    # D2 chieu 07/11: dung 6 cm canh dich (ngoai xy_goal_tolerance 0.05, trong 0.1 critic tat) -> MPPI xin < 0.01 m/s,
    # doi_xung coi la dung -> het 90 s. Critic chay toi dung nguong toi dich: khong con vung chet
    c = _nav2(tmp_path, xe_that=True)['controller_server']['ros__parameters']
    f, xy = c['FollowPath'], c['general_goal_checker']['xy_goal_tolerance']
    assert f['PathAngleCritic']['threshold_to_consider'] <= xy
    assert f['PreferForwardCritic']['threshold_to_consider'] <= xy
    g = _nav2(tmp_path)['controller_server']['ros__parameters']['FollowPath']
    assert g['PathAngleCritic']['threshold_to_consider'] == 0.5          # Gazebo nhu cu


def test_nav2_xe_that_xoay_huong_dich_nhanh_ma_khong_lo(tmp_path):
    # xe7 07/11/2026 chieu, xoay 90 do: 0.4 rad/s + nguong 0.2 rad -> lech cuoi 5-7 do; nguong 0.1 -> 2.4 do, 7.8 s;
    # 0.8 rad/s lo 10-14 do (lidar tre + xe con tron trong nhip nghi); 0.6 rad/s + gia toc 0.4 (giam toc tu ~25 do
    # cuoi) -> ~5 s, lech <= 2.7 do ca dich xa
    c = _nav2(tmp_path, xe_that=True)['controller_server']['ros__parameters']
    f, g = c['FollowPath'], c['general_goal_checker']
    assert 0.5 <= f['rotate_to_heading_angular_vel'] <= 0.6 and f['max_angular_accel'] <= 0.4
    assert g['yaw_goal_tolerance'] <= 0.1
    c = _nav2(tmp_path)['controller_server']['ros__parameters']                  # Gazebo nhu cu
    assert c['FollowPath']['rotate_to_heading_angular_vel'] == 0.4
    assert c['general_goal_checker']['yaw_goal_tolerance'] == 0.2


def test_nav2_xe_that_chiu_lidar_tac(tmp_path):
    # xe7 07/11/2026 chieu: Wi-Fi don goi, lan quet tre 1.4-2.5 s -> costmap (transform_tolerance mac dinh 0.3 s) bao
    # "Transform data too old", huy dich ngay (BT khong thu lai loi TF). Xe that chiu TF cu toi 2 s; luc lidar tac
    # collision_monitor van dung xe (lan quet cu hon source_timeout)
    p = _nav2(tmp_path, xe_that=True)
    for k in ('local_costmap', 'global_costmap'):
        assert p[k][k]['ros__parameters']['transform_tolerance'] >= 2.0
    assert p['controller_server']['ros__parameters']['FollowPath']['transform_tolerance'] >= 2.0
    assert p['collision_monitor']['ros__parameters']['source_timeout'] <= 1.0
    assert 'transform_tolerance' not in _nav2(tmp_path)['local_costmap']['local_costmap']['ros__parameters']


def test_nav2_xe_that_wifi_tac_khong_reset():
    # xe7 07/11/2026 (11:25, 13:40, 13:56): Wi-Fi tac ~6 s -> lifecycle_manager mat heartbeat map_server /
    # controller_server 4 s (bond_timeout mac dinh) -> reset ca Nav2, dich gui luc do hong ngay. lifecycle_manager khong
    # doc nav2.yaml (nav2_bringup chi truyen autostart, node_names) -> dan_duong SetParameter cho nhom Nav2
    from xe_mecanum.cau_hinh import tham_so_chung_nav2
    assert tham_so_chung_nav2(True)['bond_timeout'] >= 20.0
    assert tham_so_chung_nav2(False) == {}
