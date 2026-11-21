"""Cau hinh cua cac goi CO SAN (slam_toolbox, Nav2, RViz) dung chung cho moi xe. File config/slam.yaml,
config/nav2.yaml, rviz/xe.rviz chep tu goi goc, viet TEN thay cho ten xe (khung TF <ten>/..., topic /<ten>/scan);
launch ban_do / dan_duong goi ham o day de thay ten roi ghi ra file tam dua vao launch co san cua goi."""
import os
import re
import tempfile

import yaml

from xe_mecanum import hinh_hoc as hh


VX_LUI_XE_THAT = -0.04          # m/s, < doi_xung.XUNG_LIEN: lui luon nhap xung, trung binh dung lenh
PATH_ANGLE_XE_THAT = 0.35       # rad (~20 do): lech duong hon muc nay thi MPPI xoay tai cho ve huong duong
XOAY_DICH_XE_THAT = 0.6         # rad/s RotationShim xoay ve huong dich (0.8 lo 10-14 do, 0.4 cham)
GIA_TOC_XOAY_XE_THAT = 0.4      # rad/s^2: giam toc tu ~25 do cuoi, lidar tre ~0.3 s van khong lo
LECH_HUONG_DICH_XE_THAT = 0.1   # rad (~6 do) nguong toi dich ve huong; 0.2 -> dung lech 5-7 do
TRE_TF_XE_THAT = 2.0            # s: Wi-Fi don lan quet tre toi 2.5 s; costmap 0.3 s mac dinh -> huy dich ngay
BOND_XE_THAT = 20.0             # s: Wi-Fi tac ~6 s > bond_timeout mac dinh 4 s -> lifecycle_manager reset ca Nav2


def tham_so_chung_nav2(xe_that):
    """Tham so dat cho moi node Nav2 bang SetParameter trong dan_duong (lifecycle_manager khong doc nav2.yaml:
    nav2_bringup chi truyen autostart, node_names). Xe that: bond_timeout BOND_XE_THAT - chi lifecycle_manager dung."""
    return {'bond_timeout': BOND_XE_THAT} if xe_that else {}


def thay_ten(noi_dung, ten):
    """Thay moi tu TEN (ca tu, vd TEN/map, /TEN/scan) bang ten xe."""
    return re.sub(r'\bTEN\b', ten, noi_dung)


def _ghi_tam(noi_dung, duong_dan, ten, thu_muc):
    """Ghi de file tam CO DINH theo xe (/tmp/xe_mecanum_<ten>_<file>): launch lai khong de lai file rac."""
    ra = os.path.join(thu_muc or tempfile.gettempdir(), 'xe_mecanum_%s_%s' % (ten, os.path.basename(duong_dan)))
    with open(ra, 'w') as f:
        f.write(noi_dung)
    return ra


def file_theo_xe(duong_dan, ten, thu_muc=None):
    """File cau hinh dung chung -> file tam da thay TEN = ten; tra ve duong dan file tam."""
    with open(duong_dan) as f:
        return _ghi_tam(thay_ten(f.read(), ten), duong_dan, ten, thu_muc)


def nav2_theo_xe(duong_dan, ten, x=None, y=0.0, yaw=0.0, thu_muc=None, xe_that=False):
    """Nhu file_theo_xe cho config/nav2.yaml. x = None (mac dinh): AMCL CHO vi tri ban dau tu node tu_dinh_vi
    (/initialpose, xe dat o dau cung duoc - user + thay 27/10/2026); co x: AMCL bat dau o (x, y, yaw) m, m, rad.
    xe_that: MPPI DiffDrive, vy = 0 - xe chi tien, lui, xoay tai cho. Di xeo / vua di vua quay thi co banh chi ~0.1,
    motor dung yen (xe7 07/11/2026); xe Gazebo van di ngang. Lui cham VX_LUI_XE_THAT (doi_xung luon nhap xung) +
    PreferForwardCritic: dau xe nguoc duong thi quay dau, khong lui thang 1.3 m lech duong (xe7 07/11/2026). MPPI tu
    xoay ve huong duong (RotationShim khong lam duoc: TF lidar tre -> Extrapolation Error, xe7 + Gazebo 07/11/2026):
    bo TwirlingCritic, PathAngleCritic phat lech > PATH_ANGLE_XE_THAT rad. PathAngle + PreferForward chay toi khi cach
    dich bang xy_goal_tolerance (mac dinh 0.5: dich ngang hong xe -> MPPI ra 0 suot 40 s; 0.1: dung 6 cm canh dich
    het 90 s, xe7 07/11/2026 - trong nguong thi RotationShim lo huong dich). Xoay ve huong
    dich XOAY_DICH_XE_THAT rad/s, giam toc GIA_TOC_XOAY_XE_THAT, nguong LECH_HUONG_DICH_XE_THAT (do 07/11/2026 chieu).
    Chiu TF cu TRE_TF_XE_THAT s (lidar qua Wi-Fi tac): Nav2 cho thay vi huy dich; collision_monitor van dung xe."""
    with open(duong_dan) as f:
        d = yaml.safe_load(thay_ten(f.read(), ten))
    if xe_that:
        f = d['controller_server']['ros__parameters']['FollowPath']
        f.update(motion_model='DiffDrive', vy_max=0.0, vx_min=VX_LUI_XE_THAT)
        f['critics'] = [c for c in f['critics'] if c not in ('TwirlingCritic', 'PreferForwardCritic')] + [
            'PreferForwardCritic']
        gan = d['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']
        f['PathAngleCritic'].update(max_angle_to_furthest=PATH_ANGLE_XE_THAT, mode=0, threshold_to_consider=gan)
        f['PreferForwardCritic'].update(threshold_to_consider=gan)
        f.update(rotate_to_heading_angular_vel=XOAY_DICH_XE_THAT, max_angular_accel=GIA_TOC_XOAY_XE_THAT,
                 transform_tolerance=TRE_TF_XE_THAT)
        c = d['controller_server']['ros__parameters']
        c['general_goal_checker']['yaw_goal_tolerance'] = LECH_HUONG_DICH_XE_THAT
        for k in ('local_costmap', 'global_costmap'):
            d[k][k]['ros__parameters']['transform_tolerance'] = TRE_TF_XE_THAT
        s = d['velocity_smoother']['ros__parameters']
        s['max_velocity'][1], s['min_velocity'][0], s['min_velocity'][1] = 0.0, VX_LUI_XE_THAT, 0.0
    if x is None:
        d['amcl']['ros__parameters'].update(set_initial_pose=False)
    else:
        d['amcl']['ros__parameters'].update(
            set_initial_pose=True, initial_pose={'x': float(x), 'y': float(y), 'z': 0.0, 'yaw': float(yaw)})
    return _ghi_tam(yaml.safe_dump(d, sort_keys=False), duong_dan, ten, thu_muc)


def tham_so_rf2o(ten, ts, quet='scan'):
    """Tham so rf2o_laser_odometry (CO SAN) cho xe <ten>: odometry CHI tu lidar /<ten>/<quet> (topic.yaml
    dan_duong.quet) -> TF <ten>/odom -> <ten>/base_link + /<ten>/odom_lidar. Ten odom_lidar de KHONG ghi de
    /<ten>/odom (Gazebo do, giu de so sanh). Moi lan quet tinh mot lan (freq = tan so quet C1)."""
    return {'laser_scan_topic': '/%s/%s' % (ten, quet), 'odom_topic': '/%s/odom_lidar' % ten,
            'base_frame_id': ten + '/base_link', 'odom_frame_id': ten + '/odom', 'publish_tf': True,
            'init_pose_from_topic': '', 'freq': hh.quet_lidar(ts)['tan_so_hz']}
