"""Phan tinh cua launch/dieu_khien.launch.py (laptop thay, 07/11/2026): domain theo xe, goi apt con thieu, bien moi
truong mang, do do thi ROS xem domain da co Nav2 chua, canh bao Wi-Fi tiet kiem pin."""
import importlib.util
import os
import subprocess
import time

DOMAIN = {'xe1': 58, 'xe7': 60}         # = dong_bo_pi.XE; 10/11/2026 user: them lai xe1
CHO_DO_S = 3.0                          # s cho DDS tim node trong domain truoc khi ket luan
# goi ROS can cho dan_duong (xe that) + RViz -> goi apt; module Python -> goi apt
GOI_ROS = (('nav2_bringup', 'ros-jazzy-nav2-bringup'), ('nav2_rviz_plugins', 'ros-jazzy-navigation2'),
           ('rviz2', 'ros-jazzy-rviz2'), ('robot_state_publisher', 'ros-jazzy-robot-state-publisher'),
           ('joint_state_publisher', 'ros-jazzy-joint-state-publisher'), ('xacro', 'ros-jazzy-xacro'))
MODULE = (('scipy', 'python3-scipy'), ('PIL', 'python3-pil'), ('matplotlib', 'python3-matplotlib'),
          ('yaml', 'python3-yaml'))
NODE_NAV2 = ('bt_navigator', 'amcl', 'controller_server', 'doi_xung')
WIFI_KHONG_TIET_KIEM = ('2', 'disable')     # 802-11-wireless.powersave: 2 = disable


def ve_home_neu_mat_thu_muc():
    """Thu muc hien tai da bi xoa (terminal dung trong xe_mecanum_ws cu roi giai nen / dong goi lai) -> chdir HOME,
    tra ve HOME; con thi None. Node con thua ke cwd: bt_navigator 'cannot get current path' chet (xe7 08/11/2026)."""
    try:
        os.getcwd()
        return None
    except FileNotFoundError:
        home = os.path.expanduser('~')
        os.chdir(home)
        return home


def domain_cua(xe, domain):
    """domain '' -> theo xe (DOMAIN); co domain (thu o domain rieng) -> so do. Xe la -> ValueError."""
    if xe not in DOMAIN:
        raise ValueError('xe %r khong co, chi: %s' % (xe, ', '.join(sorted(DOMAIN))))
    return int(domain) if str(domain).strip() else DOMAIN[xe]


def goi_thieu(co_goi, co_module):
    """Ten goi apt con thieu (khong lap, ROS truoc). co_goi(ten goi ROS), co_module(ten module) -> bool."""
    ra = []
    for ten, apt in [(g, a) for g, a in GOI_ROS if not co_goi(g)] + [(m, a) for m, a in MODULE if not co_module(m)]:
        if apt not in ra:
            ra.append(apt)
    return ra


def lenh_apt(thieu):
    return 'sudo apt install ' + ' '.join(thieu)


def _co_goi(ten):
    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
    try:
        get_package_share_directory(ten)
        return True
    except PackageNotFoundError:
        return False


def _co_module(ten):
    return importlib.util.find_spec(ten) is not None


def goi_thieu_tren_may():
    return goi_thieu(_co_goi, _co_module)


def moi_truong_mang(env):
    """Bien can dat de node thay Pi qua Wi-Fi: may dat LOCALHOST / OFF hoac ROS_LOCALHOST_ONLY=1 thi mo ra mang con."""
    ra = {}
    if env.get('ROS_AUTOMATIC_DISCOVERY_RANGE', '').strip().upper() in ('LOCALHOST', 'OFF'):
        ra['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
    if env.get('ROS_LOCALHOST_ONLY', '').strip() == '1':
        ra['ROS_LOCALHOST_ONLY'] = '0'
    return ra


def nav2_dang_chay(ten_node):
    """Cac node (ten day du /ns/ten) cho thay domain da co Nav2 / doi_xung chay."""
    return [t for t in ten_node if t.rstrip('/').rsplit('/', 1)[-1] in NODE_NAV2]


def ten_node_trong_domain(domain, cho=CHO_DO_S, env_them=None):
    """Ten day du cac node DDS thay trong domain sau cho giay (context rclpy rieng, khong dung toi launch)."""
    import rclpy
    from rclpy.context import Context
    cu = {k: os.environ.get(k) for k in (env_them or {})}
    os.environ.update(env_them or {})                   # rmw doc pham vi tim kiem luc init
    c = Context()
    try:
        rclpy.init(args=[], context=c, domain_id=domain)     # khong doc sys.argv cua launch
        n = rclpy.create_node('dieu_khien_do_%d' % os.getpid(), context=c, start_parameter_services=False,
                              enable_rosout=False)
        ra, het = set(), time.monotonic() + cho
        while time.monotonic() < het:
            ra |= {'%s/%s' % (ns.rstrip('/'), ten) for ten, ns in n.get_node_names_and_namespaces()}
            time.sleep(0.2)
        n.destroy_node()
    finally:
        rclpy.try_shutdown(context=c)
        for k, v in cu.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
    return sorted(ra - {'/dieu_khien_do_%d' % os.getpid()})


def canh_bao_tiet_kiem(ten, gia_tri):
    """Wi-Fi `ten` co 802-11-wireless.powersave = gia_tri: khong tat (2 / disable) thi tra canh bao kem lenh tat."""
    if not ten or gia_tri.strip().split(' ')[0] in WIFI_KHONG_TIET_KIEM:
        return None
    return ('CANH BAO: Wi-Fi "%s" dang tiet kiem pin (powersave %s): goi ROS tre / rot. Tat: nmcli connection modify '
            '"%s" 802-11-wireless.powersave 2 && nmcli connection up "%s"' % (ten, gia_tri.strip(), ten, ten))


def wifi_dang_dung():
    """(ten ket noi Wi-Fi dang dung, gia tri powersave) theo nmcli; khong co nmcli / Wi-Fi -> ('', '')."""
    try:
        ds = subprocess.run(['nmcli', '-t', '-f', 'NAME,TYPE', 'connection', 'show', '--active'],
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, timeout=5).stdout
        ten = next((d.rsplit(':', 1)[0] for d in ds.splitlines() if d.endswith(':802-11-wireless')), '')
        ten = ten.replace('\\:', ':')                    # -t viet ':' trong ten thanh '\:'
        if not ten:
            return '', ''
        gia_tri = subprocess.run(['nmcli', '-g', '802-11-wireless.powersave', 'connection', 'show', ten],
                                 stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, timeout=5).stdout
        return ten, gia_tri.strip()
    except (OSError, subprocess.TimeoutExpired):
        return '', ''
