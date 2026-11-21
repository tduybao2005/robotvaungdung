"""Kiem truoc khi chay_xe.launch.py bat lidar + motor tren Pi (07/11/2026): thieu ROS_DOMAIN_ID thi laptop khong thay
xe; node Pi dang chay (launch lan 2, ~/chay_xe.sh dang chay) thi hai node cung gianh GPIO va cong lidar."""
import os

# duong dan tep chay cua cac node tren Pi (sau install/<goi>/)
NODE_PI = ('lib/xe_that/nut_xe_that', 'lib/xe_that/loc_lidar', 'lib/sllidar_ros2/sllidar_node')
MAU_PGREP = 'nut_xe_that|loc_lidar|sllidar_node'


def loi_domain(env):
    """Thong bao loi khi env thieu ROS_DOMAIN_ID (hoac khong phai so); dung thi None."""
    d = env.get('ROS_DOMAIN_ID', '').strip()
    if not d:
        return 'chua dat ROS_DOMAIN_ID (~/.bashrc cua Pi: export ROS_DOMAIN_ID=58 cho xe1, 60 cho xe7)'
    if not d.isdigit():
        return 'ROS_DOMAIN_ID=%r khong phai so' % d
    return None


def _la_node_pi(tep):
    return any(tep == d or tep.endswith('/' + d) for d in NODE_PI)


def node_dang_chay(ps, pid):
    """ps = ra cua `pgrep -af ...` (moi dong 'pid lenh...') -> cac dong la node Pi dang chay, tru tien trinh pid.
    Chi tinh tep chay (hoac script sau python): 'vim nut_xe_that.py', 'ros2 launch ...' khong tinh."""
    ra = []
    for dong in ps.splitlines():
        phan = dong.split()
        if len(phan) < 2 or not phan[0].isdigit() or int(phan[0]) == pid:
            continue
        tep = [phan[1]]
        if len(phan) > 2 and os.path.basename(phan[1]).startswith('python'):
            tep.append(phan[2])
        if any(_la_node_pi(t) for t in tep):
            ra.append(dong.strip())
    return ra


def canh_bao_wifi(iw_ra):
    """Ra cua `iw dev wlan0 get power_save`: dang 'on' thi tra canh bao, con lai (off, khong co iw) None."""
    if 'power save: on' in iw_ra.lower():
        return ('CANH BAO: Wi-Fi Pi dang tiet kiem pin (power_save on): lidar / lenh motor tre. Tat vinh vien tu '
                'laptop: ./dong_bo_pi.py <xe> --tat-tiet-kiem-wifi')
    return None
