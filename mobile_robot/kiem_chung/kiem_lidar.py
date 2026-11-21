"""Kiem lidar C1 + rf2o + slam_toolbox + Nav2 tren Gazebo that (phong worlds/phong_thu.sdf):
    python3 kiem_lidar.py quet <ten>     /<ten>/scan: tan so, frame, so diem; khoang cach do so voi tia ban tinh tu
                                         hinh hoc phong (SDF) tai 3 cho dat xe
    python3 kiem_lidar.py rf2o <ten>     lai xe qua doi_xung theo 1 lo trinh; odometry rf2o (/<ten>/odom_lidar) so voi
                                         vi tri that Gazebo (/model/<ten>/pose), tinh tu luc bat dau
    python3 kiem_lidar.py ban_do <ten> <file>   (dang chay ban_do.launch.py, xe bat dau o (0, 0, 0) -> khung ban do =
                                         world) lai xe di khap phong nhu nguoi cam teleop, luu ban do <file>.yaml/.pgm
                                         bang map_saver_cli; so o chiem cho voi mat vat that, vi tri SLAM voi that
    python3 kiem_lidar.py dan_duong <ten>       (dang chay dan_duong.launch.py) gui lan luot cac diem dich cho Nav2
                                         (action navigate_to_pose, nhu nut 2D Goal Pose), do vi tri THAT luc xong
Can: the gioi phong_thu + xe <ten> (quan_ly_xe da bat node xe); bai rf2o can them doi_xung va rf2o dang chay.
Nguoi lai (bai ban_do) nhin vi tri that Gazebo de bam diem; SLAM / Nav2 thi chi co lidar. Do bang /clock.
"""
import math
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.pose_xe import tim_model

WORLD = 'phong_thu'
SDF = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'ros2', 'xe_mecanum', 'worlds', 'phong_thu.sdf')
TS = hh.doc()


def vat_trong_phong(f=SDF):
    """Model tinh tru san -> [(cx, cy, nua_x, nua_y)] (hop / tru, yaw 0, bao quanh tren mat san)."""
    ds = []
    for m in ET.parse(f).getroot().find('world').findall('model'):
        if m.get('name') == 'san':
            continue
        x, y = [float(v) for v in m.find('pose').text.split()[:2]]
        g = m.find('link/collision/geometry')
        if g.find('box') is not None:
            sx, sy, _ = [float(v) for v in g.find('box/size').text.split()]
            ds.append((x, y, sx / 2, sy / 2, None))
        else:
            ds.append((x, y, None, None, float(g.find('cylinder/radius').text)))
    return ds


def tia(vat, ox, oy, goc):
    """Khoang cach tu (ox, oy) theo goc (world) toi vat gan nhat; hop: slab, tru: giao duong tron."""
    dx, dy = math.cos(goc), math.sin(goc)
    gan = math.inf
    for cx, cy, hx, hy, r in vat:
        if r is not None:
            fx, fy = ox - cx, oy - cy
            b = fx * dx + fy * dy
            c = fx * fx + fy * fy - r * r
            d = b * b - c
            if d >= 0 and -b - math.sqrt(d) > 0:
                gan = min(gan, -b - math.sqrt(d))
            continue
        t0, t1 = 0.0, math.inf
        for o, d, lo, hi in ((ox, dx, cx - hx, cx + hx), (oy, dy, cy - hy, cy + hy)):
            if abs(d) < 1e-12:
                if not lo <= o <= hi:
                    t0, t1 = 1.0, 0.0
                continue
            a, b = sorted(((lo - o) / d, (hi - o) / d))
            t0, t1 = max(t0, a), min(t1, b)
        if t0 <= t1:
            gan = min(gan, t0)
    return gan


class Do(Node):
    def __init__(self, ten):
        super().__init__('kiem_lidar_' + ten)
        self.ten, self.t, self.scan, self.pose, self.odom = ten, None, None, None, None
        self.so_scan = 0
        self.pub_v = self.create_publisher(Twist, '/%s/cmd_vel_robot' % ten, 10)
        self.pub_u = self.create_publisher(Float64MultiArray, '/%s/cmd_vel' % ten, 10)
        self.create_subscription(Clock, '/clock', self._dong_ho, 10)
        self.create_subscription(LaserScan, '/%s/scan' % ten, self._quet, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/model/%s/pose' % ten, self._pose, 10)
        self.create_subscription(Odometry, '/%s/odom_lidar' % ten, lambda m: setattr(self, 'odom', m), 10)

    def _dong_ho(self, m):
        self.t = m.clock.sec + m.clock.nanosec * 1e-9

    def _quet(self, m):
        self.scan, self.so_scan = m, self.so_scan + 1

    def _pose(self, m):
        x = tim_model(m, self.ten)
        if x is not None:
            p, q = x.transform.translation, x.transform.rotation
            self.pose = (p.x, p.y, dh.goc_yaw(q.x, q.y, q.z, q.w))

    def cho(self, dk, giay=120.0):
        het = time.monotonic() + giay
        while not dk():
            if time.monotonic() > het:
                raise TimeoutError
            rclpy.spin_once(self, timeout_sec=0.01)

    def doi(self, giay):
        t0 = self.t
        self.cho(lambda: self.t - t0 >= giay)

    def dat(self, x, y, yaw):
        self.pub_u.publish(Float64MultiArray(data=[0.0] * 4))
        self.doi(0.3)
        q = 'name: "%s" position {x: %f y: %f z: 0} orientation {z: %f w: %f}' % (
            self.ten, x, y, math.sin(yaw / 2), math.cos(yaw / 2))
        subprocess.run(['gz', 'service', '-s', '/world/%s/set_pose' % WORLD, '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', q], check=True, capture_output=True)
        self.doi(1.0)


def quet(n):
    t0, s0 = n.t, n.so_scan
    n.doi(5.0)
    hz = (n.so_scan - s0) / (n.t - t0)
    m = n.scan
    q = hh.quet_lidar(TS)
    print('== QUET /%s/scan: %.2f Hz (mong %.0f), frame %s, %d diem (mong %d), goc %.4f .. %.4f buoc %.5f rad, '
          'tam %.2f .. %.1f m' % (n.ten, hz, q['tan_so_hz'], m.header.frame_id, len(m.ranges), q['so_diem'],
                                  m.angle_min, m.angle_max, m.angle_increment, m.range_min, m.range_max))
    vat = vat_trong_phong()
    sx, sy, _ = [v / 1000 for v in hh.goc_mat_quet(TS)]
    for x, y, yaw in ((0.0, 0.0, 0.0), (-1.0, -0.3, 1.2), (1.5, 0.9, -2.0)):
        n.dat(x, y, yaw)
        s0 = n.so_scan
        n.cho(lambda: n.so_scan >= s0 + 2)
        m, (px, py, pyaw) = n.scan, n.pose
        ox, oy = px + sx * math.cos(pyaw) - sy * math.sin(pyaw), py + sx * math.sin(pyaw) + sy * math.cos(pyaw)
        lech, mat = [], 0
        for i, r in enumerate(m.ranges):
            mong = tia(vat, ox, oy, pyaw + m.angle_min + i * m.angle_increment)
            if not math.isfinite(r):
                mat += mong < m.range_max
                continue
            lech.append(r - mong)
        lech.sort()
        tb = sum(lech) / len(lech)
        std = math.sqrt(sum((v - tb) ** 2 for v in lech) / len(lech))
        print('  xe tai (%+.2f, %+.2f, %+.2f rad): %d tia | lech do - tinh: TB %+.4f m, std %.4f m, trung vi %+.4f m, '
              '|lech| < 3 cm: %.1f %% | tia mat (tinh cham ma do inf): %d' % (
                  px, py, pyaw, len(lech), tb, std, lech[len(lech) // 2],
                  100 * sum(abs(v) < 0.03 for v in lech) / len(lech), mat))


def _tuong_doi(goc, p):
    """Pose p (x, y, yaw) trong khung cua pose goc."""
    dx, dy = p[0] - goc[0], p[1] - goc[1]
    c, s = math.cos(goc[2]), math.sin(goc[2])
    return (c * dx + s * dy, -s * dx + c * dy, dh.goc_goi(p[2] - goc[2]))


LO_TRINH = [                                    # (ten, [vx, vy, wz] m/s m/s rad/s he xe, giay)
    ('tien', [0.15, 0.0, 0.0], 5.0),
    ('sang trai', [0.0, 0.12, 0.0], 5.0),
    ('quay nguoc kim', [0.0, 0.0, 0.6], 4.0),
    ('cheo', [0.1, -0.08, 0.0], 5.0),
    ('vua di vua quay', [0.1, 0.0, -0.4], 5.0),
    ('lui', [-0.15, 0.0, 0.0], 4.0),
]


def rf2o(n):
    n.dat(-1.0, -0.5, 0.0)
    n.cho(lambda: n.odom is not None, 30)
    o = n.odom.pose.pose
    goc_o = (o.position.x, o.position.y, dh.goc_yaw(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w))
    goc_t = n.pose
    print('== RF2O /%s/odom_lidar (CHI lidar) so voi vi tri that Gazebo, tinh tu luc bat dau tai (%.2f, %.2f)' % (
        n.ten, goc_t[0], goc_t[1]))
    quang = 0.0
    for ten, v, giay in LO_TRINH:
        t0 = n.t
        truoc = n.pose
        while n.t - t0 < giay:
            m = Twist()
            m.linear.x, m.linear.y, m.angular.z = v
            n.pub_v.publish(m)
            t1 = n.t
            n.cho(lambda: n.t - t1 >= 0.05)
        n.pub_v.publish(Twist())
        n.doi(1.0)
        quang += math.hypot(n.pose[0] - truoc[0], n.pose[1] - truoc[1])
        o = n.odom.pose.pose
        uoc = _tuong_doi(goc_o, (o.position.x, o.position.y,
                                 dh.goc_yaw(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)))
        that = _tuong_doi(goc_t, n.pose)
        sai = math.hypot(uoc[0] - that[0], uoc[1] - that[1])
        print('  sau %-16s that (%+.3f, %+.3f, %+6.1f do) | rf2o (%+.3f, %+.3f, %+6.1f do) | lech %.3f m (%.1f %% '
              'quang duong %.2f m), goc %+.2f do' % (
                  ten, that[0], that[1], math.degrees(that[2]), uoc[0], uoc[1], math.degrees(uoc[2]), sai,
                  100 * sai / quang, quang, math.degrees(dh.goc_goi(uoc[2] - that[2]))))


def tf_xe(n, khung):
    """(x, y, yaw) cua <ten>/base_link trong khung `khung` theo TF (SLAM / AMCL), chua co -> None."""
    try:
        t = n.buf.lookup_transform(khung, n.ten + '/base_link', rclpy.time.Time())
    except Exception:
        return None
    p, q = t.transform.translation, t.transform.rotation
    return (p.x, p.y, dh.goc_yaw(q.x, q.y, q.z, q.w))


def lai_toi(n, x, y, v=0.12, giay=90.0):
    """Nguoi lai: bam diem (x, y) world theo vi tri THAT, quay dau theo huong di. Tra ve sai so SLAM lon nhat."""
    t0, sai = n.t, 0.0
    while n.t - t0 < giay:
        px, py, pyaw = n.pose
        ex, ey = x - px, y - py
        d = math.hypot(ex, ey)
        if d < 0.04:
            break
        c, s = math.cos(pyaw), math.sin(pyaw)
        k = min(v, 1.5 * d) / d
        m = Twist()
        m.linear.x, m.linear.y = k * (c * ex + s * ey), k * (-s * ex + c * ey)
        m.angular.z = max(-0.6, min(0.6, 1.5 * dh.goc_goi(math.atan2(ey, ex) - pyaw))) if d > 0.15 else 0.0
        n.pub_v.publish(m)
        t1 = n.t
        n.cho(lambda: n.t - t1 >= 0.05)
        u = tf_xe(n, n.ten + '/map')
        if u is not None:
            sai = max(sai, math.hypot(u[0] - n.pose[0], u[1] - n.pose[1]))
    n.pub_v.publish(Twist())
    return sai


DIEM_LAI = [(1.4, 0.0), (1.4, 1.0), (1.4, 0.0), (0.0, -0.9), (-1.2, -0.6), (-1.4, 0.4), (-0.2, 0.3), (0.0, 0.0)]


def _doc_ban_do(f):
    """file .yaml cua map_saver -> (o chiem cho [(x, y)], o trong, o chua biet, do phan giai)."""
    import yaml
    with open(f) as g:
        y = yaml.safe_load(g)
    anh = y['image'] if os.path.isabs(y['image']) else os.path.join(os.path.dirname(f), y['image'])
    with open(anh, 'rb') as g:
        du = g.read()
    tu = du.split(b'\n', 4) if du.startswith(b'P5\n#') else du.split(b'\n', 3)
    w, h = [int(v) for v in tu[-3].split()]
    px = tu[-1][:w * h]
    r, (ox, oy) = y['resolution'], y['origin'][:2]
    chiem, trong, chua = [], 0, 0
    for i, v in enumerate(px):
        if v < 100:
            hang, cot = divmod(i, w)
            chiem.append((ox + (cot + 0.5) * r, oy + (h - hang - 0.5) * r))
        elif v > 250:
            trong += 1
        else:
            chua += 1
    return chiem, trong, chua, r


def _cach_mat(vat, x, y):
    """Khoang cach tu (x, y) toi mat vat gan nhat (hop: canh, tru: vong tron)."""
    gan = math.inf
    for cx, cy, hx, hy, r in vat:
        if r is not None:
            gan = min(gan, abs(math.hypot(x - cx, y - cy) - r))
            continue
        dx, dy = abs(x - cx) - hx, abs(y - cy) - hy
        gan = min(gan, math.hypot(max(dx, 0), max(dy, 0)) if dx > 0 or dy > 0 else -max(dx, dy))
    return gan


def _mat_trong_phong(vat, buoc=0.05):
    """Diem tren mat vat nhin duoc tu trong phong (x trong [-2, 2], y trong [-1.5, 1.5], khong nam trong vat khac)."""
    ds = []
    for cx, cy, hx, hy, r in vat:
        if r is not None:
            n = int(2 * math.pi * r / buoc) + 1
            ds += [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]
            continue
        nx, ny = int(2 * hx / buoc) + 1, int(2 * hy / buoc) + 1
        for k in range(nx + 1):
            ds += [(cx - hx + 2 * hx * k / nx, cy - hy), (cx - hx + 2 * hx * k / nx, cy + hy)]
        for k in range(ny + 1):
            ds += [(cx - hx, cy - hy + 2 * hy * k / ny), (cx + hx, cy - hy + 2 * hy * k / ny)]
    return [(x, y) for x, y in ds if -2.001 <= x <= 2.001 and -1.501 <= y <= 1.501
            and not any(_cach_mat([v], x, y) < -0.01 for v in vat)]


def ban_do(n, f):
    if math.hypot(n.pose[0], n.pose[1]) > 0.02 or abs(n.pose[2]) > 0.02:
        raise SystemExit('xe phai bat dau o (0, 0, 0) de khung ban do trung world (dang o %s)' % (n.pose,))
    n.cho(lambda: tf_xe(n, n.ten + '/map') is not None, 60)
    print('== VE BAN DO (%s, rf2o + slam_toolbox, CHI lidar): lai qua %d diem, sai so vi tri SLAM (map -> base_link) '
          'so voi that' % (n.ten, len(DIEM_LAI)))
    t0 = n.t
    for x, y in DIEM_LAI:
        sai = lai_toi(n, x, y)
        u = tf_xe(n, n.ten + '/map')
        print('  toi (%+.1f, %+.1f): that (%+.3f, %+.3f, %+6.1f do) | SLAM (%+.3f, %+.3f, %+6.1f do) | lech %.3f m, '
              'lon nhat tren doan %.3f m' % (x, y, n.pose[0], n.pose[1], math.degrees(n.pose[2]), u[0], u[1],
                                              math.degrees(u[2]), math.hypot(u[0] - n.pose[0], u[1] - n.pose[1]), sai))
    print('  lai het %.0f s gio mo phong' % (n.t - t0))
    n.doi(3.0)                                      # slam_toolbox cap nhat ban do (map_update_interval 2 s)
    subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', f, '--ros-args', '-p', 'use_sim_time:=true'],
                   check=True, capture_output=True, timeout=60)
    chiem, trong, chua, r = _doc_ban_do(f + '.yaml')
    vat = vat_trong_phong()
    d = sorted(abs(_cach_mat(vat, x, y)) for x, y in chiem)
    mat = _mat_trong_phong(vat)
    thay = [any(math.hypot(x - a, y - b) < 0.1 for a, b in chiem) for x, y in mat]
    print('  ban do %s.yaml: %d o chiem cho, %d o trong, %d o chua biet (o %.2f m)' % (f, len(chiem), trong, chua, r))
    print('  o chiem cho cach mat vat that: trung vi %.3f m, 95 %% < %.3f m, lon nhat %.3f m, < 0.05 m: %.1f %%' % (
        d[len(d) // 2], d[int(0.95 * len(d))], d[-1], 100 * sum(v < 0.05 for v in d) / len(d)))
    print('  mat vat trong phong co o chiem cho trong 0.1 m: %.1f %% (%d / %d diem, cach 5 cm)' % (
        100 * sum(thay) / len(thay), sum(thay), len(thay)))


DIEM_DICH = [                                   # (ten, x, y, yaw) trong khung ban do = world
    ('sau vach ngan', 1.4, 1.0, math.pi / 2),
    ('goc tay-nam canh tu', -1.1, -0.9, math.pi),
    ('canh hop', -1.5, 0.9, 0.0),
    ('ve cho cu', 0.0, 0.0, 0.0),
]


def dan_duong(n):
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    n.cho(lambda: ac.server_is_ready(), 120)
    n.cho(lambda: tf_xe(n, n.ten + '/map') is not None, 60)
    print('== DAN DUONG (%s, Nav2 + AMCL + rf2o, CHI lidar): gui diem dich nhu nut 2D Goal Pose, do vi tri THAT' % n.ten)
    for ten, x, y, yaw in DIEM_DICH:
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = n.ten + '/map'
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        t0, p0 = n.t, n.pose
        f = ac.send_goal_async(g)
        n.cho(lambda: f.done(), 30)
        h = f.result()
        if not h.accepted:
            print('  %-20s Nav2 TU CHOI diem dich' % ten)
            continue
        kq = h.get_result_async()
        quang, truoc = 0.0, p0
        while not kq.done():
            t1 = n.t
            n.cho(lambda: n.t - t1 >= 0.2 or kq.done(), 300)
            quang += math.hypot(n.pose[0] - truoc[0], n.pose[1] - truoc[1])
            truoc = n.pose
            if n.t - t0 > 240:
                h.cancel_goal_async()
                break
        n.doi(1.0)
        trang_thai = {GoalStatus.STATUS_SUCCEEDED: 'XONG', GoalStatus.STATUS_ABORTED: 'BO DO',
                      GoalStatus.STATUS_CANCELED: 'HUY (qua 240 s)'}.get(kq.result().status if kq.done() else -1, '?')
        px, py, pyaw = n.pose
        u = tf_xe(n, n.ten + '/map')
        print('  %-20s dich (%+.2f, %+.2f, %+4.0f do): %s sau %.1f s, di %.2f m | that (%+.3f, %+.3f, %+6.1f do) lech '
              '%.3f m, %+.1f do | AMCL (%+.3f, %+.3f) lech that %.3f m' % (
                  ten, x, y, math.degrees(yaw), trang_thai, n.t - t0, quang, px, py, math.degrees(pyaw),
                  math.hypot(px - x, py - y), math.degrees(dh.goc_goi(pyaw - yaw)), u[0], u[1],
                  math.hypot(u[0] - px, u[1] - py)))


def main():
    bai, ten = sys.argv[1], sys.argv[2]
    rclpy.init()
    n = Do(ten)
    if bai in ('ban_do', 'dan_duong'):
        import tf2_ros
        n.buf = tf2_ros.Buffer()
        n.nghe_tf = tf2_ros.TransformListener(n.buf, n)
    n.cho(lambda: n.t is not None and n.pose is not None and n.scan is not None, 60)
    try:
        if bai == 'ban_do':
            ban_do(n, os.path.abspath(sys.argv[3]))
        else:
            {'quet': quet, 'rf2o': rf2o, 'dan_duong': dan_duong}[bai](n)
    finally:
        n.pub_v.publish(Twist())
        n.pub_u.publish(Float64MultiArray(data=[0.0] * 4))
        sys.stdout.flush()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
