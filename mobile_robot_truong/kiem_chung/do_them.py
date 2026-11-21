"""Do them tren Gazebo that (ngoai kiem_gazebo): van toc theo xung, 1 banh, phanh gap (chui / lat), dam thanh ngang.
    python3 kiem_chung/do_them.py <bai> <ten> <x0> <y0>      bai: van_toc | phi_d | mot_banh | phanh | thanh
Can: the gioi san_phang dang chay + xe <ten> da sinh (docs/mo_phong.md), cung ROS_DOMAIN_ID / GZ_PARTITION / GZ_IP.
Ket qua 20/10/2026: kiem_chung/ket_qua_tang_tren.txt.
Moi kich ban: dat xe ve (x0, y0, yaw 0) bang set_pose, cho dung yen, gui xung, do bang /clock (gio mo phong).
"""
import math
import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.pose_xe import tim_model

TS = hh.doc()
D = dh.DongHoc(TS)
PM = hh.phi_toi_da_rad_s(TS)


def rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


class Do(Node):
    def __init__(self, ten):
        super().__init__('do_them_' + ten)
        self.ten, self.t, self.vr, self.phi, self.pose = ten, None, None, None, None
        self.pub = self.create_publisher(Float64MultiArray, '/%s/cmd_vel' % ten, 10)
        self.create_subscription(Clock, '/clock', self._dong_ho, 10)
        self.create_subscription(Float64MultiArray, '/%s/vel_robot' % ten, lambda m: setattr(self, 'vr', list(m.data)), 10)
        self.create_subscription(Float64MultiArray, '/%s/phi' % ten, lambda m: setattr(self, 'phi', list(m.data)), 10)
        self.create_subscription(TFMessage, '/model/%s/pose' % ten, self._pose, 10)

    def _dong_ho(self, m):
        self.t = m.clock.sec + m.clock.nanosec * 1e-9

    def _pose(self, m):
        x = tim_model(m, self.ten)
        if x is not None:
            p, q = x.transform.translation, x.transform.rotation
            r, pi = rpy(q)
            self.pose = (p.x, p.y, p.z, r, pi, dh.goc_yaw(q.x, q.y, q.z, q.w))

    def cho(self, dk, giay=120.0):
        het = time.monotonic() + giay
        while not dk():
            if time.monotonic() > het:
                raise TimeoutError
            rclpy.spin_once(self, timeout_sec=0.01)

    def chay(self, xung, giay):
        """Gui xung `giay` giay mo phong, tra ve mau [(t tu luc bat dau, vr, phi, pose)]."""
        t0, mau = self.t, []
        while self.t - t0 < giay:
            self.pub.publish(Float64MultiArray(data=[float(u) for u in xung]))
            t1 = self.t
            self.cho(lambda: self.t - t1 >= 0.02)
            mau.append((self.t - t0, self.vr, self.phi, self.pose))
        return mau

    def ve_cho(self, x0, y0, yaw=0.0):
        self.chay([0.0] * 4, 0.3)
        q = 'name: "%s" position {x: %f y: %f z: 0} orientation {z: %f w: %f}' % (
            self.ten, x0, y0, math.sin(yaw / 2), math.cos(yaw / 2))
        subprocess.run(['gz', 'service', '-s', '/world/san_phang/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', q],
                       check=True, capture_output=True)
        self.chay([0.0] * 4, 0.8)


def tb(ds):
    ds = [d for d in ds if d is not None]
    return [sum(c) / len(ds) for c in zip(*ds)]


def f(v):
    return '[' + ', '.join('%+.4f' % x for x in v) + ']'


def nua_sau(mau, k):
    T = mau[-1][0]
    return tb([m[k] for m in mau if m[0] >= T / 2])


def van_toc(n, x0, y0):
    print('== VAN TOC THEO XUNG (%s): do = trung binh vel_robot nua sau 1.5 s; mong = J+ (xung x %.2f rad/s)' % (n.ten, PM))
    for ten, mau_x in (('tien', [1, -1, -1, 1]), ('sang_trai', [-1, -1, 1, 1]), ('quay_nguoc_kim', [-1, -1, -1, -1])):
        for u in (0.2, 0.5, 1.0):
            n.ve_cho(x0, y0)
            xung = [u * s for s in mau_x]
            mau = n.chay(xung, 1.5)
            n.chay([0.0] * 4, 0.3)
            do, mong = nua_sau(mau, 1), D.vr_tu_phi([x * PM for x in xung])
            k = 2 if ten == 'quay_nguoc_kim' else (0 if ten == 'tien' else 1)
            # thoi gian dat 95 % van toc
            t95 = next((m[0] for m in mau if m[1] is not None and abs(m[1][k]) >= 0.95 * abs(mong[k])), float('nan'))
            print('  %-15s xung %.1f: do %s mong %s | lech truc chinh %+.2f %% | dat 95%% sau %.3f s | phi do %s' % (
                ten, u, f(do), f(mong), 100 * (do[k] - mong[k]) / mong[k], t95, f(nua_sau(mau, 2))))


def mot_banh(n, x0, y0):
    print('== CHI 1 BANH (%s): do vel_robot / phi (xung) nua sau 2 s; mong vel = J+ phi, phi = J J+ phi' % n.ten)
    for so in (1, 3):
        for u in (0.1, 0.2, 0.4, 1.0):
            n.ve_cho(x0, y0)
            xung = [0.0] * 4
            xung[so - 1] = u
            mau = n.chay(xung, 2.0)
            n.chay([0.0] * 4, 0.3)
            vr = D.vr_tu_phi([x * PM for x in xung])
            phi_mong = [p / PM for p in D.phi_tu_vr(vr)]
            do_vr, do_phi = nua_sau(mau, 1), nua_sau(mau, 2)
            lech = math.sqrt(sum((a - b) ** 2 for a, b in zip(do_vr[:2], vr[:2]))) / math.hypot(*vr[:2])
            print('  banh %d xung %.1f: vel do %s mong %s (lech %.1f %%) | phi do %s mong %s' % (
                so, u, f(do_vr), f(vr), 100 * lech, f(do_phi), f(phi_mong)))


def phanh(n, x0, y0):
    print('== PHANH GAP / DAO CHIEU (%s): goc chui (pitch) / nghieng (roll) lon nhat, do; z goc model mm' % n.ten)
    for ten, a, b in (('tien 1 -> 0', [1, -1, -1, 1], [0, 0, 0, 0]), ('tien 1 -> lui 1', [1, -1, -1, 1], [-1, 1, 1, -1]),
                      ('trai 1 -> 0', [-1, -1, 1, 1], [0, 0, 0, 0]), ('trai 1 -> phai 1', [-1, -1, 1, 1], [1, 1, -1, -1]),
                      ('quay 1 -> 0', [-1, -1, -1, -1], [0, 0, 0, 0])):
        n.ve_cho(x0, y0)
        z0 = n.pose[2]
        m1 = n.chay(a, 1.0)
        m2 = n.chay(b, 1.0)
        m3 = n.chay([0.0] * 4, 1.0)

        def lon(ms, k):
            return max(abs(math.degrees(m[3][k])) for m in ms if m[3] is not None)

        def zz(ms):
            return max(1000 * (m[3][2] - z0) for m in ms if m[3] is not None)
        print('  %-17s tang toc: pitch %.2f roll %.2f do | doi lenh: pitch %.2f roll %.2f do, z nhac len %.2f mm | '
              'sau 1 s dung: pitch %+.3f roll %+.3f do' % (
                  ten, lon(m1, 4), lon(m1, 3), lon(m2 + m3, 4), lon(m2 + m3, 3), zz(m2 + m3),
                  math.degrees(m3[-1][3][4]), math.degrees(m3[-1][3][3])))
    n.ve_cho(x0, y0)
    print('  dung yen: z goc model = %+.4f mm (lun xuong san)' % (1000 * n.pose[2]))


def thanh(n, x0, y0):
    n.ve_cho(x0, y0)
    mau = n.chay([0.3, -0.3, -0.3, 0.3], 3.0)
    n.chay([0.0] * 4, 0.5)
    p = n.pose
    print('== DAM THANH (%s): tien xung 0.3 trong 3 s tu x = %.3f -> x = %.4f (di %.4f m), pitch max %.2f do, '
          'y lech %.4f m, quay %.2f do' % (n.ten, x0, p[0], p[0] - x0,
                                           max(abs(math.degrees(m[3][4])) for m in mau if m[3]), p[1] - y0, math.degrees(p[5])))



FK_BAN = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'tinh_toan', 'donghocthuan.py')


def fk_ban(phi):
    """Chay NGUYEN VAN donghocthuan.py cua user, chi thay dong 'phi_d = ...' bang phi (rad/s) -> Vr [x, y, theta]."""
    import contextlib
    import io
    import re
    nguon = open(FK_BAN).read()
    moi, n = re.subn(r'^phi_d\s*=.*$', 'phi_d = [[%r], [%r], [%r], [%r]]' % tuple(phi), nguon, flags=re.M)
    assert n == 1, 'khong tim thay dong phi_d trong ' + FK_BAN
    g = {}
    with contextlib.redirect_stdout(io.StringIO()):
        exec(compile(moi, FK_BAN, 'exec'), g)
    return [float(v) for v in g['Vr'].ravel()]


PHI_D = [                                   # rad/s (|phi| <= 41.67 = xung 1)
    ('file dang de', [40.0, 40.0, -40.0, -40.0]),
    ('tien', [10.0, -10.0, -10.0, 10.0]),
    ('tien xung 1', [41.67, -41.67, -41.67, 41.67]),
    ('trai', [-20.0, -20.0, 20.0, 20.0]),
    ('quay', [-15.0, -15.0, -15.0, -15.0]),
    ('cheo', [0.0, -20.0, 0.0, 20.0]),
    ('chi banh 1', [8.334, 0.0, 0.0, 0.0]),
    ('tron (khong khop rang buoc)', [8.334, -16.668, -4.167, 12.501]),
]


def phi_d(n, x0, y0):
    print('== phi_d rad/s -> donghocthuan.py (Vr) vs Gazebo (%s, gui xung = phi_d / %.2f, vel_robot TB nua sau 2 s)' % (n.ten, PM))
    for ten, phi in PHI_D:
        n.ve_cho(x0, y0)
        xung = [p / PM for p in phi]
        mau = n.chay(xung, 2.0)
        n.chay([0.0] * 4, 0.3)
        vr_ban, vr_gz, vr_goi = fk_ban(phi), nua_sau(mau, 1), D.vr_tu_phi(phi)
        lech = [g - b for g, b in zip(vr_gz, vr_ban)]
        print('  %-28s phi_d %s xung %s\n      donghocthuan %s | Gazebo %s | lech %s | dong_hoc.py %s' % (
            ten, f(phi), f(xung), f(vr_ban), f(vr_gz), f(lech), f(vr_goi)))

def main():
    bai, ten, x0, y0 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
    rclpy.init()
    n = Do(ten)
    n.cho(lambda: n.t is not None and n.pose is not None and n.vr is not None and n.phi is not None, 60)
    n.cho(lambda: n.pub.get_subscription_count() > 0, 60)
    try:
        {'van_toc': van_toc, 'mot_banh': mot_banh, 'phanh': phanh, 'thanh': thanh, 'phi_d': phi_d}[bai](n, x0, y0)
    finally:
        n.pub.publish(Float64MultiArray(data=[0.0] * 4))
        sys.stdout.flush()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
