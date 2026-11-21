"""
Kiem trang ve 2D (ve_2d.py) tren Gazebo THAT - chay khi gazebo.launch.py dang chay, cung ROS_DOMAIN_ID:
  - moi diem ghi tren trang la 1 mau /tcp_pose that (dung x, y, z) va khong bo sot mau nao, o ca 3 muc
    (trong dai viet / xuyen qua / nhac but);
  - net viet o z ~ 0 va net lech z ~ -5 mm deu la net (dung z), cho nhac but khong co net;
  - service /ve_2d/xoa va nut web (POST /xoa) deu xoa het.
Chi dung topic + trang web (khong dong hoc) -> file y het tung byte o 2 goi. Can 1 tu the "duoi mat
de" cho khop 2, 3 (goc URDF, do); tu q = 0 (dau tay tren cao) di toi do thi dau tay xuyen mat z = 0:
    ros2 run canhtay_nhom7 kiem_ve_2d --duoi 70 70
    ros2 run canhtay_kit kiem_ve_2d --duoi 100 -60
Chia doi tim cho z = 0 / +20 / -20 / -5 mm, roi quay khop 1 (truc thang dung qua goc) -> cung tron o
dung do cao do (quay khop 1 khong doi z). Xong DE LAI hinh tren trang. Exit 0 = DAT.
"""
import argparse
import json
import math
import os
import sys
import time
import urllib.request

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .ve_2d import BUOC_MM, CHAM, DUOI, KHUNG, TREN

KHOP = ['joint_%d' % i for i in range(1, 7)]


class Kiem(Node):
    def __init__(self, web):
        super().__init__('kiem_ve_2d')
        self.web = web
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(PointStamped, '/tcp_pose', self._nhan, 1000)
        self.cli = self.create_client(Trigger, '/ve_2d/xoa')
        self.tcp = None
        self.mau = None          # list -> dang ghi moi /tcp_pose (mm)

    def _nhan(self, m):
        if m.header.frame_id != KHUNG:
            return
        self.tcp = (m.point.x * 1000.0, m.point.y * 1000.0, m.point.z * 1000.0)
        if self.mau is not None:
            self.mau.append(self.tcp)

    def cho(self, giay):
        het = time.monotonic() + giay
        while time.monotonic() < het:
            rclpy.spin_once(self, timeout_sec=0.02)

    def dung_yen(self, het_gio=30.0):
        """Cho toi khi dau tay xe dich < 0.02 mm trong 0.5 s (dong ho that)."""
        cuoi = time.monotonic() + het_gio
        truoc = self.tcp
        while time.monotonic() < cuoi:
            self.cho(0.5)
            if truoc is not None and math.dist(truoc, self.tcp) < 0.02:
                return
            truoc = self.tcp
        raise RuntimeError('dau tay khong dung yen sau %.0f s' % het_gio)

    def gui(self, ds_q, giay):
        """Quy dao qua cac tu the [j1, j2, j3] (rad URDF; j4..j6 = 0) deu trong `giay` s, cho dung yen."""
        m = JointTrajectory()
        m.joint_names = KHOP
        for i, q in enumerate(ds_q, 1):
            t = giay * i / len(ds_q)
            d = JointTrajectoryPoint()
            d.positions = [float(q[0]), float(q[1]), float(q[2]), 0.0, 0.0, 0.0]
            d.time_from_start = Duration(sec=int(t), nanosec=int(round((t % 1) * 1e9)))
            m.points.append(d)
        self.pub.publish(m)
        self.cho(giay)
        self.dung_yen()

    def lay(self):
        with urllib.request.urlopen(self.web + '/du_lieu?phien=&tu=0', timeout=5) as r:
            return json.loads(r.read())

    def xoa_web(self):
        yc = urllib.request.Request(self.web + '/xoa', data=b'', method='POST')
        with urllib.request.urlopen(yc, timeout=5) as r:
            return json.loads(r.read())['phien']

    def xoa_ros(self):
        if not self.cli.wait_for_service(timeout_sec=10.0):
            return None
        f = self.cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, f, timeout_sec=10.0)
        return f.result()


def kc_min(A, B):
    """Khoang cach tu MOI diem cua A (n x 2) toi diem gan nhat cua B (m x 2)."""
    if len(B) == 0:
        return np.full(len(A), np.inf)
    return np.array([np.hypot(*(B - a).T).min() for a in A])


def so_khop_mau(P, mau):
    """So diem P (n x 3) co 1 mau /tcp_pose cach <= 0.05 mm theo xy VA <= 0.06 mm theo z (lam tron 0.1)."""
    dem = 0
    for p in P:
        gan = np.hypot(mau[:, 0] - p[0], mau[:, 1] - p[1]) <= 0.05
        dem += bool(np.any(np.abs(mau[gan, 2] - p[2]) <= 0.06))
    return dem


def chay(k, duoi, loi):
    def kiem(dk, ten):
        print(('OK   ' if dk else 'FAIL ') + ten, flush=True)
        if not dk:
            loi.append(ten)
        return dk

    het = time.monotonic() + 120
    while (k.tcp is None or k.pub.get_subscription_count() == 0) and time.monotonic() < het:
        k.cho(0.5)
    if not kiem(k.tcp is not None and k.pub.get_subscription_count() > 0,
                'co /tcp_pose va cong lenh dang nghe'):
        return
    with urllib.request.urlopen(k.web + '/', timeout=5) as r:
        t = r.read().decode('utf-8')
    kiem(all(s in t for s in ('id="nut_xoa"', 'id="hien_nhac"', 'id="thang_mau"')),
         'trang web %s co nut Luot moi, o nhac but, thang mau' % k.web)
    ng = k.lay()['nguong_z_mm']
    q2, q3 = math.radians(duoi[0]), math.radians(duoi[1])

    def j(t):
        return t * q2, t * q3

    def z_tai(t):
        k.gui([[0.0, *j(t)]], 2.0)
        return k.tcp[2]

    z0, z1 = z_tai(0.0), z_tai(1.0)
    if not kiem(z0 > 30 and z1 < -30,
                'q = 0 tren cao (z = %.1f mm), --duoi duoi mat (z = %.1f mm)' % (z0, z1)):
        return

    def chia_doi(z_dich, lo, hi):
        for _ in range(30):
            t = (lo + hi) / 2
            z = z_tai(t)
            if abs(z - z_dich) < 0.15:
                return t
            lo, hi = (t, hi) if z > z_dich else (lo, t)
        raise RuntimeError('khong tim duoc cho z = %.1f mm' % z_dich)

    t0 = chia_doi(0.0, 0.0, 1.0)
    goc_A = math.atan2(k.tcp[1], k.tcp[0])        # goc cuc cua dau tay khi j1 = 0, z = 0
    t_tren = chia_doi(20.0, 0.0, t0)              # ngoai dai, phia tren
    t_duoi = chia_doi(-20.0, t0, 1.0)             # ngoai dai, phia duoi
    t_lech = chia_doi(-5.0, t0, t_duoi)           # TRONG dai, lech 5 mm xuong
    goc_B = math.atan2(k.tcp[1], k.tcp[0])
    print('t0 = %.5f, t_tren = %.5f, t_duoi = %.5f, t_lech = %.5f, nguong = %.2f mm'
          % (t0, t_tren, t_duoi, t_lech, ng), flush=True)

    # 1. service /ve_2d/xoa: ve 1 doan ngan, nhac but, xoa
    k.gui([[0.0, *j(t0)]], 2.0)
    k.gui([[x, *j(t0)] for x in (0.02, 0.04, 0.06)], 1.5)
    kiem(k.lay()['so_net'] > 0, 'dau tay tren mat -> co net')
    k.gui([[0.06, *j(t_tren)]], 2.0)
    luot = k.lay()['luot']
    r = k.xoa_ros()
    k.cho(1.0)
    d = k.lay()
    kiem(r is not None and r.success and d['luot'] == luot + 1 and d['so_net'] == 0 and d['tong'] <= 1,
         'service /ve_2d/xoa xoa het, con %d diem (cho dang nhac but) (%s)'
         % (d['tong'], r.message if r else 'khong thay service'))

    # 2. kich ban chinh: net 1 o z ~ 0, nhac but, net 2 o z ~ -5; roi quet z = -20 va z = +20
    A = [-0.40 + 0.01 * i for i in range(31)]
    B = [0.10 + 0.01 * i for i in range(31)]
    k.gui([[A[0], *j(t_tren)]], 3.0)
    p = k.xoa_web()
    d = k.lay()
    kiem(d['phien'] == p and d['so_net'] == 0 and d['tong'] <= 1, 'nut web (POST /xoa) xoa het')
    k.mau = []
    k.gui([[A[0], *j(t0)]], 2.0)                                 # ha but xuong z = 0
    k.gui([[x, *j(t0)] for x in A], 4.0)                         # net 1
    k.gui([[A[-1], *j(t_tren)]], 2.0)                            # nhac but
    k.gui([[x, *j(t_tren)] for x in (A[-1], 0.0, B[0])], 2.0)    # di tren cao
    k.gui([[B[0], *j(t_lech)]], 2.0)                             # ha but xuong z = -5 (trong dai)
    k.gui([[x, *j(t_lech)] for x in B], 4.0)                     # net 2
    k.gui([[B[-1], *j(t_duoi)]], 2.0)                            # xuyen xuong z = -20
    k.gui([[x, *j(t_duoi)] for x in reversed(A + B)], 6.0)       # quet duoi nguong
    k.gui([[A[0], *j(t_tren)]], 3.0)                             # len tren cao
    k.gui([[x, *j(t_tren)] for x in A + B], 6.0)                 # quet tren cao
    mau, k.mau = np.array(k.mau), None
    d = k.lay()

    P = np.array(d['diem'], float).reshape(-1, 3)
    z_tron = np.round(mau[:, 2], 1)                              # ve_2d phan muc tren z da tron 0.1
    muc_mau = np.where(z_tron > ng, TREN, np.where(z_tron < -ng, DUOI, CHAM))
    muc_P = np.where(P[:, 2] > ng, TREN, np.where(P[:, 2] < -ng, DUOI, CHAM))
    kiem(mau[:, 2].min() < -15 and mau[:, 2].max() > 15,
         'da di ca z = -20 (min %.1f) lan z = +20 (max %.1f mm)' % (mau[:, 2].min(), mau[:, 2].max()))
    for m, ten in ((CHAM, 'trong dai viet'), (DUOI, 'xuyen qua'), (TREN, 'nhac but')):
        Pm, Tm = P[muc_P == m], mau[muc_mau == m, :2]
        kiem(len(Pm) >= 50, 'co diem %s: %d' % (ten, len(Pm)))
        kiem(len(Pm) > 0 and so_khop_mau(Pm, mau) == len(Pm),
             '(a) moi diem %s trung 1 mau /tcp_pose (x, y, z)' % ten)
        kiem(len(Tm) > 0 and len(Pm) > 0 and kc_min(Tm, Pm[:, :2]).max() <= BUOC_MM + 0.05,
             '(b) khong bo sot mau %s nao' % ten)

    def lech_goc(g):                       # goc so voi goc_A, quy ve (-pi, pi] (khong vo khi qua +-pi)
        return (g - goc_A + math.pi) % (2 * math.pi) - math.pi

    C = P[muc_P == CHAM]
    gc = lech_goc(np.arctan2(C[:, 1], C[:, 0]))
    dB = lech_goc(goc_B)

    def trong(dau, cuoi):                  # diem CHAM co goc (so voi goc_A) trong [dau+0.05, cuoi-0.05]
        return C[(gc >= dau + 0.05) & (gc <= cuoi - 0.05)]

    n1 = trong(A[0], A[-1])                # cung net 1 (j1 = A), bo cho ha/nhac but o 2 dau
    n2 = trong(dB + B[0], dB + B[-1])      # cung net 2 (j1 = B)
    lech1 = np.abs(n1[:, 2]).max() if len(n1) else np.inf
    lech2 = np.abs(n2[:, 2] + 5.0).max() if len(n2) else np.inf
    kiem(len(n1) >= 20 and lech1 <= 1.0, '(c) net 1 nam o z ~ 0: %d diem, lech toi da %.2f mm' % (len(n1), lech1))
    kiem(len(n2) >= 20 and lech2 <= 1.0, '(c) net 2 nam o z ~ -5: %d diem, lech toi da %.2f mm' % (len(n2), lech2))
    khe = trong(A[-1], dB + B[0])          # giua 2 net (j1 tu -0.10 toi +0.10): chi co nhac but
    kiem(len(khe) == 0 and d['so_net'] >= 2,
         '(d) cho nhac but khong co net (%d diem lot vao khe), %d net' % (len(khe), d['so_net']))
    zt = d['z_thap_nhat']
    kiem(zt is not None and abs(zt + 20.0) <= 1.5, '(e) sau nhat z = %s mm (~ -20)' % zt)


def main():
    ap = argparse.ArgumentParser(description='kiem trang ve 2D tren Gazebo that')
    ap.add_argument('--duoi', nargs=2, type=float, required=True, metavar=('Q2_DO', 'Q3_DO'),
                    help='goc URDF (do) khop 2, 3 dua dau tay xuong DUOI mat z = 0 (it nhat -30 mm)')
    ap.add_argument('--cong', type=int, default=0, help='cong trang ve 2D (0 = 8000 + ROS_DOMAIN_ID)')
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    cong = a.cong or 8000 + int(os.environ.get('ROS_DOMAIN_ID') or 0)
    rclpy.init()
    k = Kiem('http://127.0.0.1:%d' % cong)
    loi = []
    try:
        chay(k, a.duoi, loi)
    except Exception as e:      # in gon, khong de traceback lam roi log
        loi.append('ngoai le: %r' % e)
        print('FAIL ngoai le: %r' % e, flush=True)
    finally:
        k.destroy_node()
        rclpy.try_shutdown()
    print('KET QUA: %s' % ('DAT' if not loi else 'HONG (%d): %s' % (len(loi), '; '.join(loi))), flush=True)
    sys.exit(1 if loi else 0)


if __name__ == '__main__':
    main()
