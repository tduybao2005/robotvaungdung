"""Kiem xe mecanum tren Gazebo THAT (khong phai unit test).

    ros2 launch xe_mecanum the_gioi.launch.py headless:=true                  # the gioi trong
    (sinh vd xe1 o (0, 0, 0), xe2 o (0, 0.6, 1.5708), xe3 o (0, -0.6, 3.1416) bang ros2 launch ros_gz_sim gz_spawn_model.launch.py ... entity_name:=xe2 y:=0.6 Y:=1.5708)
    ros2 run xe_mecanum kiem_gazebo --ten xe2 --xe-dung-yen xe1 xe3            # KET QUA: DAT 8/8

Gui lenh 4 banh qua <ten>/cmd_vel (config/topic.yaml), doc tu the THAT tu /<ten>/odom, so voi
dong hoc (dong_hoc.py: Siegwart, banh Swedish, dau theo note.md). Kiem them 3 topic do (phi,
vel_robot, vel_global) o nua sau moi kich ban (xe da chay deu) va moi xe khac phai dung yen.
Moi khoang thoi gian tinh bang /clock (gio mo phong): RTF thap chi lam chay lau hon, khong sai so.
"""
import argparse
import math
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.nut_xe import doc_topic

W = 4.0                         # rad/s moi banh
T = 2.0                         # s mo phong moi kich ban
KICH_BAN = [                    # (ten, loai lenh, gia tri, so dich chuyen trong he nao)
    ('tien', 'phi', [W, -W, -W, W], 'xe'),
    ('sang_trai', 'phi', [-W, -W, W, W], 'xe'),
    ('quay_nguoc_kim', 'phi', [-W, -W, -W, -W], 'xe'),
    ('ca_4_duong', 'phi', [W, W, W, W], 'xe'),                  # note.md: 4 banh duong -> quay CUNG kim dong ho
    ('cheo', 'phi', [0.0, -W, 0.0, W], 'xe'),                    # di cheo: chi banh 2 va 4 quay
    # chi banh 1 (user 17/10/2026): xe phai chay theo dong hoc THUAN J+ (vua tien vua quay), 3 banh kia bi
    # keo quay theo J J+ phi - kiem luon thu tu phan tu + dau cua cmd_vel / phi. De CUOI: xe lech ~-21 do,
    # cac kich ban tren van bat dau dung huong luc sinh
    ('chi_banh_1', 'phi', [W, 0.0, 0.0, 0.0], 'xe'),
]
SAI_TUONG_DOI = 0.15            # sai so cho phep (quang duong / goc quay / van toc)
TROI_M = 0.015                  # lech vi tri toi da khi quang duong nho (m)
LECH_HUONG = math.radians(3.0)  # lech goc toi da khi goc quay nho
DUNG_YEN_M, DUNG_YEN_RAD = 0.005, math.radians(1.0)


def mong_doi(loai, gia_tri, giay, dong_hoc):
    """(dx, dy, dtheta) ky vong sau `giay` giay MO PHONG thuc. He xe luc bat dau ('phi', 'vel_robot':
    Vr khong doi trong he xe -> vua tinh tien vua quay la CUNG TRON) hoac he the gioi ('vel_global': van
    toc toan cuc khong doi -> duong thang)."""
    if loai == 'vel_global':
        return tuple(x * giay for x in gia_tri)
    vx, vy, w = dong_hoc.vr_tu_phi(gia_tri) if loai == 'phi' else list(gia_tri)
    if abs(w) < 1e-9:
        return (vx * giay, vy * giay, 0.0)
    s, c = math.sin(w * giay), math.cos(w * giay)
    return ((vx * s + vy * (c - 1)) / w, (vx * (1 - c) + vy * s) / w, w * giay)


def _hang_so(v):
    """Van toc giu nguyen ca o he xe lan he the gioi khi chi tinh tien hoac chi quay."""
    return abs(v[2]) < 1e-9 or math.hypot(v[0], v[1]) < 1e-9


def mong_do(loai, gia_tri, theta0, dong_hoc):
    """Ky vong cua 3 topic do khi xe chay deu: {'phi', 'vel_robot', 'vel_global'}; bo topic nao
    doi theo theta (lenh vua tinh tien vua quay)."""
    if loai == 'vel_global':
        vi = list(gia_tri)
        vr = dh.toan_cuc_sang_robot(vi, theta0) if _hang_so(vi) else None
    else:
        vr = dong_hoc.vr_tu_phi(gia_tri) if loai == 'phi' else list(gia_tri)
        vi = dh.robot_sang_toan_cuc(vr, theta0) if _hang_so(vr) else None
    kq = {'vel_global': vi, 'vel_robot': vr, 'phi': dong_hoc.phi_tu_vr(vr) if vr is not None else None}
    return {k: v for k, v in kq.items() if v is not None}


def danh_gia(do, mong):
    """do, mong = (dx, dy, dtheta). DAT khi vi tri lech <= max(15 % quang duong, 15 mm) va goc lech
    <= max(15 % goc quay, 3 do)."""
    lech_vt = math.hypot(do[0] - mong[0], do[1] - mong[1])
    lech_goc = abs(dh.goc_goi(do[2] - mong[2]))
    return (lech_vt <= max(SAI_TUONG_DOI * math.hypot(mong[0], mong[1]), TROI_M)
            and lech_goc <= max(SAI_TUONG_DOI * abs(mong[2]), LECH_HUONG))


def gan_vec(do, mong, ti_le, toi_thieu):
    """|do - mong| <= max(ti_le * |mong|, toi_thieu), chuan Euclid."""
    lech = math.sqrt(sum((a - b) ** 2 for a, b in zip(do, mong)))
    return lech <= max(ti_le * math.sqrt(sum(b * b for b in mong)), toi_thieu)


def dat_do(tb, mong):
    """Trung binh topic do (nua sau kich ban) khop ky vong: phi lech <= max(10 %, 0.2 rad/s); van toc
    dai lech <= max(15 %, 0.01 m/s); van toc goc lech <= max(15 %, 0.05 rad/s). Thieu topic -> False."""
    for k, m in mong.items():
        d = tb.get(k)
        if d is None:
            return False
        if k == 'phi':
            ok = gan_vec(d, m, 0.10, 0.2)
        else:
            ok = gan_vec(d[:2], m[:2], SAI_TUONG_DOI, 0.01) and gan_vec(d[2:], m[2:], SAI_TUONG_DOI, 0.05)
        if not ok:
            return False
    return True


def _trung_binh(ds):
    return [sum(c) / len(ds) for c in zip(*ds)] if ds else None


class Kiem(Node):
    def __init__(self, ten, xe_khac, tp, phi_max):
        super().__init__('kiem_gazebo_' + ten)
        self.phi_max = phi_max          # rad/s ung voi xung 1: kich ban tinh bang rad/s, topic phi dung xung
        self.t = None                   # gio mo phong (s)
        self.tu_the = {}                # ten xe -> (x, y, theta) THAT
        self.moi_nhat = {}              # ten topic do -> gia tri moi nhat
        self.ghi = None                 # dang ghi: {ten topic do: [gia tri]}
        self.pub = {'phi': self.create_publisher(Float64MultiArray, '/%s/%s' % (ten, tp['lenh']['phi']), 10)}
        self.create_subscription(Clock, '/clock', self._dong_ho, 10)
        self.create_subscription(Float64MultiArray, '/%s/%s' % (ten, tp['do']['phi']),
                                 lambda m: self._do('phi', [u * phi_max for u in m.data]), 10)
        for k in ('vel_robot', 'vel_global'):           # m/s, m/s, rad/s nhu Gazebo do
            self.create_subscription(Float64MultiArray, '/%s/%s' % (ten, tp['do'][k]),
                                     lambda m, k=k: self._do(k, list(m.data)), 10)
        for xe in [ten] + list(xe_khac):
            self.create_subscription(Odometry, '/%s/odom' % xe, lambda m, xe=xe: self._odom(xe, m), 10)

    def _dong_ho(self, m):
        self.t = m.clock.sec + m.clock.nanosec * 1e-9

    def _odom(self, xe, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.tu_the[xe] = (p.x, p.y, dh.goc_yaw(q.x, q.y, q.z, q.w))

    def _do(self, k, v):
        self.moi_nhat[k] = v
        if self.ghi is not None:
            self.ghi[k].append(v)

    def cho(self, dieu_kien, giay_that, ly_do):
        het = time.monotonic() + giay_that
        while not dieu_kien():
            if time.monotonic() > het:
                raise TimeoutError(ly_do)
            rclpy.spin_once(self, timeout_sec=0.02)

    def cho_mo_phong(self, giay):
        t0 = self.t
        self.cho(lambda: self.t - t0 >= giay, 120.0, 'gio mo phong dung (Gazebo treo / RTF ~ 0?)')

    def gui(self, loai, gia_tri):
        """Chi con lenh 4 banh (loai 'phi', gia_tri rad/s) -> xung -1..1 tren <ten>/cmd_vel."""
        assert loai == 'phi', loai
        self.pub['phi'].publish(Float64MultiArray(data=[float(v) / self.phi_max for v in gia_tri]))

    def dung(self, giay=0.5):
        self.gui('phi', [0.0] * 4)
        self.cho_mo_phong(giay)

    def chay(self, loai, gia_tri, giay):
        """Gui lenh trong `giay` giay mo phong, ghi 3 topic do o NUA SAU.
        Tra ve (so giay mo phong thuc da gui, {topic do: trung binh | None})."""
        t0 = self.t
        while self.t - t0 < giay:
            self.gui(loai, gia_tri)
            if self.ghi is None and self.t - t0 >= giay / 2:
                self.ghi = {'phi': [], 'vel_robot': [], 'vel_global': []}
            self.cho_mo_phong(0.05)
        tb = {k: _trung_binh(v) for k, v in (self.ghi or {}).items()}
        self.ghi = None
        return self.t - t0, tb


def _tham_so(argv):
    p = argparse.ArgumentParser(description='Kiem xe mecanum tren Gazebo that')
    p.add_argument('--ten', required=True, help='xe duoc kiem (ten dat luc spawn = ten model = namespace)')
    p.add_argument('--xe-dung-yen', nargs='*', default=[], help='cac xe KHAC phai dung yen (vd xe2 xe3)')
    return p.parse_args(argv)


def _so(v):
    return 'khong co' if v is None else '[' + ', '.join('%+.3f' % x for x in v) + ']'


def _in(ten, dat, chi_tiet):
    print('KICH BAN %s: %s -> %s' % (ten, chi_tiet, 'DAT' if dat else 'KHONG DAT'))
    sys.stdout.flush()


def main():
    rclpy.init()
    a = _tham_so(remove_ros_args(sys.argv)[1:])
    ts = hh.doc(os.path.join(get_package_share_directory('xe_mecanum'), 'config', 'thong_so.yaml'))
    d = dh.DongHoc(ts)
    n = Kiem(a.ten, a.xe_dung_yen, doc_topic(), hh.phi_toi_da_rad_s(ts))
    kq = []
    try:
        n.cho(lambda: n.t is not None, 60, 'khong co /clock (the_gioi.launch.py chay chua?)')
        for xe in [a.ten] + a.xe_dung_yen:
            n.cho(lambda xe=xe: xe in n.tu_the, 60, 'khong co /%s/odom' % xe)
        n.cho(lambda: n.pub['phi'].get_subscription_count() > 0, 60, 'nut_xe cua %s chua nghe lenh' % a.ten)
        n.cho(lambda: 'phi' in n.moi_nhat, 60, 'chua co /%s/phi (nut_xe doc /%s/joint_states)' % (a.ten, a.ten))
        w0, t_dau = time.monotonic(), n.t
        n.dung(1.0)                                     # xe roi 2 mm xuong san, dung yen
        khac0 = {xe: n.tu_the[xe] for xe in a.xe_dung_yen}
        for ten_kb, loai, gia_tri, he in KICH_BAN:
            x0, y0, th0 = n.tu_the[a.ten]
            giay, tb = n.chay(loai, gia_tri, T)
            n.dung()
            x1, y1, th1 = n.tu_the[a.ten]
            if he == 'xe':
                dx, dy, _ = dh.toan_cuc_sang_robot([x1 - x0, y1 - y0, 0.0], th0)
            else:
                dx, dy = x1 - x0, y1 - y0
            do = (dx, dy, dh.goc_goi(th1 - th0))
            mong, md = mong_doi(loai, gia_tri, giay, d), mong_do(loai, gia_tri, th0, d)
            dat = danh_gia(do, mong) and dat_do(tb, md)
            kq.append(dat)
            _in(ten_kb, dat, '%s %s | he %s: do dx=%+.4f dy=%+.4f m dth=%+.2f do, mong dx=%+.4f dy=%+.4f m dth=%+.2f do | %s'
                % (loai, _so(gia_tri), he, do[0], do[1], math.degrees(do[2]), mong[0], mong[1],
                   math.degrees(mong[2]), ', '.join('%s=%s/%s' % (k, _so(tb.get(k)), _so(m)) for k, m in md.items())))
        for xe, (x0, y0, th0) in khac0.items():
            x1, y1, th1 = n.tu_the[xe]
            troi, quay = math.hypot(x1 - x0, y1 - y0), abs(dh.goc_goi(th1 - th0))
            dat = troi <= DUNG_YEN_M and quay <= DUNG_YEN_RAD
            kq.append(dat)
            _in('%s_dung_yen' % xe, dat, 'troi %.4f m, quay %.2f do' % (troi, math.degrees(quay)))
        print('RTF trung binh: %.2f' % ((n.t - t_dau) / (time.monotonic() - w0)))
    except TimeoutError as e:
        print('LOI: %s' % e)
        kq.append(False)
    finally:
        n.gui('phi', [0.0] * 4)
    print('KET QUA: %s %d/%d' % ('DAT' if kq and all(kq) else 'KHONG DAT', sum(kq), len(kq)))
    sys.stdout.flush()
    n.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if kq and all(kq) else 1)
