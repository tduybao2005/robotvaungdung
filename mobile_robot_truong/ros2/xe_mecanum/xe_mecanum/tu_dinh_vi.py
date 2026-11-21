"""Node TU DINH VI cua MOT xe, chay trong namespace /<ten> (launch/dan_duong.launch.py): dat xe o DAU tren ban do cung
tu biet minh dang o dau (user + thay 27/10/2026) - khong can x:= y:= yaw:= hay bam "2D Pose Estimate".

  NHAN  /map (map_server cua Nav2), /<ten>/scan, TF <ten>/base_link -> <ten>/lidar_quet (URDF),
        TF <ten>/map -> <ten>/base_link (AMCL + rf2o) de kiem vi tri AMCL con dung khong
  PHAT  /initialpose  PoseWithCovarianceStamped khung <ten>/map - nhu bam "2D Pose Estimate"; AMCL (CO SAN) nhan roi
                      bam vi tri tiep khi xe chay

Cach tim (xe dung yen, TOAN ban do): moi o cua ban do co diem exp(-d^2 / 2 SIGMA^2), d = khoang cach toi o vat gan
nhat. Thu moi o trong cach BUOC_O o (10 cm) x moi huong cach BUOC_GOC_DO (3 do): diem cua mot cho = trung binh diem
o ma cac diem quet roi vao. Lay cac cho tot nhat roi tim min dan quanh do (2.5 cm / 1 do roi 1 cm / 0.25 do).
Cho tim duoc phai trung >= NGUONG_NHAN va GIU NGUYEN qua SO_LAN_XAC_NHAN lan quet lien tiep (xe dung yen; lan 2, 3
chi tim min quanh cac cho tot cua lan 1) moi gui - nguoi di ngang lam hong 1 lan quet thi tim lai tu dau.
Khi nao tim:
  - luc bat (xe dat TRUOC khi mo chuong trinh, tim_ngay:=true): ngay khi co ban do + lan quet + AMCL nghe /initialpose;
  - xe bi dat lai SAU khi mo: moi CHU_KY s kiem ty le diem quet cach vat cua ban do < TRUNG_M tai vi tri AMCL (TF
    dung thoi diem lan quet - xe dang xoay nhanh khong bi bao nham; lay lan quet MOI NHAT DA CO TF: rf2o phat TF tre
    1 lan quet, do tren xe that 27/10/2026); duoi NGUONG_MAT SO_LAN_MAT lan lien tiep -> tim lai. AMCL khong phat
    TF SO_LAN_KHONG_TF lan (chua nhan /initialpose) -> gui lai.
Hai cho khac nhau khop gan bang nhau (phong doi xung, do_mo_ho > MO_HO) -> bao tren log; luc bat van gui cho tot
nhat (sai thi bam "2D Pose Estimate"), luc tim lai thi khong tu nhay.

Chay tay: ros2 run xe_mecanum tu_dinh_vi --ros-args -r __ns:=/<ten> -p ten:=<ten>
"""
from collections import deque
import math
import os

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
from PIL import Image
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data, ReliabilityPolicy
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
import yaml

SIGMA = 0.05            # m - nhieu C1 ~1 cm + o ban do 5 cm (nhu sigma_hit cua AMCL trong config/nav2.yaml)
CACH_TUONG = 0.08       # m - tam xe khong the cach vat gan hon (xe 177 x 195 mm)
BUOC_O = 2              # o ban do giua 2 cho thu (2 x 5 cm)
BUOC_GOC_DO = 3.0
SO_TIA = 90             # tia dung de so (lay deu trong lan quet)
SO_CHO_TOT = 15         # so cho tot nhat dem tim min
TRUNG_M = 0.10          # diem quet cach vat cua ban do duoi muc nay = trung
NGUONG_MAT = 0.5        # ty le trung tai vi tri AMCL duoi muc nay = xe da bi doi cho (hoac AMCL lac)
NGUONG_NHAN = 0.7       # cho tim duoc phai trung >= muc nay moi gui
MO_HO = 0.9             # diem cho khac / diem cho tot nhat > muc nay = khong phan biet duoc
SO_LAN_MAT = 3
SO_LAN_XAC_NHAN = 3     # lan quet lien tiep phai ra cung mot cho
SO_LAN_KHONG_TF = 5
CHU_KY = 1.0            # s


def doc_ban_do_yaml(duong_dan):
    """File .yaml cua map_saver_cli -> (luoi int8 cao x rong: 100 vat / 0 trong / -1 chua biet, hang 0 = y nho nhat
    nhu OccupancyGrid; do phan giai m; goc (x, y) m). Doc giong map_server (trinary, negate)."""
    with open(duong_dan) as f:
        y = yaml.safe_load(f)
    anh = np.asarray(Image.open(os.path.join(os.path.dirname(duong_dan), y['image'])).convert('L'), dtype=float)
    p = anh / 255.0 if y.get('negate', 0) else (255.0 - anh) / 255.0
    luoi = np.full(anh.shape, -1, dtype=np.int8)
    luoi[p > y['occupied_thresh']] = 100
    luoi[p < y['free_thresh']] = 0
    return luoi[::-1].copy(), float(y['resolution']), (float(y['origin'][0]), float(y['origin'][1]))


def diem_quet_he_xe(ranges, angle_min, angle_increment, range_min, range_max, lidar, so_tia=SO_TIA):
    """LaserScan -> (n, 2) diem quet trong he base_link; lidar = (x, y, yaw) cua lidar_quet trong base_link.
    Bo tia NaN / inf / ngoai [range_min, range_max]; lay deu toi da so_tia tia."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(len(r)) * angle_increment
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r, a = r[ok], a[ok]
    if len(r) > so_tia:
        k = np.linspace(0, len(r) - 1, so_tia).round().astype(int)
        r, a = r[k], a[k]
    lx, ly, lyaw = lidar
    return np.stack([lx + r * np.cos(a + lyaw), ly + r * np.sin(a + lyaw)], axis=1)


def _xoay(diem, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return diem @ np.array([[c, s], [-s, c]])


class BanDo:
    """Ban do cho viec tim: luoi (cao x rong, 100 / 0 / -1), res m, goc (x, y) cua o (0, 0)."""

    def __init__(self, luoi, res, goc):
        self.luoi = np.asarray(luoi, dtype=np.int8)
        self.cao, self.rong = self.luoi.shape
        self.res, self.goc = float(res), (float(goc[0]), float(goc[1]))
        self.d = distance_transform_edt(self.luoi != 100) * self.res          # m toi o vat gan nhat
        self.diem_o = np.exp(-self.d ** 2 / (2 * SIGMA ** 2)).astype(np.float32)

    @classmethod
    def tu_msg(cls, msg):
        """nav_msgs/OccupancyGrid (map_server: 100 / 0 / -1)."""
        i = msg.info
        return cls(np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width), i.resolution,
                   (i.origin.position.x, i.origin.position.y))

    def _o(self, xy):
        c = np.floor((xy[..., 0] - self.goc[0]) / self.res).astype(int)
        h = np.floor((xy[..., 1] - self.goc[1]) / self.res).astype(int)
        trong = (c >= 0) & (h >= 0) & (c < self.rong) & (h < self.cao)
        return np.where(trong, h, 0), np.where(trong, c, 0), trong

    def diem(self, xy):
        h, c, trong = self._o(xy)
        return np.where(trong, self.diem_o[h, c], 0.0)

    def ty_le_trung(self, diem_xe, pose):
        """Ty le diem quet (he xe) cach vat cua ban do < TRUNG_M khi xe o pose (x, y, yaw)."""
        xy = _xoay(diem_xe, pose[2]) + np.array(pose[:2])
        h, c, trong = self._o(xy)
        return float(np.mean(trong & (self.d[h, c] < TRUNG_M))) if len(xy) else 0.0

    def cho_thu(self, buoc=BUOC_O):
        """Tam cac o trong (cach vat >= CACH_TUONG) moi buoc o -> (m, 2) toa do m."""
        h, c = np.nonzero((self.luoi == 0) & (self.d >= CACH_TUONG))
        k = (h % buoc == 0) & (c % buoc == 0)
        return np.stack([self.goc[0] + (c[k] + 0.5) * self.res, self.goc[1] + (h[k] + 0.5) * self.res], axis=1)

    def diem_pose(self, diem_xe, x, y, yaw):
        return float(self.diem(_xoay(diem_xe, yaw) + np.array([x, y])).mean())


def _gan(a, b, xa=0.25, goc=math.radians(20)):
    return math.hypot(a[1] - b[1], a[2] - b[2]) < xa and abs(math.remainder(a[3] - b[3], 2 * math.pi)) < goc


def _tim_min(bd, diem_xe, kq, buoc_xy, buoc_goc, so=4):
    """Tim quanh kq (diem, x, y, yaw) trong luoi (2 so + 1)^3 buoc, tra cho tot nhat."""
    tot = kq
    for dx in np.arange(-so, so + 1) * buoc_xy:
        for dy in np.arange(-so, so + 1) * buoc_xy:
            for dg in np.arange(-so, so + 1) * buoc_goc:
                s = bd.diem_pose(diem_xe, kq[1] + dx, kq[2] + dy, kq[3] + dg)
                if s > tot[0]:
                    tot = (s, kq[1] + dx, kq[2] + dy, kq[3] + dg)
    return tot


def tim_toan_cuc(bd, diem_xe, buoc_o=BUOC_O, buoc_goc_do=BUOC_GOC_DO):
    """Tim xe tren TOAN ban do -> list (diem, x, y, yaw) giam dan, cac cho khac nhau (> 0.25 m hoac > 20 do)."""
    cho = bd.cho_thu(buoc_o)
    goc = np.radians(np.arange(0.0, 360.0, buoc_goc_do))
    diem = np.empty((len(goc), len(cho)), dtype=np.float32)
    for j, g in enumerate(goc):
        diem[j] = bd.diem(cho[:, None, :] + _xoay(diem_xe, g)[None, :, :]).mean(axis=1)
    thu_tu = np.argsort(diem, axis=None)[::-1]
    tot = []
    for k in thu_tu:
        j, i = divmod(int(k), len(cho))
        kq = (float(diem[j, i]), float(cho[i, 0]), float(cho[i, 1]), float(goc[j]))
        if not any(_gan(kq, t) for t in tot):
            tot.append(kq)
            if len(tot) == SO_CHO_TOT:
                break
    tinh = []
    for kq in tot:
        kq = _tim_min(bd, diem_xe, kq, 0.025, math.radians(1.0))
        kq = _tim_min(bd, diem_xe, kq, 0.01, math.radians(0.25), so=2)
        tinh.append((kq[0], kq[1], kq[2], math.remainder(kq[3], 2 * math.pi)))
    tinh.sort(reverse=True)
    return [kq for i, kq in enumerate(tinh) if not any(_gan(kq, t) for t in tinh[:i])]


def do_mo_ho(kq):
    """Diem cho tot nhi / cho tot nhat (0..1): gan 1 = 2 cho khac nhau khop nhu nhau (phong doi xung)."""
    return kq[1][0] / kq[0][0] if len(kq) > 1 and kq[0][0] > 0 else 0.0


def xac_nhan(bd, diem_xe, gia_thuyet):
    """Lan quet MOI (xe dung yen) -> tim min quanh tung cho trong gia_thuyet (ket qua tim_toan_cuc), giam dan."""
    kq = []
    for g in gia_thuyet:
        g = (bd.diem_pose(diem_xe, *g[1:]),) + tuple(g[1:])
        g = _tim_min(bd, diem_xe, g, 0.01, math.radians(0.5), so=3)
        kq.append((g[0], g[1], g[2], math.remainder(g[3], 2 * math.pi)))
    return sorted(kq, reverse=True)


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TuDinhVi(Node):
    def __init__(self):
        super().__init__('tu_dinh_vi')
        ten = self.declare_parameter('ten', '').value
        if not ten:
            raise ValueError('tu_dinh_vi can tham so ten (ten xe)')
        self.khung_ban_do, self.khung_xe, self.khung_lidar = ten + '/map', ten + '/base_link', ten + '/lidar_quet'
        # tim_ngay false: AMCL da co vi tri ban dau (dan_duong x:= y:= yaw:=) -> chi canh xe bi doi cho
        self.da_dinh_vi = not self.declare_parameter('tim_ngay', True).value
        self.bd = self.lidar = self.gia_thuyet = None
        self.cac_quet = deque(maxlen=10)                     # 1 s lan quet gan nhat
        self.so_xac_nhan = self.so_mat = self.so_khong_tf = 0
        self.t_quet = None
        self.tim_lai = self.da_dinh_vi
        self.tf = Buffer()
        TransformListener(self.tf, self, spin_thread=True)     # _buoc tinh vai giay: TF van vao buffer
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(OccupancyGrid, '/map', self._nhan_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, 'scan', lambda m: self.cac_quet.append(m), qos_profile_sensor_data)
        self.create_timer(CHU_KY, self._buoc)

    def _nhan_map(self, msg):
        self.bd = BanDo.tu_msg(msg)
        self.get_logger().info('ban do %d x %d o, %.2f m/o' % (self.bd.rong, self.bd.cao, self.bd.res))

    def _lidar(self):
        """(x, y, yaw) cua lidar_quet trong base_link (URDF, khong doi) - None khi chua co TF."""
        if self.lidar is None:
            try:
                t = self.tf.lookup_transform(self.khung_xe, self.khung_lidar, Time()).transform
                self.lidar = (t.translation.x, t.translation.y, _yaw(t.rotation))
            except Exception:
                return None
        return self.lidar

    def _pose_amcl(self, stamp):
        """(x, y, yaw) cua xe theo AMCL + rf2o tai thoi diem lan quet - None khi chua co."""
        try:
            t = self.tf.lookup_transform(self.khung_ban_do, self.khung_xe, Time.from_msg(stamp)).transform
        except Exception:
            return None
        return (t.translation.x, t.translation.y, _yaw(t.rotation))

    def _quet_co_tf(self):
        """(lan quet moi nhat da co TF map -> base_link tai dung thoi diem do, pose); chua co -> (moi nhat, None)."""
        for q in reversed(self.cac_quet):
            pose = self._pose_amcl(q.header.stamp)
            if pose is not None:
                return q, pose
        return self.cac_quet[-1], None

    def _diem(self, q):
        return diem_quet_he_xe(q.ranges, q.angle_min, q.angle_increment, q.range_min, q.range_max, self.lidar)

    def _gui(self, kq, stamp):
        m = PoseWithCovarianceStamped()
        m.header.frame_id, m.header.stamp = self.khung_ban_do, stamp
        m.pose.pose.position.x, m.pose.pose.position.y = kq[1], kq[2]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(kq[3] / 2), math.cos(kq[3] / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.05 ** 2
        m.pose.covariance[35] = math.radians(3) ** 2
        self.pub.publish(m)

    def _buoc(self):
        if self.bd is None or not self.cac_quet or self._lidar() is None:
            return
        if self.da_dinh_vi:
            q, pose = self._quet_co_tf()
            self._canh(self._diem(q), pose)
        else:
            q = self.cac_quet[-1]
            self._tim(self._diem(q), q.header.stamp)

    def _canh(self, diem_xe, pose):
        """Da dinh vi: vi tri AMCL (pose, None = chua co TF) con khop lan quet khong."""
        if pose is None:
            self.so_khong_tf += 1
            if self.so_khong_tf >= SO_LAN_KHONG_TF:
                self.get_logger().warn('AMCL chua phat vi tri sau %d s -> tim / gui lai' % self.so_khong_tf)
                self.da_dinh_vi, self.gia_thuyet, self.so_khong_tf = False, None, 0
            return
        self.so_khong_tf = 0
        trung = self.bd.ty_le_trung(diem_xe, pose)
        self.so_mat = self.so_mat + 1 if trung < NGUONG_MAT else 0
        if self.so_mat >= SO_LAN_MAT:
            self.get_logger().warn('lan quet chi trung %.0f%% tai vi tri AMCL (%.2f, %.2f) %d lan lien -> xe bi doi '
                                   'cho? tim lai' % (100 * trung, pose[0], pose[1], self.so_mat))
            self.da_dinh_vi, self.gia_thuyet, self.so_mat, self.tim_lai = False, None, 0, True

    def _tim(self, diem_xe, stamp):
        """Chua dinh vi: lan 1 tim toan ban do, lan 2..SO_LAN_XAC_NHAN xac nhan bang lan quet moi."""
        if self.gia_thuyet is None:
            kq = tim_toan_cuc(self.bd, diem_xe)
            self.so_xac_nhan = 1
        else:
            if stamp == self.t_quet:
                return
            kq = xac_nhan(self.bd, diem_xe, self.gia_thuyet)
            if not _gan(kq[0], self.gia_thuyet[0], xa=0.1, goc=math.radians(5)):
                self.get_logger().info('lan quet moi ra cho khac (%.2f, %.2f) -> tim lai tu dau' % kq[0][1:3])
                self.gia_thuyet = None
                return
            self.so_xac_nhan += 1
        trung = self.bd.ty_le_trung(diem_xe, kq[0][1:]) if kq else 0.0
        if trung < NGUONG_NHAN:
            self.get_logger().info('chua tim ra: cho tot nhat chi trung %.0f%% (can %.0f%%) - xe dat chua yen, co '
                                   'nguoi / vat la che? thu lai' % (100 * trung, 100 * NGUONG_NHAN),
                                   throttle_duration_sec=5.0)
            self.gia_thuyet = None
            return
        self.gia_thuyet, self.t_quet = kq[:5], stamp
        if self.so_xac_nhan < SO_LAN_XAC_NHAN:
            return
        mo_ho = do_mo_ho(kq)
        if mo_ho > MO_HO:
            cho2 = kq[1]
            self.get_logger().warn('MO HO: (%.2f, %.2f, %.0f do) va (%.2f, %.2f, %.0f do) khop gan nhu nhau (%.2f)%s' % (
                kq[0][1], kq[0][2], math.degrees(kq[0][3]), cho2[1], cho2[2], math.degrees(cho2[3]), mo_ho,
                ' -> KHONG tu nhay, bam "2D Pose Estimate" neu can' if self.tim_lai else
                ' -> gui cho tot nhat, sai thi bam "2D Pose Estimate"'))
            if self.tim_lai:
                self.gia_thuyet = None
                return
        if self.pub.get_subscription_count() == 0:
            self.get_logger().info('da tim ra, cho AMCL nghe /initialpose...', throttle_duration_sec=5.0)
            return
        self._gui(kq[0], stamp)
        self.get_logger().info('TIM THAY XE: x %.3f m, y %.3f m, huong %.1f do (trung %.0f%%, %d lan quet)' % (
            kq[0][1], kq[0][2], math.degrees(kq[0][3]), 100 * trung, self.so_xac_nhan))
        self.da_dinh_vi, self.gia_thuyet, self.so_mat, self.so_khong_tf = True, None, 0, 0


def main():
    rclpy.init()
    n = TuDinhVi()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()
