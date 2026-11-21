"""Node DOI XUNG cua MOT xe, chay trong namespace /<ten>: van toc robot -> xung 4 banh.

NHAN  cmd_vel_robot  geometry_msgs/Twist [linear.x, linear.y, angular.z] = [x_dot_R, y_dot_R, theta_dot] m/s, m/s,
                     rad/s theo HE XE - lenh cua Nav2 (dan_duong.launch.py) hoac teleop_twist_keyboard (ban_do).
      vrobot         std_msgs/Float64MultiArray [x_dot_R, y_dot_R, theta_dot] HE XE, cung dinh dang vel_robot - lenh
                     cua ban be (user 07/11/2026). Sai so phan tu / NaN / inf -> bo ca lenh, log error.
GUI   cmd_vel        Float64MultiArray [u1..u4] xung -1..1 nhu tay gui (nut_xe Gazebo / nut_xe_that tren Pi):
                     u = dong_hoc.phi_tu_vr(Vr) / phi_toi_da (dong hoc nguoc, cung J voi dong_hoc thuan).
Banh nhanh nhat vuot xung_toi_da (mac dinh thong_so.yaml gioi_han.xung_dan_duong) thi THU NHO CA 4 banh cung ti le:
xe giu huong di, chi cham lai. xung_toi_thieu > 0 (xe that, nav_xe.py dat = xung_toi_da; user 27/10/2026: xe that chi
chay ~0.2, xung 0.1 motor dung yen): lenh tach thanh phan tinh tien + phan xoay (tach_xung), NhapXung XEN KE cac nhip
chi tinh tien / chi xoay / 0, nhip nao cung 4 banh = +-xung_toi_thieu, ti le thoi gian sao cho van toc TRUNG BINH =
lenh. Di toi (la_di_toi, tinh tien >= XUNG_LIEN): nhan ca hai ti le cho het nhip nghi - chay lien nhu cu, giu do cong.
Xoay tai cho nhanh (la_xoay_lien, |theta_dot| >= XOAY_LIEN; thay 08/11/2026): cung chay lien - xoay MOT hoi goc lon o
xung 0.2 (that ~1 rad/s) thay vi bam 0.1 s bat / 0.15 s tat; RotationShim giam toc gan huong dich (< XOAY_LIEN, con
~18 do) thi moi nhap xung de chinh, lo thi xoay nguoc lai chinh tiep. MPPI quay dau (lenh co tinh tien, xin 0.39-0.49
rad/s) dung nguong thap hon XOAY_LIEN_MPPI. Chi lenh Nav2, vrobot khong doi.
Lenh gan 0 (< XUNG_DUNG) -> dung han. Xung 0.2 / NhapXung CHI cho lenh Nav2 (cmd_vel_robot).
vrobot (ban be tu chon toc do, user 07/11/2026): |x_dot|, |y_dot| <= 1, |theta_dot| <= 7.449 (VROBOT_TOI_DA, deu xung 100%);
so nao VUOT thi lenh bi tu choi, xe KHONG chay (khong kep; 17/11/2026), lan sau gui so trong nguong van chay. Doi THANG ra xung bang dong hoc nguoc
(xung_tu_van_toc toi da 1, toi thieu 0: banh nhanh nhat > 1 thi thu nho ca 4 banh), khong nhap xung, khong nang len
0.2; gui ngay. Xe that: gui lai cung xung moi CHU_KY_NHAP khi vrobot dang giu lenh (Pi tu dung sau het_han 0.5 s).
Hai nguon chung MOT duong xung, GiuLenh: ai dang giu lenh thi nguoi do lai; lenh cua nguon kia (ca lenh 0) bi bo toi
khi nguoi giu gui 0 (nha) hoac im qua het_han (vd may khac gui 0 lien tuc khong chen ngang duoc Nav2).
Ten topic: config/topic.yaml (dan_duong.vel_lenh, dan_duong.vrobot, lenh.phi).
nut_xe GIU lenh cu mai -> mat lenh qua het_han giay (Nav2 chet, nha phim teleop) thi gui 0 MOT lan roi im, khong
de len lenh xung gui tay. teleop_twist_keyboard chi gui khi co phim -> GIU phim de chay (terminal lap phim).
Da dung roi thi Twist 0 lap lai khong gui nua: huy dich xong velocity_smoother con phat 0 ~1.3 s, de len lenh phim cua
app_xe lam banh ca giat (06/11/2026).

Chay tay: ros2 run xe_mecanum doi_xung --ros-args -r __ns:=/<ten>
"""
import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.nut_xe import doc_topic

CHU_KY_KIEM = 0.1               # s giua 2 lan kiem het han
HET_HAN = 1.0                   # s mat lenh thi dung; > tre lap phim cua terminal (~0.5-0.66 s) khi giu phim teleop
XUNG_DUNG = 0.01                # banh nhanh nhat duoi muc nay (~0.01 m/s) = lenh dung, khong nang len xung_toi_thieu
CHU_KY_NHAP = 0.05              # s giua 2 nhip gui xung xe that
NHIP_BAT = 2                    # moi lan bat giu 2 nhip (0.1 s): goi Wi-Fi den don cuc van con xung du dai
XUNG_LIEN = 0.05                # di toi: phan tinh tien >= muc nay (~0.05 m/s) moi chay lien; nho hon thi nhap xung
# rad/s: xoay tai cho xin >= muc nay -> xoay LIEN o xung 0.2 (xe7 do 08/11/2026: that 0.99 rad/s, ly thuyet 1.49).
# RotationShim (cau_hinh XOAY_DICH 0.6, GIA_TOC 0.4 rad/s^2) xin < 0.5 khi con 0.5^2 / (2 * 0.4) = 0.31 rad (~18 do)
XOAY_LIEN = 0.5
# rad/s: MPPI quay dau (lenh co tinh tien: lui vx_min -0.04 + xoay 0.39-0.49 rad/s, xe7 do 08/11/2026) -> nguong thap
# hon de cung xoay lien; xoay thuan vx = vy = 0 chi RotationShim gui -> van XOAY_LIEN (giam toc gan huong dich som)
XOAY_LIEN_MPPI = 0.3
CO_TINH_TIEN = 1e-4             # m/s: |vx| / |vy| tren muc nay = lenh MPPI (RotationShim dat dung 0)
VROBOT_TOI_DA = (1.0, 1.0, 7.449)  # |x_dot|, |y_dot|, |theta_dot| toi da cua vrobot: deu = xung 100% (x_dot 1 -> 0.99992,
                                  # theta_dot 7.449 -> 0.99995). user 17/11/2026: VUOT -> lenh bi tu choi, xe khong chay
NAV2, VROBOT = 'nav2', 'vrobot'  # nguon lenh cua GiuLenh


def la_di_toi(vr, dong_hoc, phi_max):
    """Lenh co phan tinh tien troi hon phan xoay (MPPI bam duong) -> True; xoay tai cho (RotationShim) -> False."""
    tinh_tien = max(abs(p) for p in dong_hoc.phi_tu_vr([vr[0], vr[1], 0.0]))
    xoay = max(abs(p) for p in dong_hoc.phi_tu_vr([0.0, 0.0, vr[2]]))
    return tinh_tien >= xoay


def la_xoay_lien(vr, dong_hoc, phi_max):
    """Xoay tai cho (phan xoay troi hon tinh tien) va |theta_dot| >= nguong -> True: xoay lien o xung 0.2. Nguong
    XOAY_LIEN cho xoay thuan (RotationShim), XOAY_LIEN_MPPI khi lenh co tinh tien (MPPI quay dau)."""
    if la_di_toi(vr, dong_hoc, phi_max):
        return False
    mppi = abs(vr[0]) > CO_TINH_TIEN or abs(vr[1]) > CO_TINH_TIEN
    return abs(vr[2]) >= (XOAY_LIEN_MPPI if mppi else XOAY_LIEN)


def tach_xung(vr, dong_hoc, phi_max):
    """Vr [x_dot_R, y_dot_R, theta_dot] -> (xung tinh tien [vx, vy, 0], xung xoay [0, 0, wz]); NaN / inf -> None."""
    if not all(math.isfinite(v) for v in vr):
        return None
    return ([p / phi_max for p in dong_hoc.phi_tu_vr([vr[0], vr[1], 0.0])],
            [p / phi_max for p in dong_hoc.phi_tu_vr([0.0, 0.0, vr[2]])])


class NhapXung:
    """Xe that chi chay o xung_toi_thieu, 4 banh bang nhau (tron tinh tien + xoay thi co banh chi ~0.1, motor dung yen -
    xe7 07/11/2026). Moi CHU_KY_NHAP phat MOT trong: phan tinh tien, phan xoay (chuan hoa |max| = xung_toi_thieu) hoac
    0; moi phan chiem ti le thoi gian = |phan| / xung_toi_thieu -> van toc TRUNG BINH = lenh (nang thang len 0.2 thi
    xin xoay 0.3 rad/s thanh 1.49 rad/s, qua dich). Moi nhip cong don ti le, phan nao don >= 1 thi bat NHIP_BAT nhip.
    lien=True (di toi): nhan ca hai ti le cho tong = 1 - khong nhip nghi, nhanh, giu do cong wz / vx."""

    def __init__(self, xung_toi_thieu):
        self.toi_thieu = xung_toi_thieu
        self._dung()

    def _dung(self):
        self.phan, self.ti_le, self.don = [[0.0] * 4, [0.0] * 4], [0.0, 0.0], [0.0, 0.0]
        self.dang, self.con_bat, self.lien = 0, 0, False

    def dat(self, tinh_tien, xoay=(0.0, 0.0, 0.0, 0.0), lien=False):
        lon = [max(abs(x) for x in p) for p in (tinh_tien, xoay)]
        if max(lon) < XUNG_DUNG:
            self._dung()
            return
        for i, (p, l) in enumerate(zip((tinh_tien, xoay), lon)):
            k = self.toi_thieu / l if l > 0 else 0.0
            self.phan[i] = [x * k for x in p]
            self.ti_le[i] = l / self.toi_thieu
            if l == 0:
                self.don[i] = 0.0
        tong = sum(self.ti_le)
        if tong > 1 or lien:
            self.ti_le = [t / tong for t in self.ti_le]
        self.lien = lien

    def nhip(self):
        if not any(self.ti_le):
            return [0.0] * 4
        self.don = [d + t for d, t in zip(self.don, self.ti_le)]
        if self.con_bat == 0:
            i = 0 if self.don[0] >= self.don[1] else 1
            if self.don[i] < 1 and not self.lien:
                return [0.0] * 4
            self.dang, self.con_bat = i, NHIP_BAT
            self.don[i] -= NHIP_BAT
        self.con_bat -= 1
        return list(self.phan[self.dang])


class GiuLenh:
    """Ai dang giu lenh thi nguoi do lai (Nav2 va vrobot chung mot duong xung). Chua ai giu hoac nguoi giu im qua
    het_han: lenh khac 0 -> nguon do giu lenh. Lenh cua nguoi dang giu luon duoc ap, gui 0 thi nha. Lenh cua nguon
    khac (0 hay khac 0) bi bo khi dang co nguoi giu; lenh 0 khi chua ai giu cung bo (xe da dung)."""

    def __init__(self, het_han):
        self.het_han = het_han
        self.nguon, self.t = None, None

    def nhan(self, nguon, khac_0, bay_gio):
        """True: ap lenh nay."""
        if nguon == self.nguon:
            self.t = bay_gio
            if not khac_0:
                self.nguon = None
            return True
        if self.nguon is not None and bay_gio - self.t <= self.het_han:
            return False
        if not khac_0:
            return False
        self.nguon, self.t = nguon, bay_gio
        return True


def xung_tu_van_toc(vr, dong_hoc, phi_max, xung_toi_da, xung_toi_thieu=0.0):
    """Vr [x_dot_R, y_dot_R, theta_dot] -> [u1..u4] xung; |u| lon nhat <= xung_toi_da (thu nho ca vecto), va >=
    xung_toi_thieu neu lenh khac 0 (nang ca vecto; < XUNG_DUNG thi = 0). Co NaN / inf -> None (bo lenh)."""
    if not all(math.isfinite(v) for v in vr):
        return None
    u = [p / phi_max for p in dong_hoc.phi_tu_vr(vr)]
    lon = max(abs(x) for x in u)
    if lon > xung_toi_da:
        u = [x * xung_toi_da / lon for x in u]
    elif lon < xung_toi_thieu:
        u = [x * xung_toi_thieu / lon for x in u] if lon >= XUNG_DUNG else [0.0] * 4
    return [float(x) for x in u]


class DoiXung(Node):
    def __init__(self):
        super().__init__('doi_xung')
        ts = hh.doc()
        tp = doc_topic()
        self.D = dh.DongHoc(ts)
        self.phi_max = hh.phi_toi_da_rad_s(ts)
        self.xung_toi_da = float(self.declare_parameter('xung_toi_da', hh.xung_dan_duong(ts)).value)
        self.xung_toi_thieu = float(self.declare_parameter('xung_toi_thieu', 0.0).value)
        self.het_han = float(self.declare_parameter('het_han', HET_HAN).value)
        if not 0 < self.xung_toi_da <= 1:
            raise ValueError('xung_toi_da phai trong (0, 1], dang la %r' % self.xung_toi_da)
        if not 0 <= self.xung_toi_thieu <= self.xung_toi_da:
            raise ValueError('xung_toi_thieu phai trong [0, xung_toi_da], dang la %r' % self.xung_toi_thieu)
        self.t_cuoi, self.da_dung = None, True
        self.giu, self.u_vrobot = GiuLenh(self.het_han), None
        self.nhap = NhapXung(self.xung_toi_thieu) if self.xung_toi_thieu > 0 else None
        self.pub = self.create_publisher(Float64MultiArray, tp['lenh']['phi'], 10)
        self.create_subscription(Twist, tp['dan_duong']['vel_lenh'], self._nhan, 10)
        self.create_subscription(Float64MultiArray, tp['dan_duong']['vrobot'], self._nhan_vrobot, 10)
        self.create_timer(CHU_KY_KIEM, lambda: self._kiem_het_han(self._bay_gio()))
        if self.nhap is not None:
            self.create_timer(CHU_KY_NHAP, self._nhip_xung)
        self.get_logger().info('%s (m/s, rad/s he xe) -> %s xung 4 banh, toi da %.2f, toi thieu %.2f; %s -> %s' % (
            tp['dan_duong']['vel_lenh'], tp['lenh']['phi'], self.xung_toi_da, self.xung_toi_thieu,
            tp['dan_duong']['vrobot'], tp['lenh']['phi']))

    def _bay_gio(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _nhan(self, msg):
        vr = [msg.linear.x, msg.linear.y, msg.angular.z]
        if self.nhap is None:                           # mo phong
            u = xung_tu_van_toc(vr, self.D, self.phi_max, self.xung_toi_da, self.xung_toi_thieu)
        else:
            # xe that: tach tinh tien / xoay cho NhapXung xen ke, _nhip_xung gui. MPPI xin +-0.02 m/s doi chieu: chay
            # lien phong len 0.2 thi xe giat toi lui (xe7 07/11/2026) -> tinh tien nho (< XUNG_LIEN) khong chay lien
            u = tach_xung(vr, self.D, self.phi_max)
        if u is None:
            self.get_logger().error('bo lenh van toc hong (NaN/inf): %s' % msg)
            return
        if self.nhap is None:
            dung = not any(u)
        else:
            dung = max(abs(x) for p in u for x in p) < XUNG_DUNG
        if not self._cua(NAV2, dung):
            return
        if dung and self.da_dung:
            return
        self.t_cuoi, self.da_dung = self._bay_gio(), dung
        if self.nhap is None:
            self.pub.publish(Float64MultiArray(data=u))
            return
        lien = (la_di_toi(vr, self.D, self.phi_max) and max(abs(x) for x in u[0]) >= XUNG_LIEN) or la_xoay_lien(
            vr, self.D, self.phi_max)
        self.nhap.dat(*u, lien=lien)
        if dung:
            self.pub.publish(Float64MultiArray(data=[0.0] * 4))

    def _nhan_vrobot(self, msg):
        vr = list(msg.data)
        if len(vr) != 3 or not all(math.isfinite(v) for v in vr):
            self.get_logger().error('bo vrobot hong (can 3 so [x_dot_R, y_dot_R, theta_dot], khong NaN/inf): %s' % vr)
            return
        if any(abs(v) > t for v, t in zip(vr, VROBOT_TOI_DA)):
            # KHONG kep: so vuot nguong la hong mach dieu khien (user 17/11/2026) -> xe khong chay. Di nhu lenh 0 qua
            # GiuLenh: dang chay lenh vrobot thi dung va nha; lenh vrobot trong nguong gui sau do chay binh thuong;
            # Nav2 dang giu lenh thi khong bi anh huong
            self.get_logger().error('vrobot ngoai nguong %s (|x_dot|, |y_dot| <= %g, |theta_dot| <= %g): xe KHONG chay'
                                    % (vr, VROBOT_TOI_DA[0], VROBOT_TOI_DA[2]), throttle_duration_sec=2.0)
            vr = [0.0, 0.0, 0.0]
        u = xung_tu_van_toc(vr, self.D, self.phi_max, 1.0, 0.0)    # thang dong hoc nguoc, khong ep xung 0.2
        dung = not any(u)
        if not self._cua(VROBOT, dung):
            return
        if dung and self.da_dung:
            return
        self.t_cuoi, self.da_dung = self._bay_gio(), dung
        if self.nhap is not None:                       # xe that: _nhip_xung gui lai u moi CHU_KY_NHAP
            self.nhap.dat([0.0] * 4)                    # Nav2 lay lai lenh thi bat dau nhu tu xe dung
            self.u_vrobot = None if dung else u
        self.pub.publish(Float64MultiArray(data=u))

    def _cua(self, nguon, dung):
        """GiuLenh: True = ap lenh cua nguon nay."""
        if not self.giu.nhan(nguon, not dung, self._bay_gio()):
            if self.giu.nguon not in (None, nguon):
                self.get_logger().warn('bo lenh %s: %s dang giu lenh (cho no gui 0 hoac im %.1f s)' % (
                    nguon, self.giu.nguon, self.het_han), throttle_duration_sec=2.0)
            return False
        if nguon != VROBOT:
            self.u_vrobot = None
        return True

    def _nhip_xung(self):
        if not self.da_dung:
            u = self.nhap.nhip() if self.u_vrobot is None else list(self.u_vrobot)
            self.pub.publish(Float64MultiArray(data=u))

    def _kiem_het_han(self, bay_gio):
        if self.t_cuoi is not None and not self.da_dung and bay_gio - self.t_cuoi > self.het_han:
            if self.nhap is not None:
                self.nhap.dat([0.0] * 4)
            self.pub.publish(Float64MultiArray(data=[0.0] * 4))
            self.da_dung, self.u_vrobot = True, None


def main():
    rclpy.init()
    n = DoiXung()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()
