"""App lai xe tren laptop (PyQt5): lai bang phim ca luc quet map, xem ban do + xe + lidar + toa do, keo chuot dat dich
cho Nav2. Process rieng, chi noi vao topic / action co san, chay duoc luc ban_do hoac dan_duong dang mo.

    ros2 run xe_mecanum app_xe --ros-args -p ten:=xe_that
    ros2 run xe_mecanum app_xe --ros-args -p ten:=xe1 -p use_sim_time:=true        # Gazebo

Phim: mui ten hoac W S A D (trai / phai = xoay dau); + - toc do; Space dung + huy dich; Esc huy chon dich.
Chuot: trai dat dich (giu + keo + tha, hoac bam diem roi bam huong); keo phai / giua di ban do; lan zoom.

  NHAN  /map, /<ten>/scan (ban chep tren laptop, khong doc thang scan_pi), /<ten>/pose_ban_do, /plan,
        TF <ten>/map -> khung lan quet
  PHAT  /<ten>/cmd_vel [u1..u4] CHI khi dang bam phim; action /navigate_to_pose khung <ten>/map
Mat focus (Alt+Tab, cua so khong nhan duoc key-up) hoac dong cua so thi xe dung.
"""
import math
import signal
import sys
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
from PyQt5.QtCore import QEvent, QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QApplication, QHBoxLayout, QLabel, QPushButton, QSlider, QVBoxLayout, QWidget
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.app_tinh import anh_ban_do, ChonDich, KhungNhin, KiemDich, o_di_duoc, quat_tu_yaw
from xe_mecanum.lenh_phim import huong_phim, PhimXe, SO_LAN_DUNG
from xe_mecanum.nut_xe import doc_topic
from xe_mecanum.tu_dinh_vi import diem_quet_he_xe

CHU_KY_SPIN_MS = 20
CHU_KY_NHIP_MS = 100            # PhimXe.nhip 10 Hz
CHU_KY_VE_MS = 100
SO_TIA_VE = 720
SO_CALLBACK_MOI_SPIN = 20       # moi lan spin xu ly toi da tung nay callback, khong giu GUI lau
CU_S = 1.0                      # s khong co tin moi = mat tin hieu
BAN_KINH_XE_M = 0.1
DUNG_TRUOC_KHI_TAT_S = 0.2      # cho DDS gui xong lenh dung roi moi huy node

DANG_GUI, DANG_DI, TOI_DICH, DA_HUY, THAT_BAI = 'dang gui dich', 'dang di', 'toi dich', 'da huy', 'that bai'
KIEM_LAI = 'kiem lai'              # Nav2 bao toi, cho toa do on dinh roi so voi dich (app_tinh.KiemDich)
PHIM_CHAY = {Qt.Key_Up: 'tien', Qt.Key_W: 'tien', Qt.Key_Down: 'lui', Qt.Key_S: 'lui',
             Qt.Key_Left: 'trai', Qt.Key_A: 'trai', Qt.Key_Right: 'phai', Qt.Key_D: 'phai'}


class CauRos(Node):
    """Noi ROS cua app. GUI doc cac thuoc tinh, moi callback chay trong spin() (luong GUI); TF co luong rieng."""

    def __init__(self, ten=None):
        super().__init__('app_xe')
        self.ten = ten or self.declare_parameter('ten', '').value
        if not self.ten:
            raise ValueError('app_xe can tham so ten (ten xe)')
        self.khung_ban_do = self.ten + '/map'
        self.toa_do = self.t_toa_do = self.ban_do_msg = self.diem_quet = self.t_quet = self.duong = None
        self.trang_thai = ''
        self.dich_hd, self.can_huy, self.ma_dich = None, False, 0
        self.kiem = KiemDich()
        tp = doc_topic()
        self.tf = Buffer()
        # node None: TF co node + luong rieng, /tf tan so cao khong chen vao spin cua GUI
        self.nghe_tf = TransformListener(self.tf, None, spin_thread=True)
        self.pub = self.create_publisher(Float64MultiArray, '/%s/%s' % (self.ten, tp['lenh']['phi']), 10)
        self.create_subscription(OccupancyGrid, '/map', self._nhan_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, '/%s/%s' % (self.ten, tp['dan_duong']['quet']), self._nhan_quet,
                                 qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/%s/%s' % (self.ten, tp['dan_duong']['pose_ban_do']),
                                 self._nhan_toa_do, 10)
        self.create_subscription(Path, '/plan', self._nhan_duong, 10)
        self.hd = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.exec = SingleThreadedExecutor()
        self.exec.add_node(self)

    def spin(self):
        for _ in range(SO_CALLBACK_MOI_SPIN):
            self.exec.spin_once(timeout_sec=0)
        if self.trang_thai == KIEM_LAI:
            kq = self.kiem.xet(self.toa_do, self.t_toa_do, time.monotonic())
            if kq is True:
                self.trang_thai = TOI_DICH
            elif kq is not None:
                self.gui_dich(*kq, gui_lai=True)                # lech qua nguong: gui lai cung dich

    def _nhan_map(self, m):
        self.ban_do_msg = m

    def _nhan_toa_do(self, m):
        self.toa_do, self.t_toa_do = list(m.data), time.monotonic()

    def _nhan_duong(self, m):
        self.duong = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    def _nhan_quet(self, m):
        self.t_quet = time.monotonic()
        try:
            t = self.tf.lookup_transform(self.khung_ban_do, m.header.frame_id, Time()).transform
        except Exception:
            return                                      # chua co ban do: van biet lidar song
        q = t.rotation
        self.diem_quet = diem_quet_he_xe(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max,
                                         (t.translation.x, t.translation.y, dh.goc_yaw(q.x, q.y, q.z, q.w)),
                                         so_tia=SO_TIA_VE)

    def gui_lenh(self, u):
        self.pub.publish(Float64MultiArray(data=[float(x) for x in u]))

    def co_nav2(self):
        return self.hd.server_is_ready()

    def gui_dich(self, x, y, yaw, gui_lai=False):
        if not gui_lai:
            self.kiem.gui((x, y, yaw))
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = self.khung_ban_do
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = quat_tu_yaw(yaw)
        self.ma_dich += 1
        ma = self.ma_dich
        self.dich_hd, self.can_huy, self.trang_thai = None, False, DANG_GUI
        self.hd.send_goal_async(g).add_done_callback(lambda f: self._duoc_nhan(f, ma))

    def _duoc_nhan(self, f, ma):
        h = f.result()
        if ma != self.ma_dich:                          # da gui dich moi: Nav2 tu bo dich cu
            return
        if not h.accepted:
            self.trang_thai = THAT_BAI
            return
        self.dich_hd, self.trang_thai = h, DANG_DI
        h.get_result_async().add_done_callback(lambda f2: self._xong(f2, ma))
        if self.can_huy:                                # bam phim luc dich chua toi Nav2
            h.cancel_goal_async()

    def _xong(self, f, ma):
        if ma != self.ma_dich:
            return
        self.dich_hd = None
        s = f.result().status
        if s == GoalStatus.STATUS_SUCCEEDED and self.kiem.dich is not None:
            self.kiem.toi(time.monotonic())
            self.trang_thai = KIEM_LAI
            return
        self.kiem.huy()
        self.trang_thai = (TOI_DICH if s == GoalStatus.STATUS_SUCCEEDED else
                           DA_HUY if s == GoalStatus.STATUS_CANCELED else THAT_BAI)

    def huy_dich(self):
        self.kiem.huy()
        if self.trang_thai == KIEM_LAI:
            self.trang_thai = DA_HUY
        if self.dich_hd is not None:
            self.dich_hd.cancel_goal_async()
        elif self.trang_thai == DANG_GUI:
            self.can_huy = True


class KhungVe(QWidget):
    """Phan ban do cua cua so: ve + chuot. cs = CuaSoXe."""

    def __init__(self, cs):
        super().__init__()
        self.cs = cs
        self.nhin = KhungNhin(self.width(), self.height())
        self.chon = ChonDich()
        self.msg = self.anh = self.luoi = self.keo_tu = None
        self.setMouseTracking(True)
        self.setMinimumSize(500, 400)

    def doi_ban_do(self, m):
        """Ban do moi; lan dau vua khung."""
        lan_dau = self.msg is None
        self.msg = m
        i = m.info
        self.luoi = np.asarray(m.data, dtype=np.int8).reshape(i.height, i.width)
        a = anh_ban_do(self.luoi, i.width, i.height)
        self.anh = QImage(a.data, i.width, i.height, i.width, QImage.Format_Grayscale8).copy()
        if lan_dau:
            self.vua()

    def vua(self):
        if self.msg is not None:
            i = self.msg.info
            x, y = i.origin.position.x, i.origin.position.y
            self.nhin.vua(x, y, x + i.width * i.resolution, y + i.height * i.resolution)
            self.update()

    def resizeEvent(self, ev):
        self.nhin.rong, self.nhin.cao = self.width(), self.height()
        super().resizeEvent(ev)

    def _diem(self, x, y):
        return QPointF(*self.nhin.man_hinh(x, y))

    def _mui_ten(self, p, x, y, yaw, mau, dai_px=28):
        """Mui ten dai dai_px bat dau tu (x, y) ban do, huong yaw (man hinh y xuong duoi nen doi dau sin)."""
        p.setPen(QPen(mau, 2))
        p0 = self._diem(x, y)
        d = QPointF(math.cos(yaw), -math.sin(yaw)) * dai_px
        dinh = p0 + d
        p.drawLine(p0, dinh)
        for lech in (2.6, -2.6):
            p.drawLine(dinh, dinh + QPointF(math.cos(yaw + lech), -math.sin(yaw + lech)) * (dai_px * 0.35))

    def paintEvent(self, _):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(205, 205, 205))
        cau = self.cs.cau
        if self.anh is not None:
            i = self.msg.info
            cao_m = i.height * i.resolution
            goc = self._diem(i.origin.position.x, i.origin.position.y + cao_m)
            ty_le = self.nhin.ty_le
            p.drawImage(QRectF(goc.x(), goc.y(), i.width * i.resolution * ty_le, cao_m * ty_le), self.anh)
            # goc (0, 0, 0) = cho xe dung luc bat dau quet map: truc x do, truc y xanh
            self._mui_ten(p, 0.0, 0.0, 0.0, QColor(220, 0, 0), dai_px=40)
            self._mui_ten(p, 0.0, 0.0, math.pi / 2, QColor(0, 160, 0), dai_px=40)
        if self.cs.dich is not None and cau.duong:
            p.setPen(QPen(QColor(0, 120, 215), 2))
            p.drawPolyline(QPolygonF([self._diem(*d) for d in cau.duong]))
        if cau.diem_quet is not None:
            p.setPen(QPen(QColor(220, 0, 0), 3))
            p.drawPoints(QPolygonF([self._diem(x, y) for x, y in cau.diem_quet]))
        if cau.toa_do is not None:
            x, y, theta = cau.toa_do
            r = max(BAN_KINH_XE_M * self.nhin.ty_le, 6)
            p.setPen(QPen(QColor(0, 140, 0), 2))
            p.drawEllipse(self._diem(x, y), r, r)
            self._mui_ten(p, x, y, theta, QColor(0, 140, 0), dai_px=2 * r)
        if self.cs.dich is not None:
            self._mui_ten(p, *self.cs.dich, QColor(200, 0, 200))
        if self.chon.xem_truoc is not None:
            x, y, yaw = self.chon.xem_truoc
            p.setPen(QPen(QColor(255, 140, 0), 2))
            p.drawEllipse(self._diem(x, y), 5, 5)
            if yaw is not None:
                self._mui_ten(p, x, y, yaw, QColor(255, 140, 0))

    def mousePressEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            self.chon.bam(*self.nhin.ban_do(ev.x(), ev.y()), ev.x(), ev.y())
        else:
            self.keo_tu = (ev.x(), ev.y())
        self.update()

    def mouseMoveEvent(self, ev):
        x, y = self.nhin.ban_do(ev.x(), ev.y())
        self.cs.nhan_con_tro.setText('Chuot: %.3f, %.3f m' % (x, y))
        if self.keo_tu is not None:
            self.nhin.keo(ev.x() - self.keo_tu[0], ev.y() - self.keo_tu[1])
            self.keo_tu = (ev.x(), ev.y())
        else:
            self.chon.keo(x, y, ev.x(), ev.y())
        self.update()

    def mouseReleaseEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            kq = self.chon.tha(*self.nhin.ban_do(ev.x(), ev.y()), ev.x(), ev.y())
            if kq is not None:
                self.cs.dat_dich(*kq)
        else:
            self.keo_tu = None
        self.update()

    def wheelEvent(self, ev):
        v = ev.position()
        self.nhin.zoom(v.x(), v.y(), 1.2 if ev.angleDelta().y() > 0 else 1 / 1.2)
        self.update()


class CuaSoXe(QWidget):
    """cau: object bat ky co spin, gui_lenh, co_nav2, gui_dich, huy_dich va cac thuoc tinh cua CauRos."""

    def __init__(self, cau, phim):
        super().__init__()
        self.cau, self.phim = cau, phim
        self.dich = None                                # dich dang gui cho Nav2 (x, y, yaw)
        self.khung = KhungVe(self)
        self.nhan_toa_do = QLabel()
        self.nhan_che_do = QLabel()
        self.nhan_lidar = QLabel()
        self.nhan_nav2 = QLabel()
        self.nhan_con_tro = QLabel('Chuot: -')
        self.nhan_muc = QLabel()
        self.thong_bao = QLabel()
        self.thong_bao.setWordWrap(True)
        self.thong_bao.setStyleSheet('color: #c00000')
        self.thanh = QSlider(Qt.Horizontal)
        self.thanh.setRange(round(phim.thap * 100), round(phim.cao * 100))
        self.thanh.setSingleStep(round(phim.buoc * 100))
        self.thanh.setPageStep(round(phim.buoc * 100))
        self.nut_giam, self.nut_tang = QPushButton('-'), QPushButton('+')
        self.nut_giam.setFixedWidth(36)
        self.nut_tang.setFixedWidth(36)
        nut_vua, nut_huy = QPushButton('Vua khung'), QPushButton('Huy dich')

        muc = QHBoxLayout()
        for w in (self.nut_giam, self.thanh, self.nut_tang):
            muc.addWidget(w)
        phai = QVBoxLayout()
        for w in (self.nhan_toa_do, self.nhan_che_do, self.nhan_lidar, self.nhan_nav2, self.nhan_con_tro,
                  QLabel('Toc do dong co'), self.nhan_muc):
            phai.addWidget(w)
        phai.addLayout(muc)
        for w in (nut_vua, nut_huy, self.thong_bao):
            phai.addWidget(w)
        phai.addStretch(1)
        ben_phai = QWidget()
        ben_phai.setLayout(phai)
        ben_phai.setFixedWidth(240)
        chinh = QHBoxLayout(self)
        chinh.addWidget(self.khung, 1)
        chinh.addWidget(ben_phai)

        self.setFocusPolicy(Qt.StrongFocus)
        for w in self.findChildren(QWidget):
            w.setFocusPolicy(Qt.NoFocus)                # phim mui ten luon ve cua so
        self.thanh.valueChanged.connect(lambda v: self._dat_muc(v / 100))
        self.nut_tang.clicked.connect(lambda: self._dat_muc(phim.muc + phim.buoc))
        self.nut_giam.clicked.connect(lambda: self._dat_muc(phim.muc - phim.buoc))
        nut_vua.clicked.connect(self.khung.vua)
        nut_huy.clicked.connect(self._huy_dich)
        self._dat_muc(phim.muc)
        self._cap_nhat()
        for chu_ky, viec in ((CHU_KY_SPIN_MS, cau.spin), (CHU_KY_NHIP_MS, self._nhip), (CHU_KY_VE_MS, self._cap_nhat)):
            t = QTimer(self)
            t.timeout.connect(viec)
            t.start(chu_ky)

    def _dat_muc(self, x):
        self.phim.dat_muc(x)
        self.thanh.setValue(round(self.phim.muc * 100))
        self.nhan_muc.setText('%d %%' % round(self.phim.muc * 100))

    def _nhip(self):
        u = self.phim.nhip()
        if u is not None:
            self.cau.gui_lenh(u)

    def _huy_dich(self):
        if self.dich is not None:
            self.cau.huy_dich()
            self.dich = None

    def dat_dich(self, x, y, yaw):
        m = self.cau.ban_do_msg
        if m is None:
            self.thong_bao.setText('Chua co ban do')
        elif not o_di_duoc(self.khung.luoi, m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y),
                           x, y):
            self.thong_bao.setText('Dich phai nam tren o trong da biet (%.2f, %.2f)' % (x, y))
        elif not self.cau.co_nav2():
            self.thong_bao.setText('Nav2 chua chay (mo dan_duong.launch.py)')
        else:
            self.thong_bao.setText('')
            self.cau.gui_dich(x, y, yaw)
            self.dich = (x, y, yaw)

    def _cap_nhat(self):
        c = self.cau
        bay_gio = time.monotonic()
        if c.ban_do_msg is not None and c.ban_do_msg is not self.khung.msg:
            self.khung.doi_ban_do(c.ban_do_msg)
        if c.toa_do is None:
            self.nhan_toa_do.setText('x -\ny -\ntheta -')
        else:
            cu = '' if c.t_toa_do is not None and bay_gio - c.t_toa_do <= CU_S else '\n(toa do cu)'
            self.nhan_toa_do.setText('x %.3f m\ny %.3f m\ntheta %.3f rad (%.1f do)%s' % (
                c.toa_do[0], c.toa_do[1], c.toa_do[2], math.degrees(c.toa_do[2]), cu))
        nav2 = c.co_nav2()
        self.nhan_che_do.setText('Che do: ' + ('dan duong' if nav2 else 'quet map'))
        self.nhan_lidar.setText('Lidar: ' + ('co' if c.t_quet is not None and bay_gio - c.t_quet <= CU_S else 'MAT'))
        self.nhan_nav2.setText('Nav2: ' + (c.trang_thai or 'san sang') if nav2 else 'Nav2: khong chay')
        if self.dich is not None and c.trang_thai in (TOI_DICH, DA_HUY, THAT_BAI):
            self.dich = None
        self.khung.update()

    def keyPressEvent(self, ev):
        k = ev.key()
        if k in PHIM_CHAY:
            # X11: nha phim o cua so khac thi Qt giu co auto-repeat, lan bam sau van bao lap -> chi bo khi dang giu that
            if not (ev.isAutoRepeat() and PHIM_CHAY[k] in self.phim.giu):
                self._huy_dich()
                self.phim.nhan(PHIM_CHAY[k])
        elif ev.isAutoRepeat():
            pass
        elif k == Qt.Key_Space:
            self._huy_dich()
            self.phim.nha_het()
        elif k == Qt.Key_Escape:
            self.khung.chon.huy()
            self.khung.update()
        elif k in (Qt.Key_Plus, Qt.Key_Equal):
            self._dat_muc(self.phim.muc + self.phim.buoc)
        elif k == Qt.Key_Minus:
            self._dat_muc(self.phim.muc - self.phim.buoc)
        else:
            super().keyPressEvent(ev)

    def keyReleaseEvent(self, ev):
        if not ev.isAutoRepeat() and ev.key() in PHIM_CHAY:
            self.phim.nha(PHIM_CHAY[ev.key()])

    def changeEvent(self, ev):
        if ev.type() == QEvent.ActivationChange and not self.isActiveWindow():
            self.phim.nha_het()                         # Alt+Tab: key-up se khong toi cua so nay
        super().changeEvent(ev)

    def closeEvent(self, ev):
        self._huy_dich()
        if self.phim.dang_chay:
            self.phim.dung_ngay()
            for _ in range(SO_LAN_DUNG):
                self.cau.gui_lenh([0.0] * 4)
        super().closeEvent(ev)


def main():
    # NO: tu bat Ctrl+C de dong cua so, gui lenh dung truoc khi tat rclpy
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    cau = CauRos()
    ung_dung = QApplication(sys.argv[:1])
    ts = hh.doc()
    w = CuaSoXe(cau, PhimXe(huong_phim(dh.DongHoc(ts)), **hh.xung_phim(ts)))
    w.setWindowTitle('app_xe - ' + cau.ten)
    w.resize(1100, 750)
    w.show()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: w.close())          # Python chay handler o nhip QTimer ke tiep
    try:
        ung_dung.exec_()
    except ExternalShutdownException:
        pass
    time.sleep(DUNG_TRUOC_KHI_TAT_S)
    cau.destroy_node()
    rclpy.try_shutdown()
