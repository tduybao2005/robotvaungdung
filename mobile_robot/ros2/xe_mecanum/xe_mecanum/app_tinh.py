"""Phan tinh cua app_xe, chi numpy + math: doi toa do ban do <-> man hinh, anh ban do, chon dich bang chuot."""
import math

import numpy as np

TY_LE_DAU = 100.0               # px/m khi chua co ban do
VIEN = 0.95                     # vua khung: chua 5 % le
KEO_TOI_THIEU_PX = 8            # chuot di duoi muc nay = bam, chua co huong
SAI_XY_M = 0.05                 # = nav2.yaml general_goal_checker.xy_goal_tolerance
SAI_HUONG_RAD = 0.1             # = cau_hinh.LECH_HUONG_DICH_XE_THAT
CHO_ON_DINH_S = 1.0             # s sau khi Nav2 bao toi dich: toa do (lidar tre 0.1-0.5 s) bat kip xe roi moi xet
CHO_TOA_DO_TOI_DA_S = 2.0       # them chung nay ma khong co toa do moi (lidar mat) thi thoi, khong gui lai
SO_LAN_GUI_LAI = 2


class KhungNhin:
    """Ban do (m, y len tren) <-> man hinh (px, y xuong duoi). tam = diem ban do o giua cua so."""

    def __init__(self, rong, cao):
        self.rong, self.cao = rong, cao
        self.ty_le = TY_LE_DAU
        self.tam = (0.0, 0.0)

    def man_hinh(self, x, y):
        return (self.rong / 2 + (x - self.tam[0]) * self.ty_le, self.cao / 2 - (y - self.tam[1]) * self.ty_le)

    def ban_do(self, px, py):
        return (self.tam[0] + (px - self.rong / 2) / self.ty_le, self.tam[1] - (py - self.cao / 2) / self.ty_le)

    def zoom(self, px, py, he_so):
        """Phong to he_so lan, diem duoi con tro dung yen."""
        x, y = self.ban_do(px, py)
        self.ty_le *= he_so
        x2, y2 = self.ban_do(px, py)
        self.tam = (self.tam[0] + x - x2, self.tam[1] + y - y2)

    def keo(self, dx, dy):
        """Noi dung ban do di theo chuot dx, dy px."""
        self.tam = (self.tam[0] - dx / self.ty_le, self.tam[1] + dy / self.ty_le)

    def vua(self, xmin, ymin, xmax, ymax):
        self.tam = ((xmin + xmax) / 2, (ymin + ymax) / 2)
        if xmax > xmin and ymax > ymin:
            self.ty_le = VIEN * min(self.rong / (xmax - xmin), self.cao / (ymax - ymin))


def anh_ban_do(data, rong, cao):
    """OccupancyGrid.data -> anh xam (cao x rong) uint8, mau nhu map_saver: -1 -> 205, 0 -> 254, 100 -> 0.
    OccupancyGrid hang 0 = y nho nhat; anh hang 0 = tren cung -> lat doc."""
    o = np.asarray(data, dtype=np.int16).reshape(cao, rong)
    anh = np.full(o.shape, 205, dtype=np.uint8)
    biet = o >= 0
    anh[biet] = np.rint(254 - o[biet] * 2.54).astype(np.uint8)
    return anh[::-1].copy()


def o_di_duoc(luoi, res, goc, x, y):
    """True khi (x, y) m nam tren o trong da biet; o vat, chua biet, ngoai ban do -> False.
    luoi cao x rong hang 0 = y nho nhat, goc (x, y) m cua o (0, 0)."""
    c = math.floor((x - goc[0]) / res)
    h = math.floor((y - goc[1]) / res)
    return 0 <= h < luoi.shape[0] and 0 <= c < luoi.shape[1] and luoi[h, c] == 0


def quat_tu_yaw(yaw):
    """(z, w) cua quaternion quay yaw quanh z."""
    return (math.sin(yaw / 2), math.cos(yaw / 2))


class ChonDich:
    """Hai cach dat dich: giu chuot + keo + tha; hoac bam mot cai chon diem roi bam cai nua chon huong."""

    def __init__(self):
        self.huy()

    def huy(self):
        self.diem = self.diem_px = self.xem_truoc = None

    def _huong(self, x, y, px, py):
        """Goc tu diem da chon toi chuot; None khi chuot con sat diem do."""
        if math.hypot(px - self.diem_px[0], py - self.diem_px[1]) < KEO_TOI_THIEU_PX:
            return None
        return math.atan2(y - self.diem[1], x - self.diem[0])

    def bam(self, x, y, px, py):
        if self.diem is None:
            self.diem, self.diem_px = (x, y), (px, py)
            self.xem_truoc = (x, y, None)

    def keo(self, x, y, px, py):
        if self.diem is not None:
            self.xem_truoc = self.diem + (self._huong(x, y, px, py),)

    def tha(self, x, y, px, py):
        """(x, y, yaw) khi da du diem + huong, chua du thi None."""
        if self.diem is None:
            return None
        self.keo(x, y, px, py)
        kq = self.xem_truoc
        if kq[2] is None:
            return None
        self.huy()
        return kq


class KiemDich:
    """Nav2 xet toi dich theo toa do lidar TRE: xe con quay / troi sau khi dung (xe7 07/11/2026: lo 8-12 do khi lidar
    tre 0.5 s luc xoay cuoi). Sau khi Nav2 bao toi dich, cho CHO_ON_DINH_S roi so toa do moi voi dich; lech qua
    SAI_XY_M / SAI_HUONG_RAD thi gui lai dich (lan sau chi chinh vai do, xoay cham, trung), toi da SO_LAN_GUI_LAI lan.
    gui(dich) khi nguoi dung dat dich moi; toi(bay_gio) khi Nav2 bao toi; huy() khi huy dich / bam phim."""

    def __init__(self):
        self.huy()

    def huy(self):
        self.dich, self.t_toi, self.con = None, None, 0

    def gui(self, dich):
        self.dich, self.t_toi, self.con = tuple(dich), None, SO_LAN_GUI_LAI

    def toi(self, bay_gio):
        self.t_toi = bay_gio

    def xet(self, toa_do, t_toa_do, bay_gio):
        """toa_do [x, y, theta] nhan luc t_toa_do -> None (con cho), True (xong, khong gui gi), (x, y, yaw) gui lai."""
        if self.dich is None or self.t_toi is None:
            return True
        if toa_do is None or t_toa_do is None or t_toa_do < self.t_toi + CHO_ON_DINH_S:
            if bay_gio - self.t_toi < CHO_ON_DINH_S + CHO_TOA_DO_TOI_DA_S:
                return None
            self.t_toi = None
            return True
        self.t_toi = None
        x, y, yaw = self.dich
        lech_xy = math.hypot(toa_do[0] - x, toa_do[1] - y)
        dung = lech_xy <= SAI_XY_M and abs(math.remainder(toa_do[2] - yaw, 2 * math.pi)) <= SAI_HUONG_RAD
        if dung or self.con == 0:
            return True
        self.con -= 1
        return self.dich
