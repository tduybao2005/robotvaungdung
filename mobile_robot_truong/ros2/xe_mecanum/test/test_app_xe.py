"""Cua so app_xe voi cau ROS GIA (QT_QPA_PLATFORM=offscreen): giu phim, dung khi mat focus / dong cua so, dat dich bang
chuot, thanh toc do. Phan noi ROS that (CauRos) kiem tren Gazebo. Can source ROS."""
import math
import os

os.environ['QT_QPA_PLATFORM'] = 'offscreen'

from nav_msgs.msg import OccupancyGrid                      # noqa: E402
import numpy as np                                          # noqa: E402
from PyQt5.QtCore import QEvent, QPoint, QPointF, Qt        # noqa: E402
from PyQt5.QtGui import QColor, QKeyEvent, QMouseEvent      # noqa: E402
from PyQt5.QtTest import QTest                              # noqa: E402
from PyQt5.QtWidgets import QApplication, QWidget           # noqa: E402
import pytest                                               # noqa: E402

from xe_mecanum import dong_hoc as dh                       # noqa: E402
from xe_mecanum import hinh_hoc as hh                       # noqa: E402
from xe_mecanum.app_xe import CuaSoXe                       # noqa: E402
from xe_mecanum.lenh_phim import huong_phim, PhimXe, SO_LAN_DUNG    # noqa: E402

TS = hh.doc()
UNG_DUNG = QApplication.instance() or QApplication([])


class CauGia:
    def __init__(self):
        self.lenh, self.dich, self.so_huy = [], [], 0
        self.nav2 = True
        self.toa_do = self.t_toa_do = self.ban_do_msg = self.diem_quet = self.t_quet = self.duong = None
        self.trang_thai = ''

    def spin(self):
        pass

    def gui_lenh(self, u):
        self.lenh.append(list(u))

    def co_nav2(self):
        return self.nav2

    def gui_dich(self, x, y, yaw):
        self.dich.append((x, y, yaw))

    def huy_dich(self):
        self.so_huy += 1


def _ban_do():
    """40 x 40 o 0.1 m, goc (-2, -2), trong het; o quanh (1, 1) la vat."""
    m = OccupancyGrid()
    m.info.width, m.info.height, m.info.resolution = 40, 40, 0.1
    m.info.origin.position.x, m.info.origin.position.y = -2.0, -2.0
    o = np.zeros((40, 40), dtype=np.int8)
    o[29:32, 29:32] = 100
    m.data = o.ravel().tolist()
    return m


@pytest.fixture
def ca():
    cau = CauGia()
    phim = PhimXe(huong_phim(dh.DongHoc(TS)), **hh.xung_phim(TS))
    w = CuaSoXe(cau, phim)
    w.resize(1000, 700)
    w.show()
    yield w, cau, phim
    cau.lenh.clear()
    w.close()


def _co_ban_do(w, cau):
    cau.ban_do_msg = _ban_do()
    w._cap_nhat()


def _px(w, x, y):
    px, py = w.khung.nhin.man_hinh(x, y)
    return QPoint(round(px), round(py))


def _chuot_di(k, diem, nut=Qt.LeftButton):
    UNG_DUNG.sendEvent(k, QMouseEvent(QEvent.MouseMove, QPointF(diem), QPointF(k.mapToGlobal(diem)), Qt.NoButton, nut,
                                      Qt.NoModifier))


def _keo(w, tu, toi):
    k = w.khung
    QTest.mousePress(k, Qt.LeftButton, pos=tu)
    _chuot_di(k, toi)
    QTest.mouseRelease(k, Qt.LeftButton, pos=toi)


def _phim_lap(w, phim, kieu):
    UNG_DUNG.sendEvent(w, QKeyEvent(kieu, phim, Qt.NoModifier, '', True))


def test_giu_phim_gui_lenh(ca):
    w, cau, _ = ca
    QTest.keyPress(w, Qt.Key_Up)
    w._nhip()
    w._nhip()
    assert cau.lenh[-1] == pytest.approx([0.2, -0.2, -0.2, 0.2])
    QTest.keyRelease(w, Qt.Key_Up)
    tien, lui = [0.2, -0.2, -0.2, 0.2], [-0.2, 0.2, 0.2, -0.2]
    for k, u in ((Qt.Key_W, tien), (Qt.Key_S, lui), (Qt.Key_Down, lui), (Qt.Key_Left, [-0.2] * 4), (Qt.Key_A, [-0.2] * 4),
                 (Qt.Key_Right, [0.2] * 4), (Qt.Key_D, [0.2] * 4)):
        QTest.keyPress(w, k)
        for _ in range(5):
            w._nhip()
        assert cau.lenh[-1] == pytest.approx(u)
        QTest.keyRelease(w, k)
    for _ in range(10):
        w._nhip()
    assert cau.lenh[-1] == [0.0] * 4
    so = len(cau.lenh)
    w._nhip()
    assert len(cau.lenh) == so                                  # nha phim xong thi im


def test_khong_bam_phim_thi_khong_phat(ca):
    w, cau, _ = ca
    for _ in range(20):
        w._nhip()
    assert cau.lenh == []


def test_auto_repeat_khong_lam_dung(ca):
    w, cau, _ = ca
    QTest.keyPress(w, Qt.Key_Up)
    w._nhip()
    for _ in range(5):
        _phim_lap(w, Qt.Key_Up, QEvent.KeyRelease)
        _phim_lap(w, Qt.Key_Up, QEvent.KeyPress)
        w._nhip()
    assert cau.lenh[-1] == pytest.approx([0.2, -0.2, -0.2, 0.2])


def test_mat_focus_thi_dung(ca):
    w, cau, phim = ca
    w.activateWindow()
    assert QTest.qWaitForWindowActive(w, 2000)
    QTest.keyPress(w, Qt.Key_Up)
    w._nhip()
    w._nhip()
    assert any(cau.lenh[-1])
    khac = QWidget()
    khac.show()
    khac.activateWindow()
    assert QTest.qWaitForWindowActive(khac, 2000)               # Alt+Tab: cua so xe khong nhan duoc key-up
    assert not w.isActiveWindow()
    for _ in range(10):
        w._nhip()
    assert cau.lenh[-1] == [0.0] * 4 and not phim.dang_chay
    khac.close()


def test_bam_lai_sau_mat_focus(ca):
    # X11: nha phim o cua so khac thi Qt khong thay key-up, lan bam sau van mang co auto-repeat (do tren Xvfb 06/11)
    w, cau, _ = ca
    QTest.keyPress(w, Qt.Key_Up)
    w._nhip()
    w.phim.nha_het()                                            # cua so mat active
    for _ in range(10):
        w._nhip()
    cau.lenh.clear()
    _co_ban_do(w, cau)
    _keo(w, _px(w, 0, 0), _px(w, 1, 0))
    _phim_lap(w, Qt.Key_Up, QEvent.KeyPress)
    assert cau.so_huy == 1                                      # van gianh duoc quyen khoi Nav2
    w._nhip()
    w._nhip()
    assert cau.lenh[-1] == pytest.approx([0.2, -0.2, -0.2, 0.2])
    # auto-repeat that cua + - Space khong chay lai
    muc = w.phim.muc
    _phim_lap(w, Qt.Key_Plus, QEvent.KeyPress)
    assert w.phim.muc == muc


def test_dong_cua_so_gui_0(ca):
    w, cau, phim = ca
    QTest.keyPress(w, Qt.Key_Up)
    w._nhip()
    w._nhip()
    so = len(cau.lenh)
    w.close()
    assert cau.lenh[so:] == [[0.0] * 4] * SO_LAN_DUNG and not phim.dang_chay


def test_dong_cua_so_khi_chua_lai_thi_khong_phat(ca):
    w, cau, _ = ca
    w.close()
    assert cau.lenh == []                                       # khong de lenh cua Nav2 / ban be


def test_phim_huy_dich(ca):
    w, cau, _ = ca
    _co_ban_do(w, cau)
    _keo(w, _px(w, 0, 0), _px(w, 1, 0))
    assert len(cau.dich) == 1 and cau.so_huy == 0
    QTest.keyPress(w, Qt.Key_Up)
    assert cau.so_huy == 1
    QTest.keyRelease(w, Qt.Key_Up)
    QTest.keyPress(w, Qt.Key_Down)                              # het dich: khong huy lai
    assert cau.so_huy == 1
    QTest.keyRelease(w, Qt.Key_Down)
    # Space: dung + huy dich
    _keo(w, _px(w, 0, 0), _px(w, 1, 0))
    QTest.keyPress(w, Qt.Key_Left)
    assert cau.so_huy == 2
    w._nhip()
    _keo(w, _px(w, 0, 0), _px(w, 1, 0))
    QTest.keyClick(w, Qt.Key_Space)
    assert cau.so_huy == 3
    for _ in range(10):
        w._nhip()
    assert cau.lenh[-1] == [0.0] * 4


def test_keo_chuot_gui_dich(ca):
    w, cau, _ = ca
    _co_ban_do(w, cau)
    _keo(w, _px(w, -1, 0.5), _px(w, -1, 1.5))
    x, y, yaw = cau.dich[-1]
    tu_ty_le = 1 / w.khung.nhin.ty_le
    assert x == pytest.approx(-1, abs=tu_ty_le) and y == pytest.approx(0.5, abs=tu_ty_le)
    assert yaw == pytest.approx(math.pi / 2, abs=0.01)
    # cach 2: bam mot cai chon diem, bam cai nua chon huong
    QTest.mouseClick(w.khung, Qt.LeftButton, pos=_px(w, 0, 0))
    assert len(cau.dich) == 1
    QTest.mouseClick(w.khung, Qt.LeftButton, pos=_px(w, 1, 0))
    assert len(cau.dich) == 2 and cau.dich[-1][2] == pytest.approx(0, abs=0.01)
    # Esc huy chon giua chung
    QTest.mouseClick(w.khung, Qt.LeftButton, pos=_px(w, 0, 0))
    QTest.keyClick(w, Qt.Key_Escape)
    QTest.mouseClick(w.khung, Qt.LeftButton, pos=_px(w, 1, 0))
    assert len(cau.dich) == 2


def test_dich_vao_vat_bi_tu_choi(ca):
    w, cau, _ = ca
    _co_ban_do(w, cau)
    _keo(w, _px(w, 1.05, 1.05), _px(w, 0, 1))
    assert cau.dich == [] and w.thong_bao.text() != ''
    _keo(w, _px(w, 0, 0), _px(w, 1, 0))                         # dich dung thi xoa thong bao
    assert len(cau.dich) == 1 and w.thong_bao.text() == ''


def test_khong_nav2_khong_gui_dich(ca):
    w, cau, _ = ca
    cau.nav2 = False
    _co_ban_do(w, cau)
    _keo(w, _px(w, 0, 0), _px(w, 1, 0))
    assert cau.dich == [] and w.thong_bao.text() != ''


def test_thanh_toc_do_doi_muc(ca):
    w, cau, phim = ca
    assert all(c.focusPolicy() == Qt.NoFocus for c in w.findChildren(QWidget))      # phim mui ten luon ve cua so
    assert '20' in w.nhan_muc.text()
    w.thanh.setValue(35)
    assert phim.muc == pytest.approx(0.35) and '35' in w.nhan_muc.text()
    QTest.mouseClick(w.nut_tang, Qt.LeftButton)
    assert phim.muc == pytest.approx(0.40) and '40' in w.nhan_muc.text() and w.thanh.value() == 40
    QTest.mouseClick(w.nut_giam, Qt.LeftButton)
    assert phim.muc == pytest.approx(0.35) and w.thanh.value() == 35
    QTest.keyClick(w, Qt.Key_Plus)
    assert phim.muc == pytest.approx(0.40) and w.thanh.value() == 40
    QTest.keyClick(w, Qt.Key_Minus)
    assert phim.muc == pytest.approx(0.35) and '35' in w.nhan_muc.text()
    assert cau.lenh == []                                       # doi toc do khong phat lenh


def test_ve_khong_loi_khi_chua_co_gi(ca):
    w, cau, _ = ca
    w._cap_nhat()
    assert not w.grab().isNull()
    # du moi thu: khong loi, va ban do da duoc ve (anh khac mau nen)
    _co_ban_do(w, cau)
    cau.toa_do = [0.5, 0.5, 1.0]
    cau.diem_quet = np.array([[0.1, 0.2], [0.5, -0.5]])
    cau.duong = [(0.0, 0.0), (0.5, 0.5)]
    _keo(w, _px(w, 0, 0), _px(w, 1, 0))
    QTest.mouseClick(w.khung, Qt.LeftButton, pos=_px(w, -1, -1))
    w._cap_nhat()
    anh = w.khung.grab().toImage()
    p = _px(w, -1.5, 1.5)
    assert anh.pixelColor(p).value() == 254


def test_ve_goc_toa_do(ca):
    # goc (0, 0, 0) = cho xe dung luc bat dau quet map: truc x ve mau do tu goc sang phai
    w, cau, _ = ca
    _co_ban_do(w, cau)
    anh = w.khung.grab().toImage()
    x0, y0 = w.khung.nhin.man_hinh(0.0, 0.0)
    do = [QColor(anh.pixel(round(x0) + 12, round(y0) + dy)) for dy in (-1, 0, 1)]
    assert any(c.red() > 150 and c.green() < 80 and c.blue() < 80 for c in do)
