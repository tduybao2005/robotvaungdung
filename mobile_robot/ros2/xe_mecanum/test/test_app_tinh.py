"""Phan tinh cua app_xe (chi numpy, math): doi toa do man hinh <-> ban do, zoom, anh ban do, o di duoc, chon dich."""
import math

import numpy as np
import pytest

from xe_mecanum.app_tinh import (anh_ban_do, CHO_ON_DINH_S, ChonDich, KEO_TOI_THIEU_PX, KhungNhin, KiemDich, o_di_duoc,
                                 quat_tu_yaw, SAI_HUONG_RAD, SAI_XY_M, SO_LAN_GUI_LAI)


def test_doi_qua_lai():
    k = KhungNhin(800, 600)
    k.zoom(100, 50, 2.5)
    k.keo(30, -70)
    for x, y in ((0, 0), (1.5, -2.25), (-3, 4)):
        assert k.ban_do(*k.man_hinh(x, y)) == pytest.approx((x, y))


def test_y_len_tren():
    k = KhungNhin(800, 600)
    assert k.man_hinh(0, 1)[1] < k.man_hinh(0, 0)[1]    # y ban do tang -> di len man hinh
    assert k.man_hinh(1, 0)[0] > k.man_hinh(0, 0)[0]
    x0, y0 = k.ban_do(400, 300)
    k.keo(10, 10)                                       # keo noi dung xuong duoi phai
    px, py = k.man_hinh(x0, y0)
    assert (px, py) == pytest.approx((410, 310))


def test_zoom_giu_diem_duoi_chuot():
    k = KhungNhin(800, 600)
    truoc = k.ban_do(123, 456)
    k.zoom(123, 456, 3.0)
    assert k.ban_do(123, 456) == pytest.approx(truoc)
    d = math.dist(k.man_hinh(0, 0), k.man_hinh(1, 0))
    k.zoom(0, 0, 2.0)
    assert math.dist(k.man_hinh(0, 0), k.man_hinh(1, 0)) == pytest.approx(2 * d)


def test_vua_khung_thay_het():
    for rong, cao in ((800, 600), (300, 900)):
        k = KhungNhin(rong, cao)
        k.vua(-1.0, -2.0, 5.0, 2.0)
        for x, y in ((-1, -2), (5, 2), (-1, 2), (5, -2)):
            px, py = k.man_hinh(x, y)
            assert 0 <= px <= rong and 0 <= py <= cao
        tam = k.man_hinh(2.0, 0.0)
        assert tam == pytest.approx((rong / 2, cao / 2))
    k = KhungNhin(800, 600)
    k.vua(1.0, 1.0, 1.0, 1.0)                           # khung rong khong chia 0
    assert all(math.isfinite(v) for v in k.man_hinh(1, 1))


def test_mau_va_chieu_anh():
    # OccupancyGrid: hang 0 = y nho nhat (duoi); anh: hang 0 = tren cung
    a = anh_ban_do([-1, 0, 100, 0, 0, 0], 3, 2)
    assert a.dtype == np.uint8 and a.shape == (2, 3)
    assert a.tolist() == [[254, 254, 254], [205, 254, 0]]


def test_o_di_duoc():
    luoi = np.array([[0, 100, -1], [0, 0, 0]], dtype=np.int8)
    res, goc = 0.5, (-1.0, 2.0)
    assert o_di_duoc(luoi, res, goc, -0.75, 2.25)       # o (0, 0)
    assert o_di_duoc(luoi, res, goc, 0.25, 2.75)        # o hang 1 cot 2
    assert not o_di_duoc(luoi, res, goc, -0.25, 2.25)   # vat
    assert not o_di_duoc(luoi, res, goc, 0.25, 2.25)    # chua biet
    assert not o_di_duoc(luoi, res, goc, -1.25, 2.25)   # ngoai trai
    assert not o_di_duoc(luoi, res, goc, 0.75, 2.25)    # ngoai phai
    assert not o_di_duoc(luoi, res, goc, 0.0, 1.9)      # ngoai duoi
    assert not o_di_duoc(luoi, res, goc, 0.0, 3.1)      # ngoai tren


def test_keo_ra_huong():
    c = ChonDich()
    c.bam(1.0, 2.0, 100, 100)
    assert c.xem_truoc == (1.0, 2.0, None)
    c.keo(1.0, 3.0, 100, 50)
    assert c.xem_truoc == pytest.approx((1.0, 2.0, math.pi / 2))
    assert c.tha(0.0, 2.0, 50, 100) == pytest.approx((1.0, 2.0, math.pi))
    assert c.xem_truoc is None


def test_bam_roi_bam_chon_huong():
    c = ChonDich()
    c.bam(1.0, 2.0, 100, 100)
    assert c.tha(1.0, 2.0, 100, 100) is None
    assert c.xem_truoc == (1.0, 2.0, None)              # diem da chon, cho bam lan 2
    c.keo(2.0, 2.0, 200, 100)                           # re chuot khong giu nut van xem truoc duoc huong
    assert c.xem_truoc == pytest.approx((1.0, 2.0, 0.0))
    c.bam(1.0, 1.0, 100, 200)
    assert c.tha(1.0, 1.0, 100, 200) == pytest.approx((1.0, 2.0, -math.pi / 2))
    assert c.xem_truoc is None


def test_keo_ngan_la_bam():
    c = ChonDich()
    d = KEO_TOI_THIEU_PX - 1
    c.bam(1.0, 2.0, 100, 100)
    c.keo(9.0, 9.0, 100 + d, 100)
    assert c.xem_truoc == (1.0, 2.0, None)
    assert c.tha(9.0, 9.0, 100 + d, 100) is None
    # lan bam 2 trung diem: chua co huong, cho bam tiep
    c.bam(1.0, 2.0, 100, 100)
    assert c.tha(1.0, 2.0, 100, 100) is None
    assert c.xem_truoc == (1.0, 2.0, None)


def test_huy():
    c = ChonDich()
    c.bam(1.0, 2.0, 100, 100)
    c.tha(1.0, 2.0, 100, 100)
    c.huy()
    assert c.xem_truoc is None
    assert c.tha(3.0, 4.0, 300, 400) is None            # tha sau huy khong ra dich
    c.keo(3.0, 4.0, 300, 400)
    assert c.xem_truoc is None
    c.bam(5.0, 6.0, 10, 10)                             # bam moi bat dau lai tu dau
    assert c.xem_truoc == (5.0, 6.0, None)


def test_quat():
    assert quat_tu_yaw(0.0) == pytest.approx((0.0, 1.0))
    assert quat_tu_yaw(math.pi) == pytest.approx((1.0, 0.0))
    z, w = quat_tu_yaw(-math.pi / 2)
    assert 2 * math.atan2(z, w) == pytest.approx(-math.pi / 2) and z ** 2 + w ** 2 == pytest.approx(1)


DICH = (1.0, 2.0, math.radians(-59))


def _kiem(t_toi=10.0):
    k = KiemDich()
    k.gui(DICH)
    k.toi(t_toi)
    return k


def _sau(k, lech_xy=0.0, lech_do=0.0, t=None):
    """xet voi toa do lech khoi dich, nhan sau khi da cho on dinh."""
    t = 10.0 + CHO_ON_DINH_S + 0.1 if t is None else t
    return k.xet([DICH[0] + lech_xy, DICH[1], DICH[2] + math.radians(lech_do)], t, t)


def test_kiem_dich_cho_toa_do_on_dinh():
    # xe7 07/11/2026: lidar tre 0.1-0.5 s, Nav2 bao toi dich roi xe con quay them 8-12 do -> chua xet ngay
    k = _kiem()
    assert k.xet(list(DICH), 10.5, 10.5) is None
    assert k.xet([DICH[0], DICH[1], DICH[2] + 0.3], 10.0, 10.0 + CHO_ON_DINH_S + 0.5) is None   # toa do cu


def test_kiem_dich_dung_thi_xong():
    assert _sau(_kiem(), lech_xy=SAI_XY_M * 0.9, lech_do=math.degrees(SAI_HUONG_RAD) * 0.9) is True


def test_kiem_dich_lech_thi_gui_lai_co_han():
    k = _kiem()
    for i in range(SO_LAN_GUI_LAI):
        assert _sau(k, lech_do=-12.2) == DICH
        assert _sau(k, lech_do=-12.2) is True                # chua bao toi lai: khong gui chong
        k.toi(10.0)
    assert _sau(k, lech_do=-12.2) is True                   # het luot: thoi
    k.gui(DICH)                                             # dich moi tu nguoi dung: du luot lai
    k.toi(10.0)
    assert _sau(k, lech_xy=0.08) == DICH


def test_kiem_dich_mat_toa_do_thi_thoi():
    k = _kiem()
    assert k.xet(None, None, 10.0 + CHO_ON_DINH_S + 0.5) is None
    assert k.xet(None, None, 10.0 + CHO_ON_DINH_S + 3.0) is True


def test_kiem_dich_huy():
    k = _kiem()
    k.huy()
    assert _sau(k, lech_do=30) is True


def test_kiem_dich_nguong_bang_nav2():
    import os
    import yaml
    from xe_mecanum.cau_hinh import LECH_HUONG_DICH_XE_THAT
    f = os.path.join(os.path.dirname(__file__), '..', 'config', 'nav2.yaml')
    g = yaml.safe_load(open(f))['controller_server']['ros__parameters']['general_goal_checker']
    assert SAI_XY_M == g['xy_goal_tolerance'] and SAI_HUONG_RAD == LECH_HUONG_DICH_XE_THAT
