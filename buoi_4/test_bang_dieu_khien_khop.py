import pytest

import bang_dieu_khien_khop as bdk
from bang_dieu_khien_khop import (
    KHOP_INFO, do_sang_pulse, kep_do, hoi_quy_tuyen_tinh, PULSE_MIN, PULSE_MAX,
    split_command, wait_time, xay_dung_lenh,
)


def test_hoi_quy_tuyen_tinh_hai_diem():
    a, b = hoi_quy_tuyen_tinh([(0, 1545), (90, 525)])
    assert a == pytest.approx(-11.333333, abs=1e-4)
    assert b == pytest.approx(1545.0, abs=1e-6)


def test_do_sang_pulse_khop_1_tai_diem_hieu_chinh():
    assert do_sang_pulse(1, 0) == 1545
    assert do_sang_pulse(1, 90) == 525


def test_do_sang_pulse_khop_1_tai_gioi_han_am():
    assert do_sang_pulse(1, -80) == 2452


def test_do_sang_pulse_khop_3_tai_diem_hieu_chinh():
    """Hieu chinh lai 9/2026: goc 0 o pulse 1060, va pulse san 500 chi con ung ~45 do."""
    assert do_sang_pulse(3, 0) == 1060
    assert do_sang_pulse(3, 45) == 500


def test_do_sang_pulse_khop_3_bien_am_khong_con_cham_tran_pulse():
    """Truoc day -38 do roi vao 2503 -> bi kep ve 2500. Sau khi doi goc 0 ve 1060 thi
    -38 do chi can pulse 1533, con cach tran 2500 kha xa."""
    assert do_sang_pulse(3, -38) == 1533


def test_do_sang_pulse_khop_4_gan_dung_ba_diem_hieu_chinh():
    assert do_sang_pulse(4, 0) == 1462
    assert do_sang_pulse(4, -87) == 2492
    assert do_sang_pulse(4, 82) == 500


def test_do_sang_pulse_luon_trong_khoang_pulse_hop_le():
    for khop in (1, 3, 4):
        lo, hi = KHOP_INFO[khop]['gioi_han_do']
        for goc in (lo, (lo + hi) / 2, hi):
            p = do_sang_pulse(khop, goc)
            assert PULSE_MIN <= p <= PULSE_MAX


def test_kep_do_khong_cho_vuot_gioi_han():
    assert kep_do(1, 999) == 90
    assert kep_do(1, -999) == -80
    assert kep_do(3, 50) == 45          # tran khop 3 giam 136 -> 45


def test_xay_dung_lenh_ca_bon_khop():
    """Khop 2 da vao KHOP_INFO (lap lai 9/2026) nen di qua vong lap nhu moi khop khac,
    khong con dong append rieng cho khop khoa."""
    lenh = xay_dung_lenh({1: 0, 2: 0, 3: 0, 4: 0})
    assert lenh == '#26P1545#27P1450#28P1060#30P1462T1000D500'


def test_xay_dung_lenh_kep_goc_ngoai_gioi_han():
    lenh = xay_dung_lenh({1: 999, 2: 999})
    assert '#26P525' in lenh        # khop 1 kep ve 90 do
    assert '#27P500' in lenh        # khop 2 kep ve 90 do (= pulse san 500)


def test_xay_dung_lenh_thoi_gian_tuy_chinh():
    lenh = xay_dung_lenh({1: 0}, thoi_gian_ms=800, tre_ms=200)
    assert lenh.endswith('T800D200')


def test_split_command_giu_nguyen_neu_ngan():
    lenh = '#26P1545#28P1060#30P1462#27P1450T1000D500'
    assert split_command(lenh) == [lenh]


def test_split_command_tach_khi_dai_hon_max_len():
    lenh = '#1P1500#2P1500#3P1500#4P1500#5P1500#6P1500#7P1500#8P1500T1000D500'
    goi = split_command(lenh, max_len=30)
    assert len(goi) > 1
    for g in goi:
        assert g.endswith('T1000D500')
    noi_lai = ''.join(g[:-len('T1000D500')] for g in goi)
    assert noi_lai == '#1P1500#2P1500#3P1500#4P1500#5P1500#6P1500#7P1500#8P1500'


def test_wait_time_doc_tu_lenh():
    assert wait_time('#26P1545T1000D500') == pytest.approx(1.55)


def test_wait_time_mac_dinh_khi_khong_co_hau_to():
    assert wait_time('#26P1545') == pytest.approx(1.05)


class ConSerialGia:
    """Doi tuong gia lap serial.Serial - chi ghi lai cac goi da gui, khong dung phan cung that."""

    def __init__(self):
        self.da_gui = []

    def write(self, du_lieu):
        self.da_gui.append(du_lieu)

    def flush(self):
        pass


def test_gui_lenh_gui_dung_cac_goi_da_tach(monkeypatch):
    monkeypatch.setattr(bdk.time, 'sleep', lambda s: None)
    ser = ConSerialGia()
    lenh = xay_dung_lenh({1: 0, 3: 0, 4: 0})
    bdk.gui_lenh(ser, lenh)
    goi_da_gui = [g.decode('ascii') for g in ser.da_gui]
    assert goi_da_gui == [g + '\r\n' for g in split_command(lenh)]


def test_khop_2_la_khop_thuong_va_khop_voi_ros2():
    """Khop 2 phai co mat trong KHOP_INFO (dieu khien duoc) va gioi han trung GIOI_HAN cua ROS2."""
    assert sorted(KHOP_INFO) == [1, 2, 3, 4]
    assert KHOP_INFO[2]['kenh'] == 27
    assert KHOP_INFO[2]['gioi_han_do'] == (-25.0, 90.0)
    assert do_sang_pulse(2, 0) == 1450 and do_sang_pulse(2, 90) == 500
    assert kep_do(2, -10) == -10.0 and kep_do(2, -999) == -25.0 and kep_do(2, 999) == 90.0


def test_gioi_han_trung_GIOI_HAN_cua_mo_hinh_ros2():
    """buoi_4 va ROS2 phai cung mot bo gioi han - neu lech thi robot that va mo phong khac nhau."""
    import os
    import sys
    import math
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'canhtay'))
    from dong_hoc_v2 import GIOI_HAN
    for khop, chi_so in ((1, 0), (2, 1), (3, 2), (4, 3)):
        lo, hi = KHOP_INFO[khop]['gioi_han_do']
        lo_ros, hi_ros = (math.degrees(v) for v in GIOI_HAN[chi_so])
        assert abs(lo - lo_ros) < 1e-9 and abs(hi - hi_ros) < 1e-9, (khop, (lo, hi), (lo_ros, hi_ros))
