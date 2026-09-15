import pytest

from bang_dieu_khien_khop import (
    KHOP_INFO, do_sang_pulse, kep_do, hoi_quy_tuyen_tinh, PULSE_MIN, PULSE_MAX,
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
    assert do_sang_pulse(3, 0) == 2085
    assert do_sang_pulse(3, 90) == 1095


def test_do_sang_pulse_khop_3_gioi_han_am_bi_kep_ve_pulse_max():
    assert do_sang_pulse(3, -38) == 2500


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
    assert kep_do(3, 50) == 50
