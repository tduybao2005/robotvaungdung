"""
Test bang chinh khop. Cac test ham thuan khong can ROS chay va khong can man hinh;
rieng test smoke GUI tu bo qua khi khong co DISPLAY.
Chay: python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v
"""
import os
import re

import numpy as np
import pytest

from canhtay_arm.bang_khop import gioi_han_do, kep_do, chuoi_diem_cuoi


def test_gioi_han_khop_1_doi_ra_do():
    lo, hi = gioi_han_do(0)
    assert lo == pytest.approx(-80.0)
    assert hi == pytest.approx(90.0)


def test_khop_2_bi_khoa_dai_bang_khong():
    assert gioi_han_do(1) == pytest.approx((0.0, 0.0))


def test_gioi_han_lay_tu_GIOI_HAN_khong_chep_tay():
    """Moi khop deu phai khop voi GIOI_HAN trong dong_hoc_v2 (nguon su that duy nhat)."""
    from canhtay_arm.dong_hoc_v2 import GIOI_HAN
    for j, (lo, hi) in GIOI_HAN.items():
        assert gioi_han_do(j) == pytest.approx((np.degrees(lo), np.degrees(hi)))


def test_kep_do_cat_gia_tri_ngoai_han():
    assert kep_do(2, 999.0) == pytest.approx(136.0)     # joint_3 max = 136 do
    assert kep_do(2, -999.0) == pytest.approx(-38.0)    # joint_3 min = -38 do
    assert kep_do(2, 10.0) == pytest.approx(10.0)       # trong han -> giu nguyen


def test_chuoi_diem_cuoi_tai_home():
    """q = 0 -> tool0 = (0, -0.54175, 0.1905) theo bang DH."""
    s = chuoi_diem_cuoi(np.zeros(5))
    so = [float(x) for x in re.findall(r'[-+]\d+\.\d+', s)]
    assert so == pytest.approx([0.0, -0.54175, 0.1905], abs=1e-4)


def test_chuoi_diem_cuoi_doi_khi_xoay_khop_1():
    """Xoay joint_1 90 do -> tay quay sang truc X, y ve 0."""
    q = np.zeros(5)
    q[0] = np.pi / 2
    so = [float(x) for x in re.findall(r'[-+]\d+\.\d+', chuoi_diem_cuoi(q))]
    assert so == pytest.approx([0.54175, 0.0, 0.1905], abs=1e-4)


def test_khop_5_khong_doi_vi_tri_diem_cuoi():
    """joint_5 la roll quanh chinh truc dung cu -> keo slider q5 khong doi X/Y/Z.
    So sanh SO da tach ra, khong so sanh chuoi: sai so 1e-17 co the lat dau '+0.0000'/'-0.0000'."""
    q = np.zeros(5)
    q[4] = np.pi / 3
    so_q5 = [float(x) for x in re.findall(r'[-+]\d+\.\d+', chuoi_diem_cuoi(q))]
    so_0 = [float(x) for x in re.findall(r'[-+]\d+\.\d+', chuoi_diem_cuoi(np.zeros(5)))]
    assert so_q5 == pytest.approx(so_0, abs=1e-9)
