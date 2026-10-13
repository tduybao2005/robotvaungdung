"""Ham thuan cua kiem_gazebo: ky vong theo dong hoc + cach cham diem. Can source ROS (import msg)."""
import math

import pytest

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.kiem_gazebo import KICH_BAN, danh_gia, dat_do, gan_vec, mong_do, mong_doi

DH = dh.DongHoc(hh.doc())


def test_danh_gia_tinh_tien():
    assert danh_gia((0.19, 0.005, 0.01), (0.192, 0, 0))
    assert not danh_gia((0.10, 0.0, 0.0), (0.192, 0, 0))              # thieu qua nua
    assert not danh_gia((0.19, 0.05, 0.0), (0.192, 0, 0))             # troi ngang 5 cm
    assert not danh_gia((0.19, 0.0, math.radians(10)), (0.192, 0, 0)) # lech huong 10 do


def test_danh_gia_quay():
    assert danh_gia((0.003, -0.002, 1.40), (0, 0, 1.43))
    assert not danh_gia((0.0, 0.0, -1.43), (0, 0, 1.43))              # quay nguoc chieu
    assert not danh_gia((0.03, 0.0, 1.43), (0, 0, 1.43))              # tam xe troi 3 cm


def test_danh_gia_bat_loi_quen_R_theta():
    # lenh toan cuc (0.06, 0, 0.4) trong 2 s: dung -> tam xe di THANG 0.12 m theo x the gioi.
    # quen R(theta) (coi Vi la Vr) -> xe di cung tron ban kinh 0.15 m: lech ~4.7 cm
    mong = mong_doi('vel_global', [0.06, 0.0, 0.4], 2.0, DH)
    assert mong == pytest.approx((0.12, 0.0, 0.8))
    assert danh_gia((0.118, 0.004, 0.79), mong)
    r = 0.06 / 0.4
    assert not danh_gia((r * math.sin(0.8), r * (1 - math.cos(0.8)), 0.8), mong)


def test_mong_doi_theo_giay_mo_phong_thuc():
    # RTF thap -> so giay mo phong da gui lenh co the 2.1 thay vi 2.0: ky vong theo so thuc
    assert mong_doi('phi', [4, -4, -4, 4], 2.1, DH) == pytest.approx((0.096 * 2.1, 0, 0), abs=1e-12)
    assert mong_doi('vel_robot', [0.06, 0.06, 0.0], 2.0, DH) == pytest.approx((0.12, 0.12, 0.0))


def test_mong_do_3_topic():
    # xe nhin ve +y (theta0 = 90 do), chay tien: van toc toan cuc = +y
    m = mong_do('phi', [4, -4, -4, 4], math.pi / 2, DH)
    assert m['phi'] == pytest.approx([4, -4, -4, 4])
    assert m['vel_robot'] == pytest.approx([0.096, 0, 0], abs=1e-12)
    assert m['vel_global'] == pytest.approx([0, 0.096, 0], abs=1e-12)
    # vua tinh tien vua quay: van toc he xe + toc do banh doi theo theta -> chi kiem vel_global
    assert set(mong_do('vel_global', [0.06, 0, 0.4], 0.0, DH)) == {'vel_global'}


def test_gan_vec_va_dat_do():
    assert gan_vec([0.09, 0.0], [0.096, 0.0], 0.15, 0.01)
    assert not gan_vec([0.05, 0.0], [0.096, 0.0], 0.15, 0.01)
    assert gan_vec([0.004], [0.0], 0.15, 0.05)                          # quanh 0: nguong tuyet doi
    mong = {'phi': [4, -4, -4, 4], 'vel_robot': [0.096, 0, 0]}
    assert dat_do({'phi': [3.9, -4.0, -4.1, 4.0], 'vel_robot': [0.092, 0.003, 0.01]}, mong)
    assert not dat_do({'phi': [3.9, -4.0, -4.1, 4.0]}, mong)            # thieu topic do
    assert not dat_do({'phi': [4, 4, -4, 4], 'vel_robot': [0.096, 0, 0]}, mong)   # banh 2 sai dau


def test_kich_ban_du_3_loai_lenh():
    assert {kb[1] for kb in KICH_BAN} == {'phi', 'vel_robot', 'vel_global'}
    ten = [kb[0] for kb in KICH_BAN]
    assert 'ca_4_duong' in ten and 'vi_di_thang_vua_quay' in ten
