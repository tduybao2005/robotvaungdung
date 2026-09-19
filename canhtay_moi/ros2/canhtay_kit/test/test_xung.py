"""Test doi goc <-> xung. Thuan python, khong can ROS."""
import json
import math

import pytest

from canhtay_kit import xung


def test_thieu_file_thi_tra_rong_chu_khong_no():
    assert xung.doc_base('/khong/co/file/nay.json') == {}


def test_doc_file_hong_cung_tra_rong(tmp_path):
    p = tmp_path / 'x.json'
    p.write_text('khong phai json')
    assert xung.doc_base(str(p)) == {}


def test_doc_dung_dinh_dang_cua_bang_xung(tmp_path):
    p = tmp_path / 'x.json'
    p.write_text(json.dumps({'khop': {'1': {'base_us': 1480, 'us_moi_do': 11.0},
                                      '3': {'base_us': 1520}}}))
    b = xung.doc_base(str(p))
    assert b[1] == {'base_us': 1480.0, 'us_moi_do': 11.0, 'da_do': False,
                    'co_dinh': False}
    assert b[3]['base_us'] == 1520.0
    assert b[3]['us_moi_do'] == pytest.approx(xung.US_MOI_DO_MAC_DINH)
    assert xung.thieu_khop(b) == [2, 4, 5, 6]


def test_bo_qua_muc_hong_giu_muc_tot(tmp_path):
    p = tmp_path / 'x.json'
    p.write_text(json.dumps({'khop': {'1': {'base_us': 'xxx'}, '2': {'base_us': 1500}}}))
    assert list(xung.doc_base(str(p))) == [2]


def test_goc_BASE_ra_dung_xung_base():
    """Xung base ung voi goc URDF tai DIEM BASE, khong phai voi goc 0.

    q = 0 cua URDF la tu the GAP luu san trong file CAD - robot that khong bao gio dung
    o do. Tinh nham cho ra xung lech ca chuc do tren servo that.
    """
    b = {'base_us': 1480.0, 'us_moi_do': 11.0, 'da_do': True}
    assert xung.goc_sang_xung(math.radians(-43.20), b, -43.20) == 1480.0
    assert xung.goc_sang_xung(math.radians(-33.20), b, -43.20) == pytest.approx(1590.0)
    assert xung.goc_sang_xung(0.0, b, -43.20) == pytest.approx(1480.0 + 43.20 * 11.0)


def test_he_so_AM_thi_xung_tang_khi_goc_giam():
    """Khop 2 lap nguoc chieu truc URDF: us_moi_do am. Nham dau la servo chay nguoc."""
    b = {'base_us': 2345.0, 'us_moi_do': -12.640, 'da_do': True}
    assert xung.goc_sang_xung(math.radians(-43.20), b, -43.20) == 2345.0
    # ngang (q2 = +46.80) la 90 do phia kia -> xung phai GIAM 1137.6 us
    assert xung.goc_sang_xung(math.radians(46.80), b, -43.20) == pytest.approx(1207.4)


def test_doi_qua_lai_khong_mat_gia_tri():
    b = {'base_us': 1480.0, 'us_moi_do': 11.0, 'da_do': True}
    for goc in (-0.8, -0.1, 0.0, 0.3, 0.9):
        assert xung.xung_sang_goc(xung.goc_sang_xung(goc, b, -20.0), b, -20.0) == pytest.approx(goc, abs=1e-12)


def test_kep_trong_khoang_servo_hieu_duoc():
    b = {'base_us': 1500.0, 'us_moi_do': 11.11, 'da_do': True}
    assert xung.goc_sang_xung(math.radians(200), b) == xung.XUNG_MAX
    assert xung.goc_sang_xung(math.radians(-200), b) == xung.XUNG_MIN


def test_chua_do_he_so_thi_tra_None_chu_khong_dung_so_doan():
    """da_do = false nghia la us_moi_do moi chi la 11.111 doan bua - khong duoc dung."""
    b = {'base_us': 1500.0, 'us_moi_do': 11.111, 'da_do': False}
    assert xung.goc_sang_xung(0.5, b) is None
    assert xung.xung_sang_goc(1500.0, b) is None
    assert xung.thieu_he_so({1: b, 2: dict(b, da_do=True)}, 2) == [1]


def test_chua_do_thi_tra_None_chu_khong_doan_bua():
    """Doan bua = servo dam co khi. Phai tra None de goi y bat buoc phai do truoc."""
    assert xung.goc_sang_xung(0.5, None) is None
    assert xung.goc_sang_xung(0.5, {}) is None
    assert xung.xung_sang_goc(1500.0, None) is None


def test_khop_CO_DINH_luon_ra_xung_base_chu_khong_phai_None():
    """Khop 5, 6 khong dung nhung van phai biet phat xung nao xuong de chung giu nguyen.

    Khac han "chua do he so" (tra None): o day ta BIET chinh xac xung can phat.
    """
    b = {'base_us': 1570.0, 'da_do': False, 'co_dinh': True}
    assert xung.goc_sang_xung(0.0, b) == 1570.0
    assert xung.khop_co_dinh({5: b}, 6) == [5]
    # va khong con bi bao la "thieu he so" nua - no dau can he so
    assert xung.thieu_he_so({5: b}, 6) == []


def test_khop_chua_do_van_khac_khop_co_dinh():
    chua = {'base_us': 1500.0, 'us_moi_do': 11.111, 'da_do': False, 'co_dinh': False}
    assert xung.goc_sang_xung(0.0, chua) is None
    assert xung.thieu_he_so({1: chua}, 1) == [1]
    assert xung.khop_co_dinh({1: chua}, 1) == []
