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
    assert b[1] == {'base_us': 1480.0, 'us_moi_do': 11.0}
    assert b[3]['base_us'] == 1520.0
    assert b[3]['us_moi_do'] == pytest.approx(xung.US_MOI_DO_MAC_DINH)
    assert xung.thieu_khop(b) == [2, 4, 5, 6]


def test_bo_qua_muc_hong_giu_muc_tot(tmp_path):
    p = tmp_path / 'x.json'
    p.write_text(json.dumps({'khop': {'1': {'base_us': 'xxx'}, '2': {'base_us': 1500}}}))
    assert list(xung.doc_base(str(p))) == [2]


def test_goc_0_ra_dung_xung_base():
    b = {'base_us': 1480.0, 'us_moi_do': 11.0}
    assert xung.goc_sang_xung(0.0, b) == 1480.0


def test_doi_qua_lai_khong_mat_gia_tri():
    b = {'base_us': 1480.0, 'us_moi_do': 11.0}
    for goc in (-0.8, -0.1, 0.0, 0.3, 0.9):
        assert xung.xung_sang_goc(xung.goc_sang_xung(goc, b), b) == pytest.approx(goc, abs=1e-12)


def test_kep_trong_khoang_servo_hieu_duoc():
    b = {'base_us': 1500.0, 'us_moi_do': 11.11}
    assert xung.goc_sang_xung(math.radians(200), b) == xung.XUNG_MAX
    assert xung.goc_sang_xung(math.radians(-200), b) == xung.XUNG_MIN


def test_chua_do_thi_tra_None_chu_khong_doan_bua():
    """Doan bua = servo dam co khi. Phai tra None de goi y bat buoc phai do truoc."""
    assert xung.goc_sang_xung(0.5, None) is None
    assert xung.goc_sang_xung(0.5, {}) is None
    assert xung.xung_sang_goc(1500.0, None) is None
