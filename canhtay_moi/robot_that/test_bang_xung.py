"""Test logic cua bang chinh xung - khong mo cua so, khong can cam phan cung."""
import json

import pytest

from bang_xung import (
    KHOP_KENH, US_MOI_DO_MAC_DINH, XUNG_MAX, XUNG_MIN,
    do_sang_xung, doc_base, ghi_base, kep_xung, xung_sang_do,
)


# ---------- so do khop -> kenh ----------

def test_sau_khop_ung_voi_kenh_0_den_5():
    assert KHOP_KENH == {1: 0, 2: 1, 3: 2, 4: 3, 5: 4, 6: 5}


# ---------- kep xung ----------

def test_kep_xung_giu_nguyen_gia_tri_trong_khoang():
    assert kep_xung(1500) == 1500


def test_kep_xung_chan_duoi_500_va_tren_2500():
    """Ngoai khoang 500..2500 la vung servo khong hieu - phai kep chu khong gui xuong."""
    assert kep_xung(100) == XUNG_MIN == 500
    assert kep_xung(9999) == XUNG_MAX == 2500


# ---------- quy doi xung <-> do ----------

def test_tai_dung_xung_base_thi_goc_bang_0_do():
    assert xung_sang_do(1500, base_us=1500, us_moi_do=US_MOI_DO_MAC_DINH) == 0


def test_xung_lon_hon_base_cho_goc_duong():
    assert xung_sang_do(1500 + 111.11, 1500, 11.111) == pytest.approx(10.0, abs=0.01)


def test_do_sang_xung_la_phep_nguoc():
    assert do_sang_xung(10, 1500, 11.111) == pytest.approx(1611.11, abs=0.01)


def test_quy_doi_hai_chieu_khop_lai_voi_nhau():
    for goc in (-30.0, 0.0, 12.5, 45.0):
        us = do_sang_xung(goc, 1450, 11.111)
        assert xung_sang_do(us, 1450, 11.111) == pytest.approx(goc, abs=1e-9)


def test_us_moi_do_am_dao_chieu_quay():
    """Servo lap nguoc thi goc duong lai ung voi xung NHO hon - ghi so am trong file base."""
    assert do_sang_xung(10, 1500, -11.111) == pytest.approx(1388.89, abs=0.01)


# ---------- doc/ghi file base ----------

def test_doc_base_tra_ve_rong_khi_chua_co_file(tmp_path):
    """Chua do base thi app phai chay duoc va khong gui gi ca, khong duoc no."""
    assert doc_base(tmp_path / 'chua_co.json') == {}


def test_doc_base_tra_ve_rong_khi_file_hong(tmp_path):
    duong_dan = tmp_path / 'hong.json'
    duong_dan.write_text('{ day khong phai json')
    assert doc_base(duong_dan) == {}


def test_ghi_roi_doc_lai_ra_dung_so(tmp_path):
    duong_dan = tmp_path / 'xung_base.json'
    ghi_base(duong_dan, {1: {'base_us': 1545.0, 'us_moi_do': 11.111},
                         2: {'base_us': 1450.0, 'us_moi_do': -11.111}})

    doc_lai = doc_base(duong_dan)
    assert doc_lai[1]['base_us'] == 1545.0
    assert doc_lai[2]['us_moi_do'] == -11.111


def test_doc_base_doi_khoa_chuoi_thanh_so_khop(tmp_path):
    """JSON luon luu khoa dang chuoi; app dung so nguyen khop nen phai doi lai."""
    duong_dan = tmp_path / 'xung_base.json'
    duong_dan.write_text(json.dumps({'khop': {'3': {'base_us': 1060, 'us_moi_do': 11.0}}}))

    doc_lai = doc_base(duong_dan)
    assert 3 in doc_lai
    assert doc_lai[3]['base_us'] == 1060


def test_base_ghi_ra_bi_kep_trong_khoang_xung_hop_le(tmp_path):
    """Khong duoc luu base ngoai 500..2500 - mo app lan sau se gui xung bay."""
    duong_dan = tmp_path / 'xung_base.json'
    ghi_base(duong_dan, {1: {'base_us': 9999.0, 'us_moi_do': 11.111}})

    assert doc_base(duong_dan)[1]['base_us'] == XUNG_MAX


def test_file_base_doc_duoc_bang_mat_thuong(tmp_path):
    """Nguoi dung se mo file nay ra sua tay nen phai xuong dong, khong don 1 cuc."""
    duong_dan = tmp_path / 'xung_base.json'
    ghi_base(duong_dan, {1: {'base_us': 1500.0, 'us_moi_do': 11.111}})

    assert '\n' in duong_dan.read_text()
