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


# ---------- nut +/- phai ra SO TRON ----------
#
# Su co 20/09/2026: tu base khop 2 (2245 us) bam nut "-10" (don vi Do) thi o goc hien
# -10.02 chu khong phai -10. Hai nguyen nhan chong len nhau:
#   1) -10 do = 2124.193 us, ma thanh truot chi co do phan giai 1 us
#   2) Tk HOAN lenh cua Scale sang vong idle nen co `_dang_dat` khong chan kip, keo()
#      vang lai 2124.0 va ghi de mat phan .193
# Xem canhtay_moi/ros2/canhtay_kit/test/test_bang_khop.py cho bang Gazebo - hai bang
# phai ra CUNG mot con so thi moi doi chieu sim <-> that duoc.

import types

from bang_xung import BangXung, chot_luoi, so_gon


def _bang_gia(xung_ban_dau, don_vi='do', base_us=2245.0, us_moi_do=12.0807):
    """Du truong cho buoc()/keo()/_dat_tu() chay - khong mo cua so, khong cam phan cung."""
    g = types.SimpleNamespace(
        xung={2: float(xung_ban_dau)},
        base={2: {'base_us': base_us, 'us_moi_do': us_moi_do}},
        co_dinh=set(),
        _dang_dat=False,
        don_vi=types.SimpleNamespace(get=lambda: don_vi),
        _ve_lai=lambda khop, tru_thanh=False: None,
        hen_gui=lambda khop: None,
    )
    g._base_cua = lambda khop: BangXung._base_cua(g, khop)
    g._gia_tri = lambda khop, dv: BangXung._gia_tri(g, khop, dv)
    g._dat_tu = lambda khop, dv, gt: BangXung._dat_tu(g, khop, dv, gt)
    return g


def _goc(g):
    return BangXung._gia_tri(g, 2, 'do')


def test_chot_luoi_keo_ve_boi_gan_nhat():
    assert chot_luoi(-10.0160, 1.0) == -10.0
    assert chot_luoi(-9.6, 1.0) == -10.0
    assert chot_luoi(-0.1749, 0.01) == pytest.approx(-0.17)


def test_bam_tru_10_tu_base_ra_dung_tru_10_do():
    g = _bang_gia(2245.0)                     # dung o base khop 2
    BangXung.buoc(g, 2, 0)                    # nut -10
    assert _goc(g) == pytest.approx(-10.0)


def test_bam_tiep_tru_1_van_giu_so_tron():
    g = _bang_gia(2245.0)
    BangXung.buoc(g, 2, 0)                    # -10
    BangXung.buoc(g, 2, 1)                    # -1
    assert _goc(g) == pytest.approx(-11.0)


def test_bam_cong_10_tu_goc_le_thi_keo_ve_luoi_chu_khong_cong_don_le():
    """Dang o -10.016 do (vi truoc do go thang xung) - bam +10 phai ra 0, khong phai -0.016."""
    g = _bang_gia(2124.0)
    assert _goc(g) == pytest.approx(-10.0160, abs=1e-4)
    BangXung.buoc(g, 2, 3)                    # nut +10
    assert _goc(g) == pytest.approx(0.0, abs=1e-9)


def test_nut_don_vi_xung_van_nhay_tung_us_tron():
    g = _bang_gia(2124.193, don_vi='xung')
    BangXung.buoc(g, 2, 2)                    # nut +1 us
    assert g.xung[2] == pytest.approx(2125.0)


def test_keo_bo_qua_tieng_vang_cua_chinh_thanh_truot():
    """_ve_lai() set thanh truot ve 2124 -> Tk vang lai o vong idle. Khong duoc an."""
    g = _bang_gia(2124.193)
    BangXung.keo(g, 2, '2124')
    assert g.xung[2] == pytest.approx(2124.193)


def test_keo_that_su_thi_van_doi_xung():
    g = _bang_gia(2124.193)
    BangXung.keo(g, 2, '2130')
    assert g.xung[2] == pytest.approx(2130.0)


def test_so_gon_cat_duoi_khong_thua_nhung_giu_so_le_that():
    assert so_gon('%+.2f', -10.0) == '-10'
    assert so_gon('%+.2f', -10.016) == '-10.02'
    assert so_gon('%+.4f', -0.17) == '-0.17'
    assert so_gon('%.0f', 2124.193) == '2124'


# ---------- duong VE LAI that: 3 o + thanh truot ----------

class _O:
    """Thay cho tk.StringVar / tk.Scale - chi can nho gia tri cuoi cung duoc dat."""

    def __init__(self):
        self.chu = None

    def set(self, chu):
        self.chu = chu


def _bang_co_o(xung_ban_dau, da_do=True, base_us=2245.0, us_moi_do=12.0807):
    g = _bang_gia(xung_ban_dau, base_us=base_us, us_moi_do=us_moi_do)
    g.base[2]['da_do'] = da_do
    g.thanh = {2: _O()}
    g.o_nhap = {2: {dv: (None, _O()) for dv in ('xung', 'do', 'rad')}}
    del g._ve_lai
    return g


def _chu(g):
    return {dv: g.o_nhap[2][dv][1].chu for dv in ('xung', 'do', 'rad')}


def test_ve_lai_o_so_tron_thi_khong_con_duoi_thua():
    g = _bang_co_o(do_sang_xung(-10.0, 2245.0, 12.0807))     # 2124.193 us
    BangXung._ve_lai(g, 2)
    assert _chu(g)['do'] == '-10'
    assert _chu(g)['xung'] == '2124'          # o xung van lam tron de doc
    assert g.thanh[2].chu == 2124             # thanh truot chi co do phan giai 1 us
    assert g.xung[2] == pytest.approx(2124.193)   # nhung so THAT khong bi bo phan le


def test_ve_lai_giu_nguyen_so_le_that_khi_go_thang_xung():
    g = _bang_co_o(2124.0)
    BangXung._ve_lai(g, 2)
    assert _chu(g)['do'] == '-10.02'          # khong lam tron thanh -10


def test_ve_lai_danh_dau_nga_cho_khop_chua_do_he_so():
    g = _bang_co_o(2245.0, da_do=False)
    BangXung._ve_lai(g, 2)
    assert _chu(g)['do'] == '~+0'
    assert _chu(g)['xung'] == '2245'          # o xung khong danh dau


# ---------- '-0' la dau am cua mot so BANG KHONG ----------
#
# Khop 1 o base: (1690 - 1690) / -11.7331 = -0.0 -> o do hien '-0'. Ben Gazebo con te hon,
# khop 1 dao quanh 0 o muc 1e-18 rad (nhieu so cua bo giai) nen o "Gazebo do ve" nhay
# '-0' <-> '+0' khoang 98 lan moi giay - nhin nhu bang bi giat.

def test_so_gon_khong_de_lot_dau_am_cua_so_khong():
    assert so_gon('%+.2f', -0.0) == '+0'
    assert so_gon('%+.2f', -1e-18) == '+0'
    assert so_gon('%+.2f', -0.004) == '+0'
    assert so_gon('%.2f', -0.0) == '0'


def test_so_gon_van_giu_dau_am_cua_so_khac_khong():
    assert so_gon('%+.2f', -0.02) == '-0.02'
    assert so_gon('%+.2f', -10.016) == '-10.02'


def test_khop_1_o_base_hien_khong_chu_khong_phai_am_khong():
    """us_moi_do cua khop 1 la SO AM nen 0/am = -0.0 - dung bay nay gap that."""
    g = _bang_co_o(1690.0, base_us=1690.0, us_moi_do=-11.7331)
    BangXung._ve_lai(g, 2)
    assert _chu(g)['do'] == '+0'
