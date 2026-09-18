"""Test cho driver PCA9685 - chay duoc ma khong can cam phan cung (dung bus I2C gia)."""
import pytest

from pca9685 import (
    LED0_ON_L, MODE1, MODE1_AI, MODE1_RESTART, MODE1_SLEEP, PRESCALE,
    PCA9685, dem_sang_xung, tan_so_thuc, tinh_prescale, xung_sang_dem,
)


class BusGia:
    """Bus I2C gia: ghi lai moi lan ghi de test kiem tra, tra ve gia tri da cai san khi doc."""

    def __init__(self, gia_tri_doc=None):
        self.da_ghi = []                      # danh sach (thanh_ghi, [byte...])
        self.gia_tri_doc = gia_tri_doc or {}

    def doc_byte(self, thanh_ghi):
        return self.gia_tri_doc.get(thanh_ghi, 0)

    def ghi(self, thanh_ghi, *du_lieu):
        self.da_ghi.append((thanh_ghi, list(du_lieu)))


# ---------- quy doi tan so / xung ----------

def test_prescale_cho_50hz_la_121():
    """50 Hz la tan so servo tieu chuan; datasheet: prescale = round(25MHz/(4096*f)) - 1."""
    assert tinh_prescale(50.0) == 121


def test_tan_so_thuc_cua_prescale_121_gan_50hz():
    assert tan_so_thuc(121) == pytest.approx(50.03, abs=0.01)


def test_prescale_bi_kep_trong_khoang_cho_phep():
    """Datasheet cho phep prescale 3..255; ngoai khoang phai kep lai chu khong ghi bua."""
    assert tinh_prescale(2000.0) == 3
    assert tinh_prescale(1.0) == 255


def test_xung_1500us_tai_50hz_ra_307_dem():
    """1500us / (1/50 s = 20000us) * 4096 = 307.2"""
    assert xung_sang_dem(1500, 50.0) == 307


def test_xung_500_va_2500us_tai_50hz():
    assert xung_sang_dem(500, 50.0) == 102
    assert xung_sang_dem(2500, 50.0) == 512


def test_dem_bi_kep_trong_0_4095():
    assert xung_sang_dem(-100, 50.0) == 0
    assert xung_sang_dem(999999, 50.0) == 4095


def test_dem_sang_xung_la_phep_nguoc_cua_xung_sang_dem():
    assert dem_sang_xung(307, 50.0) == pytest.approx(1499.0, abs=1.0)


# ---------- khoi tao chip ----------

def test_khoi_tao_ngu_truoc_khi_doi_prescale_roi_danh_thuc():
    """PCA9685 chi cho doi PRESCALE khi dang ngu -> phai ngu, ghi prescale, roi thuc lai."""
    bus = BusGia()
    PCA9685(bus, tan_so_hz=50.0).khoi_tao()

    assert bus.da_ghi[0] == (MODE1, [MODE1_SLEEP])
    assert bus.da_ghi[1] == (PRESCALE, [121])
    assert bus.da_ghi[2] == (MODE1, [MODE1_AI])
    assert bus.da_ghi[3] == (MODE1, [MODE1_AI | MODE1_RESTART])


# ---------- dat xung tung kenh ----------

def test_dat_xung_kenh_0_ghi_4_byte_dung_thanh_ghi():
    """ON = 0, OFF = so dem; 4 byte lien tiep tu LED0_ON_L."""
    bus = BusGia()
    PCA9685(bus, tan_so_hz=50.0).dat_xung(0, 1500)

    assert bus.da_ghi == [(LED0_ON_L, [0, 0, 307 & 0xFF, 307 >> 8])]


def test_dat_xung_kenh_3_dung_thanh_ghi_lech_12_byte():
    """Moi kenh chiem 4 thanh ghi -> kenh 3 bat dau o LED0_ON_L + 12."""
    bus = BusGia()
    PCA9685(bus, tan_so_hz=50.0).dat_xung(3, 1500)

    assert bus.da_ghi[0][0] == LED0_ON_L + 12


def test_dat_xung_kenh_ngoai_0_15_bi_tu_choi():
    bus = BusGia()
    pca = PCA9685(bus, tan_so_hz=50.0)
    with pytest.raises(ValueError):
        pca.dat_xung(16, 1500)
    with pytest.raises(ValueError):
        pca.dat_xung(-1, 1500)


def test_nha_kenh_bat_bit_tat_han_de_servo_mem_ra():
    """Bit 4 cua LED_OFF_H = "full off" -> ngung phat xung, servo khong con giu luc."""
    bus = BusGia()
    PCA9685(bus, tan_so_hz=50.0).nha(2)

    assert bus.da_ghi == [(LED0_ON_L + 8, [0, 0, 0, 0x10])]


def test_nha_het_nha_du_16_kenh():
    bus = BusGia()
    PCA9685(bus, tan_so_hz=50.0).nha_het()

    assert len(bus.da_ghi) == 16
    assert all(byte[3] == 0x10 for _, byte in bus.da_ghi)
