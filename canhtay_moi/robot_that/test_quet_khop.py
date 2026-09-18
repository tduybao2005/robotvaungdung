"""Test quet_khop.py - phan logic thuan, khong dung toi phan cung that."""
import pytest

import pca9685 as p
import quet_khop as qk


class BusGia:
    """Bus gia: nho lai 4 byte moi kenh, tra loi doc_byte nhu chip that."""

    def __init__(self):
        self.o = {}
        self.o[p.MODE1] = p.MODE1_AI
        self.o[p.PRESCALE] = p.tinh_prescale(50.0)
        self.lich_su = []

    def doc_byte(self, tg):
        return self.o.get(tg, 0)

    def ghi(self, tg, *b):
        for i, x in enumerate(b):
            self.o[tg + i] = x
        if len(b) == 4:
            self.lich_su.append(b[2] | ((b[3] & 0x0F) << 8))


def _pca(bus):
    c = p.PCA9685(bus, tan_so_hz=50.0)
    c.tan_so_hz = p.tan_so_thuc(bus.doc_byte(p.PRESCALE))
    return c


def test_doc_xung_tra_ve_dung_cai_vua_ghi():
    bus = BusGia(); pca = _pca(bus)
    pca.dat_xung(1, 1500)
    assert abs(qk.doc_xung(bus, 1, pca.tan_so_hz) - 1500) < 5


def test_doc_xung_bao_None_khi_kenh_tat_han():
    bus = BusGia(); pca = _pca(bus)
    pca.nha(1)
    assert qk.doc_xung(bus, 1, pca.tan_so_hz) is None


def test_bo_dan_khong_nhay_cai_ma_di_tung_buoc():
    bus = BusGia(); pca = _pca(bus)
    qk.bo_dan(pca, bus, 1, 1200, 2000, buoc=100, nghi=0)
    us = [p.dem_sang_xung(d, pca.tan_so_hz) for d in bus.lich_su]
    assert len(us) == 8, us
    assert abs(us[-1] - 2000) < 5
    assert all(b - a < 110 for a, b in zip(us, us[1:])), us


def test_bo_dan_di_duoc_ca_chieu_giam():
    bus = BusGia(); pca = _pca(bus)
    qk.bo_dan(pca, bus, 1, 2000, 1200, buoc=100, nghi=0)
    us = [p.dem_sang_xung(d, pca.tan_so_hz) for d in bus.lich_su]
    assert abs(us[-1] - 1200) < 5
    assert all(a - b < 110 for a, b in zip(us, us[1:])), us


def test_bo_dan_tu_kenh_dang_tat_thi_dat_thang():
    bus = BusGia(); pca = _pca(bus)
    qk.bo_dan(pca, bus, 1, None, 1700, nghi=0)
    assert len(bus.lich_su) == 1
    assert abs(p.dem_sang_xung(bus.lich_su[0], pca.tan_so_hz) - 1700) < 5


@pytest.mark.parametrize('argv', [
    ['2', '400', '2000'],       # dau duoi 500
    ['2', '1200', '2600'],      # cuoi tren 2500
    ['2', '1200', '2000', '--buoc', '0'],
])
def test_tu_choi_tham_so_ngoai_khoang(argv):
    with pytest.raises(SystemExit):
        qk.main(argv)


def test_moi_khop_mot_kenh_rieng():
    assert sorted(qk.KHOP_KENH) == [1, 2, 3, 4, 5, 6]
    assert len(set(qk.KHOP_KENH.values())) == 6
