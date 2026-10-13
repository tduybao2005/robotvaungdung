"""Hinh hoc xe tu thong_so.yaml - khong can build:
    cd mobile_robot/ros2/xe_mecanum && python3 -m pytest test/test_hinh_hoc.py -v"""
import copy
import math

import pytest

from xe_mecanum import hinh_hoc as hh


@pytest.fixture
def ts():
    return hh.doc()


def _cach_tam(x, y, tx, ty):
    """Khoang cach tu tam xe toi duong thang qua (x, y) huong don vi (tx, ty)."""
    return abs(x * ty - y * tx)


def test_so_do_kich_thuoc_md_khop_nhau(ts):
    assert hh.kiem_cheo(ts) == []


def test_kiem_cheo_bat_so_sua_le(ts):
    ts2 = copy.deepcopy(ts)
    ts2['mica']['ngang_y'] = 130.0          # sua mica ma quen tong 195
    assert any('ngang_ngoai_banh_y' in s for s in hh.kiem_cheo(ts2))


def test_kiem_cheo_bat_loai_banh_sai(ts):
    ts2 = copy.deepcopy(ts)
    ts2['loai_banh'][2] = 'B'               # banh 3 khac banh 1
    assert any('loai_banh' in s for s in hh.kiem_cheo(ts2))


def test_tam_banh_theo_kich_thuoc_md(ts):
    # x = 50/2 + 48/2 = 49; y = 128.5/2 + 8.75 + 24.5/2 = 85.25; z = ban kinh 24
    assert hh.tam_banh(ts, 1) == pytest.approx((49.0, 85.25, 24.0))
    assert hh.tam_banh(ts, 2) == pytest.approx((49.0, -85.25, 24.0))
    assert hh.tam_banh(ts, 3) == pytest.approx((-49.0, -85.25, 24.0))
    assert hh.tam_banh(ts, 4) == pytest.approx((-49.0, 85.25, 24.0))


def test_truc_khop_chi_ra_ngoai_nen_duong_la_nguoc_kim_dong_ho(ts):
    for so in hh.BANH:
        truc, y = hh.truc_khop(so), hh.tam_banh(ts, so)[1]
        assert truc[0] == 0 and truc[2] == 0 and truc[1] * y > 0, so


def test_loai_banh_mac_dinh(ts):
    assert [hh.loai(ts, so) for so in hh.BANH] == ['A', 'B', 'A', 'B']


def test_fdir1_doc_theo_con_lan_cham_san():
    # con lan lan tu do VUONG GOC truc cua no -> huong co ma sat (fdir1) = truc con lan cham san
    for loai in 'AB':
        d, f = hh.huong_con_lan_cham_san(loai), hh.fdir1(loai)
        assert abs(d[0] * f[1] - d[1] * f[0]) < 1e-12 and d[2] == 0 and f[2] == 0
    # = banh truoc-trai / truoc-phai cua gz-sim8/worlds/mecanum_drive.sdf
    assert hh.fdir1('A') == (1.0, -1.0, 0.0)
    assert hh.fdir1('B') == (1.0, 1.0, 0.0)


def test_nhin_tu_tren_con_lan_dinh_tao_chu_X(ts):
    # con lan o dinh = con lan cham san quay 180 do quanh truc banh (y): (dx, dy) -> (-dx, dy).
    # Chu X: duong truc con lan dinh di GAN tam xe hon duong truc con lan cham san.
    for so in hh.BANH:
        x, y, _ = hh.tam_banh(ts, so)
        dx, dy, _ = hh.huong_con_lan_cham_san(hh.loai(ts, so))
        assert _cach_tam(x, y, -dx, dy) < _cach_tam(x, y, dx, dy), so
        # canh tay don cua luc ma sat = (l_x + l_y) / sqrt 2 -> he so quay l_x + l_y = 134.25 mm
        assert _cach_tam(x, y, dx, dy) == pytest.approx((abs(x) + abs(y)) / math.sqrt(2))


def test_con_lan_0_cham_san_va_deu_quanh_truc(ts):
    rc = 24.0 - 4.5
    for loai in 'AB':
        cl = hh.con_lan(ts, loai)
        assert len(cl) == ts['banh']['so_con_lan']
        tam0, huong0 = cl[0]
        assert tam0 == pytest.approx((0.0, 0.0, -rc), abs=1e-9)
        assert huong0 == pytest.approx(hh.huong_con_lan_cham_san(loai))
        for tam, huong in cl:
            assert math.hypot(tam[0], tam[2]) == pytest.approx(rc)
            assert tam[1] == pytest.approx(0.0, abs=1e-9)
            assert math.hypot(*huong) == pytest.approx(1.0)
            # truc con lan nam trong mat tiep tuyen: vuong goc ban kinh
            assert huong[0] * tam[0] + huong[2] * tam[2] == pytest.approx(0.0, abs=1e-9)


def test_khe_ho_duong(ts):
    k = hh.khe_ho(ts)
    assert k == pytest.approx({'ke_cach_san': 9.0, 'motor_cach_san': 11.5, 'motor_cach_ke_ngang': 5.5,
                               'hai_motor_cach_nhau': 20.5, 'banh_cach_mica_y': 8.75})
    assert all(v > 0 for v in k.values())


def test_khoi_luong_tong_400g(ts):
    than, banh = hh.khoi_luong_kg(ts)
    assert than + 4 * banh == pytest.approx(0.400)
    assert than == pytest.approx(0.300) and banh == pytest.approx(0.025)


def test_hang_so_dong_hoc(ts):
    assert hh.ban_kinh_m(ts) == pytest.approx(0.024)
    assert hh.l_cong_w_m(ts) == pytest.approx(0.13425)
