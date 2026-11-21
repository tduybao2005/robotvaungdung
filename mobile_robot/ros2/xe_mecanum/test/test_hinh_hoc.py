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
    # ong dong: tam (61.5, 39.75), ban kinh ngoai luc giac 5 / sqrt 3 = 2.887
    # - cach lidar (y toi 26.5): 39.75 - 2.887 - 26.5 = 10.363
    # - cach cung bo goc mica tren (tam cung (57.5, 35.75), r 10): 10 - 4 sqrt 2 - 2.887 = 1.456
    assert k == pytest.approx({'ke_cach_san': 9.0, 'motor_cach_san': 11.5, 'motor_cach_ke_ngang': 5.5,
                               'hai_motor_cach_nhau': 20.5, 'banh_cach_mica_y': 8.75,
                               'ong_dong_cach_lidar_y': 10.363, 'ong_dong_cach_mep_mica_tren': 1.456},
                              abs=1e-3)
    assert all(v > 0 for v in k.values())


def test_mica_tren_theo_kich_thuoc_md(ts):
    # 177 - 2 x 21 = 135; 128.5 - 2 x 18.5 = 91.5; mat tren = 49 + 47 = 96, day 5
    assert hh.kich_thuoc_mica_tren(ts) == pytest.approx((135.0, 91.5))
    assert hh.z_mica_tren(ts) == pytest.approx((91.0, 96.0))
    assert hh.goc_mica_tren(ts) == pytest.approx((0.0, 0.0, 96.0))


def test_ong_dong_o_4_goc_mica_tren_danh_so_nhu_banh(ts):
    assert hh.tam_ong_dong(ts) == {1: pytest.approx((61.5, 39.75)), 2: pytest.approx((61.5, -39.75)),
                                   3: pytest.approx((-61.5, -39.75)), 4: pytest.approx((-61.5, 39.75))}


def test_lidar_mep_truoc_trung_mep_truoc_mica_tren(ts):
    # user 20/10/2026: mep ngoai lidar dat o mep ngoai mica tren; giua theo y; ngoi tren mat mica tren
    x, y, z = hh.goc_lidar(ts)
    assert (x, y, z) == pytest.approx((41.0, 0.0, 96.0))
    assert x + ts['lidar']['doc_x'] / 2 == pytest.approx(hh.kich_thuoc_mica_tren(ts)[0] / 2)


def test_mat_quet_lidar_nam_tren_goc_lidar(ts):
    # khung lidar_quet (frame cua LaserScan) = goc lidar nang len cao_mat_quet; nam trong than lidar
    x, y, z = hh.goc_lidar(ts)
    assert hh.goc_mat_quet(ts) == pytest.approx((x, y, z + ts['lidar']['cao_mat_quet']))
    assert ts['lidar']['de_cao'] < ts['lidar']['cao_mat_quet'] < ts['lidar']['cao']


def test_quet_rplidar_c1_theo_datasheet(ts):
    # user 20/10/2026: lidar that la RPLIDAR C1 - 10 Hz, 5000 mau/s -> 500 diem / vong (0.72 do), tam 0.05 - 12 m
    q = hh.quet_lidar(ts)
    assert q['tan_so_hz'] == 10.0 and q['so_diem'] == 500
    assert (q['tam_gan_m'], q['tam_xa_m']) == pytest.approx((0.05, 12.0))
    assert q['goc_min'] == pytest.approx(-math.pi)
    assert q['goc_max'] - q['goc_min'] == pytest.approx(2 * math.pi * 499 / 500)    # khong trung tia -pi / pi
    assert 0 < q['nhieu_m'] < 0.05


def test_kiem_cheo_bat_lidar_lon_hon_mica_tren(ts):
    ts2 = copy.deepcopy(ts)
    ts2['lidar']['ngang_y'] = 95.0          # rong hon mica tren 91.5
    assert any('lidar' in s for s in hh.kiem_cheo(ts2))


def test_khoi_luong_xe_duoi_400g_cong_them_tang_tren(ts):
    than, banh = hh.khoi_luong_kg(ts)
    assert than + 4 * banh == pytest.approx(0.400)          # xe duoi giu nguyen (user uoc 13/10/2026)
    assert than == pytest.approx(0.300) and banh == pytest.approx(0.025)
    # user 20/10/2026: CONG THEM mica tren 73 + 4 ong dong x 6 + lidar 110 g
    assert hh.khoi_luong_tang_tren_kg(ts) == pytest.approx((0.073 + 4 * 0.006, 0.110))
    assert hh.tong_khoi_luong_kg(ts) == pytest.approx(0.607)


def test_hang_so_dong_hoc(ts):
    assert hh.ban_kinh_m(ts) == pytest.approx(0.024)
    assert hh.l_cong_w_m(ts) == pytest.approx(0.13425)



def test_thong_so_tim_duoc_khi_cai_khong_symlink(tmp_path):
    # goi gui thay build KHONG symlink (07/11/2026): module nam o install/<goi>/lib/pythonX/site-packages/xe_mecanum,
    # thong_so.yaml chi co o install/<goi>/share/xe_mecanum/config -> doi_xung chet vi khong thay file
    import importlib.util
    import os
    import shutil
    goc = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..')
    cai = tmp_path / 'install' / 'xe_mecanum'
    mod = cai / 'lib' / 'python3.12' / 'site-packages' / 'xe_mecanum'
    cfg = cai / 'share' / 'xe_mecanum' / 'config'
    mod.mkdir(parents=True)
    cfg.mkdir(parents=True)
    shutil.copy(os.path.join(goc, 'xe_mecanum', 'hinh_hoc.py'), mod)
    shutil.copy(os.path.join(goc, 'config', 'thong_so.yaml'), cfg)
    spec = importlib.util.spec_from_file_location('hinh_hoc_cai', str(mod / 'hinh_hoc.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    assert os.path.samefile(m.THONG_SO, cfg / 'thong_so.yaml')
    assert m.doc() == hh.doc()
