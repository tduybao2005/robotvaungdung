"""chon_diem: cua so matplotlib ve ban do (anh xam nhu RViz, truc m), bam chuot trai ra (x, y) tren he ban do;
bam giu roi keo ve mot huong (nhu 2D Goal Pose cua RViz, user 10/11/2026) ra them theta.
Phai chay voi matplotlib 3.6 (ban apt tren may thay)."""
import math
import os
import types

import matplotlib
matplotlib.use('Agg')
import numpy as np                      # noqa: E402
import pytest                           # noqa: E402

from xe_mecanum import chon_diem        # noqa: E402
from xe_mecanum.tu_dinh_vi import doc_ban_do_yaml    # noqa: E402


def _share():
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')


def test_pham_vi_theo_goc_va_do_phan_giai():
    luoi = np.zeros((40, 60), dtype=np.int8)
    assert chon_diem.pham_vi(luoi, 0.05, (-2.274, -1.9)) == pytest.approx((-2.274, 0.726, -1.9, 0.1))


def test_mo_ta_diem_tung_loai_o():
    luoi = np.zeros((4, 4), dtype=np.int8)
    luoi[0, 1] = 100
    luoi[0, 2] = -1
    assert chon_diem.mo_ta_diem(luoi, 1.0, (0, 0), 0.5, 0.5) == 'x = 0.500 m, y = 0.500 m (ô trống)'
    assert chon_diem.mo_ta_diem(luoi, 1.0, (0, 0), 1.5, 0.5).endswith('(vật cản)')
    assert chon_diem.mo_ta_diem(luoi, 1.0, (0, 0), 2.5, 0.5).endswith('(chưa quét)')
    assert chon_diem.mo_ta_diem(luoi, 1.0, (0, 0), 9.0, 0.5).endswith('(ngoài bản đồ)')
    assert chon_diem.mo_ta_diem(luoi, 1.0, (0, 0), 0.5, -0.5).endswith('(ngoài bản đồ)')


def test_mo_ta_diem_co_theta():
    luoi = np.zeros((4, 4), dtype=np.int8)
    assert chon_diem.mo_ta_diem(luoi, 1.0, (0, 0), 0.5, 0.5, math.pi / 2) == \
        'x = 0.500 m, y = 0.500 m, theta = 1.571 rad (90.0°) (ô trống)'
    assert 'theta = -1.571 rad (-90.0°)' in chu_theta(-math.pi / 2)
    assert 'theta = 3.142 rad (180.0°)' in chu_theta(math.pi)


def chu_theta(t):
    return chon_diem.mo_ta_diem(np.zeros((4, 4), dtype=np.int8), 1.0, (0, 0), 0.5, 0.5, t)


def _su_kien(ax, x, y, nut=1):
    return types.SimpleNamespace(inaxes=ax if x is not None else None, button=nut, xdata=x, ydata=y)


def _chu(ax, co_san):
    return [t.get_text() for t in ax.texts[co_san:]]


def test_bam_chuot_hien_toa_do_dung_he_ban_do():
    fig, ax, chuot = chon_diem.ve(os.path.join(_share(), 'ban_do', 'phong_lop.yaml'))
    chuot.bam(_su_kien(ax, 0.3, -0.2))
    assert any('x = 0.300 m, y = -0.200 m' in t.get_text() for t in ax.texts)


def test_bam_lan_hai_thay_diem_cu():
    fig, ax, chuot = chon_diem.ve(os.path.join(_share(), 'ban_do', 'phong_lop.yaml'))
    co_san = len(ax.texts)
    chuot.bam(_su_kien(ax, 0.3, -0.2))
    chuot.tha(_su_kien(ax, 0.3, -0.2))
    chuot.bam(_su_kien(ax, 0.5, 0.1))
    chuot.tha(_su_kien(ax, 0.5, 0.1))
    chuot.bam(_su_kien(ax, 0.9, 0.9, nut=3))                 # chuot phai: bo qua
    chuot.bam(_su_kien(ax, None, None))                      # ngoai truc: bo qua
    chu = _chu(ax, co_san)
    assert len(chu) == 1 and 'x = 0.500 m, y = 0.100 m' in chu[0]


def test_keo_chuot_ra_theta_nhu_2d_goal_pose(capsys):
    fig, ax, chuot = chon_diem.ve(os.path.join(_share(), 'ban_do', 'phong_lop.yaml'))
    co_san = len(ax.texts)
    chuot.bam(_su_kien(ax, 0.3, -0.2))
    chuot.keo(_su_kien(ax, 0.3, 0.8))                         # keo len (+y): 90 do
    assert any('theta = 1.571 rad (90.0°)' in c for c in _chu(ax, co_san))
    chuot.keo(_su_kien(ax, -0.7, -0.2))                       # keo sang trai (-x): 180 do
    assert any('theta = 3.142 rad (180.0°)' in c for c in _chu(ax, co_san))
    chuot.keo(_su_kien(ax, None, None))                       # ra ngoai truc: giu huong cu
    chuot.tha(_su_kien(ax, None, None))                       # tha ngoai truc: van chot
    ra = capsys.readouterr().out.strip().splitlines()
    assert len(ra) == 1 and ra[0].startswith('x = 0.300 m, y = -0.200 m, theta = 3.142 rad (180.0°) (')
    assert len(_chu(ax, co_san)) == 2                        # chu + mui ten huong
    chuot.keo(_su_kien(ax, 0.3, -1.2))                        # da tha: keo khong doi gi
    assert any('theta = 3.142 rad' in c for c in _chu(ax, co_san))
    chuot.bam(_su_kien(ax, 0.5, 0.1))                         # bam moi: xoa chu + mui ten cu
    assert len(_chu(ax, co_san)) == 1 and 'theta' not in _chu(ax, co_san)[0]


def test_bam_tha_tai_cho_hoac_keo_ngan_chi_ra_x_y(capsys):
    fig, ax, chuot = chon_diem.ve(os.path.join(_share(), 'ban_do', 'phong_lop.yaml'))
    co_san = len(ax.texts)
    chuot.tha(_su_kien(ax, 0.3, -0.2))                        # chua bam: khong in gi
    chuot.keo(_su_kien(ax, 0.3, -0.2))
    assert capsys.readouterr().out == '' and _chu(ax, co_san) == []
    chuot.bam(_su_kien(ax, 0.3, -0.2))
    chuot.keo(_su_kien(ax, 0.32, -0.19))                      # rung tay < 1 o (5 cm): khong tinh huong
    chuot.tha(_su_kien(ax, 0.32, -0.19))
    ra = capsys.readouterr().out.strip().splitlines()
    assert len(ra) == 1 and ra[0].startswith('x = 0.300 m, y = -0.200 m (') and 'theta' not in ra[0]


def test_anh_dung_huong_va_pham_vi_nhu_rviz():
    # o (hang, cot) cua luoi (hang 0 = y nho nhat) phai nam dung cho (x, y) tren truc: so diem anh voi o_di_duoc
    f = os.path.join(_share(), 'ban_do', 'phong_lop.yaml')
    luoi, res, goc = doc_ban_do_yaml(f)
    fig, ax, _ = chon_diem.ve(f)
    anh = ax.images[0]
    assert tuple(anh.get_extent()) == pytest.approx(chon_diem.pham_vi(luoi, res, goc))
    a = np.asarray(anh.get_array())
    h, c = np.argwhere(luoi == 100)[0]
    assert a[luoi.shape[0] - 1 - h, c] == 0                  # vat can: den, anh lat doc (origin upper)
    h, c = np.argwhere(luoi == 0)[0]
    assert a[luoi.shape[0] - 1 - h, c] == 254
    assert ax.get_title() == 'phong_lop'


def test_dang_zoom_thi_bam_khong_dat_diem():
    fig, ax, chuot = chon_diem.ve(os.path.join(_share(), 'ban_do', 'phong_lop.yaml'))
    co_san = len(ax.texts)
    fig.canvas.toolbar = types.SimpleNamespace(mode='zoom rect')       # nhu _Mode.ZOOM (str(mode) = 'zoom rect')
    chuot.bam(_su_kien(ax, 0.3, -0.2))
    chuot.keo(_su_kien(ax, 0.3, 0.8))                                  # keo khung zoom: khong ve mui ten
    chuot.tha(_su_kien(ax, 0.3, 0.8))
    assert len(ax.texts) == co_san
    fig.canvas.toolbar = None                                         # Agg: khong co thanh cong cu
    chuot.bam(_su_kien(ax, 0.3, -0.2))
    assert len(ax.texts) == co_san + 1
