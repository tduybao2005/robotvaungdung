"""xem_3d.py: nap duoc projection 3d (ke ca may co 2 ban matplotlib), 2 khung 3D, duong xanh du diem, que tay = FK,
ve vet sau khi dung, chu khong de khung, luu PNG."""
import os
import subprocess
import sys

import matplotlib
import numpy as np
import pytest

matplotlib.use('Agg')
import dong_hoc_nguoc as dh  # noqa: E402
import xem_3d  # noqa: E402
from test_dong_hoc_nguoc import GazeboGia, ros  # noqa: E402,F401  (fixture ros dung lai)


@pytest.fixture(scope='module')
def cac_lenh():
    return dh.tinh_ca_chu()


@pytest.fixture
def xem(cac_lenh):
    x = xem_3d.Xem3D(cac_lenh)
    yield x
    x.dong()


def test_co_projection_3d():
    from matplotlib import projections
    assert projections.get_projection_class('3d').__name__ == 'Axes3D'


def test_import_khong_con_canh_bao_axes3d():
    """May co 2 ban matplotlib (apt 3.6 + pip 3.10): import xem_3d trong tien trinh MOI khong duoc in
    'Unable to import Axes3D' va phai tao duoc khung 3d."""
    r = subprocess.run([sys.executable, '-c', 'import xem_3d, matplotlib.pyplot as plt; '
                        'print(plt.figure().add_subplot(projection="3d").name)'],
                       cwd=os.path.dirname(os.path.abspath(__file__)), capture_output=True, text=True,
                       env={**os.environ, 'MPLBACKEND': 'Agg'}, timeout=60)
    assert r.returncode == 0 and r.stdout.strip() == '3d', r.stderr
    assert 'Unable to import Axes3D' not in r.stderr


def test_cho_khong_keo_cua_so_len_tren_cung():
    """Luc cho tay dung, cho() duoc goi ~50 lan/s. User 09/10: chuyen sang terminal thi cua so 3D lai nhay len tren
    cung - vi plt.pause -> show() -> raise_window keo cua so len MOI LAN. Chi duoc dua len 1 lan (lan hien dau).
    Thu tren Qt that (offscreen, khong hien len man hinh)."""
    pytest.importorskip('matplotlib.backends.backend_qtagg')
    ma = ('import xem_3d, dong_hoc_nguoc as dh, matplotlib.pyplot as plt\n'
          'from matplotlib.backends.backend_qt import FigureManagerQT\n'
          'dem = [0]\n'
          'goc = FigureManagerQT.show\n'
          'def show(self):\n'
          '    goc(self)\n'
          '    dem[0] += bool(plt.rcParams["figure.raise_window"])\n'
          'FigureManagerQT.show = show\n'
          'x = xem_3d.Xem3D(dh.tinh_ca_chu())\n'
          'for _ in range(10):\n'
          '    x.cho(0.02)\n'
          'print("tuong tac", x._tuong_tac, "raise", dem[0])\n'
          'x.dong()\n')
    r = subprocess.run([sys.executable, '-c', ma], cwd=os.path.dirname(os.path.abspath(__file__)),
                       capture_output=True, text=True, timeout=120,
                       env={**os.environ, 'MPLBACKEND': 'QtAgg', 'QT_QPA_PLATFORM': 'offscreen'})
    assert r.returncode == 0, r.stderr
    assert r.stdout.strip().splitlines()[-1] == 'tuong tac True raise 1'


def test_hai_khung_3d_va_duong_xanh_du_diem(xem, cac_lenh):
    assert xem.ax_tay.name == '3d' and xem.ax_chu.name == '3d'
    so = sum(len(l.duong()) for l in cac_lenh[1:])
    assert len(xem.X) == so
    x, y, z = xem.ax_chu.lines[0].get_data_3d()                 # net lien = cac diem z = 0
    assert np.nanmax(np.abs(z)) == 0.0 and np.isfinite(x).sum() == (np.abs(xem.X[:, 2]) <= 1e-9).sum()


def test_que_tay_la_goc_8_khung_fk(xem, cac_lenh):
    q = cac_lenh[15].Q[-1]
    xem.dat_tay(q)
    x, y, z = xem.l_tay.get_data_3d()
    G = np.array([K[:3, 3] for K in dh.khung_dh([*q, 0.0, 0.0])])
    assert np.allclose(np.column_stack([x, y, z]), G)
    assert np.allclose(np.ravel(xem.l_but.get_data_3d()), dh.diem_cuoi(q))


def test_ve_lenh_them_vet_do_va_chu(xem, cac_lenh):
    l = cac_lenh[15]
    D = l.duong()
    vet = np.column_stack([np.linspace(0, 1, len(D)), D + [0.0, 0.0, 0.001]])
    xem.ve_lenh(l, vet, 'lenh  15/125 ...', 'trang thai thu')
    x, y, z = xem.l_vet.get_data_3d()
    assert np.isfinite(x).sum() == len(xem_3d._loc(D))
    assert np.allclose(np.ravel(xem.l_dung.get_data_3d()), D[-1] + [0.0, 0.0, 0.001])
    assert xem.o_chu.get_text().startswith('lenh  15/125') and xem.trang_thai.get_text() == 'trang thai thu'
    xem.ve_lenh(cac_lenh[0], np.zeros((3, 4)), 'lenh 0', 'tt')    # lenh 0: khong them vet
    assert np.isfinite(xem.l_vet.get_data_3d()[0]).sum() == len(xem_3d._loc(D))


def test_loc_bo_mau_dung_yen():
    X = np.vstack([np.zeros((100, 3)), [[0.1, 0.0, 0.0]], np.tile([0.1, 0.0, 0.0], (50, 1))])
    assert len(xem_3d._loc(X)) == 3                              # dau, diem nhich 0.1 mm, cuoi


def test_chu_khong_de_khung(xem, cac_lenh):
    """o chu lenh vua chay (trai duoi), o chu diem bam (phai duoi, dai nhat = 2 lenh trung diem), dong trang thai
    (tren cung): khong de khung ve, khong de len nhau."""
    L = cac_lenh
    k = next(i for i in range(1, len(L)) if L[i].manh.pha == 'ha' and L[i].manh.vong == 3)
    xem.ve_lenh(L[15], None, dh.chu_lenh(L[15], np.array([[0.0, *L[15].P[-1]]]), (0.0012, 0.0034)), 'x')
    xem.fig.canvas.draw()
    assert xem.chon(*_pixel(xem, L[k].P[-1])).count('lenh ') == 2  # o chu diem bam o muc dai nhat
    r = xem.fig.canvas.get_renderer()
    o = xem.o_chu.get_window_extent(r)
    b = xem.o_bam.get_window_extent(r)
    tt = xem.trang_thai.get_window_extent(r)
    assert o.x1 <= b.x0 and b.x1 <= xem.fig.bbox.x1 and b.y0 >= 0
    for ax in (xem.ax_tay, xem.ax_chu):
        kh = ax.get_position().transformed(xem.fig.transFigure)
        assert o.y1 <= kh.y0 + 1 and b.y1 <= kh.y0 + 1 and tt.y0 >= kh.y1 - 1


# ---------------------------------------------------------------------------
#  Bam vao cham cuoi lenh o khung phai -> lenh thu may, toa do mong muon, /tcp_pose, goc khop gui Gazebo
# ---------------------------------------------------------------------------
def _pixel(xem, p):
    """Pixel man hinh cua diem 3D p tren khung phai, theo goc nhin hien tai."""
    from mpl_toolkits.mplot3d import proj3d
    x, y, _ = proj3d.proj_transform([p[0]], [p[1]], [p[2]], xem.ax_chu.get_proj())
    return xem.ax_chu.transData.transform([[x[0], y[0]]])[0]


def _su_kien(xem, x, y, nut=1):
    return type('SuKien', (), {'x': x, 'y': y, 'button': nut, 'inaxes': xem.ax_chu})()


def test_bam_trung_cham_hien_lenh_toa_do_va_goc_khop(xem, cac_lenh, capsys):
    l = cac_lenh[15]
    g = l.P[-1] + [-0.001, 0.0006, -0.001]                  # |e| = 0.00154 mm
    xem.ve_lenh(l, np.array([[0.0, *l.P_dau], [1.0, *g]]), 'chu', 'tt')
    xem.fig.canvas.draw()
    px, py = _pixel(xem, l.P[-1])
    chu = xem.chon(px + 3, py - 2)                               # lech 3.6 px van trung
    assert 'lenh  15/125' in chu and 'vong  2' in chu and 'viet' in chu
    assert '( 224.561,   27.227,   0.000)' in chu                # mong muon (khai bao)
    assert '( 224.560,   27.228,  -0.001)' in chu and 'sai so 0.0015 mm' in chu    # /tcp_pose doc ve
    assert '[  2.240,  46.732,  42.459,  61.808] do' in chu      # 4 goc khop gui vao Gazebo
    q = cac_lenh[15].Q[-1]
    assert ('[%s] rad' % ', '.join('%7.4f' % v for v in q)) in chu
    assert np.allclose(np.ravel(xem.l_chon.get_data_3d()), l.P[-1])
    assert xem.o_bam.get_text() == chu and chu in capsys.readouterr().out


def test_bam_diem_chua_chay_toi(xem, cac_lenh):
    xem.fig.canvas.draw()
    chu = xem.chon(*_pixel(xem, cac_lenh[50].P[-1]))
    assert 'lenh  50/125' in chu and 'chua chay toi' in chu and ' do' in chu and ' rad' in chu


def test_bam_diem_trung_nhieu_lenh_liet_ke_het(xem, cac_lenh):
    """Diem ha but cua vong = diem cuoi manh viet cuoi cung cua vong (vong kin) -> 2 lenh dung cung 1 cho."""
    L = cac_lenh
    k = next(i for i in range(1, len(L)) if L[i].manh.pha == 'ha' and L[i].manh.vong == 2)
    cung = [i for i in range(len(L)) if np.allclose(L[i].P[-1], L[k].P[-1])]
    assert len(cung) == 2 and cung[0] == k
    xem.fig.canvas.draw()
    chu = xem.chon(*_pixel(xem, L[k].P[-1]))
    for i in cung:
        assert 'lenh %3d/125' % i in chu


def test_bam_ra_ngoai_xoa_chon(xem, cac_lenh):
    xem.fig.canvas.draw()
    xem.chon(*_pixel(xem, cac_lenh[15].P[-1]))
    assert xem.chon(5.0, 5.0) == ''
    assert len(xem.l_chon.get_data_3d()[0]) == 0 and xem.o_bam.get_text() == xem_3d.HUONG_DAN_BAM


def test_keo_chuot_de_xoay_khong_tinh_la_bam(xem, cac_lenh):
    xem.fig.canvas.draw()
    px, py = _pixel(xem, cac_lenh[15].P[-1])
    xem._an_chuot(_su_kien(xem, px, py))
    xem._nha_chuot(_su_kien(xem, px + 12, py))                   # keo 12 px = xoay, khong phai bam
    assert xem.o_bam.get_text() == xem_3d.HUONG_DAN_BAM
    xem._an_chuot(_su_kien(xem, px, py))
    xem._nha_chuot(_su_kien(xem, px + 1, py + 1))                # nhich 1.4 px = bam
    assert 'lenh  15/125' in xem.o_bam.get_text()
    xem._an_chuot(_su_kien(xem, px, py, nut=3))                  # chuot phai (phong to): khong bam
    xem._nha_chuot(_su_kien(xem, px, py, nut=3))
    assert 'lenh  15/125' in xem.o_bam.get_text()


def test_luu_anh(xem, tmp_path):
    xem.ket_thuc(str(tmp_path / 'a.png'))
    assert os.path.getsize(tmp_path / 'a.png') > 50000


def test_vong_chinh_ve_luu_anh_qua_dds(ros, tmp_path):
    """dong_hoc_nguoc.py --ve --luu-anh voi 'Gazebo gia' qua DDS that: du 126 lenh, luu anh."""
    gia = GazeboGia(ros)
    try:
        assert dh.main(['--ve', '--luu-anh', str(tmp_path / 'a.png')]) == 0
    finally:
        gia.dong()
    assert len(gia.nhan) == 126 and os.path.getsize(tmp_path / 'a.png') > 50000
