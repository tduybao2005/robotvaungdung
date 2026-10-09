"""xem_sai_so.py: hinh hoc doan thang, ghi mau Gazebo (loc, di toi diem dau / theo quy dao, viet xong),
nghe /tcp_pose that qua DDS, cua so matplotlib (2 mau, duong XANH tu phuong trinh manh, bam chuot -> doan
A->B + goc / van toc khop + phuong trinh manh + sai so toi duong cong)."""
import re
import time

import matplotlib
matplotlib.use('Agg')                                  # test khong can man hinh

import numpy as np
import pytest

import dong_hoc_nguoc as dh
import xem_sai_so as xs


def _duong_thu():
    """Quy dao nho dung kieu duong_but: nhac but (0,0,15) -> ha -> viet toi (10,0,0) -> nhac -> di toi
    (20,0,15) -> ha -> viet toi (20,10,0) -> nhac. 35 diem. Q gia = [i, 2i, 3i, 4i] do (de doc)."""
    P = [[0.0, 0.0, 15.0]]

    def toi(x, y, z, n):
        a = np.array(P[-1])
        for k in range(1, n + 1):
            P.append(list(a + (np.array([x, y, z], float) - a) * k / n))

    toi(0, 0, 0, 3); toi(10, 0, 0, 10); toi(10, 0, 15, 3); toi(20, 0, 15, 2)
    toi(20, 0, 0, 3); toi(20, 10, 0, 10); toi(20, 10, 15, 3)
    P = np.array(P)
    t = np.arange(len(P), dtype=float)
    Q = np.radians(np.column_stack([np.arange(len(P)) * k for k in (1.0, 2.0, 3.0, 4.0)]))
    return P, t, Q


def _qd_thu():
    """_duong_thu thanh QuyDao: moi doan P[j] -> P[j+1] la 1 manh thang (vong / pha theo z nhu duong_but),
    van toc khop gia [10, 20, 30, 40] do/s moi nut."""
    P, t, Q = _duong_thu()
    manh, vong = [], 1
    for a, b in zip(P[:-1], P[1:]):
        pha = (dh.PHA_HA if b[2] < a[2] else dh.PHA_NHAC if b[2] > a[2] else
               dh.PHA_VIET if b[2] == dh.Z_VIET else dh.PHA_DI)
        vong += bool(manh) and manh[-1].pha == dh.PHA_NHAC and pha != dh.PHA_NHAC
        manh.append(dh.Manh([a, b], vong, pha, 1.0, True, True))
    N = len(P)
    return dh.QuyDao(P, t, Q, np.tile(np.radians([10.0, 20.0, 30.0, 40.0]), (N, 1)), manh, np.arange(N - 1),
                     np.tile([0.0, 1.0], (N - 1, 1)))


C_CONG = np.array([[0.0, 0.0, 0.0], [5.0, 10.0, 0.0], [10.0, 0.0, 0.0]])   # parabol, dinh (5, 5); R(s=0.25) = 7.07 mm


def _qd_cong():
    """1 manh CONG bac 2 (C_CONG, dai 14.79 mm) chia 2 doan s = 0 -> 0.5 -> 1: 3 nut (0,0), (5,5), (10,0) -
    day cung 2 nut cach duong cong toi ~1.25 mm, de thay ro duong XANH ve tu phuong trinh chu khong noi nut."""
    m = dh.Manh(C_CONG, 1, dh.PHA_VIET, dh.V_VIET, True, True)
    P = m.diem([0.0, 0.5, 1.0])
    Q = np.radians([[1.0, 2.0, 3.0, 4.0], [2.0, 4.0, 6.0, 8.0], [3.0, 6.0, 9.0, 12.0]])
    Qd = np.radians([[0.0] * 4, [5.0, 6.0, 7.0, 8.0], [0.0] * 4])
    return dh.QuyDao(P, [0.0, 1.0, 2.0], Q, Qd, [m], [0, 0], [(0.0, 0.5), (0.5, 1.0)])


# ---- PHAN 1: hinh hoc ----
def test_chieu_doan_va_doan_suy_bien():
    A = np.array([[0.0, 0.0], [5.0, 5.0]])
    B = np.array([[10.0, 0.0], [5.0, 5.0]])            # doan 2 suy bien A = B (ha but thang dung nhin tu tren)
    d, u, C = xs._chieu(np.array([[3.0, 4.0], [12.0, 0.0], [5.0, 6.0]]), A, B)
    assert np.allclose(d[:, 0], [4.0, 2.0, 6.0]) and np.allclose(u[:, 0], [0.3, 1.0, 0.5])
    assert np.allclose(d[:, 1], [np.hypot(2, 1), np.hypot(7, 5), 1.0]) and np.all(np.isfinite(C))
    assert np.allclose(u[:, 1], 0.0)


def test_doan_gan_nhat_3d_tach_ha_but_khoi_net_viet():
    qd = _qd_thu()
    P, (_, pha) = qd.P, qd.nhan()
    j, _, _, d = xs.doan_gan_nhat([0.0, 0.0, 2.0], P)   # cung xy dau net viet nhung dang ha but
    assert pha[j + 1] == dh.PHA_HA and d == pytest.approx(0.0, abs=1e-9)
    j, _, c, d = xs.doan_gan_nhat([5.0, 0.3, 0.0], P)   # lech 0.3 mm theo y o giua net viet 1
    assert pha[j + 1] == dh.PHA_VIET and d == pytest.approx(0.3) and np.allclose(c, [5.0, 0.0, 0.0])
    X = np.array([[5.0, 0.3, 0.0], [20.0, 5.0, -0.2], [0.0, 0.0, 15.0]])
    assert np.allclose(xs.kc_toi_duong(X, P), [0.3, 0.2, 0.0])
    assert np.allclose(xs.kc_toi_duong(X, P, khoi=1), [0.3, 0.2, 0.0])    # chia khoi khong doi ket qua
    assert xs.kc_toi_duong(np.empty((0, 3)), P).shape == (0,)


def test_tach_cham_net_lien_va_doan_chuyen_tiep():
    X = np.array([[0, 0, 15], [1, 0, 8], [2, 0, 0], [3, 0, 0], [4, 0, 0], [5, 0, 9]], float)
    (xc, _), (xn, _) = xs.tach_cham(X, X[:, 2] < 5)
    assert np.isnan(xc).tolist() == [True, True, False, False, False, True]    # net lien: doan 2-3, 3-4
    assert np.isnan(xn).tolist() == [False, False, False, True, False, False]  # net dut: 0-1, 1-2, 4-5


# ---- PHAN 2: ghi mau ----
def test_ghi_mau_truoc_theo_loc_va_xong():
    P, _, _ = _duong_thu()                               # P[0] = (0,0,15), P[-1] = (20,10,15)
    g = xs.GhiMau(P)
    assert g.them((50.0, 50.0, 50.0), 0.0) and g.them((10.0, 10.0, 30.0), 0.1)   # di tu tu the cu toi
    assert not g.them((10.0, 10.0, 30.01), 0.2)          # cach mau truoc < 0.05 mm: bo
    assert g.them((0.0, 0.0, 16.0), 0.3)                 # cach P[0] 1 mm: van dang TOI P[0] -> 'truoc'
    assert g.them((0.0, 0.0, 15.2), 0.35)                # gan P[0] nhat (0.2 mm) -> van 'truoc'
    assert g.them((0.0, 0.0, 14.0), 0.4)                 # xa P[0] dan = da qua P[0] -> bat dau 'theo'
    assert g.them((0.0, 0.0, 10.0), 0.5)
    d = g.lay()
    assert d['truoc'].shape == (4, 3) and not d['xong']
    assert np.allclose(d['theo'], [[0.0, 0.0, 14.0], [0.0, 0.0, 10.0]])   # ca 2 nam tren P[0] -> P[3]
    assert np.allclose(d['hien_tai'], [0.0, 0.0, 10.0])
    g.them(tuple(P[-1]), 10.0)                           # toi diem cuoi
    assert not g.them(tuple(P[-1] + [0.01, 0.0, 0.0]), 10.5)   # dung yen: mau bi loc nhung van dem gio
    g.them(tuple(P[-1] + [0.5, 0.0, 0.0]), 11.0)
    assert not g.lay()['xong']                           # moi 1 s
    g.them(tuple(P[-1]), 12.1)
    assert g.lay()['xong']                               # gan P[-1] lien >= 2 s


@pytest.fixture
def ros():
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.try_shutdown()


def test_ghi_tcp_nghe_tcp_pose_that_chi_khung_base_link(ros):
    from geometry_msgs.msg import PointStamped
    P, _, _ = _duong_thu()
    g = xs.GhiMau(P)
    tcp = xs.GhiTcp(g)
    phat = ros.create_node('phat_tcp_thu')
    pub = phat.create_publisher(PointStamped, '/tcp_pose', 10)
    try:
        het = time.monotonic() + 5.0
        while pub.get_subscription_count() == 0 and time.monotonic() < het:
            time.sleep(0.05)
        for khung, z in (('khac', 0.5), ('base_link', 0.015), ('base_link', 0.010)):   # met
            m = PointStamped()
            m.header.frame_id = khung
            m.point.z = z
            pub.publish(m)
            time.sleep(0.1)
        het = time.monotonic() + 3.0
        while len(g.lay()['theo']) < 1 and time.monotonic() < het:
            time.sleep(0.05)
        d = g.lay()                                      # 'khac' bo; (0,0,15) = P[0] -> 'truoc'; roi P[0] -> 'theo'
        assert np.allclose(d['truoc'], [[0.0, 0.0, 15.0]]) and np.allclose(d['theo'], [[0.0, 0.0, 10.0]])
    finally:
        tcp.dong()
        phat.destroy_node()


# ---- PHAN 3: cua so (backend Agg) ----
def test_chu_trang_thai_theo_tung_giai_doan():
    rong = np.empty((0, 3))
    d = {'truoc': rong, 'theo': rong, 'hien_tai': None, 'xong': False}
    assert '--chi-tinh' in xs.chu_trang_thai(d, np.empty(0), False)
    assert 'Chưa nhận /tcp_pose' in xs.chu_trang_thai(d, np.empty(0), True)
    d['hien_tai'] = np.zeros(3)
    assert 'tư thế cũ' in xs.chu_trang_thai(d, np.empty(0), True)
    d['theo'] = np.array([[0.0, 0.0, 15.0], [0.0, 0.0, 0.0]])
    s = np.array([0.1, 0.25])
    c = xs.chu_trang_thai(d, s, True)
    assert 'đang viết' in c and '2 mẫu' in c and 'TB 0.175 mm' in c and 'lớn nhất 0.250 mm' in c
    assert 'z < 5 mm: lớn nhất 0.250 mm' in c
    d['xong'] = True
    assert 'ĐÃ VIẾT XONG' in xs.chu_trang_thai(d, s, True)


@pytest.fixture
def xem():
    x = xs.XemSaiSo(_qd_thu(), ros=False)
    x.cap_nhat()
    x.fig.canvas.draw()                                  # chot khung (aspect) truoc khi doi mm -> pixel
    yield x
    x.dong()


def _px(x, xy):
    return x.ax.transData.transform([xy])[0]


def _gazebo_lech(x):
    """Mau Gazebo gia: dung o P[0] ('truoc'), roi chay doc net viet 1 lech +0.3 mm theo y, z = 0.1 mm ('theo')."""
    x.ghi.them((0.0, 0.0, 15.0), 0.0)
    for k, xx in enumerate(np.arange(0.0, 10.01, 0.1)):
        x.ghi.them((xx, 0.3, 0.1), 1.0 + k * 0.01)
    x.cap_nhat()
    x.fig.canvas.draw()


def test_bam_duong_mong_muon_hien_A_B_va_goc_khop(xem):
    chu = xem.chon(*_px(xem, (5.5, 0.0)))               # giua doan diem 8 (x=5) -> 9 (x=6) cua net viet 1
    assert 'Đoạn #9: điểm 8 → 9' in chu and 'vòng 1' in chu and 'viết' in chu
    assert 'A = (   5.000,    0.000,    0.000) mm' in chu and 'B = (   6.000,    0.000,    0.000) mm' in chu
    assert 'q_A = [   8.00,   16.00,   24.00,   32.00] độ' in chu
    assert 'q_B = [   9.00,   18.00,   27.00,   36.00] độ' in chu
    assert 'Δq = [  +1.00,   +2.00,   +3.00,   +4.00] độ' in chu
    assert 'Điểm bấm trên đường mong muốn = (5.500, 0.000, 0.000) mm   (s = 0.500)' in chu
    assert 'ω_A = [  10.00,   20.00,   30.00,   40.00] độ/s' in chu
    assert ('Mảnh #9 (đoạn thẳng, dài 1.00 mm; đoạn này s = 0.000 → 1.000): C(s) = (1 − s)·P₀ + s·P₁\n'
            '  P₀ = (5.000, 0.000, 0.000)   P₁ = (6.000, 0.000, 0.000)') in chu
    assert np.allclose(xem.l_ab.get_xdata(), [5.0, 6.0]) and xem.o_chu.get_text() == chu
    assert xem.chon(*_px(xem, (5.5, 6.0))) == '' and not xem.l_bam.get_xdata()   # bam cho trong: xoa danh dau


def test_bam_mau_gazebo_hien_sai_so_va_doan_gan_nhat(xem):
    _gazebo_lech(xem)
    chu = xem.chon(*_px(xem, (5.0, 0.3)))               # bam dung 1 mau DO
    assert 'Gazebo (mẫu bấm) = (5.000, 0.300, 0.100) mm' in chu
    assert 'điểm gần nhất trên đường mong muốn = (5.000, 0.000, 0.000) mm' in chu
    assert 'sai số = %.3f mm' % np.hypot(0.3, 0.1) in chu and 'dy +0.300' in chu and 'dz +0.100' in chu
    assert 'viết' in chu and 'q_A = [' in chu            # kem doan A -> B XANH gan nhat + goc khop
    assert np.allclose(xem.l_loi.get_ydata(), [0.3, 0.0])     # vecto sai so ve tu mau DO toi duong XANH


def test_an_mau_thi_khong_bam_trung(xem):
    _gazebo_lech(xem)
    xem.nut.set_active(1)                                # bo tick "Gazebo (do)"
    assert not xem.l_g_viet.get_visible() and xem.l_m_viet.get_visible()
    chu = xem.chon(*_px(xem, (5.5, 0.0)))
    assert 'Gazebo' not in chu and 'Đoạn #9' in chu
    xem.nut.set_active(0)                                # bo tick ca "Mong muon (xanh)"
    assert xem.chon(*_px(xem, (5.5, 0.0))) == ''


def test_bam_chuot_that_qua_su_kien_matplotlib(xem):
    from matplotlib.backend_bases import MouseEvent
    px, py = _px(xem, (5.5, 0.0))
    xem.fig.canvas.callbacks.process('button_press_event',
                                     MouseEvent('button_press_event', xem.fig.canvas, px, py, button=3))
    assert xem.o_chu.get_text() == xs.HUONG_DAN          # chuot phai: bo qua
    xem.fig.canvas.callbacks.process('button_press_event',
                                     MouseEvent('button_press_event', xem.fig.canvas, px, py, button=1))
    assert 'Đoạn #9' in xem.o_chu.get_text()


def test_cap_nhat_chi_tinh_sai_so_cho_mau_moi(xem, monkeypatch):
    goi, that = [], xs.kc_toi_duong
    monkeypatch.setattr(xs, 'kc_toi_duong', lambda X, P: goi.append(len(X)) or that(X, P))
    xem.ghi.them((0.0, 0.0, 15.0), 0.0)                  # dung o P[0] -> 'truoc'; mau sau roi P[0] -> 'theo'
    for xx in np.arange(0.0, 5.01, 0.5):
        xem.ghi.them((xx, 0.0, 0.0), 1.0)
    xem.cap_nhat()
    for xx in np.arange(5.5, 10.01, 0.5):
        xem.ghi.them((xx, 0.0, 0.0), 2.0)
    xem.cap_nhat()
    xem.cap_nhat()                                       # khong co mau moi -> khong tinh lai
    assert goi == [11, 10] and len(xem.sai_so) == 21 and xem.sai_so.max() < 1e-9
    assert np.count_nonzero(~np.isnan(xem.l_g_viet.get_xdata())) == 21   # 21 mau z < 5 mm tren net DO


def test_chay_chi_tinh_luu_anh(tmp_path):
    f = tmp_path / 'mong_muon.png'
    assert xs.chay(_qd_thu(), ros=False, luu_anh=str(f)) == 0
    assert f.stat().st_size > 10000


# ---- duong cong (cach 1): XANH ve tu phuong trinh, bam -> phuong trinh manh + s ----
@pytest.fixture
def xem_cong():
    x = xs.XemSaiSo(_qd_cong(), ros=False)
    x.cap_nhat()
    x.fig.canvas.draw()
    yield x
    x.dong()


def test_duong_xanh_ve_tu_phuong_trinh_va_cham_nut(xem_cong):
    x, y = xem_cong.l_m_viet.get_xdata(), xem_cong.l_m_viet.get_ydata()
    assert np.count_nonzero(~np.isnan(x)) > 50                  # day (<= 0.25 mm), khong phai 3 nut
    assert np.max(y) == pytest.approx(5.0, abs=1e-3)            # qua dinh parabol (5, 5)
    D = np.column_stack([x, y, np.zeros(len(x))])
    assert dh.chieu_len_doan(dh.bezier(C_CONG, [0.25]), D[:-1], D[1:])[0].min() < 0.003   # sat C(0.25)
    assert np.allclose(xem_cong.l_nut.get_xdata(), [0.0, 5.0, 10.0])   # cham xanh = 3 nut


def test_bam_duong_cong_hien_phuong_trinh_va_s(xem_cong):
    c = dh.bezier(C_CONG, [0.25])[0]                            # (2.5, 3.75, 0): cach day cung 2 nut ~0.88 mm
    chu = xem_cong.chon(*_px(xem_cong, c[:2]))
    assert 'Đoạn #1: điểm 0 → 1 · vòng 1 · viết' in chu
    assert ('Mảnh #1 (cong bậc 2, dài 14.79 mm; đoạn này s = 0.000 → 0.500): '
            'C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂') in chu
    assert 'P₀ = (0.000, 0.000, 0.000)   P₁ = (5.000, 10.000, 0.000)   P₂ = (10.000, 0.000, 0.000)' in chu
    assert 'ω_A = [   0.00,    0.00,    0.00,    0.00] độ/s   ω_B = [   5.00,    6.00,    7.00,    8.00] độ/s' in chu
    m = re.search(r'Điểm bấm trên đường mong muốn = \(([-\d.]+), ([-\d.]+), ([-\d.]+)\) mm   \(s = ([\d.]+)\)', chu)
    assert np.allclose([float(v) for v in m.groups()[:3]], c, atol=0.01) and float(m.group(4)) == pytest.approx(0.25, abs=0.002)
    vx, vy = xem_cong.l_ab.get_xdata(), xem_cong.l_ab.get_ydata()   # vet A -> B chay THEO duong cong
    assert len(vx) > 20 and np.max(vy) == pytest.approx(5.0, abs=1e-3) and (vx[0], vx[-1]) == (0.0, 5.0)


def test_sai_so_tinh_toi_duong_cong_khong_toi_day_cung(xem_cong):
    n = np.array([-1.0, 1.0, 0.0]) / np.sqrt(2.0)               # phap tuyen tai s = 0.25 (tiep tuyen (1, 1))
    g = dh.bezier(C_CONG, [0.25])[0] + 0.2 * n                  # mau Gazebo lech 0.2 mm khoi duong cong
    xem_cong.ghi.them((0.0, 0.0, 0.0), 0.0)                     # o P[0] ('truoc'), roi roi P[0] ('theo')
    xem_cong.ghi.them(tuple(g), 1.0)
    xem_cong.cap_nhat()
    assert xem_cong.sai_so[-1] == pytest.approx(0.2, abs=0.003)     # day cung 2 nut thi ~1.08 mm
    xem_cong.fig.canvas.draw()
    chu = xem_cong.chon(*_px(xem_cong, g[:2]))
    assert 'sai số = 0.200 mm' in chu and 'Mảnh #1 (cong bậc 2' in chu
    assert np.allclose(xem_cong.l_loi.get_xdata()[1:], [2.5], atol=0.01)   # vecto sai so cham DUNG C(0.25)


def test_bo_cuc_chu_khong_de_nhau(xem_cong):
    xem_cong.ghi.them((0.0, 0.0, 0.0), 0.0)
    xem_cong.ghi.them((2.4, 3.9, 0.1), 1.0)
    xem_cong.cap_nhat()
    xem_cong.fig.canvas.draw()
    chu = xem_cong.chon(*_px(xem_cong, (2.4, 3.9)))             # o chu dai nhat: doan + manh + Gazebo = 10 dong
    assert chu.count('\n') == 9
    f = xem_cong.fig
    f.canvas.draw()
    r = f.canvas.get_renderer()
    o, tt, cg = xem_cong.o_chu.get_window_extent(r), xem_cong.chu_tt.get_window_extent(r), xem_cong.chu_giai.get_window_extent(r)
    nut, truc = xem_cong.ax_nut.get_window_extent(r), xem_cong.ax.get_tightbbox(r)
    assert not o.overlaps(cg) and not o.overlaps(nut) and not cg.overlaps(nut)
    assert o.y0 >= 0 and o.y1 <= tt.y0 + 2 and tt.y1 < truc.y0      # o chu < dong trang thai < so truc
    assert o.x1 <= f.bbox.x1 and cg.y1 < truc.y0
