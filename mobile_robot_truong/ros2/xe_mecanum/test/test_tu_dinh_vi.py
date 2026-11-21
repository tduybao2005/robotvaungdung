"""tu_dinh_vi: dat xe o DAU tren ban do cung tu tim ra vi tri (user + thay 27/10/2026). Lan quet gia = ban tia tren
ban do mau phong_thu (ve tren Gazebo 20/10/2026) tai vi tri biet truoc, cung luoi goc RPLIDAR C1 tren xe that."""
import math
import os

import numpy as np
import pytest

from xe_mecanum import tu_dinh_vi as tdv

GOI = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..')
LIDAR = (0.041, 0.0, 0.0)                 # base_link -> lidar_quet (x, y, yaw) nhu URDF
N, AMIN = 720, -math.pi
INC = 2 * math.pi / (N - 1)


@pytest.fixture(scope='module')
def ban_do():
    luoi, res, goc = tdv.doc_ban_do_yaml(os.path.join(GOI, 'test', 'du_lieu', 'phong_thu.yaml'))
    return tdv.BanDo(luoi, res, goc)


def ban_tia(bd, x, y, yaw, xa=12.0):
    """Lan quet gia tai pose xe (x, y, yaw): moi tia di tung buoc res / 4 toi o vat dau tien."""
    lx = x + LIDAR[0] * math.cos(yaw) - LIDAR[1] * math.sin(yaw)
    ly = y + LIDAR[0] * math.sin(yaw) + LIDAR[1] * math.cos(yaw)
    r = np.full(N, math.inf)
    buoc = np.arange(0.05, xa, bd.res / 4)
    for i in range(N):
        a = yaw + LIDAR[2] + AMIN + i * INC
        px, py = lx + buoc * math.cos(a), ly + buoc * math.sin(a)
        c = np.floor((px - bd.goc[0]) / bd.res).astype(int)
        h = np.floor((py - bd.goc[1]) / bd.res).astype(int)
        ngoai = (c < 0) | (h < 0) | (c >= bd.rong) | (h >= bd.cao)
        cham = np.zeros_like(ngoai)
        cham[~ngoai] = bd.luoi[h[~ngoai], c[~ngoai]] == 100
        k = np.argmax(cham | ngoai)
        if cham[k]:
            r[i] = buoc[k]
    return r


def diem(r):
    return tdv.diem_quet_he_xe(r, AMIN, INC, 0.05, 16.0, LIDAR)


def lech(kq, x, y, yaw):
    return math.hypot(kq[1] - x, kq[2] - y), abs(math.degrees(math.remainder(kq[3] - yaw, 2 * math.pi)))


def test_doc_ban_do_yaml_dung_chieu(ban_do):
    # pgm hang tren cung = y lon nhat; OccupancyGrid hang 0 = y nho nhat (goc ban do)
    assert ban_do.res == pytest.approx(0.05)
    assert set(np.unique(ban_do.luoi)) <= {-1, 0, 100}
    assert (ban_do.luoi == 100).sum() > 100 and (ban_do.luoi == 0).sum() > 1000


def test_diem_quet_he_xe_cong_vi_tri_lidar():
    r = np.full(N, math.inf)
    r[(N - 1) // 2] = 1.0                          # tia goc ~0 cua lidar
    p = tdv.diem_quet_he_xe(r, AMIN, INC, 0.05, 16.0, LIDAR)
    assert p.shape == (1, 2) and p[0] == pytest.approx([1.041, 0.0], abs=0.01)
    r[0] = 0.03                                    # duoi range_min: bo
    assert len(tdv.diem_quet_he_xe(r, AMIN, INC, 0.05, 16.0, LIDAR)) == 1


@pytest.mark.parametrize('x, y, yaw', [(0.0, 0.0, 0.0), (-1.0, -0.3, 1.2), (1.5, 0.9, -2.0), (0.4, -0.6, 3.0)])
def test_tim_toan_cuc_ra_dung_cho_xe(ban_do, x, y, yaw):
    kq = tdv.tim_toan_cuc(ban_do, diem(ban_tia(ban_do, x, y, yaw)))
    d, g = lech(kq[0], x, y, yaw)
    assert d < 0.05 and g < 3, kq[:3]
    assert ban_do.ty_le_trung(diem(ban_tia(ban_do, x, y, yaw)), kq[0][1:]) > 0.9
    assert tdv.do_mo_ho(kq) < 0.9                  # phong_thu co vat can -> khong doi xung


def test_ty_le_trung_thap_khi_xe_bi_doi_cho(ban_do):
    p = diem(ban_tia(ban_do, -1.0, -0.3, 1.2))
    assert ban_do.ty_le_trung(p, (-1.0, -0.3, 1.2)) > 0.9
    assert ban_do.ty_le_trung(p, (-0.4, -0.3, 1.2)) < tdv.NGUONG_MAT          # lech 0.6 m
    assert ban_do.ty_le_trung(p, (-1.0, -0.3, 1.2 + 0.8)) < tdv.NGUONG_MAT    # lech 46 do


def test_phong_doi_xung_bao_mo_ho():
    # phong chu nhat trong, khong do dac: xoay 180 do khop y het -> phai bao mo ho
    luoi = np.zeros((60, 80), dtype=np.int8)
    luoi[0, :] = luoi[-1, :] = luoi[:, 0] = luoi[:, -1] = 100
    bd = tdv.BanDo(luoi, 0.05, (0.0, 0.0))
    kq = tdv.tim_toan_cuc(bd, diem(ban_tia(bd, 1.0, 1.5, 0.3)))
    assert tdv.do_mo_ho(kq) > 0.9


def _nut_gia(bd, **k):
    """TuDinhVi gia (khong rclpy): ghi lai /initialpose da gui va canh bao."""
    import types
    from xe_mecanum.tu_dinh_vi import TuDinhVi
    gui, canh_bao = [], []
    g = types.SimpleNamespace(
        bd=bd, gia_thuyet=None, so_xac_nhan=0, t_quet=None, tim_lai=False, da_dinh_vi=False, so_mat=0,
        so_khong_tf=0, khung_ban_do='xe1/map',
        pub=types.SimpleNamespace(publish=gui.append, get_subscription_count=lambda: 1),
        get_logger=lambda: types.SimpleNamespace(info=lambda *a, **kw: None, warn=lambda m, **kw: canh_bao.append(m)))
    g.__dict__.update(k)
    g._gui = lambda kq, st: TuDinhVi._gui(g, kq, st)
    return g, gui, canh_bao


def _st(i):
    from builtin_interfaces.msg import Time as TimeMsg
    return TimeMsg(sec=i)


def test_node_xac_nhan_du_3_lan_quet_moi_gui(ban_do):
    from xe_mecanum.tu_dinh_vi import TuDinhVi
    g, gui, _ = _nut_gia(ban_do)
    p = diem(ban_tia(ban_do, 1.5, 0.9, -2.0))
    TuDinhVi._tim(g, p, _st(1))
    TuDinhVi._tim(g, p, _st(1))                   # cung lan quet: khong tinh
    TuDinhVi._tim(g, p, _st(2))
    assert gui == [] and g.so_xac_nhan == 2
    TuDinhVi._tim(g, p, _st(3))
    assert len(gui) == 1 and g.da_dinh_vi
    m = gui[0]
    assert m.header.frame_id == 'xe1/map' and m.header.stamp.sec == 3
    yaw = 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)
    assert lech((0, m.pose.pose.position.x, m.pose.pose.position.y, yaw), 1.5, 0.9, -2.0) < (0.05, 3)


def test_node_lan_quet_moi_ra_cho_khac_thi_tim_lai(ban_do):
    from xe_mecanum.tu_dinh_vi import TuDinhVi
    g, gui, _ = _nut_gia(ban_do)
    TuDinhVi._tim(g, diem(ban_tia(ban_do, 1.5, 0.9, -2.0)), _st(1))
    TuDinhVi._tim(g, diem(ban_tia(ban_do, -1.0, -0.3, 1.2)), _st(2))       # xe bi nhac di giua chung
    assert g.gia_thuyet is None and gui == []


def test_node_xe_bi_doi_cho_thi_tim_lai(ban_do):
    from xe_mecanum.tu_dinh_vi import SO_LAN_MAT, TuDinhVi
    g, _, canh_bao = _nut_gia(ban_do, da_dinh_vi=True)
    p, amcl = diem(ban_tia(ban_do, 1.5, 0.9, -2.0)), (1.5, 0.9, -2.0)
    for i in range(5):
        TuDinhVi._canh(g, p, amcl)
    assert g.da_dinh_vi and not canh_bao                                    # AMCL dung -> khong lam gi
    p = diem(ban_tia(ban_do, -1.0, -0.3, 1.2))                              # dat xe sang cho khac
    for i in range(SO_LAN_MAT):
        TuDinhVi._canh(g, p, amcl)
    assert not g.da_dinh_vi and g.tim_lai and len(canh_bao) == 1


def test_node_amcl_khong_nhan_thi_gui_lai(ban_do):
    from xe_mecanum.tu_dinh_vi import SO_LAN_KHONG_TF, TuDinhVi
    g, _, canh_bao = _nut_gia(ban_do, da_dinh_vi=True)
    for i in range(SO_LAN_KHONG_TF):
        TuDinhVi._canh(g, None, None)
    assert not g.da_dinh_vi and len(canh_bao) == 1


def test_node_lay_lan_quet_moi_nhat_da_co_tf():
    # rf2o phat TF tre 1 lan quet (xe that 27/10/2026): lan quet moi nhat chua co TF -> dung lan truoc do
    import collections
    import types
    from xe_mecanum.tu_dinh_vi import TuDinhVi
    q = [types.SimpleNamespace(header=types.SimpleNamespace(stamp=_st(i))) for i in range(4)]
    g = types.SimpleNamespace(cac_quet=collections.deque(q),
                              _pose_amcl=lambda st: (float(st.sec), 0.0, 0.0) if st.sec <= 2 else None)
    assert TuDinhVi._quet_co_tf(g) == (q[2], (2.0, 0.0, 0.0))
    g._pose_amcl = lambda st: None
    assert TuDinhVi._quet_co_tf(g) == (q[3], None)


def test_node_tim_lai_ma_mo_ho_thi_khong_tu_nhay():
    from xe_mecanum.tu_dinh_vi import TuDinhVi
    luoi = np.zeros((60, 80), dtype=np.int8)
    luoi[0, :] = luoi[-1, :] = luoi[:, 0] = luoi[:, -1] = 100
    bd = tdv.BanDo(luoi, 0.05, (0.0, 0.0))
    p = diem(ban_tia(bd, 1.0, 1.5, 0.3))
    for tim_lai, so_gui in ((True, 0), (False, 1)):                         # luc bat: van gui + canh bao
        g, gui, canh_bao = _nut_gia(bd, tim_lai=tim_lai)
        for i in range(4):
            TuDinhVi._tim(g, p, _st(i))
        assert len(gui) == so_gui and any('MO HO' in c for c in canh_bao)
