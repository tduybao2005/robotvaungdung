"""Node doi_xung: van toc robot (geometry_msgs/Twist m/s, rad/s he xe - Nav2, teleop) -> xung 4 banh cmd_vel bang
dong hoc nguoc (dong_hoc.phi_tu_vr / phi_toi_da). Cung mot node cho xe Gazebo va xe that. Can source ROS."""
import math
import os
import types

from geometry_msgs.msg import Twist
import pytest
from std_msgs.msg import Float64MultiArray

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.doi_xung import (DoiXung, GiuLenh, la_di_toi, la_xoay_lien, NHIP_BAT, NhapXung, tach_xung,
                                 VROBOT_TOI_DA, XOAY_LIEN, XOAY_LIEN_MPPI, XUNG_LIEN, xung_tu_van_toc)
from xe_mecanum.nut_xe import doc_topic

TS = hh.doc()
D = dh.DongHoc(TS)
PM = hh.phi_toi_da_rad_s(TS)
TOPIC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'topic.yaml')


def test_tien_dung_dong_hoc_nguoc():
    u = xung_tu_van_toc([0.1, 0.0, 0.0], D, PM, 1.0)
    assert u == pytest.approx([p / PM for p in D.phi_tu_vr([0.1, 0.0, 0.0])])
    k = 0.1 / (hh.ban_kinh_m(TS) * PM)                      # 100% xung = 1.00008 m/s
    assert u == pytest.approx([k, -k, -k, k])               # tien = [+, -, -, +] nhu docs/mo_phong.md


def test_dung_dong_hoc_thuan_quay_lai():
    for vr in ([0.05, 0.0, 0.0], [0.0, -0.08, 0.0], [0.0, 0.0, 0.6], [0.04, 0.03, -0.2]):
        u = xung_tu_van_toc(vr, D, PM, 1.0)
        assert D.vr_tu_phi([x * PM for x in u]) == pytest.approx(vr, abs=1e-12)


def test_qua_nguong_thi_thu_nho_ca_vecto_giu_huong():
    vr = [0.3, 0.2, 0.5]
    goc = [p / PM for p in D.phi_tu_vr(vr)]
    u = xung_tu_van_toc(vr, D, PM, 0.2)
    assert max(abs(x) for x in u) == pytest.approx(0.2)
    k = u[0] / goc[0]
    assert 0 < k < 1 and u == pytest.approx([k * g for g in goc])


def test_xe_that_duoi_nguong_thi_nang_ca_vecto_len_xung_toi_thieu():
    # user 27/10/2026: xe that chi chay ~0.2 (xung 0.1 motor dung yen) -> lenh nho van chay 0.2, giu huong
    for vr in ([0.02, 0.0, 0.0], [0.03, -0.02, 0.0], [0.0, 0.0, 0.3], [0.05, 0.05, -0.1]):
        goc = [p / PM for p in D.phi_tu_vr(vr)]
        u = xung_tu_van_toc(vr, D, PM, 0.2, xung_toi_thieu=0.2)
        assert max(abs(x) for x in u) == pytest.approx(0.2)
        k = u[0] / goc[0] if goc[0] else u[1] / goc[1]
        assert k > 1 and u == pytest.approx([k * g for g in goc])
    # lenh gan 0 (Nav2 sap dung) -> dung han, khong nang
    assert xung_tu_van_toc([0.005, 0.0, 0.0], D, PM, 0.2, xung_toi_thieu=0.2) == [0.0] * 4
    assert xung_tu_van_toc([0.0, 0.0, 0.0], D, PM, 0.2, xung_toi_thieu=0.2) == [0.0] * 4
    # mo phong (mac dinh 0): lenh nho giu nguyen nhu cu
    assert xung_tu_van_toc([0.02, 0.0, 0.0], D, PM, 0.2) == pytest.approx([p / PM for p in D.phi_tu_vr([0.02, 0, 0])])


def test_dung_yen_va_lenh_hong():
    assert xung_tu_van_toc([0.0, 0.0, 0.0], D, PM, 0.2) == [0.0] * 4
    assert xung_tu_van_toc([float('nan'), 0.0, 0.0], D, PM, 0.2) is None
    assert xung_tu_van_toc([0.1, float('inf'), 0.0], D, PM, 0.2) is None


def test_xung_toi_da_mac_dinh_trong_thong_so():
    # user 17/10/2026: khi thu chi dung xung 0.2
    assert hh.xung_dan_duong(TS) == pytest.approx(0.2)
    assert 0 < hh.xung_dan_duong(TS) <= 1


def test_topic_van_toc_robot_rieng_khong_dung_cmd_vel():
    t = doc_topic(TOPIC)
    assert t['dan_duong']['vel_lenh'] == 'cmd_vel_robot'
    assert t['lenh'] == {'phi': 'cmd_vel'}                   # cmd_vel van la xung 4 banh


def _gia(**k):
    ra = []
    d = dict(D=D, phi_max=PM, xung_toi_da=0.2, xung_toi_thieu=0.0, het_han=0.5, t_cuoi=None, da_dung=True, nhap=None,
             giu=GiuLenh(0.5), u_vrobot=None, pub=types.SimpleNamespace(publish=lambda m: ra.append(list(m.data))),
             get_logger=lambda: types.SimpleNamespace(error=lambda *a, **kw: None, warn=lambda *a, **kw: None))
    d.update(k)
    g = types.SimpleNamespace(**d)
    g._cua = lambda *a, **kw: DoiXung._cua(g, *a, **kw)
    return g, ra


def test_nhan_twist_gui_xung_cmd_vel():
    g, ra = _gia(_bay_gio=lambda: 3.0)
    m = Twist()
    m.linear.x, m.linear.y, m.angular.z = 0.1, 0.0, 0.0
    DoiXung._nhan(g, m)
    assert ra == [pytest.approx(xung_tu_van_toc([0.1, 0.0, 0.0], D, PM, 0.2))]
    assert (g.t_cuoi, g.da_dung) == (3.0, False)
    m.linear.x = float('nan')
    DoiXung._nhan(g, m)
    assert len(ra) == 1                                     # lenh hong: bo, khong gui


def test_mat_lenh_qua_het_han_thi_dung_mot_lan():
    # Nav2 / teleop chet giua chung thi xe khong chay mai (nut_xe giu lenh cu): gui 0 MOT lan, khong de lenh tay
    g, ra = _gia(t_cuoi=10.0, da_dung=False)
    DoiXung._kiem_het_han(g, 10.4)
    assert ra == []
    DoiXung._kiem_het_han(g, 10.6)
    assert ra == [[0.0] * 4]
    DoiXung._kiem_het_han(g, 11.5)
    assert ra == [[0.0] * 4]
    g2, ra2 = _gia()
    DoiXung._kiem_het_han(g2, 99.0)
    assert ra2 == []


def test_lenh_0_lap_lai_chi_gui_mot_lan():
    # huy dich: velocity_smoother con phat Twist 0 ~1.3 s; chuyen tiep ca thi de len lenh phim cua app_xe, banh ca giat
    # (do tren Gazebo 06/11/2026: 9 lenh 0 chen vao + 1 lenh het han)
    g, ra = _gia(_bay_gio=lambda: 3.0)
    tien, dung = Twist(), Twist()
    tien.linear.x = 0.1
    DoiXung._nhan(g, tien)
    for _ in range(5):
        DoiXung._nhan(g, dung)
    assert len(ra) == 2 and ra[1] == [0.0] * 4 and g.da_dung
    DoiXung._kiem_het_han(g, 99.0)
    assert len(ra) == 2                                     # da gui 0 roi: het han khong gui lai
    DoiXung._nhan(g, tien)
    assert len(ra) == 3 and any(ra[2])
    g2, ra2 = _gia(_bay_gio=lambda: 3.0)
    DoiXung._nhan(g2, dung)                                 # chua chay gi: im
    assert ra2 == []


def test_het_han_mac_dinh_dai_hon_tre_lap_phim():
    # teleop_twist_keyboard chi gui khi co phim; giu phim thi terminal lap sau ~0.5-0.66 s (Xorg mac dinh 660 ms)
    # -> het han ngan hon thi xe giat dung luc moi giu phim. Nav2 gui 20 lan/s nen 1 s van dung kip khi Nav2 chet.
    from xe_mecanum.doi_xung import HET_HAN
    assert 0.66 < HET_HAN <= 1.5


def _xoay(wz):
    return [p / PM for p in D.phi_tu_vr([0.0, 0.0, wz])]


def test_nhap_xung_lenh_lon_giu_nguyen():
    n = NhapXung(0.2)
    u = [0.2, -0.2, -0.2, 0.2]
    n.dat(u)
    assert all(n.nhip() == u for _ in range(10))


def test_nhap_xung_trung_binh_bang_lenh():
    # truong 07/11/2026: Nav2 xin xoay 0.2-0.3 rad/s, nang len xung 0.2 thanh 1.49 rad/s -> qua dich, quay lai
    for wz in (0.1, 0.3, 0.8):
        u = _xoay(wz)
        n = NhapXung(0.2)
        n.dat(u)
        ra = [n.nhip() for _ in range(200)]
        bat = [x for x in ra if any(x)]
        assert all(max(abs(v) for v in x) == pytest.approx(0.2) for x in bat)
        assert all(x == pytest.approx([v * 0.2 / max(abs(c) for c in u) for v in u]) for x in bat)
        tb = [sum(x[i] for x in ra) / len(ra) for i in range(4)]
        assert tb == pytest.approx(u, abs=0.01)
        chuoi, dai = [], 0                                  # moi lan bat dai >= NHIP_BAT nhip (goi Wi-Fi don cuc)
        for x in ra:
            if any(x):
                dai += 1
            elif dai:
                chuoi.append(dai)
                dai = 0
        assert chuoi and min(chuoi) >= NHIP_BAT


def test_nhap_xung_duoi_giam_toc_ngan_khong_bat():
    # velocity_smoother giam toc: vai lenh nho roi 0 -> truoc day xoay vot 0.15 s o 85 do/s, qua dich ~20 do
    n = NhapXung(0.2)
    ra = []
    for wz in (0.13, 0.08, 0.03):
        n.dat(_xoay(wz))
        ra.append(n.nhip())
    n.dat([0.0] * 4)
    ra += [n.nhip() for _ in range(5)]
    assert not any(any(x) for x in ra)


def test_nhap_xung_lenh_0_dung_ngay():
    n = NhapXung(0.2)
    n.dat(_xoay(0.9))
    assert any(any(n.nhip()) for _ in range(5))
    n.dat([0.0] * 4)
    assert n.nhip() == [0.0] * 4


def test_xe_that_node_nhap_xung_va_dung():
    g, ra = _gia(_bay_gio=lambda: 3.0, xung_toi_thieu=0.2, nhap=NhapXung(0.2))
    m = Twist()
    m.angular.z = 0.3
    DoiXung._nhan(g, m)
    assert ra == [] and not g.da_dung                      # xe that: nhip gui, khong gui ngay
    for _ in range(40):
        DoiXung._nhip_xung(g)
    assert len(ra) == 40 and 0 < sum(1 for x in ra if any(x)) < 40
    DoiXung._nhan(g, Twist())
    assert ra[-1] == [0.0] * 4 and g.da_dung
    n = len(ra)
    DoiXung._nhip_xung(g)
    DoiXung._nhan(g, Twist())
    assert len(ra) == n                                     # da dung: im


def test_la_di_toi_khi_tinh_tien_troi_hon_xoay():
    # di toi (MPPI bam duong) chay xung 0.2 lien nhu cu; chi xoay tai cho (RotationShim) moi nhap xung
    assert la_di_toi([0.05, 0.0, 0.1], D, PM)
    assert la_di_toi([0.0, -0.03, 0.05], D, PM)
    assert not la_di_toi([0.0, 0.0, 0.4], D, PM)
    assert not la_di_toi([0.01, 0.0, 0.3], D, PM)


def test_la_xoay_lien_khi_xoay_tai_cho_nhanh():
    # thay 08/11/2026: xoay tai cho mot hoi goc lon (xung 0.2 lien) roi moi chinh, khong bam nho
    assert la_xoay_lien([0.0, 0.0, 0.6], D, PM) and la_xoay_lien([0.0, 0.0, -XOAY_LIEN], D, PM)
    assert la_xoay_lien([0.01, 0.0, 0.6], D, PM)                # MPPI xoay ve huong duong, vx nho
    assert not la_xoay_lien([0.0, 0.0, 0.4], D, PM)             # gan huong dich (RotationShim giam toc): nhap
    assert not la_xoay_lien([0.1, 0.0, 0.6], D, PM)             # di toi: luat la_di_toi lo
    # MPPI quay dau (xe7 do 08/11/2026): lui vx_min -0.04 + xoay 0.39-0.49 rad/s, sat duoi XOAY_LIEN -> 4-6 / 10 nhip
    # -> co tinh tien (lenh MPPI) thi nguong XOAY_LIEN_MPPI; xoay thuan vx = vy = 0 (RotationShim) van XOAY_LIEN
    assert la_xoay_lien([-0.04, 0.0, -0.45], D, PM) and la_xoay_lien([0.027, 0.0, -0.38], D, PM)
    assert la_xoay_lien([-0.04, 0.0, -XOAY_LIEN_MPPI], D, PM)
    assert not la_xoay_lien([0.0, 0.0, 0.45], D, PM)            # RotationShim giam toc gan huong dich: nhap
    assert not la_xoay_lien([-0.04, 0.0, -0.25], D, PM)


def test_xe_that_xoay_tai_cho_nhanh_thi_xoay_lien_cham_thi_nhap():
    g, ra = _gia(_bay_gio=lambda: 3.0, xung_toi_thieu=0.2, nhap=NhapXung(0.2))
    m = Twist()
    m.angular.z = 0.6                                           # cau_hinh.XOAY_DICH_XE_THAT
    DoiXung._nhan(g, m)
    for _ in range(20):
        DoiXung._nhip_xung(g)
    assert len(ra) == 20 and all(_deu(x) and max(abs(v) for v in x) == pytest.approx(0.2) for x in ra)
    xoay = D.vr_tu_phi([v * PM for v in ra[0]])
    assert xoay[2] > 0 and abs(xoay[0]) < 1e-9 and abs(xoay[1]) < 1e-9
    m.angular.z = 0.3                                           # con ~17 do: giam toc -> nhip ngan de chinh
    DoiXung._nhan(g, m)
    for _ in range(20):
        DoiXung._nhip_xung(g)
    assert 0 < sum(1 for x in ra[20:] if any(x)) < 20


def test_xe_that_mppi_quay_dau_xoay_lien():
    g, ra = _gia(_bay_gio=lambda: 3.0, xung_toi_thieu=0.2, nhap=NhapXung(0.2))
    m = Twist()
    m.linear.x, m.angular.z = -0.04, -0.45                      # MPPI quay dau, do tren xe7 08/11/2026
    DoiXung._nhan(g, m)
    for _ in range(20):
        DoiXung._nhip_xung(g)
    assert len(ra) == 20 and all(max(abs(v) for v in x) == pytest.approx(0.2) for x in ra)
    tb = _vr_tb(ra)
    assert tb[2] < 0 and tb[0] < 0                              # giu chieu xoay + lui, giu do cong vx / wz
    assert tb[0] / tb[2] == pytest.approx(-0.04 / -0.45, rel=0.05)


def test_nhap_xung_di_toi_chay_lien():
    n = NhapXung(0.2)
    u = [p / PM for p in D.phi_tu_vr([0.03, 0.0, 0.0])]
    n.dat(u, lien=True)
    ra = [n.nhip() for _ in range(20)]
    assert all(max(abs(v) for v in x) == pytest.approx(0.2) for x in ra)
    assert all(x == pytest.approx([v * 0.2 / max(abs(c) for c in u) for v in u]) for x in ra)


def test_xe_that_node_di_toi_lien_xoay_thi_nhap():
    g, ra = _gia(_bay_gio=lambda: 3.0, xung_toi_thieu=0.2, nhap=NhapXung(0.2))
    m = Twist()
    m.linear.x, m.angular.z = 0.1, 0.05
    DoiXung._nhan(g, m)
    for _ in range(10):
        DoiXung._nhip_xung(g)
    assert len(ra) == 10 and all(max(abs(v) for v in x) == pytest.approx(0.2) for x in ra)
    m2 = Twist()
    m2.angular.z = 0.4
    DoiXung._nhan(g, m2)
    for _ in range(20):
        DoiXung._nhip_xung(g)
    assert 0 < sum(1 for x in ra[10:] if any(x)) < 20


def _deu(x):
    return min(abs(v) for v in x) == pytest.approx(max(abs(v) for v in x))


def _vr_tb(ra):
    return [sum(D.vr_tu_phi([v * PM for v in x])[i] for x in ra) / len(ra) for i in range(3)]


def test_tach_xung():
    tt, xo = tach_xung([0.1, 0.0, 0.5], D, PM)
    assert tt == pytest.approx([p / PM for p in D.phi_tu_vr([0.1, 0.0, 0.0])])
    assert xo == pytest.approx([p / PM for p in D.phi_tu_vr([0.0, 0.0, 0.5])])
    assert tach_xung([float('nan'), 0.0, 0.0], D, PM) is None


def test_giu_lenh_so_0_cua_nguon_khac_khong_dung_xe():
    # may la phat 0 lien tuc (domain 5 cu): nguoi khong giu lenh gui 0 thi bo qua, Nav2 van lai
    g = GiuLenh(1.0)
    assert g.nhan('nav2', True, 0.0)
    assert not g.nhan('vrobot', False, 0.1) and not g.nhan('vrobot', True, 0.2)
    assert g.nhan('nav2', False, 0.3)                     # nav2 nha
    assert g.nhan('vrobot', True, 0.4) and not g.nhan('nav2', True, 0.5)
    assert g.nhan('nav2', True, 1.5)                      # vrobot im qua het_han


def _vrobot(g, *v):
    DoiXung._nhan_vrobot(g, Float64MultiArray(data=list(v)))


def _xe_that(**k):
    return _gia(**dict(dict(_bay_gio=lambda: 3.0, xung_toi_thieu=0.2, nhap=NhapXung(0.2)), **k))


def test_nhan_vrobot_gui_xung_va_bo_lenh_hong():          # mo phong: gui ngay, dong hoc nguoc
    g, ra = _gia(_bay_gio=lambda: 3.0)
    _vrobot(g, 0.1, 0.0, 0.0)
    assert ra == [pytest.approx(xung_tu_van_toc([0.1, 0.0, 0.0], D, PM, 1.0))]
    for hong in ([0.1, 0.0], [0.1, 0.0, 0.0, 0.0], [float('nan'), 0.0, 0.0], [0.1, float('inf'), 0.0]):
        _vrobot(g, *hong)
    assert len(ra) == 1


def test_xe_that_vrobot_moi_nhip_dung_dong_hoc_nguoc():
    # user 07/11/2026: ban be tu chon toc do - khong nhap xung 0.2 nhu Nav2; xe that: gui lai cung xung moi nhip
    g, ra = _xe_that()
    _vrobot(g, 0.06, 0.04, 0.2)
    u = xung_tu_van_toc([0.06, 0.04, 0.2], D, PM, 1.0, 0.0)
    assert ra == [pytest.approx(u)] and not g.da_dung
    for _ in range(40):
        DoiXung._nhip_xung(g)
    assert len(ra) == 41 and all(x == pytest.approx(u) for x in ra)
    assert D.vr_tu_phi([v * PM for v in ra[-1]]) == pytest.approx([0.06, 0.04, 0.2])
    assert max(abs(v) for v in u) < 0.2                     # khong nang len xung 0.2


_NGOAI_NGUONG = ([1.01, 0.0, 0.0], [0.0, -1.01, 0.0], [0.0, 0.0, 7.5], [0.0, 0.0, -7.5], [2.0, -3.0, 0.0],
                 [0.1, 0.1, 9.0])


def _hai_kieu_xe():
    return (_gia(_bay_gio=lambda: 3.0), _xe_that())          # mo phong, xe that


def test_vrobot_nguong_x_y_theta_cung_100_phan_tram_xung():
    # user 17/11/2026: theta_dot toi da = muc xung 100% nhu x_dot / y_dot 1 (7.449 rad/s), khong phai 1 hay 1.5
    assert VROBOT_TOI_DA == (1.0, 1.0, 7.449)
    xung = [max(abs(v) for v in xung_tu_van_toc(vr, D, PM, 100.0, 0.0))
            for vr in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 7.449])]
    assert xung == pytest.approx([1.0, 1.0, 1.0], abs=1e-3) and max(xung) <= 1.0


def test_vrobot_trong_nguong_chay_ke_ca_dung_nguong():
    for vr in ([-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -7.449], [0.0, 0.0, 7.449]):
        for g, ra in _hai_kieu_xe():
            _vrobot(g, *vr)
            assert ra == [pytest.approx(xung_tu_van_toc(vr, D, PM, 1.0, 0.0))] and not g.da_dung
            assert max(abs(u) for u in ra[0]) <= 1.0


def test_vrobot_ngoai_nguong_thi_xe_khong_chay():
    # user 17/11/2026: so nao vuot nguong -> KHONG chay (khong kep ve nguong): vuot la hong mach dieu khien
    for vr in _NGOAI_NGUONG:
        for g, ra in _hai_kieu_xe():
            _vrobot(g, *vr)
            for _ in range(5):
                DoiXung._nhip_xung(g)
            assert not any(any(u) for u in ra) and g.da_dung and g.u_vrobot is None


def test_vrobot_dang_chay_gap_so_vuot_nguong_thi_dung_roi_gui_lai_trong_nguong_van_chay():
    # khong dung han: lan sau gui so nho hon thi xe chay binh thuong
    for vr in _NGOAI_NGUONG:
        for g, ra in _hai_kieu_xe():
            _vrobot(g, 0.5, 0.0, 0.0)
            assert any(ra[-1]) and not g.da_dung
            _vrobot(g, *vr)
            assert ra[-1] == [0.0] * 4 and g.da_dung and g.u_vrobot is None and g.giu.nguon is None
            n = len(ra)
            for _ in range(5):
                DoiXung._nhip_xung(g)
            assert len(ra) == n                              # khong gui lai lenh cu 0.5
            _vrobot(g, 0.5, 0.0, 0.3)
            assert ra[-1] == pytest.approx(xung_tu_van_toc([0.5, 0.0, 0.3], D, PM, 1.0, 0.0)) and not g.da_dung
            assert any(ra[-1])


def test_vrobot_ngoai_nguong_khong_dung_nav2_dang_lai():
    for g, ra in _hai_kieu_xe():
        m = Twist()
        m.linear.x = 0.1
        DoiXung._nhan(g, m)
        n = len(ra)
        _vrobot(g, 0.0, 0.0, 9.0)
        assert len(ra) == n and not g.da_dung and g.giu.nguon == 'nav2'


def test_vrobot_nho_giu_nho():
    g, ra = _xe_that()
    _vrobot(g, 0.05, 0.0, 0.0)
    DoiXung._nhip_xung(g)
    k = 0.05 / (hh.ban_kinh_m(TS) * PM)
    assert ra == [pytest.approx([k, -k, -k, k])] * 2 and abs(k - 0.05) < 1e-3


def test_vrobot_im_qua_het_han_thi_dung_va_thoi_gui_lai():
    t = [3.0]
    g, ra = _xe_that(_bay_gio=lambda: t[0])
    _vrobot(g, 0.1, 0.0, 0.0)
    DoiXung._nhip_xung(g)
    DoiXung._kiem_het_han(g, 3.4)
    assert len(ra) == 2 and not g.da_dung
    DoiXung._kiem_het_han(g, 3.6)                           # het_han 0.5 s
    assert ra[-1] == [0.0] * 4 and g.da_dung and g.u_vrobot is None
    n = len(ra)
    for _ in range(5):
        DoiXung._nhip_xung(g)
    assert len(ra) == n


def test_vrobot_gui_0_thi_dung_va_nav2_lai_lai_nhu_tu_xe_dung():
    g, ra = _xe_that()
    _vrobot(g, 0.0, 0.1, 0.0)
    _vrobot(g, 0.0, 0.0, 0.0)
    assert ra[-1] == [0.0] * 4 and g.da_dung and g.u_vrobot is None and g.giu.nguon is None
    m = Twist()
    m.angular.z = 0.3
    DoiXung._nhan(g, m)
    for _ in range(40):
        DoiXung._nhip_xung(g)
    g2, ra2 = _xe_that()                                    # Nav2 tren xe moi bat
    DoiXung._nhan(g2, m)
    for _ in range(40):
        DoiXung._nhip_xung(g2)
    assert ra[2:] == ra2


def test_vrobot_khong_cuop_lenh_nav2_dang_lai():
    # thay dat dich RViz, ban be van gui vrobot: Nav2 dang giu lenh thi lenh vrobot (0 hay khac 0) bi bo
    for g, ra in (_gia(_bay_gio=lambda: 3.0), _xe_that()):
        m = Twist()
        m.linear.x = 0.1
        DoiXung._nhan(g, m)
        n = len(ra)
        for v in ([0.0, 0.0, 0.0], [0.0, 0.1, 0.0]):
            _vrobot(g, *v)
        assert len(ra) == n and not g.da_dung and g.u_vrobot is None


def test_topic_vrobot_trong_yaml():
    assert doc_topic(TOPIC)['dan_duong']['vrobot'] == 'vrobot'


def test_nhap_xung_xen_ke_trung_binh_bang_lenh():
    # xe7 07/11/2026: cat phan be lai cho 4 banh deu -> xe que it hon MPPI tinh, dung canh dich 40 s. Xen ke nhip
    # tinh tien | nhip xoay, moi nhip 4 banh deu 0.2: van toc TRUNG BINH = lenh
    for vr in ([0.04, 0.0, 0.3], [-0.03, 0.0, 0.4], [0.02, 0.0, -0.1]):
        n = NhapXung(0.2)
        n.dat(*tach_xung(vr, D, PM))
        ra = [n.nhip() for _ in range(400)]
        assert all(_deu(x) for x in ra if any(x))
        assert _vr_tb(ra) == pytest.approx(vr, abs=0.004)


def test_nhap_xung_xen_ke_lien_giu_do_cong():
    # di toi lien: khong nhip nghi, nhan ca hai phan cung ti le -> giu do cong wz / vx cua MPPI
    n = NhapXung(0.2)
    n.dat(*tach_xung([0.06, 0.0, 0.37], D, PM), lien=True)
    ra = [n.nhip() for _ in range(400)]
    assert all(any(x) and _deu(x) for x in ra)
    v = _vr_tb(ra)
    assert v[2] / v[0] == pytest.approx(0.37 / 0.06, rel=0.05) and v[0] > 0.06


def test_xe_that_node_di_toi_ca_4_banh_du_xung():
    g, ra = _gia(_bay_gio=lambda: 3.0, xung_toi_thieu=0.2, nhap=NhapXung(0.2))
    m = Twist()
    m.linear.x, m.angular.z = 0.08, -0.4
    DoiXung._nhan(g, m)
    for _ in range(100):
        DoiXung._nhip_xung(g)
    assert len(ra) == 100 and all(any(x) and _deu(x) and max(abs(v) for v in x) == pytest.approx(0.2) for x in ra)
    v = _vr_tb(ra)
    assert v[0] > 0 and v[2] / v[0] == pytest.approx(-0.4 / 0.08, rel=0.05)     # van re phai dung do cong


def test_xe_that_tien_lui_nho_thi_nhap_khong_giat():
    # xe7 07/11/2026: MPPI xin +-0.02 m/s doi chieu lien tuc, chay lien phong len 0.2 -> xe giat toi lui 50 s.
    # Tien / lui nho hon XUNG_LIEN: nhap xung, toc do trung binh = lenh
    g, ra = _gia(_bay_gio=lambda: 3.0, xung_toi_thieu=0.2, nhap=NhapXung(0.2))
    m = Twist()
    m.linear.x = 0.02
    DoiXung._nhan(g, m)
    for _ in range(100):
        DoiXung._nhip_xung(g)
    tb = sum(D.vr_tu_phi([v * PM for v in x])[0] for x in ra) / len(ra)
    assert tb == pytest.approx(0.02, abs=0.004) and sum(1 for x in ra if not any(x)) > 50
    assert XUNG_LIEN <= 0.05


def test_xe_that_xoay_kem_lui_nho_van_4_banh_deu():
    # Gazebo 07/11/2026 (cau hinh xe that): MPPI xoay ve huong duong 0.4 rad/s kem lui -0.04 m/s -> tron chung thi
    # xe that 2 banh chi ~0.03. Xen ke: nhip nao cung 4 banh deu, trung binh = lenh
    g, ra = _gia(_bay_gio=lambda: 3.0, xung_toi_thieu=0.2, nhap=NhapXung(0.2))
    m = Twist()
    m.linear.x, m.angular.z = -0.04, 0.4
    DoiXung._nhan(g, m)
    for _ in range(400):
        DoiXung._nhip_xung(g)
    bat = [x for x in ra if any(x)]
    # thay 08/11/2026: MPPI quay dau (co tinh tien, >= XOAY_LIEN_MPPI) xoay LIEN, khong bam: nhip nao cung chay, 4 banh
    # deu (xen ke tinh tien / xoay), giu do cong vx / wz cua MPPI - nhanh hon lenh, MPPI tu doc odom ma giam
    assert len(bat) == 400 and all(_deu(x) for x in bat)
    tb = _vr_tb(ra)
    assert tb[0] < 0 < tb[2] and tb[0] / tb[2] == pytest.approx(-0.04 / 0.4, rel=0.05)
