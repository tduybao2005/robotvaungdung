"""Dong hoc mecanum (Siegwart, banh Swedish) theo quy uoc note.md - khong can build:
    cd mobile_robot/ros2/xe_mecanum && python3 -m pytest test/test_dong_hoc.py -v"""
import copy
import math

import numpy as np
import pytest

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh

TS = hh.doc()
R_BANH, K = 0.024, 0.13425


def test_R_theo_siegwart():
    th, vi = 0.7, [0.1, -0.2, 0.3]
    vr = dh.toan_cuc_sang_robot(vi, th)
    assert vr == pytest.approx([0.1 * math.cos(th) - 0.2 * math.sin(th),
                                -0.1 * math.sin(th) - 0.2 * math.cos(th), 0.3])
    assert dh.robot_sang_toan_cuc(vr, th) == pytest.approx(vi)     # Vi = R^-1 Vr
    assert vr[2] == pytest.approx(vi[2])                            # theta_dot nhu nhau o 2 he


def test_goc():
    assert dh.goc_goi(math.radians(350)) == pytest.approx(math.radians(-10))
    assert dh.goc_yaw(0, 0, math.sin(0.5), math.cos(0.5)) == pytest.approx(1.0)


def test_alpha_beta_gamma_l_tung_banh():
    mong = {1: (60.11, 29.89, -45), 2: (-60.11, -29.89, 45),
            3: (-119.89, 29.89, -45), 4: (119.89, -29.89, 45)}
    for so, (a, b, g) in mong.items():
        alpha, beta, gamma, l = dh.goc_banh(TS, so)
        assert math.degrees(alpha) == pytest.approx(a, abs=0.01), so
        assert math.degrees(beta) == pytest.approx(b, abs=0.01), so
        assert math.degrees(gamma) == pytest.approx(g, abs=1e-9), so
        assert l == pytest.approx(0.098329, abs=1e-6), so
    # note.md: 2 banh trai alpha duong, 2 banh phai alpha am
    assert dh.goc_banh(TS, 1)[0] > 0 and dh.goc_banh(TS, 4)[0] > 0
    assert dh.goc_banh(TS, 2)[0] < 0 and dh.goc_banh(TS, 3)[0] < 0


def test_J_tu_rang_buoc_swedish_bang_cong_thuc_gon():
    # = Lynch & Park (Modern Robotics 13.2) viet lai theo dau note.md
    mong = np.array([[1, -1, -K], [-1, -1, -K], [-1, 1, -K], [1, 1, -K]]) / R_BANH
    assert dh.ma_tran_J(TS) == pytest.approx(mong)


def test_thuan_nguoc_nghich_dao():
    d = dh.DongHoc(TS)
    for vr in ([0.1, 0, 0], [0, 0.1, 0], [0, 0, 1.0], [0.05, -0.03, 0.4]):
        assert d.vr_tu_phi(d.phi_tu_vr(vr)) == pytest.approx(vr, abs=1e-12)


def test_kich_ban_co_ban_dung_note_md():
    d, w = dh.DongHoc(TS), 4.0
    assert d.vr_tu_phi([w, -w, -w, w]) == pytest.approx([R_BANH * w, 0, 0], abs=1e-12)    # tien
    assert d.vr_tu_phi([-w, -w, w, w]) == pytest.approx([0, R_BANH * w, 0], abs=1e-12)    # sang trai
    assert d.vr_tu_phi([-w, -w, -w, -w]) == pytest.approx([0, 0, R_BANH * w / K], abs=1e-12)
    # note.md: ca 4 banh quay duong (nguoc kim dong ho nhin tu ngoai) -> xe quay CUNG kim dong ho
    vx, vy, wz = d.vr_tu_phi([1, 1, 1, 1])
    assert abs(vx) < 1e-12 and abs(vy) < 1e-12 and wz < 0


def test_mecanum_di_ngang_duoc_y_R_khac_0():
    # note.md ghi "dao ham yR bat buoc = 0": dung voi banh thuong (rang buoc truot cua xe 2 banh),
    # KHONG dung voi banh Swedish - con lan tu do bo rang buoc truot, xe di ngang duoc.
    d = dh.DongHoc(TS)
    phi = d.phi_tu_vr([0, 0.1, 0])
    assert max(abs(v) for v in phi) > 1.0
    assert d.vr_tu_phi(phi) == pytest.approx([0, 0.1, 0], abs=1e-12)


def test_lenh_toan_cuc_qua_R_theta():
    d = dh.DongHoc(TS)
    # xe nhin ve +y toan cuc (theta = 90 do): di theo +x toan cuc = di sang PHAI trong he xe
    assert dh.toan_cuc_sang_robot([0.1, 0, 0], math.pi / 2) == pytest.approx([0, -0.1, 0], abs=1e-12)
    assert d.phi_tu_vi([0.1, 0, 0], math.pi / 2) == pytest.approx(d.phi_tu_vr([0, -0.1, 0]))
    assert d.vi_tu_phi(d.phi_tu_vi([0.03, 0.04, 0.2], 1.0), 1.0) == pytest.approx([0.03, 0.04, 0.2])


def test_xe_lap_banh_kieu_O_van_tinh_dung():
    # xe that lap nguoc (nhin tu tren ra chu O) -> loai_banh [B, A, B, A]; he so quay con |l_y - l_x|
    ts = copy.deepcopy(TS)
    ts['loai_banh'] = ['B', 'A', 'B', 'A']
    assert dh.ma_tran_J(ts)[:, 2] == pytest.approx(np.array([-(0.08525 - 0.049) / R_BANH] * 4))
    assert dh.DongHoc(ts).vr_tu_phi([1, -1, -1, 1]) == pytest.approx([R_BANH, 0, 0], abs=1e-12)


def test_van_toc_robot_theo_phan_tram_xung():
    # user 16/10/2026: quy doi V robot (m/s, rad/s Gazebo do) ra % xung (1 = 100%) - dap an de cham ban be
    d = dh.DongHoc(TS)
    assert d.vr_phan_tram_tu_xung([0.5, -0.5, -0.5, 0.5]) == pytest.approx([0.5, 0, 0], abs=1e-12)    # tien 50%
    assert d.vr_phan_tram_tu_xung([1, -1, -1, 1]) == pytest.approx([1, 0, 0], abs=1e-12)              # tien 100%
    assert d.vr_phan_tram_tu_xung([-0.5, -0.5, 0.5, 0.5]) == pytest.approx([0, 0.5, 0], abs=1e-12)    # trai 50%
    assert d.vr_phan_tram_tu_xung([0.5, 0.5, 0.5, 0.5]) == pytest.approx([0, 0, -0.5], abs=1e-12)     # quay cung kim
    assert d.vr_phan_tram_tu_xung([-1, -1, -1, -1]) == pytest.approx([0, 0, 1], abs=1e-12)            # quay nguoc kim
    rng = np.random.default_rng(3)
    for _ in range(200):
        u = rng.uniform(-1, 1, 4)
        cong_thuc = [(u[0] - u[1] - u[2] + u[3]) / 4, (-u[0] - u[1] + u[2] + u[3]) / 4,
                     -(u[0] + u[1] + u[2] + u[3]) / 4]
        assert d.vr_phan_tram_tu_xung(u) == pytest.approx(cong_thuc, abs=1e-12)
        pm = hh.phi_toi_da_rad_s(TS)
        assert d.vr_phan_tram(d.vr_tu_phi(u * pm), pm) == pytest.approx(cong_thuc, abs=1e-12)


def test_x_y_cung_thang_do_phan_tram():
    # vel_global = R(theta)^-1 vel_robot chi dung khi x, y chia cung mot so
    v = dh.DongHoc(TS).vr_100(hh.phi_toi_da_rad_s(TS))
    assert v[0] == pytest.approx(v[1])
