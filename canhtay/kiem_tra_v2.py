"""Kiem tra dong hoc v2. Chay:  venv/bin/python kiem_tra_v2.py"""
import numpy as np
from spatialmath import SE3

from dong_hoc_v2 import (DH_ROWS, GIOI_HAN, fk, fk_all, joint_frames,
                         build_robot, q_day_du, giai_dong_hoc_nguoc)

d2r = np.pi / 180


def test_bang_dh_co_10_hang():
    assert len(DH_ROWS) == 10
    assert [r[4] for r in DH_ROWS] == [0, None, None, 1, 2, 3, None, None, 4, None]


def test_fk_tai_home():
    frames = joint_frames(np.zeros(5))
    assert len(frames) == 6
    mong_doi = [(0, 0, 0.2), (0, 0, 0.2155), (0, -0.2, 0.2155),
                (0, -0.4, 0.2155), (0, -0.4, 0.1905), (0, -0.54175, 0.1905)]
    for T, p in zip(frames, mong_doi):
        assert np.allclose(T[:3, 3], p, atol=1e-9), (T[:3, 3], p)
    T_tool = fk(np.zeros(5))
    assert np.allclose(T_tool[:3, 2], [0, -1, 0], atol=1e-9)   # truc z dung cu doc theo -Y
    assert np.allclose(T_tool[:3, 0], [0, 0, -1], atol=1e-9)   # truc x dung cu chuc xuong


def test_truc_khop_tai_home():
    frames = joint_frames(np.zeros(5))
    z = lambda T: T[:3, 2]
    assert np.allclose(z(frames[0]), [0, 0, 1])    # J1 quay quanh Z the gioi
    assert np.allclose(z(frames[1]), [1, 0, 0])    # J2 quay quanh X the gioi
    assert np.allclose(z(frames[2]), [1, 0, 0])    # J3 song song J2
    assert np.allclose(z(frames[3]), [1, 0, 0])    # J4 song song J2
    assert np.allclose(z(frames[4]), [0, -1, 0])   # J5 doc theo canh tay


def test_numpy_fk_khop_voi_roboticstoolbox():
    rng = np.random.default_rng(0)
    for khoa in (False, True):
        robot = build_robot(khoa_khop_2=khoa)
        assert robot.n == (4 if khoa else 5)
        for _ in range(100):
            q_ik = rng.uniform(-np.pi, np.pi, robot.n)
            T_rtb = robot.fkine(q_ik).A
            T_np = fk(q_day_du(q_ik, khoa))
            assert np.allclose(T_rtb, T_np, atol=1e-9)


def test_q_day_du():
    assert np.allclose(q_day_du(np.array([1, 2, 3, 4]), True), [1, 0, 2, 3, 4])
    assert np.allclose(q_day_du(np.array([1, 2, 3, 4, 5]), False), [1, 2, 3, 4, 5])


def test_ik_quay_ve_dung_diem():
    robot = build_robot(khoa_khop_2=True)
    rng = np.random.default_rng(1)
    for _ in range(20):
        q_that = np.array([rng.uniform(*GIOI_HAN[i]) for i in (0, 2, 3, 4)])
        p = robot.fkine(q_that).t
        ds_q = giai_dong_hoc_nguoc(robot, [p], q_bat_dau=np.zeros(4))
        assert ds_q.shape == (1, 4)
        assert np.linalg.norm(robot.fkine(ds_q[0]).t - p) < 1e-4


def test_so_6_nam_trong_tam_voi():
    from quy_dao_so_6 import diem_so_6, noi_suy, tao_kich_ban
    P = diem_so_6()
    assert P.shape == (7, 3) and np.allclose(P[:, 2], 0)
    duong = noi_suy(P, buoc=0.01)
    assert len(duong) > 50
    robot = build_robot(khoa_khop_2=True)
    ds_q, ha_but, duong_ve = tao_kich_ban(robot, buoc=0.01, n_chuyen=10)
    assert ds_q.shape[1] == 5 and len(ds_q) == len(ha_but)
    assert ha_but.sum() == len(duong_ve)
    assert np.allclose(ds_q[:, 1], 0)                        # khop 2 luon = 0
    # dau but thuc te (FK) trung duong ve tai cac buoc ha but
    vet = np.array([fk(q)[:3, 3] for q, h in zip(ds_q, ha_but) if h])
    assert np.abs(vet - duong_ve).max() < 1e-4
    # nghiem nam trong gioi han khop
    for j in (0, 2, 3, 4):
        lo, hi = GIOI_HAN[j]
        assert ds_q[ha_but, j].min() >= lo - 1e-6 and ds_q[ha_but, j].max() <= hi + 1e-6


if __name__ == '__main__':
    for ten, ham in list(globals().items()):
        if ten.startswith('test_') and callable(ham):
            ham()
            print('OK ', ten)
    print('TAT CA TEST DAT.')
