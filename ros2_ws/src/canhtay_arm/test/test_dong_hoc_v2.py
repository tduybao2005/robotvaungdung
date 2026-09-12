import numpy as np
from canhtay_arm.dong_hoc_v2 import fk, joint_frames, build_robot, q_day_du, GIOI_HAN, giai_dong_hoc_nguoc
from canhtay_arm.quy_dao_so_6 import tao_kich_ban


def test_fk_tai_home():
    frames = joint_frames(np.zeros(5))
    mong_doi = [(0, 0, 0.2), (0, 0, 0.3), (0, -0.2, 0.3), (0, -0.4, 0.3), (0, -0.4, 0.2), (0, -0.6, 0.2)]
    for T, p in zip(frames, mong_doi):
        assert np.allclose(T[:3, 3], p, atol=1e-9)
    assert np.allclose(fk(np.zeros(5))[:3, 2], [0, -1, 0])


def test_numpy_fk_khop_rtb():
    robot = build_robot(khoa_khop_2=True)
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.uniform(-np.pi, np.pi, 4)
        assert np.allclose(robot.fkine(q).A, fk(q_day_du(q)), atol=1e-9)


def test_kich_ban_so_6_trong_gioi_han():
    robot = build_robot(khoa_khop_2=True)
    ds_q, ha_but, duong_ve = tao_kich_ban(robot, n_chuyen=5)
    assert np.allclose(ds_q[:, 1], 0)
    vet = np.array([fk(q)[:3, 3] for q, h in zip(ds_q, ha_but) if h])
    assert np.abs(vet - duong_ve).max() < 1e-4
    for j in (0, 2, 3, 4):
        lo, hi = GIOI_HAN[j]
        assert ds_q[ha_but, j].min() >= lo - 1e-6 and ds_q[ha_but, j].max() <= hi + 1e-6
