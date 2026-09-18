"""Kiem tra dong hoc v2. Chay:  venv/bin/python kiem_tra_v2.py"""
import numpy as np

from dong_hoc_v2 import DH_ROWS, GIOI_HAN, fk, fk_all, joint_frames, q_day_du

d2r = np.pi / 180


def test_bang_dh_co_10_hang():
    assert len(DH_ROWS) == 10
    assert [r[4] for r in DH_ROWS] == [0, None, None, 1, 2, 3, None, None, 4, None]


def test_fk_tai_home():
    frames = joint_frames(np.zeros(5))
    assert len(frames) == 6
    mong_doi = [(0, 0, 0.0772), (0.01081, 0, 0.0927), (0.01081, -0.10199, 0.0927),
                (0.01081, -0.2325, 0.0927), (0.01081, -0.2325, 0.0687), (0.01081, -0.4005, 0.0687)]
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


def test_q_day_du():
    assert np.allclose(q_day_du(np.array([1, 2, 3, 4]), True), [1, 0, 2, 3, 4])
    assert np.allclose(q_day_du(np.array([1, 2, 3, 4, 5]), False), [1, 2, 3, 4, 5])


def test_ik_giai_tich_vong_lap():
    from dong_hoc_nguoc import ik_tat_ca
    rng = np.random.default_rng(1)
    for _ in range(1000):
        q = np.array([rng.uniform(*GIOI_HAN[0]), 0.0, rng.uniform(*GIOI_HAN[2]),
                      rng.uniform(*GIOI_HAN[3]), 0.0])
        p = fk(q)[:3, 3]
        ds = ik_tat_ca(p)
        assert ds, p
        for s_ in ds:
            assert np.abs(fk(s_)[:3, 3] - p).max() < 1e-9


def test_kich_ban_ba_quy_dao():
    import quy_dao as qd
    from quy_dao_so_6 import diem_so_6
    P = diem_so_6()
    assert P.shape == (7, 3) and np.allclose(P[:, 2], qd.Z_VE)
    for duong in (qd.noi_suy(P, buoc=0.01), qd.duong_thang(), qd.duong_tron()):
        ds_q, dang_ve, duong_ve = qd.tao_kich_ban(duong, n_chuyen=10)
        assert ds_q.shape[1] == 5 and len(ds_q) == len(dang_ve)
        assert dang_ve.sum() == len(duong_ve)
        assert np.allclose(ds_q[:, 1], 0)                    # khop 2 luon = 0
        # dau dung cu thuc te (FK) trung duong ve tai cac buoc ve
        vet = np.array([fk(q)[:3, 3] for q, h in zip(ds_q, dang_ve) if h])
        assert np.abs(vet - duong_ve).max() < 1e-9
        # nghiem nam trong gioi han khop
        for j in range(5):
            lo, hi = GIOI_HAN[j]
            assert ds_q[:, j].min() >= lo - 1e-6 and ds_q[:, j].max() <= hi + 1e-6


def test_ik_dung_voi_mat_phang_lech_truc():
    """FK(IK(p)) = p tren luoi diem trong tam voi - bat loi cong thuc q1 khi co lech ngang."""
    import dong_hoc_nguoc as dhn
    assert abs(dhn.OFF - 0.021) < 1e-12, 'OFF phai suy tu DH_ROWS[2][1]'
    n = 0
    for x in np.linspace(-0.12, 0.12, 9):
        for y in np.linspace(-0.28, -0.14, 8):
            for z in (-0.130, -0.085, -0.045, 0.005):   # = (0.015, 0.06, 0.10, 0.15) cu - 0.145
                p = np.array([x, y, z])
                for q in dhn.ik_tat_ca(p):
                    assert np.allclose(fk(q)[:3, 3], p, atol=1e-9), (p, q, fk(q)[:3, 3])
                    n += 1
    assert n >= 100, f'chi kiem duoc {n} nghiem - luoi qua hep'


def test_ba_quy_dao_nam_tron_trong_tam_voi():
    """Tam voi co lai con s <= 0.313 m tai mat ban -> 3 hinh mau phai duoc chinh cho vua."""
    import dong_hoc_nguoc as dhn
    import quy_dao as qd
    from quy_dao_so_6 import diem_so_6
    for ten, duong in (('thang', qd.duong_thang()), ('tron', qd.duong_tron()),
                       ('so_6', qd.noi_suy(diem_so_6(z=qd.Z_VE)))):
        for i, p in enumerate(duong):
            assert dhn.voi_toi(p), f'{ten} diem {i} {np.round(p, 4)}: {dhn.ly_do_khong_voi(p)}'


def test_diem_trong_hinh_tru_chet_thi_vo_nghiem():
    """Diem co hypot(px,py) < OFF nam trong hinh tru ban kinh 21 mm -> khong mat phang nao chua."""
    import dong_hoc_nguoc as dhn
    assert dhn.ik_tat_ca([0.0, 0.0, 0.10]) == []
    assert 'hinh tru' in dhn.ly_do_khong_voi([0.0, 0.0, 0.10])


if __name__ == '__main__':
    for ten, ham in list(globals().items()):
        if ten.startswith('test_') and callable(ham):
            ham()
            print('OK ', ten)
    print('TAT CA TEST DAT.')
