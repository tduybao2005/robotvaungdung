"""Test thuat toan dong hoc nguoc giai tich."""
import numpy as np
import pytest

from canhtay_arm.dong_hoc_v2 import DH_ROWS, GIOI_HAN, fk, joint_frames
from canhtay_arm import dong_hoc_nguoc as dhn


def test_hang_so_suy_tu_bang_dh():
    """Hang so rut gon phai bang dung gia tri do TRUC TIEP tu FK - neu bang DH doi thi test nay bat duoc."""
    p0 = fk(np.zeros(5))[:3, 3]                 # tool0 tai home
    fr = joint_frames(np.zeros(5))              # J1, J2, J3, J4, J5, tool0
    j3, j4 = fr[2][:3, 3], fr[3][:3, 3]
    # tai home mat phang la x = 0, huong tien u = -Y, do cao goc = S_Z
    assert abs(dhn.S_Z - fr[1][2, 3]) < 1e-12           # vai J2
    assert abs(dhn.S_J3 - (-j3[1])) < 1e-12             # J3 cach truc 0.2 doc -Y
    assert abs(dhn.L1 - np.linalg.norm(j4 - j3)) < 1e-12
    assert abs(dhn.L2 - np.linalg.norm(p0 - j4)) < 1e-12
    assert abs(dhn.PHI0 - np.arctan2(p0[2] - j4[2], -(p0[1] - j4[1]))) < 1e-12
    # khong duoc chep tay so: hang so phai doi theo DH_ROWS
    assert abs(dhn.L2 - np.hypot(DH_ROWS[9][2], DH_ROWS[7][1])) < 1e-15


def test_fk_cua_ik_tra_ve_dung_diem():
    """Vong lap FK(IK(p)) == p tren 2000 diem sinh tu FK."""
    rng = np.random.default_rng(1)
    sai_max, so_nghiem = 0.0, 0
    for _ in range(2000):
        q = np.array([rng.uniform(*GIOI_HAN[0]), 0.0, rng.uniform(*GIOI_HAN[2]),
                      rng.uniform(*GIOI_HAN[3]), 0.0])
        p = fk(q)[:3, 3]
        ds = dhn.ik_tat_ca(p)
        assert ds, f'diem sinh tu FK phai co it nhat 1 nghiem: {p}'
        so_nghiem += len(ds)
        for s in ds:
            sai_max = max(sai_max, np.abs(fk(s)[:3, 3] - p).max())
    assert sai_max < 1e-9, sai_max
    assert so_nghiem >= 2000


def test_moi_nghiem_nam_trong_gioi_han():
    rng = np.random.default_rng(2)
    for _ in range(500):
        p = np.array([rng.uniform(-0.15, 0.15), rng.uniform(-0.30, -0.15), rng.uniform(-0.145, 0.005)])
        for q in dhn.ik_tat_ca(p):
            assert q[1] == 0.0
            for j in range(5):
                lo, hi = GIOI_HAN[j]
                assert lo - 1e-9 <= q[j] <= hi + 1e-9, (j, q[j], lo, hi)


def test_q5_khong_doi_vi_tri():
    """q5 la roll quanh chinh truc dung cu -> khong doi vi tri tool0 (tinh chat hinh hoc,
    van dung ke ca khi khop 5 bi khoa)."""
    q = np.zeros(5)
    p0 = fk(q)[:3, 3]
    for goc in (0.5, 1.2, -1.0):
        q[4] = goc
        assert np.allclose(fk(q)[:3, 3], p0, atol=1e-12), goc


def test_khop_5_bi_khoa_nen_ik_tu_choi_q5_khac_0():
    """thongso.md: khop 5 co dinh o xung 500 (= goc 0) -> IK chi chap nhan q5 = 0."""
    p = np.array([0.0, -0.24, -0.137])
    assert dhn.ik(p, q5=0.0)[4] == 0.0
    assert dhn.ik_tat_ca(p, q5=1.2) == []
    with pytest.raises(RuntimeError):
        dhn.ik(p, q5=1.2)


def test_diem_ngoai_vung_tra_ve_rong():
    for p in ([0.0, -0.45, -0.145], [0.0, -0.02, -0.045], [0.0, -0.24, 0.155]):
        assert dhn.ik_tat_ca(np.array(p)) == []
        assert not dhn.voi_toi(np.array(p))
        with pytest.raises(RuntimeError):
            dhn.ik(np.array(p))
    assert 'xa qua tam voi' in dhn.ly_do_khong_voi(np.array([0.0, -0.45, -0.145]))


def test_chon_nhanh_lien_tuc_tren_quy_dao():
    """Quy dao phai lien tuc: khong duoc nhay nhanh khuyu giua chung."""
    duong = np.array([[0.04 * np.sin(a), -0.24 + 0.04 * np.cos(a), -0.137]
                      for a in np.linspace(0, 2 * np.pi, 60)])
    Q = dhn.giai_quy_dao(duong)
    assert Q.shape == (60, 5)
    assert np.abs(np.diff(Q, axis=0)).max() < np.radians(10)
    assert max(np.abs(fk(q)[:3, 3] - p).max() for q, p in zip(Q, duong)) < 1e-9


def test_giai_quy_dao_bao_loi_kem_chi_so_diem():
    duong = np.array([[0.0, -0.24, -0.137], [0.0, -0.45, -0.137]])
    with pytest.raises(RuntimeError, match=r'diem 1'):
        dhn.giai_quy_dao(duong)


def test_ve_hinh_duong_theo_ten():
    from canhtay_arm.ve_hinh import duong_theo_ten
    from canhtay_arm import quy_dao as qd
    for ten, n in (('so_6', 31), ('thang', 40), ('tron', 60)):
        d = duong_theo_ten(ten, qd.Z_VE)
        assert d.shape == (n, 3), (ten, d.shape)
        assert np.allclose(d[:, 2], qd.Z_VE)
        assert all(dhn.voi_toi(p) for p in d), ten
    with pytest.raises(ValueError):
        duong_theo_ten('hinh_la', qd.Z_VE)


def test_ve_duoc_tren_mat_that():
    """NANG LUC BI CHAN (khung v6). De bat THANG len thot go (da xac nhan voi chu robot, khong ke gi)
    -> khop 1 chi cao 45.5 mm. Voi but THANG DUNG, vung voi toi tai (0, -0.24) chi la
    z in [-0.158, -0.072]: ca mat thot (z = 0) lan mat ban (z = -0.040) deu NGOAI vung.
    Nen qd.Z_VE la MAT PHANG AO, khong phai be mat that. Test nay chi pass sau khi ke them
    qd.DOAN_NANG_CAN = 130 mm giua thot go va tam nhom den, roi cong vao d1."""
    from canhtay_arm import quy_dao as qd
    if not qd.VE_DUOC_TREN_MAT_THAT:
        pytest.skip('chua ke doan nang %.0f mm: z=0 (mat thot) va z=-0.040 (mat ban) deu ngoai vung voi toi'
                    % (qd.DOAN_NANG_CAN * 1000))
    assert dhn.voi_toi(np.array([0.0, -0.24, 0.0])), 'mat tren thot go phai voi toi duoc'
