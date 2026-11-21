"""Ghim bang DH suy tu URDF: phai ra CUNG dong hoc, va phai khop so do tay cu."""
import math

import numpy as np
import pytest

from canhtay_kit import bang_dh as bd
from canhtay_kit import dong_hoc as dh


@pytest.fixture(scope='module')
def bang():
    return bd.tinh()


def test_FK_duong_DH_trung_FK_duong_URDF(bang):
    """Ly do ton tai cua ca file: hai duong phai ra cung mot diem.

    Nguong 1e-6 m (1 micromet): sai so con lai la do coi truc khop 2 // khop 3 la song
    song tuyet doi, trong khi URDF lam tron <axis> nen chung lech 2.4e-6 do.
    """
    assert bd.kiem_tra(bang, so_lan=300) < 1e-6


def test_FK_DH_dung_ca_o_tu_the_base(bang):
    assert np.allclose(bd.fk(np.zeros(6), bang)[:3, 3], dh.tcp_urdf(np.zeros(6)), atol=1e-9)


def test_do_dai_khau_trung_so_do_TAY_cua_bang_DH_cu():
    """Kiem cheo doc lap: bang DH cu (canhtay/dong_hoc_v2.py) do bang thuoc tren robot
    that, ban nay suy tu CAD. Ba con so xuong song phai trung nhau.

        a2 = 0.01081  lech ngang khop 1 -> mat phang canh tay
        a3 = 0.10199  tam dau motor 2 -> motor 3
        a4 = 0.13051  tam dau motor 3 -> motor 4
    """
    b = bd.tinh()
    for i, cu in ((1, 0.01081), (2, 0.10199), (3, 0.13051)):
        assert b['a'][i] == pytest.approx(cu, abs=5e-5), (i, b['a'][i], cu)


def test_truc_khop_2_va_3_ra_alpha_bang_0_vi_chung_song_song(bang):
    assert abs(math.degrees(bang['alpha'][2])) < 1e-3, math.degrees(bang['alpha'][2])


def test_khong_con_tham_so_vo_ly(bang):
    """Chan lai loi da mac: nguong song song qua chat lam d2, d3 ra +-1 957 260 m.

    Luc do FK van DUNG (hai so triet tieu nhau) nen khong co gi bao - chi bang DH la
    thanh rac. Canh tay dai chua toi 0.4 m nen moi a, d phai duoi 0.5 m.
    """
    for ten in ('a', 'd'):
        for i, v in enumerate(bang[ten]):
            assert abs(v) < 0.5, '%s[%d] = %g m - vo ly' % (ten, i, v)


# ------------------------------------------------------------- dang DHViz

import math                                       # noqa: E402


def test_bang_dhviz_tu_no_du_dung_ca_canh_tay():
    """Ly do ton tai: nhap thang vao DHViz phai ra dung canh tay, khong can them gi.

    Bang tinh() thieu T_de va T_kim roi ben ngoai - DHViz khong nhan duoc hai thu do
    nen dung ra thieu doan de va thieu dau kim. bang_dhviz() gop chung thanh cac hang.
    """
    h = bd.bang_dhviz()
    r = np.random.default_rng(0)
    for _ in range(200):
        q = r.uniform(-math.pi, math.pi, dh.SO_KHOP)
        assert np.linalg.norm(bd.fk_dhviz(q, h)[:3, 3] - dh.tcp_urdf(q)) < 1e-6


def test_bang_dhviz_bat_dau_tu_GOC_THE_GIOI():
    """Hang 1 phai xuat phat ngay tai goc the gioi thi DHViz moi dat robot dung cho."""
    h = bd.bang_dhviz()
    # a0 = 0 vi truc khop 1 di qua dung goc the gioi. alpha0 chi duoc la 0 hoac pi: truc
    # khop 1 THANG DUNG, pi la truong hop z1 chia XUONG (khop 1 da lat chieu 20/09/2026).
    assert h[0][1] == 0.0, 'a0 phai bang 0 - truc khop 1 di qua goc the gioi'
    assert abs(math.sin(h[0][0])) < 1e-9, 'alpha0 phai la 0 hoac pi (truc khop 1 thang dung)'
    assert np.allclose(bd.fk_dhviz(np.zeros(6), h)[:3, 3] * 1000, [298.7, -19.7, 217.8],
                       atol=0.5)


def test_thu_tu_cot_dung_nhu_bang_cu_alpha_a_d_theta():
    """Ghim THU TU COT: alpha(i-1), a(i-1), d(i), theta(i) - dung nhu DH_ROWS cua bang
    cu (canhtay/dong_hoc_v2.py). Da co lan in nham thanh alpha, a, theta, d."""
    h = bd.bang_dhviz()
    al, a, d, th, bien = h[1]                       # hang 2: vai
    assert abs(abs(math.degrees(al)) - 90.0) < 0.01, 'cot 1 phai la alpha'
    assert abs(a - 0.010814) < 1e-5, 'cot 2 phai la a (lech ngang 10.8 mm)'
    assert abs(abs(d) - 0.037321) < 1e-5, 'cot 3 phai la d'
    assert abs(abs(math.degrees(th)) - 90.0) < 0.01, 'cot 4 phai la theta'
    assert bien == 2


def test_bang_dhviz_dung_6_hang_khop_va_hang_co_dinh_o_CUOI():
    h = bd.bang_dhviz()
    bien = [b for *_, b in h]
    assert bien[:6] == [1, 2, 3, 4, 5, 6], bien
    assert all(b is None for b in bien[6:]), bien
    assert len(h) <= 9, 'qua nhieu hang - DHViz go met'
