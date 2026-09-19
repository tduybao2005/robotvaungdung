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
    assert np.allclose(bd.fk(np.zeros(6), bang)[:3, 3], dh.tcp(np.zeros(6)), atol=1e-9)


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
