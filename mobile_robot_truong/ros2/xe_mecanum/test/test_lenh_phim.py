"""Logic phim lai xe (khong dinh ROS, Qt): huong tu dong hoc, doc len / xuong tu tu, nha phim gui 0 roi im,
phim giu sau thang. Can source ROS chi vi lenh_hop_le nam trong nut_xe."""
import pytest

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.lenh_phim import BUOC_DOC, SO_LAN_DUNG, huong_phim, PhimXe
from xe_mecanum.nut_xe import lenh_hop_le

TS = hh.doc()
D = dh.DongHoc(TS)
HUONG = huong_phim(D)


def _phim():
    return PhimXe(HUONG, **hh.xung_phim(TS))


def _lon(u):
    return max(abs(x) for x in u)


def test_huong_dung_dong_hoc():
    assert HUONG['tien'] == pytest.approx([1, -1, -1, 1])
    assert HUONG['lui'] == pytest.approx([-1, 1, 1, -1])
    assert HUONG['trai'] == pytest.approx([-1] * 4)
    assert HUONG['phai'] == pytest.approx([1] * 4)
    for u in HUONG.values():
        assert _lon(u) == 1


def test_trai_la_xoay_tai_cho():
    x, y, w = D.vr_tu_phi(HUONG['trai'])
    assert x == pytest.approx(0, abs=1e-9) and y == pytest.approx(0, abs=1e-9) and w > 0


def test_khong_phim_thi_im():
    p = _phim()
    assert [p.nhip() for _ in range(20)] == [None] * 20
    p.nha('tien')                               # nha phim chua giu, doi muc: van im
    p.nha_het()
    p.tang()
    assert p.nhip() is None


def test_doc_len():
    p = _phim()
    assert p.muc == pytest.approx(0.2)
    p.nhan('tien')
    u1, u2, u3 = p.nhip(), p.nhip(), p.nhip()
    assert _lon(u1) == pytest.approx(0.1) and _lon(u2) == pytest.approx(0.2) and _lon(u3) == pytest.approx(0.2)
    assert u2 == pytest.approx([0.2, -0.2, -0.2, 0.2])
    # doi chieu: tung banh cung chi doi toi da BUOC_DOC moi nhip
    truoc = u3
    p.nha('tien')
    p.nhan('lui')
    while truoc != pytest.approx([-0.2, 0.2, 0.2, -0.2]):
        sau = p.nhip()
        assert max(abs(a - b) for a, b in zip(sau, truoc)) <= BUOC_DOC + 1e-12
        truoc = sau


def test_nha_phim_gui_0_roi_im():
    p = _phim()
    p.nhan('tien')
    p.nhip(), p.nhip()
    p.nha('tien')
    ra = []
    for _ in range(12):
        ra.append(p.nhip())
    khac_0 = [u for u in ra if u is not None and any(u)]
    assert len(khac_0) == 1 and _lon(khac_0[0]) == pytest.approx(0.1)
    bang_0 = [u for u in ra if u == [0.0] * 4]
    assert len(bang_0) == SO_LAN_DUNG
    assert ra[1 + SO_LAN_DUNG:] == [None] * (12 - 1 - SO_LAN_DUNG)


def test_phim_giu_sau_thang():
    p = _phim()
    p.nhan('tien')
    p.nhip(), p.nhip()
    p.nhan('trai')
    for _ in range(5):
        u = p.nhip()
    assert u == pytest.approx([-0.2] * 4)
    p.nha('trai')
    for _ in range(5):
        u = p.nhip()
    assert u == pytest.approx([0.2, -0.2, -0.2, 0.2])
    p.nha('tien')
    p.nhan('trai')
    p.nhan('tien')
    p.nha('tien')                               # con trai dang giu
    for _ in range(5):
        u = p.nhip()
    assert u == pytest.approx([-0.2] * 4)


def test_nha_het_dung():
    p = _phim()
    p.nhan('tien')
    p.nhan('trai')
    p.nhip(), p.nhip()
    p.nha_het()
    ra = [p.nhip() for _ in range(10)]
    assert ra[-1] is None and [0.0] * 4 in ra
    assert [u for u in ra if u is not None and any(u)] == [ra[0]] and _lon(ra[0]) == pytest.approx(0.1)


def test_gioi_han_muc():
    g = hh.xung_phim(TS)
    assert g == {'mac_dinh': 0.2, 'buoc': 0.05, 'thap': 0.15, 'cao': 0.5}
    p = _phim()
    for _ in range(20):
        p.tang()
        assert p.muc <= g['cao']
    assert p.muc == pytest.approx(g['cao'])
    for _ in range(20):
        p.giam()
        assert p.muc >= g['thap']
    assert p.muc == pytest.approx(g['thap'])
    p.tang()
    assert p.muc == 0.2                         # cong float khong de lai duoi 0.2000000001
    p.dat_muc(9)
    assert p.muc == g['cao']
    p.dat_muc(0)
    assert p.muc == g['thap']
    for muc in (0.15, 0.3, 0.5):
        p = _phim()
        p.dat_muc(muc)
        p.nhan('tien')
        lon = [_lon(p.nhip()) for _ in range(8)]
        assert max(lon) == pytest.approx(muc) and all(x <= muc for x in lon)
    # dang chay ma ha muc: |u| xuong tu tu (khong nhay > BUOC_DOC), ve dung muc moi
    p.dat_muc(0.15)
    truoc = lon[-1]
    for _ in range(6):
        sau = _lon(p.nhip())
        assert abs(sau - truoc) <= BUOC_DOC + 1e-12
        truoc = sau
    assert truoc == pytest.approx(0.15)


def test_lenh_hop_le():
    p = _phim()
    p.dat_muc(0.5)
    for ten in ('tien', 'lui', 'trai', 'phai'):
        p.nhan(ten)
        for _ in range(8):
            assert lenh_hop_le(p.nhip(), 4, 1.0)
        p.nha(ten)
    while (u := p.nhip()) is not None:
        assert lenh_hop_le(u, 4, 1.0)
