"""Kiem world Gazebo: canh tay bat thang len THOT GO TRON, mat tren thot la z = 0."""
import os
import xml.etree.ElementTree as ET

import pytest

GOI = 'canhtay_kit'
# User do 19/09/2026: "day 3.4 gan 3.5 cm, duong kinh 26.4 gan 26.5 cm" -> lay diem giua.
DAY = 0.0345
BAN_KINH = 0.13225
# Robot KHONG dung tam thot. User do: mep ngoai tam de - mep ve phia canh tay chia ra -
# cach mep thot 8.95 cm. Mep do trong CAD o x = +12.52 mm, nen tam thot o
#   x = 0.0895 + 0.01252 - 0.13225 = -0.03023 m
TAM_THOT_X = -0.02522
TAM_THOT_Y = 0.00075
# 4 khoang tu mep de toi mep thot, user do 19/09/2026 (m): +X, -X, +Y, -Y
DO_MEP = (0.0895, 0.0830, 0.0850, 0.0850)
BAO_DE = (-0.06945, 0.01252, -0.04425, 0.04575)      # xa, xb, ya, yb tu base_link.stl


def _world():
    for goc in os.environ.get('AMENT_PREFIX_PATH', '').split(':'):
        d = os.path.join(goc, 'share', GOI, 'worlds', 'ban_ve.sdf')
        if os.path.isfile(d):
            return ET.parse(d).getroot()
    pytest.skip('chua colcon build canhtay_kit')


def _thot():
    m = _world().find("world/model[@name='thot_go']")
    assert m is not None, 'khong tim thay model thot_go'
    pose = [float(x) for x in m.find('pose').text.split()]
    link = m.find("link[@name='thot']")
    lp = [float(x) for x in link.find('pose').text.split()]
    hinh = link.find('visual/geometry/cylinder')
    return pose, lp, float(hinh.find('radius').text), float(hinh.find('length').text)


def test_thot_dung_kich_thuoc_user_do():
    _, _, r, l = _thot()
    assert r == pytest.approx(BAN_KINH), 'ban kinh thot sai: %.5f' % r
    assert l == pytest.approx(DAY), 'day thot sai: %.5f' % l


def test_mat_tren_thot_dung_bang_z_0():
    """z = 0 la goc he base_link. Thot lech thi robot lo lung hoac lun vao go."""
    pose, lp, _, l = _thot()
    assert abs(pose[2] + lp[2] + l / 2) < 1e-9, 'mat tren thot khong o z = 0'


def test_thot_dat_dung_cho_user_do():
    """Robot LECH 30 mm khoi tam thot, ve phia canh tay chia ra.

    Dich THOT chu khong dich robot: goc the gioi la goc base_link, moi so do trong he
    robot (truc khop, hang lo de, bang DH) deu neo vao do.
    """
    pose, lp, r, _ = _thot()
    x, y = pose[0] + lp[0], pose[1] + lp[1]
    assert x == pytest.approx(TAM_THOT_X, abs=1e-5), 'tam thot o x = %.5f' % x
    assert y == pytest.approx(TAM_THOT_Y, abs=1e-5), 'tam thot o y = %.5f' % y
    # tai lai 4 phep do cua user. Nguong 6 mm vi bon so do do ngu y thot O257.2 trong khi
    # ta dang giu O264.5 theo phep do truc tiep - chenh nay CHUA giai quyet, xem ghi chu
    # trong ban_ve.sdf. Test se chat lai duoc khi do lai be rong tam de.
    xa, xb, ya, yb = BAO_DE
    tinh = ((x + r) - xb, xa - (x - r), (y + r) - yb, ya - (y - r))
    for t, d in zip(tinh, DO_MEP):
        assert abs(t - d) < 0.006, 'lech %+.1f mm so voi so user do' % ((t - d) * 1000)


def test_ca_tam_de_van_nam_tron_tren_thot():
    """Dich thot 30 mm ma quen kiem thi co the day mot goc de tho ra ngoai."""
    import numpy as np
    pose, lp, r, _ = _thot()
    x0 = pose[0] + lp[0]
    xa, xb, ya, yb = BAO_DE
    for gx, gy in ((xa, ya), (xb, ya), (xb, yb), (xa, yb)):
        assert np.hypot(gx - x0, gy - (pose[1] + lp[1])) < r, 'goc de (%g, %g) tho ra ngoai thot' % (gx, gy)


def test_san_nha_do_sat_day_thot():
    """Thot dat thang xuong san - da bo ban, mica va thanh nhom."""
    m = _world().find("world/model[@name='san_nha']")
    z = float(m.find('pose').text.split()[2])
    assert z == pytest.approx(-DAY), 'san nha o %.4f, phai o %.4f' % (z, -DAY)


def test_da_bo_han_ban_mica_va_thanh_nhom():
    """User chot ngoai doi khong con nhung thu nay - de lai la mo phong sai hien truong."""
    ten = {m.get('name') for m in _world().findall('world/model')}
    assert 'ban_ve' not in ten, 'cai ban van con trong world'
    assert ten == {'san_nha', 'thot_go'}, ten


def test_thot_NHO_HON_tam_voi_cua_tay():
    """Ghim su that hinh hoc: ban kinh thot 132 mm ma tay vuon 298 mm.

    Tay chia han ra ngoai mep thot - dung nhu ngoai doi. Test do nghia la ai do nhap
    nham kich thuoc thot thanh to hon ca tam voi.
    """
    _, _, r, _ = _thot()
    assert r < 0.20, 'thot to bat thuong: ban kinh %.3f m' % r


# --------------------------------------------- kiem cheo: tay co dung thot dung cho khong

def _dinh_link():
    """[ndarray(n,3)] dinh mesh cua 6 link, don vi met, da thua bot cho nhanh."""
    import struct

    import numpy as np
    d = None
    for goc in os.environ.get('AMENT_PREFIX_PATH', '').split(':'):
        t = os.path.join(goc, 'share', GOI, 'meshes')
        if os.path.isdir(t):
            d = t
            break
    if d is None:
        pytest.skip('chua colcon build canhtay_kit')
    ra = []
    for i in range(1, 7):
        raw = open(os.path.join(d, 'link_%d.stl' % i), 'rb').read()
        n = struct.unpack('<I', raw[80:84])[0]
        v = np.frombuffer(bytearray(raw[84:84 + n * 50]), dtype=np.uint8).reshape(n, 50)[:, 12:48].copy()
        P = v.view('<f4').reshape(n * 3, 3).astype(float) / 1000.0
        ra.append(np.unique(P.round(4), axis=0)[::7])
    return ra


def _q2_dung_thot(q3_do, dinh):
    """Goc khop 2 (do) dau tien lam mot phan canh tay thut xuong duoi mat thot."""
    import numpy as np
    from canhtay_kit import dong_hoc as dh
    kh = dh.doc_khop()
    for q2 in range(0, -141, -5):
        P, RL, _ = dh.khung(np.deg2rad([0, q2, q3_do, 0, 0, 0]), kh)
        for i in range(6):
            W = (RL[i] @ dinh[i].T).T + P[i]
            tren = W[np.hypot(W[:, 0] - TAM_THOT_X, W[:, 1] - TAM_THOT_Y) <= BAN_KINH]
            if len(tren) and tren[:, 2].min() < 0.0:
                return q2
    return None


def test_thot_giai_thich_dung_gioi_han_duoi_cua_khop_2():
    """KIEM CHEO DOC LAP manh nhat hien co.

    User ghi trong thong_so_motor.md: "min 675 vi se dung thot go, 675 khi khop 3 o 2175,
    con khong thi se dung thot go TRUOC khi 675". Mo hinh (kich thuoc thot + base/do doc
    khop 2, 3 + chieu dai khau tu CAD) phai tai lai duoc CA HAI ve cau do.

    Test do nghia la mot trong nhung thu sau da sai: kich thuoc thot, cao do mat thot,
    hieu chuan khop 2 hoac 3, hay chieu dai khau trong CAD.
    """
    from canhtay_kit import xung as xg
    dinh = _dinh_link()
    b = xg.doc_base()
    q3_gap = (2175.0 - b[3]['base_us']) / b[3]['us_moi_do']
    assert _q2_dung_thot(q3_gap, dinh) == -130, 'khop 3 gap len thi phai dung thot dung o -130 do'
    q2_base = _q2_dung_thot(0.0, dinh)
    assert q2_base is not None and q2_base > -130, \
        'khop 3 o base thi phai dung thot SOM HON -130 do, dang %s' % q2_base
