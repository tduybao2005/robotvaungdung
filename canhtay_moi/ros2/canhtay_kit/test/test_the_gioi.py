"""Kiem world Gazebo: robot phai dung GIUA mat ban va mat ban phai do sat day thot go."""
import os
import xml.etree.ElementTree as ET

import pytest

GOI = 'canhtay_kit'
THO_DAY = 0.040          # day thot go tron - mat tren thot la z = 0 = goc base_link


def _world():
    for goc in os.environ.get('AMENT_PREFIX_PATH', '').split(':'):
        d = os.path.join(goc, 'share', GOI, 'worlds', 'ban_ve.sdf')
        if os.path.isfile(d):
            return ET.parse(d).getroot()
    pytest.skip('chua colcon build canhtay_kit')


def _ban():
    m = _world().find("world/model[@name='ban_ve']")
    pose = [float(x) for x in m.find('pose').text.split()]
    link = m.find("link[@name='mat_ban']")
    lp = [float(x) for x in link.find('pose').text.split()]
    kt = [float(x) for x in link.find('visual/geometry/box/size').text.split()]
    return pose, lp, kt


def test_robot_dung_giua_mat_ban():
    """Robot luon o goc the gioi, nen tam ban phai la (0, 0) thi robot moi o giua.

    Truoc day tam ban o y = -0.2 lam robot nam cach mep +Y chi 0.2 m - nhin nhu sap roi
    khoi ban. Sua bang cach dich BAN, khong duoc dich robot: goc the gioi = goc base_link,
    moi so do trong he robot (truc khop, hang lo de, bang DH sau nay) deu neo vao do.
    """
    pose, _, kt = _ban()
    assert abs(pose[0]) < 1e-9 and abs(pose[1]) < 1e-9, 'tam ban khong o goc: %s' % pose[:2]
    assert min(kt[0] / 2, kt[1] / 2) >= 0.35, 'ban qua nho, mep cach robot %.3f m' % min(kt[:2])


def test_mat_ban_do_sat_day_thot_go():
    """Mat tren cua ban phai o z = -0.040 de thot go day 40 mm tì len vua khit."""
    pose, lp, kt = _ban()
    assert abs(pose[2] + lp[2] + kt[2] / 2 + THO_DAY) < 1e-9, 'mat ban khong khop day thot'


def test_4_chan_ban_nam_duoi_4_goc_mat_ban():
    """Doi tam ban ma quen chan ban thi ban se dung mot chan lo lung ngoai khong khi."""
    m = _world().find("world/model[@name='ban_ve']")
    _, _, kt = _ban()
    chan = [[float(x) for x in l.find('pose').text.split()][:2]
            for l in m.findall('link') if l.get('name').startswith('chan_')]
    assert len(chan) == 4, len(chan)
    for x, y in chan:
        assert abs(x) < kt[0] / 2 and abs(y) < kt[1] / 2, 'chan (%g, %g) thò ra ngoai mat ban' % (x, y)
