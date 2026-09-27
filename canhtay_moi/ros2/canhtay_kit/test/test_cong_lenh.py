"""Cong lenh (cong_lenh.py - BAN SAO Y HET ben canhtay_nhom7) tren mo hinh canhtay_kit.

Tu the 'Gazebo dung that' do 27/09/2026 (goc URDF, do): gui lenh dam thot/san vao Gazebo (PGS),
doc /joint_states luc tay nam im - mo hinh va cham phai cho khoang ho ~0 o do.
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_kit import cong_lenh as cl
from canhtay_kit import dong_hoc as dh

GOI = 'canhtay_kit'
KHOP = ['joint_%d' % i for i in range(1, 7)]
GAZEBO_DUNG = [[0, 43.837, 0, 0, 0, 0], [0, 53.056, -36.954, 108.862, 0, 0],
               [0, 75.784, -85.944, 108.862, 0, 0], [24.962, 64.617, 0, -51.566, 0, 0]]


@pytest.fixture(scope='module')
def mh():
    try:
        return cl.MoHinh.tu_goi(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_kit')


def _lenh(goc, giay=2.0):
    m = JointTrajectory()
    m.joint_names = list(KHOP)
    d = JointTrajectoryPoint()
    d.positions = [float(x) for x in goc]
    d.time_from_start = Duration(sec=int(giay))
    m.points = [d]
    return m


def test_gioi_han_lay_thang_tu_urdf(mh):
    assert sorted(mh.gioi_han) == KHOP
    assert mh.gioi_han['joint_2'] == pytest.approx((-0.368264, 2.268928))


def test_fk_trung_dong_hoc_tcp_urdf(mh):
    """FK cua cong (URDF goc) = duong URDF doc lap da kiem cua dong_hoc.py."""
    rng = np.random.default_rng(3)
    for _ in range(20):
        q = np.array([rng.uniform(*mh.gioi_han[t]) for t in KHOP])
        R, p = cl.khung(mh.chuoi, dict(zip(KHOP, q)))['link_6']
        assert np.allclose(p + R @ dh.DIEM_TCP, dh.tcp_urdf(dh.tu_urdf(q)), atol=1e-9)


@pytest.mark.parametrize('goc_do', GAZEBO_DUNG)
def test_khoang_ho_trung_cho_gazebo_dung_that(mh, goc_do):
    assert abs(mh.khoang_ho(dict(zip(KHOP, np.radians(goc_do))))) < 0.002


def test_khoang_ho_base_va_truoc_khi_cham(mh):
    assert mh.khoang_ho({}) > 0.05
    assert mh.khoang_ho({'joint_2': math.radians(40)}) > 0.015


def test_khop_2_ha_qua_gioi_han_dung_tren_thot(mh):
    ra, ghi = cl.loc_lenh(mh, _lenh([0, 3.0, 0, 0, 0, 0]), dict.fromkeys(KHOP, 0.0))
    q2 = math.degrees(ra.points[0].positions[1])
    assert 40.0 < q2 < 43.837                        # Gazebo tì thot o 43.837 do
    assert any('kep' in g for g in ghi) and any('cham thot/san' in g for g in ghi)


def test_bam_tang_khop_2_lien_tuc_van_dung_tren_thot(mh):
    """bang_khop: bam +10 do khop 2 lien tuc toi 130 do - tay dung tren thot, khong lun dan."""
    q, dat = dict.fromkeys(KHOP, 0.0), dict.fromkeys(KHOP, 0.0)
    for _ in range(30):
        dat['joint_2'] = mh.kep('joint_2', dat['joint_2'] + math.radians(10))
        ra, _ = cl.loc_lenh(mh, _lenh([dat[t] for t in KHOP]), q)
        if ra is not None:                               # None = tay dang ti thot, lenh bi bo
            q = dict(zip(KHOP, ra.points[0].positions))
    assert math.degrees(q['joint_2']) < 43.837
    assert mh.khoang_ho(q) >= cl.BIEN_SAN - cl.DUNG_SAI_SAN - 1e-4


def test_world_dung_bo_giai_pgs():
    try:
        d = get_package_share_directory(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_kit')
    w = ET.parse(os.path.join(d, 'worlds', 'ban_ve.sdf')).getroot()
    assert w.findtext('world/physics/dart/solver/solver_type') == 'pgs'
