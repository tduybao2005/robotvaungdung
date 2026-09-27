"""Cong lenh (cong_lenh.py) tren mo hinh canhtay_nhom7.

Tu the 'Gazebo dung that' do 27/09/2026: gui lenh dam san vao Gazebo (DART, bo giai PGS), doc
/joint_states luc tay nam im tren thot - mo hinh va cham phai cho khoang ho ~0 o do.
"""
import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_nhom7 import cong_lenh as cl

GOI = 'canhtay_nhom7'
KHOP = ['joint_%d' % i for i in range(1, 7)]
NUA_PI = 1.570796                       # gioi han URDF +-90 do (in %.6f)
DAM_SAN = [0, 1.5, 1.5, 1.5, 0, 0]      # rad - lenh lam Gazebo abort (Dantzig) 27/09/2026
GAZEBO_DUNG = [[0, 48.7, 58.8, 85.9, 0, 0], [0, 65.63, 26.245, 67.5, 0, 0]]    # do


@pytest.fixture(scope='module')
def mh():
    try:
        return cl.MoHinh.tu_goi(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_nhom7')


def _lenh(goc, giay=2.0, ten=KHOP):
    m = JointTrajectory()
    m.joint_names = list(ten)
    d = JointTrajectoryPoint()
    d.positions = [float(x) for x in goc]
    d.time_from_start = Duration(sec=int(giay), nanosec=int(round((giay % 1) * 1e9)))
    m.points = [d]
    return m


def _q(goc_do):
    return dict(zip(KHOP, np.radians(goc_do)))


def _giay(d):
    return d.sec + d.nanosec * 1e-9


def test_gioi_han_du_6_khop_bo_tcp_joint(mh):
    assert sorted(mh.gioi_han) == KHOP
    for t in KHOP:
        assert mh.gioi_han[t] == pytest.approx((-NUA_PI, NUA_PI), abs=1e-9), t


def test_chi_kiem_6_link_quay(mh):
    assert sorted(mh.dinh) == ['link_%d' % i for i in range(1, 7)]
    assert all(len(v) > 50 for v in mh.dinh.values())


def test_fk_tcp_tai_base_trung_khop_json(mh):
    with open(os.path.join(get_package_share_directory(GOI), 'config', 'khop.json')) as f:
        tcp = np.array(json.load(f)['tcp_mm']) / 1000.0
    assert np.allclose(cl.khung(mh.chuoi, {})['tcp'][1], tcp, atol=5e-6)


def test_fk_khop_1_quay_90_do_xoay_tcp_quanh_truc_z(mh):
    # truc khop 1 = +Z di qua x = y = 0 (khop.json truc_mm joint_1)
    p0 = cl.khung(mh.chuoi, {})['tcp'][1]
    p = cl.khung(mh.chuoi, {'joint_1': math.pi / 2})['tcp'][1]
    assert np.allclose(p, [-p0[1], p0[0], p0[2]], atol=1e-6)


def test_vat_can_doc_tu_world(mh):
    mat = [v for v in mh.vat_can if v[0] == 'mat']
    tru = [v for v in mh.vat_can if v[0] == 'tru']
    assert len(mat) == 1 and len(tru) == 1
    assert mat[0][1] == pytest.approx(-0.0345)
    assert tru[0][1:] == pytest.approx((-0.02522, 0.00075, 0.0, 0.13225), abs=1e-9)


def test_khoang_ho_base_xa_san(mh):
    assert mh.khoang_ho({}) > 0.05


@pytest.mark.parametrize('goc_do', GAZEBO_DUNG)
def test_khoang_ho_trung_cho_gazebo_dung_that(mh, goc_do):
    assert abs(mh.khoang_ho(_q(goc_do))) < 0.002


def test_goc_vuot_gioi_han_kep_ve_dung_gioi_han(mh):
    ra, ghi = cl.loc_lenh(mh, _lenh([-3.0, 0, 0, 2.5, 0, 0]), _q([0] * 6))
    d = ra.points[0]
    assert d.positions[0] == pytest.approx(-NUA_PI, abs=1e-9)
    assert d.positions[3] == pytest.approx(NUA_PI, abs=1e-9)
    assert list(d.positions[1:3]) + list(d.positions[4:]) == [0.0] * 4
    assert any('joint_4' in g for g in ghi) and any('joint_1' in g for g in ghi)


def test_lenh_trong_tam_xa_san_di_nguyen(mh):
    goc = [0.3, 0.2, -0.3, -0.5, 0, 0]
    ra, ghi = cl.loc_lenh(mh, _lenh(goc), _q([0] * 6))
    assert list(ra.points[0].positions) == pytest.approx(goc) and ghi == []
    assert _giay(ra.points[0].time_from_start) == pytest.approx(2.0)


def test_lenh_dam_san_bi_cat_dung_tren_san(mh):
    ra, ghi = cl.loc_lenh(mh, _lenh(DAM_SAN), _q([0] * 6))
    assert len(ra.points) == 1 and any('cham thot/san' in g for g in ghi)
    q = np.array(ra.points[0].positions)
    s = q[1] / DAM_SAN[1]
    assert 0.1 < s < 1.0
    assert np.allclose(q, s * np.array(DAM_SAN), atol=1e-9)          # nam tren doan thang
    assert _giay(ra.points[0].time_from_start) == pytest.approx(2.0 * s, abs=1e-6)
    assert cl.BIEN_SAN - 1e-4 <= mh.khoang_ho(dict(zip(KHOP, q))) <= cl.BIEN_SAN + 1e-3


def test_gui_lai_lenh_dam_san_khong_lun_them(mh):
    ra, _ = cl.loc_lenh(mh, _lenh(DAM_SAN), _q([0] * 6))
    q1 = dict(zip(KHOP, ra.points[0].positions))
    ra2, ghi = cl.loc_lenh(mh, _lenh(DAM_SAN), q1)
    q2 = dict(zip(KHOP, ra2.points[0].positions))
    assert any('cham thot/san' in g for g in ghi)
    assert mh.khoang_ho(q2) >= mh.khoang_ho(q1) - cl.DUNG_SAI_SAN - 1e-4


def test_gui_lai_lenh_dam_san_30_lan_khong_lun_dan(mh):
    # 27/09/2026: nguong 'khoang ho dau - DUNG_SAI_SAN' cho moi lan gui lai lun them 0.5 mm,
    # 30 lan la lun 12.5 mm vao thot. San phai la TUYET DOI.
    q, bo = _q([0] * 6), 0
    for _ in range(30):
        ra, _ = cl.loc_lenh(mh, _lenh(DAM_SAN), q)
        if ra is None:                                   # bi bo: tay dung yen
            bo += 1
            continue
        q = dict(zip(KHOP, ra.points[0].positions))
    assert mh.khoang_ho(q) >= cl.BIEN_SAN - cl.DUNG_SAI_SAN - 1e-4
    assert bo == 28                      # lan 1 cat o 2 mm, lan 2 xuong 1.5 mm, sau do bo het


def test_ti_san_lenh_chi_ep_xuong_bi_bo_tay_dung_yen(mh):
    ra, _ = cl.loc_lenh(mh, _lenh(DAM_SAN), _q([0] * 6))
    q1 = dict(zip(KHOP, ra.points[0].positions))
    ra, _ = cl.loc_lenh(mh, _lenh(DAM_SAN), q1)
    q2 = dict(zip(KHOP, ra.points[0].positions))                 # 1.5 mm = san tuyet doi
    ra, ghi = cl.loc_lenh(mh, _lenh(DAM_SAN), q2)
    assert ra is None and 'giu lenh truoc' in ghi[-1]
    ra, ghi = cl.loc_lenh(mh, _lenh([0] * 6), q2)                # lenh ve van chay het
    assert list(ra.points[0].positions) == [0.0] * 6 and ghi == []


def test_quy_dao_nhieu_diem_diem_sau_chi_ep_xuong_bi_bo(mh):
    """Diem dau = cho dang ti san (kieu planner), diem sau ep xuong -> con dung diem dau, khong
    trung time_from_start (JTC tu choi ca lenh), bo velocities o diem cuoi (JTC doi = 0)."""
    ra, _ = cl.loc_lenh(mh, _lenh(DAM_SAN), _q([0] * 6))
    q1 = dict(zip(KHOP, ra.points[0].positions))
    ra, _ = cl.loc_lenh(mh, _lenh(DAM_SAN), q1)
    q2 = [ra.points[0].positions[i] for i in range(6)]
    m = _lenh(q2, giay=1.0)
    d = JointTrajectoryPoint()
    d.positions = [float(x) for x in DAM_SAN]
    d.time_from_start = Duration(sec=3)
    m.points.append(d)
    for d in m.points:
        d.velocities = [0.1] * 6
    ra, ghi = cl.loc_lenh(mh, m, dict(zip(KHOP, q2)))
    assert len(ra.points) == 1 and list(ra.points[0].positions) == pytest.approx(q2)
    assert list(ra.points[0].velocities) == [] and _giay(ra.points[0].time_from_start) == 1.0
    assert 'giu lenh truoc' in ghi[-1] and len(m.points) == 2


def test_bam_tang_khop_2_lien_tuc_khong_lun_dan(mh):
    """Kieu bang chinh khop: bam +10 do khop 2 lien tuc (dich moi lan sau hon)."""
    q, dat = _q([0, 0, 60, 0, 0, 0]), _q([0, 0, 60, 0, 0, 0])
    for _ in range(30):
        dat['joint_2'] = mh.kep('joint_2', dat['joint_2'] + math.radians(10))
        ra, _ = cl.loc_lenh(mh, _lenh([dat[t] for t in KHOP]), q)
        if ra is not None:
            q = dict(zip(KHOP, ra.points[0].positions))
    assert mh.khoang_ho(q) >= cl.BIEN_SAN - cl.DUNG_SAI_SAN - 1e-4


def test_dang_cham_san_ve_base_luon_di_duoc_lun_them_khong(mh):
    o_san = _q(GAZEBO_DUNG[0])                   # Gazebo dang tì thot, khoang ho ~ -0.7 mm
    ra, ghi = cl.loc_lenh(mh, _lenh([0] * 6), o_san)
    assert list(ra.points[0].positions) == [0.0] * 6 and ghi == []
    ra, ghi = cl.loc_lenh(mh, _lenh(DAM_SAN), o_san)       # dang lun ma lenh chi ep xuong them
    assert ra is None and 'giu lenh truoc' in ghi[-1]


def test_quy_dao_nhieu_diem_cat_tai_doan_dam_san(mh):
    m = _lenh([0, 0.3, 0, 0, 0, 0], giay=1.0)
    for goc, giay in ((DAM_SAN, 3), ([0] * 6, 5)):
        d = JointTrajectoryPoint()
        d.positions = [float(x) for x in goc]
        d.time_from_start = Duration(sec=giay)
        m.points.append(d)
    for d in m.points:
        d.velocities = [0.0] * 6
    ra, ghi = cl.loc_lenh(mh, m, _q([0] * 6))
    assert len(ra.points) == 2
    assert list(ra.points[0].positions) == pytest.approx([0, 0.3, 0, 0, 0, 0])
    assert list(ra.points[0].velocities) == [0.0] * 6
    cuoi = ra.points[1]
    assert list(cuoi.velocities) == [] and 1.0 < _giay(cuoi.time_from_start) < 3.0
    assert mh.khoang_ho(dict(zip(KHOP, cuoi.positions))) >= cl.BIEN_SAN - 1e-4
    assert len(m.points) == 3                                # lenh goc khong bi sua


def test_ten_khop_dao_thu_tu_van_kep_dung_khop(mh):
    ten = KHOP[::-1]                                          # joint_6 .. joint_1
    ra, _ = cl.loc_lenh(mh, _lenh([0, 0, 2.5, 0, 0, 0], ten=ten), _q([0] * 6))
    assert list(ra.joint_names) == ten
    assert ra.points[0].positions[2] == pytest.approx(NUA_PI, abs=1e-9)    # o 2 = joint_4


def test_lenh_thieu_ten_chuyen_nguyen_xi(mh):
    m = _lenh([0, 0, 0, 2.5], ten=KHOP[:4])
    ra, ghi = cl.loc_lenh(mh, m, _q([0] * 6))
    assert ra is m and 'nguyen xi' in ghi[0]


def test_lenh_co_nan_bi_bo(mh):
    ra, ghi = cl.loc_lenh(mh, _lenh([0, float('nan'), 0, 0, 0, 0]), _q([0] * 6))
    assert ra is None and 'NaN' in ghi[0]


def test_loi_kiem_san_van_cho_lenh_da_kep_di_qua(mh, monkeypatch):
    def hong(q):
        raise RuntimeError('gia lap')
    monkeypatch.setattr(mh, 'khoang_ho', hong)
    ra, ghi = cl.loc_lenh(mh, _lenh([0, 0, 0, 2.5, 0, 0]), _q([0] * 6))
    assert ra.points[0].positions[3] == pytest.approx(NUA_PI, abs=1e-9)
    assert any(g.startswith('LOI') for g in ghi)


def test_node_chi_nhan_lenh_khi_da_noi_toi_controller(mh, monkeypatch):
    """27/09/2026: cong vua bat da nhan lenh, chuyen tiep khi DDS chua noi toi arm_controller ->
    mat lenh dau (1/8 lan tren Gazebo). Cong chi nghe TOPIC_VAO khi TOPIC_RA da co subscriber."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=97)
    try:
        ex = SingleThreadedExecutor(context=ctx)
        cong = cl.CongLenh(mh, context=ctx)
        ex.add_node(cong)
        for _ in range(20):
            ex.spin_once(timeout_sec=0.05)
        assert cong.sub is None                          # chua ai nghe TOPIC_RA
        gia_controller = Node('gia_arm_controller', context=ctx)
        gia_controller.create_subscription(JointTrajectory, cl.TOPIC_RA, lambda m: None, 10)
        ex.add_node(gia_controller)
        for _ in range(200):
            ex.spin_once(timeout_sec=0.05)
            if cong.sub is not None:
                break
        assert cong.sub is not None and cong.sub.topic_name == cl.TOPIC_VAO
    finally:
        rclpy.shutdown(context=ctx)


def test_noi_rong_gioi_han_chi_khop_quay_co_tam():
    try:
        goc = cl.doc_urdf(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_nhom7')

    def gh(x):
        return {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
                for j in ET.fromstring(x).findall('joint') if j.find('limit') is not None}

    a, b = gh(goc), gh(cl.noi_rong_gioi_han(goc))
    assert cl.BIEN_VAT_LY == pytest.approx(math.radians(5))
    for t in KHOP:
        assert b[t] == pytest.approx((a[t][0] - cl.BIEN_VAT_LY, a[t][1] + cl.BIEN_VAT_LY)), t
    assert b['tcp_joint'] == a['tcp_joint'] == (0.0, 0.0)


def test_world_dung_bo_giai_pgs():
    try:
        d = get_package_share_directory(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_nhom7')
    w = ET.parse(os.path.join(d, 'worlds', 'ban_ve.sdf')).getroot()
    assert w.findtext('world/physics/dart/solver/solver_type') == 'pgs'


def test_hai_ban_sao_y_het():
    """cong_lenh.py + kiem_cong_lenh.py phai giong HET ban trong canhtay_kit (docstring cong_lenh)."""
    day = os.path.dirname(os.path.realpath(cl.__file__))       # .../canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7
    kia = os.path.join(day, '..', '..', '..', '..', 'canhtay_moi', 'ros2', 'canhtay_kit', 'canhtay_kit')
    for ten in ('cong_lenh.py', 'kiem_cong_lenh.py'):
        b = os.path.join(kia, ten)
        if not os.path.isfile(b):
            pytest.skip('khong thay ban canhtay_kit: %s' % b)
        with open(os.path.join(day, ten), 'rb') as f1, open(b, 'rb') as f2:
            assert f1.read() == f2.read(), ten
