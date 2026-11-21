"""Cong lenh (cong_lenh.py) cua canhtay_kit_v2 - CHI kep gioi han khop + bo NaN/inf, KHONG con
san/vat can (user chot 04/10/2026, giong CT3). Tay di toi dung goc da kep, ke ca xuong duoi mat de va
xuyen qua chinh no. File nay o canhtay_kit_v2/ghi_de/test/ - xoay_he_truc.py chep de len goi sinh ra.
test_hai_ban_sao_y_het (cong_lenh/kiem_cong_lenh y het nhom7) nam ben canhtay_nhom7."""
import copy
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from ament_index_python.packages import PackageNotFoundError
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_kit import cong_lenh as cl

GOI = 'canhtay_kit'
KHOP = ['joint_%d' % i for i in range(1, 7)]
GOI_SRC = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
# goc URDF, trong tam; goc nguoi dung [0, -100, 60, 0, 0, 0] do (qua DAU): dong_hoc.tcp cho
# dau tay z = -106.3 mm, DUOI mat de (kiem_gioi_han kiem tren Gazebo)
DUOI_DE = {'joint_1': 0.0, 'joint_2': math.radians(100), 'joint_3': math.radians(-60),
           'joint_4': 0.0, 'joint_5': 0.0, 'joint_6': 0.0}


@pytest.fixture(scope='module')
def mh():
    try:
        return cl.MoHinh.tu_goi(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build %s' % GOI)


def _lenh(goc, giay=2.0, ten=KHOP):
    m = JointTrajectory()
    m.joint_names = list(ten)
    d = JointTrajectoryPoint()
    d.positions = [float(x) for x in goc]
    d.time_from_start = Duration(sec=int(giay), nanosec=int(round((giay % 1) * 1e9)))
    m.points = [d]
    return m


def _giua(mh):
    return [sum(mh.gioi_han[t]) / 2 for t in KHOP]


def test_gioi_han_du_6_khop_bo_tcp_joint(mh):
    assert sorted(mh.gioi_han) == KHOP


def test_cong_khong_con_chan_san():
    code = open(cl.__file__).read().split('"""', 2)[2]          # bo docstring module
    for chu in ('vat_can', 'khoang_ho', 'BIEN_SAN', 'ban_ve.sdf', 'JointState', 'q_hien'):
        assert chu not in code, chu


@pytest.mark.parametrize('k', range(6))
@pytest.mark.parametrize('vuot', [0.5, 3.0])
def test_vuot_gioi_han_dung_dung_gioi_han_khop_khac_toi_dich(mh, k, vuot):
    lo, hi = mh.gioi_han[KHOP[k]]
    for dich, bien in ((hi + vuot, hi), (lo - vuot, lo)):
        goc = _giua(mh)
        goc[k] = dich
        ra, ghi = cl.loc_lenh(mh, _lenh(goc))
        mong = _giua(mh)
        mong[k] = bien
        assert list(ra.points[0].positions) == mong
        assert len(ghi) == 1 and KHOP[k] in ghi[0]


def test_lenh_trong_tam_di_nguyen(mh):
    r = np.random.default_rng(7)
    for _ in range(300):
        goc = [r.uniform(*mh.gioi_han[t]) for t in KHOP]
        ra, ghi = cl.loc_lenh(mh, _lenh(goc))
        assert list(ra.points[0].positions) == goc and ghi == []


def test_lenh_dua_dau_tay_duoi_mat_de_di_nguyen(mh):
    goc = [DUOI_DE[t] for t in KHOP]
    ra, ghi = cl.loc_lenh(mh, _lenh(goc))
    assert list(ra.points[0].positions) == goc and ghi == []


def test_ten_dao_thu_tu_van_kep_dung_khop(mh):
    ten = list(reversed(KHOP))
    goc = [sum(mh.gioi_han[t]) / 2 for t in ten]
    goc[0] = 99.0                                                   # joint_6
    ra, _ = cl.loc_lenh(mh, _lenh(goc, ten=ten))
    assert ra.points[0].positions[0] == mh.gioi_han['joint_6'][1]


def test_lenh_thieu_ten_chuyen_nguyen_xi(mh):
    m = _lenh([0.0] * 4, ten=KHOP[:4])
    ra, ghi = cl.loc_lenh(mh, m)
    assert ra is m and 'nguyen xi' in ghi[0]


@pytest.mark.parametrize('xau', [float('nan'), float('inf'), -float('inf')])
def test_lenh_co_nan_inf_bi_bo(mh, xau):
    goc = _giua(mh)
    goc[2] = xau
    ra, ghi = cl.loc_lenh(mh, _lenh(goc))
    assert ra is None and 'NaN' in ghi[0]


def test_nhieu_diem_kep_tung_diem(mh):
    m = _lenh(_giua(mh), giay=1.0)
    d2 = copy.deepcopy(m.points[0])
    d2.positions = [9.0] * 6
    d2.time_from_start = Duration(sec=3)
    m.points.append(d2)
    ra, _ = cl.loc_lenh(mh, m)
    assert list(ra.points[0].positions) == _giua(mh)
    assert list(ra.points[1].positions) == [mh.gioi_han[t][1] for t in KHOP]
    assert ra.points[1].time_from_start.sec == 3


def test_lenh_goc_khong_bi_sua(mh):
    m = _lenh([9.0] * 6)
    cl.loc_lenh(mh, m)
    assert list(m.points[0].positions) == [9.0] * 6


def test_world_pgs_khong_co_model_nao():
    w = ET.parse(os.path.join(GOI_SRC, 'worlds', 'ban_ve.sdf')).getroot().find('world')
    assert w.findall('model') == []
    assert w.find('physics/dart/solver/solver_type').text.strip() == 'pgs'


def test_duoi_de_that_su_duoi_mat_de_theo_dh():
    from canhtay_kit import dong_hoc as dh
    q = dh.tu_urdf(np.array([DUOI_DE[t] for t in KHOP]))
    assert dh.tcp(q)[2] < -0.05


def test_gioi_han_lay_thang_tu_urdf_goc(mh):
    from canhtay_kit import dong_hoc as dh
    for (ten, _, _, _, lo, hi) in dh.doc_khop():
        assert mh.gioi_han[ten] == pytest.approx((lo, hi), abs=1e-9)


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
    # kit: tcp_joint (revolute 0..0) chi co trong URDF Gazebo (use_gazebo=true) - dung URDF ma
    # gazebo.launch.py dua vao noi_rong_gioi_han (khac nhom7: co tcp_joint ca khi khong Gazebo)
    import xacro
    from ament_index_python.packages import get_package_share_directory
    try:
        d = get_package_share_directory(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_kit')
    goc = xacro.process_file(os.path.join(d, 'urdf', 'canhtay.urdf.xacro'),
                             mappings={'use_gazebo': 'true'}).toxml()

    def gh(x):
        return {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
                for j in ET.fromstring(x).findall('joint') if j.find('limit') is not None}

    a, b = gh(goc), gh(cl.noi_rong_gioi_han(goc))
    assert cl.BIEN_VAT_LY == pytest.approx(math.radians(5))
    for t in KHOP:
        assert b[t] == pytest.approx((a[t][0] - cl.BIEN_VAT_LY, a[t][1] + cl.BIEN_VAT_LY)), t
    assert b['tcp_joint'] == a['tcp_joint'] == (0.0, 0.0)
