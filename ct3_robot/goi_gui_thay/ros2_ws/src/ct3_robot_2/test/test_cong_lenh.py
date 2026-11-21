"""Cong lenh CT3 (cong_lenh.py, phat trien tu nhom7; 02/10/2026 bo han phan chan san theo yeu cau
user) tren goi ct3_robot_2: kep +-90 do (khop vuot dung dung gioi han, khop khac toi dich), bo NaN/inf, thieu
ten chuyen nguyen xi, chi nghe khi da noi controller, noi rong 5 do luc spawn; world PGS KHONG co
model nao - lenh dua dau tay xuong duoi mat de (z < 0) di NGUYEN."""
import json
import math
import os
import re
import xml.etree.ElementTree as ET

import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ct3_robot_2 import cong_lenh as cl
from ct3_robot_2.kiem_cong_lenh import lenh

GOI = 'ct3_robot_2'
NUA_PI = 1.570796


@pytest.fixture(scope='module')
def mh():
    try:
        return cl.MoHinh.tu_goi(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build ' + GOI)


@pytest.fixture(scope='module')
def kj(mh):
    with open(os.path.join(get_package_share_directory(GOI), 'config', 'khop.json')) as f:
        return json.load(f)


@pytest.fixture(scope='module')
def khop(kj):
    return kj['khop']


def _l(khop, goc, ten=None):
    return lenh(dict(zip(ten or khop, goc)))


def test_gioi_han_pm90_moi_khop_bo_tcp_joint(mh, khop):
    assert sorted(mh.gioi_han) == sorted(khop)
    for t in khop:
        assert mh.gioi_han[t] == pytest.approx((-NUA_PI, NUA_PI), abs=1e-9), t


def test_cong_khong_con_chan_san():
    for ten in ('BIEN_SAN', 'DUNG_SAI_SAN', 'khoang_ho', 'doc_vat_can', 'doc_stl', 'phan_an_toan', 'khung'):
        assert not hasattr(cl, ten) and not hasattr(cl.MoHinh, ten), ten
    with open(cl.__file__) as f:
        nguon = f.read()
    assert not re.search(r'^\s*(import|from) (numpy|scipy)', nguon, re.M)


def test_khop_vuot_dung_gioi_han_khop_khac_toi_dich(mh, khop):
    goc = [0.0] * len(khop)
    goc[0], goc[1] = 3.0, 0.4
    ra, ghi = cl.loc_lenh(mh, _l(khop, goc))
    p = list(ra.points[0].positions)
    assert p[0] == pytest.approx(NUA_PI, abs=1e-6) and p[1] == 0.4
    assert p[2:] == [0.0] * (len(khop) - 2)
    assert len(ghi) == 1 and khop[0] in ghi[0]


@pytest.mark.parametrize('dau', [1.0, -1.0])
def test_moi_khop_vuot_dung_dung_gioi_han_cac_khop_khac_giu(mh, khop, dau):
    for t in khop:
        goc = [(dau * (NUA_PI + 0.5) if k == t else 0.0) for k in khop]
        ra, _ = cl.loc_lenh(mh, _l(khop, goc))
        p = list(ra.points[-1].positions)
        assert p[khop.index(t)] == pytest.approx(dau * NUA_PI, abs=1e-6), t
        assert all(v == 0.0 for k, v in zip(khop, p) if k != t), t
    ra, ghi = cl.loc_lenh(mh, _l(khop, [3.0 * dau] * len(khop)))
    assert list(ra.points[0].positions) == pytest.approx([dau * NUA_PI] * len(khop), abs=1e-6)
    assert len(ghi) == len(khop)


def test_lenh_trong_tam_di_nguyen(mh, khop):
    goc = [0.0] * len(khop)
    goc[0], goc[1] = 0.3, 0.2
    ra, ghi = cl.loc_lenh(mh, _l(khop, goc))
    assert list(ra.points[0].positions) == goc and ghi == []


def test_lenh_dua_dau_tay_duoi_mat_de_di_nguyen(mh, kj, khop):
    """Khong co san: tu the 'duoi_de' (test_urdf ghim dau tay z < -50 mm) qua cong KHONG bi sua."""
    goc = kj['vi_du']['duoi_de']
    m = _l(khop, goc)
    ra, ghi = cl.loc_lenh(mh, m)
    assert ghi == [] and list(ra.points[0].positions) == goc
    assert list(m.points[0].positions) == goc                  # lenh goc khong bi dong vao


def test_ten_dao_thu_tu_van_kep_dung_khop(mh, khop):
    ten = khop[::-1]
    goc = [0.0] * (len(khop) - 1) + [2.5]                 # vi tri cuoi = khop[0]
    ra, _ = cl.loc_lenh(mh, _l(khop, goc, ten))
    assert list(ra.joint_names) == ten and ra.points[0].positions[-1] == pytest.approx(NUA_PI, abs=1e-6)


def test_lenh_thieu_ten_chuyen_nguyen_xi(mh, khop):
    m = _l(khop[:-1], [0.0] * (len(khop) - 1))
    ra, ghi = cl.loc_lenh(mh, m)
    assert ra is m and 'nguyen xi' in ghi[0]


@pytest.mark.parametrize('xau', [float('nan'), float('inf')])
def test_lenh_co_nan_inf_bi_bo(mh, khop, xau):
    goc = [0.0] * len(khop)
    goc[1] = xau
    ra, ghi = cl.loc_lenh(mh, _l(khop, goc))
    assert ra is None and 'NaN' in ghi[0]


def test_nhieu_diem_kep_tung_diem(mh, khop):
    m = JointTrajectory()
    m.joint_names = list(khop)
    for i, g in enumerate((2.0, -2.0)):
        d = JointTrajectoryPoint()
        d.positions = [g] + [0.1] * (len(khop) - 1)
        d.time_from_start = Duration(sec=2 * (i + 1))
        m.points.append(d)
    ra, _ = cl.loc_lenh(mh, m)
    assert [p.positions[0] for p in ra.points] == pytest.approx([NUA_PI, -NUA_PI], abs=1e-6)
    assert all(list(p.positions[1:]) == [0.1] * (len(khop) - 1) for p in ra.points)


def test_node_chi_nhan_lenh_khi_da_noi_toi_controller(mh, monkeypatch):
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
        assert cong.sub is None
        gia = Node('gia_arm_controller', context=ctx)
        gia.create_subscription(JointTrajectory, cl.TOPIC_RA, lambda m: None, 10)
        ex.add_node(gia)
        for _ in range(200):
            ex.spin_once(timeout_sec=0.05)
            if cong.sub is not None:
                break
        assert cong.sub is not None and cong.sub.topic_name == cl.TOPIC_VAO
    finally:
        rclpy.shutdown(context=ctx)


def test_noi_rong_gioi_han_chi_khop_quay_co_tam(mh, khop):
    goc = cl.doc_urdf(GOI)

    def gh(x):
        return {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
                for j in ET.fromstring(x).findall('joint') if j.find('limit') is not None}

    a, b = gh(goc), gh(cl.noi_rong_gioi_han(goc))
    assert cl.BIEN_VAT_LY == pytest.approx(math.radians(5))
    for t in khop:
        assert b[t] == pytest.approx((a[t][0] - cl.BIEN_VAT_LY, a[t][1] + cl.BIEN_VAT_LY)), t
    assert b['tcp_joint'] == a['tcp_joint'] == (0.0, 0.0)


def test_world_pgs_khong_co_model_nao(mh):
    """Khong san, khong vat can: world chi co physics PGS + den + gui; robot gan co dinh vao world."""
    w = ET.parse(os.path.join(get_package_share_directory(GOI), 'worlds', 'ban_ve.sdf')).getroot()
    assert w.findtext('world/physics/dart/solver/solver_type') == 'pgs'
    assert w.findall('world/model') == []
