"""Ham thuan cua nut_xe: chon lenh, bo lenh hong, xep phi theo so banh, topic.yaml.
Can source ROS (import message)."""
import math
import os
import types

from nav_msgs.msg import Odometry
import pytest

from xe_mecanum import hinh_hoc as hh
from xe_mecanum.nut_xe import KHOP, NutXe, doc_topic, lenh_hop_le, momen_tu_xung, phi_theo_thu_tu

TS = hh.doc()
PM = hh.phi_toi_da_rad_s(TS)
TOPIC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'topic.yaml')


def test_gioi_han_trong_yaml():
    assert PM == pytest.approx(1.0 / hh.ban_kinh_m(TS), rel=1e-3)      # 1 m/s ung voi xung 1 (~ 40 rad/s)


def test_xung_nhan_momen_ket_ra_momen():
    # xung PWM = dien ap -> mo-men luc dung yen; xung 0 = 0 N.m (con giam chan khop = ham dong nang L298N)
    tau = hh.momen_ket_n_m(TS)
    assert momen_tu_xung([1, -0.5, 0.0, -1], tau) == pytest.approx([tau, -tau / 2, 0.0, -tau])


def test_lenh_ngoai_khoang_bi_bo():
    # user 14/10/2026: cmd_vel ngoai -1..1 -> bao loi, KHONG gui (khong cat)
    assert lenh_hop_le([1.0, -1.0, 0.0, 0.5], 4, 1.0)
    assert not lenh_hop_le([1.2, 0.0, 0.0, 0.0], 4, 1.0)
    assert not lenh_hop_le([0.0, 0.0, 0.0, -1.0001], 4, 1.0)
    assert lenh_hop_le([5.0, 0.0, 0.0, 0.0], 4)                        # khong truyen gioi_han -> chi kiem huu han


def test_lenh_hong_bi_bo():
    assert lenh_hop_le([1.0, 2.0, 3.0, 4.0], 4)
    assert not lenh_hop_le([1.0, 2.0, 3.0], 4)
    assert not lenh_hop_le([1.0, float('nan'), 3.0, 4.0], 4)
    assert not lenh_hop_le([0.1, float('inf'), 0.0], 3)


def test_phi_xep_dung_thu_tu_banh():
    ten = ['khop_banh_3', 'khop_banh_1', 'khop_banh_4', 'khop_banh_2']
    assert phi_theo_thu_tu(ten, [3.0, 1.0, 4.0, 2.0]) == [1.0, 2.0, 3.0, 4.0]
    assert phi_theo_thu_tu(ten[:3], [3.0, 1.0, 4.0]) is None
    assert phi_theo_thu_tu(ten, []) is None


def test_topic_yaml_chi_1_lenh_cmd_vel():
    # gop y cua thay 14/10/2026: topic <tenxe>/cmd_vel, chi gui toc do 4 banh
    t = doc_topic(TOPIC)
    assert t['lenh'] == {'phi': 'cmd_vel'}
    do = [t['do'][k] for k in ('phi', 'vel_robot', 'vel_global', 'pose')]
    assert do == ['phi', 'vel_robot', 'vel_global', 'pose']
    ten = ['cmd_vel'] + do
    assert len(set(ten)) == len(ten) and not any(x.startswith('/') for x in ten)
    assert KHOP == ['khop_banh_1', 'khop_banh_2', 'khop_banh_3', 'khop_banh_4']


def test_vel_robot_la_m_s_gazebo_do():
    # user 16/10/2026: vel_robot / vel_global = van toc Gazebo DO (m/s, rad/s), KHONG doi ra %; ban be tu doi
    ra = {}
    gia = types.SimpleNamespace(pub_vr=types.SimpleNamespace(publish=lambda m: ra.update(vr=list(m.data))),
                                pub_vi=types.SimpleNamespace(publish=lambda m: ra.update(vi=list(m.data))))
    m = Odometry()
    m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = 0.096, -0.02, 0.5
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)  # theta 90
    NutXe._odom(gia, m)
    assert ra['vr'] == pytest.approx([0.096, -0.02, 0.5])
    assert ra['vi'] == pytest.approx([0.02, 0.096, 0.5])
