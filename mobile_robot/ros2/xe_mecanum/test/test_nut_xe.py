"""Ham thuan cua nut_xe: chon lenh, bo lenh hong, xep phi theo so banh, topic.yaml.
Can source ROS (import message)."""
import math
import os

import pytest

from xe_mecanum import dong_hoc as dh
from xe_mecanum import hinh_hoc as hh
from xe_mecanum.nut_xe import KHOP, doc_topic, lenh_hop_le, phi_theo_lenh, phi_theo_thu_tu

DH = dh.DongHoc(hh.doc())
TOPIC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'topic.yaml')


def test_lenh_phi_giu_nguyen():
    assert phi_theo_lenh('phi', [1, -2, 3, -4], None, DH) == [1.0, -2.0, 3.0, -4.0]


def test_lenh_vel_robot_qua_dong_hoc_nguoc():
    assert phi_theo_lenh('vel_robot', [0.096, 0, 0], None, DH) == pytest.approx([4, -4, -4, 4])


def test_lenh_vel_global_qua_R_theta():
    # xe nhin ve +y (theta = 90 do): lenh di +x toan cuc = di sang PHAI trong he xe
    assert phi_theo_lenh('vel_global', [0.096, 0, 0], math.pi / 2, DH) == \
        pytest.approx(phi_theo_lenh('vel_robot', [0, -0.096, 0], None, DH))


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


def test_topic_yaml_6_ten_tuong_doi_khong_trung():
    t = doc_topic(TOPIC)
    ten = [t[m][k] for m in ('lenh', 'do') for k in ('phi', 'vel_robot', 'vel_global')]
    assert ten == ['cmd_phi', 'cmd_vel_robot', 'cmd_vel_global', 'phi', 'vel_robot', 'vel_global']
    assert len(set(ten)) == 6 and not any(x.startswith('/') for x in ten)
    assert KHOP == ['khop_banh_1', 'khop_banh_2', 'khop_banh_3', 'khop_banh_4']
