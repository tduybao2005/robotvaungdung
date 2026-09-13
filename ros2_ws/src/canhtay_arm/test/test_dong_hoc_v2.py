import os
import subprocess
import xml.etree.ElementTree as ET_xml

import numpy as np
from ament_index_python.packages import get_package_share_directory

from canhtay_arm.dong_hoc_v2 import fk, joint_frames, build_robot, q_day_du, GIOI_HAN, giai_dong_hoc_nguoc
from canhtay_arm.quy_dao_so_6 import tao_kich_ban


def test_fk_tai_home():
    frames = joint_frames(np.zeros(5))
    mong_doi = [(0, 0, 0.2), (0, 0, 0.2155), (0, -0.2, 0.2155),
                (0, -0.4, 0.2155), (0, -0.4, 0.1905), (0, -0.54175, 0.1905)]
    for T, p in zip(frames, mong_doi):
        assert np.allclose(T[:3, 3], p, atol=1e-9)
    assert np.allclose(fk(np.zeros(5))[:3, 2], [0, -1, 0])


def test_numpy_fk_khop_rtb():
    robot = build_robot(khoa_khop_2=True)
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.uniform(-np.pi, np.pi, 4)
        assert np.allclose(robot.fkine(q).A, fk(q_day_du(q)), atol=1e-9)


def test_kich_ban_so_6_trong_gioi_han():
    robot = build_robot(khoa_khop_2=True)
    ds_q, ha_but, duong_ve = tao_kich_ban(robot, n_chuyen=5)
    assert np.allclose(ds_q[:, 1], 0)
    vet = np.array([fk(q)[:3, 3] for q, h in zip(ds_q, ha_but) if h])
    assert np.abs(vet - duong_ve).max() < 1e-4
    for j in (0, 2, 3, 4):
        lo, hi = GIOI_HAN[j]
        assert ds_q[ha_but, j].min() >= lo - 1e-6 and ds_q[ha_but, j].max() <= hi + 1e-6


CHUOI_DH = ('joint_1', 'fix_2', 'fix_3', 'joint_2', 'joint_3', 'joint_4', 'fix_7', 'fix_8', 'joint_5', 'fix_10')


def _urdf_tool_pose(q5):
    """Dung URDF (qua xacro) roi nhan chuoi joint bang tay -> pose tool0. Dung de chung minh URDF == bang DH."""
    from canhtay_arm.dong_hoc_v2 import mdh
    xacro_file = os.path.join(get_package_share_directory('canhtay_arm'), 'urdf', 'canhtay.urdf.xacro')
    urdf = subprocess.check_output(['xacro', xacro_file]).decode()
    root = ET_xml.fromstring(urdf)
    goc = {f'joint_{i + 1}': q5[i] for i in range(5)}
    T = np.eye(4)
    for j in root.findall('joint'):
        ten = j.get('name')
        if ten not in CHUOI_DH:          # bo world_fixed, joint_6, joint_6_guong va cac joint fixed chi tiet ct_*
            continue
        o = j.find('origin')
        xyz = [float(v) for v in o.get('xyz').split()]
        r, p, y = [float(v) for v in o.get('rpy').split()]
        assert p == 0.0, 'macro hang_dh chi dung roll/yaw'
        # URDF rpy = Rz(y).Ry(p).Rx(r); voi p = 0 va (r, y) khong dong thoi khac 0 -> trung Rx(r).Rz(y)
        T = T @ np.array([[1, 0, 0, xyz[0]], [0, 1, 0, xyz[1]], [0, 0, 1, xyz[2]], [0, 0, 0, 1]])
        T = T @ mdh(r, 0, 0, y)
        if j.get('type') == 'revolute':
            T = T @ mdh(0, 0, 0, goc[ten])
    return T


def test_urdf_trung_bang_dh():
    rng = np.random.default_rng(2)
    for _ in range(10):
        q5 = rng.uniform(-1, 1, 5)
        assert np.allclose(_urdf_tool_pose(q5), fk(q5), atol=1e-9)
