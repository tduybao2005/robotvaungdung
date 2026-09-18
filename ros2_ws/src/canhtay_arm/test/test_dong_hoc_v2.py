import os
import subprocess
import xml.etree.ElementTree as ET_xml

import numpy as np
from ament_index_python.packages import get_package_share_directory

from canhtay_arm.dong_hoc_v2 import fk, joint_frames, GIOI_HAN, quat_tu_ma_tran
from canhtay_arm import quy_dao as qd
from canhtay_arm.quy_dao_so_6 import diem_so_6


def test_fk_tai_home():
    frames = joint_frames(np.zeros(5))
    mong_doi = [(0, 0, 0.0772), (0.01081, 0, 0.0927), (0.01081, -0.10199, 0.0927),
                (0.01081, -0.2325, 0.0927), (0.01081, -0.2325, 0.0687), (0.01081, -0.4005, 0.0687)]
    for T, p in zip(frames, mong_doi):
        assert np.allclose(T[:3, 3], p, atol=1e-9)
    assert np.allclose(fk(np.zeros(5))[:3, 2], [0, -1, 0])


def test_quat_tu_ma_tran():
    """Quaternion tu viet (thay spatialmath.r2q): dung chuan hoa va dung ma tran quay."""
    rng = np.random.default_rng(3)
    for _ in range(200):
        R = fk(rng.uniform(-np.pi, np.pi, 5))[:3, :3]
        w, x, y, z = quat_tu_ma_tran(R)
        assert abs(w * w + x * x + y * y + z * z - 1.0) < 1e-12
        R2 = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                       [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                       [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        assert np.allclose(R2, R, atol=1e-12)


def test_noi_suy_khop_la_quintic_dung_dau_cuoi():
    q0, q1 = np.zeros(5), np.array([0.3, 0.0, 0.5, -0.4, 0.2])
    Q = qd.noi_suy_khop(q0, q1, 40)
    assert Q.shape == (40, 5)
    assert np.allclose(Q[0], q0) and np.allclose(Q[-1], q1)
    # van toc hai dau bang 0 (dac trung quintic)
    assert np.abs(Q[1] - Q[0]).max() < np.abs(Q[20] - Q[19]).max()
    assert np.abs(Q[-1] - Q[-2]).max() < np.abs(Q[20] - Q[19]).max()


def test_ba_quy_dao_giai_duoc_va_trong_gioi_han():
    for ten, duong in (('so_6', qd.noi_suy(diem_so_6())),
                       ('thang', qd.duong_thang()),
                       ('tron', qd.duong_tron())):
        ds_q, ha_but, duong_ve = qd.tao_kich_ban(duong, n_chuyen=5)
        assert np.allclose(ds_q[:, 1], 0), ten
        vet = np.array([fk(q)[:3, 3] for q, h in zip(ds_q, ha_but) if h])
        assert np.abs(vet - duong_ve).max() < 1e-9, ten
        for j in range(5):
            lo, hi = GIOI_HAN[j]
            assert ds_q[:, j].min() >= lo - 1e-6 and ds_q[:, j].max() <= hi + 1e-6, (ten, j)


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
            # <axis xyz="0 0 +-1">: dau -1 nghia la chieu duong cua khop nguoc voi Rz cua chuoi DH
            truc_z = float(j.find('axis').get('xyz').split()[2])
            assert abs(abs(truc_z) - 1.0) < 1e-12, 'axis phai la 0 0 +-1'
            T = T @ mdh(0, 0, 0, truc_z * goc[ten])
    return T


def test_urdf_trung_bang_dh():
    rng = np.random.default_rng(2)
    for _ in range(10):
        q5 = rng.uniform(-1, 1, 5)
        assert np.allclose(_urdf_tool_pose(q5), fk(q5), atol=1e-9)
