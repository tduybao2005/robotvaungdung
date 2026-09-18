"""
Test bang chinh khop. Cac test ham thuan khong can ROS chay va khong can man hinh;
rieng test smoke GUI tu bo qua khi khong co DISPLAY.
Chay: python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v
"""
import os
import re

import numpy as np
import pytest

from canhtay_arm.bang_khop import gioi_han_do, kep_do, chuoi_diem_cuoi


def test_gioi_han_khop_1_doi_ra_do():
    lo, hi = gioi_han_do(0)
    assert lo == pytest.approx(-80.0)
    assert hi == pytest.approx(90.0)


def test_khop_2_da_mo_khoa_con_khop_5_van_khoa():
    """Khop 2 lap lai duoc (9/2026): -25..+90 do. Tran duoi -25 la chan va cham - tai do
    diem thap nhat cua tay con cach mat ban 2.8 cm (o -29 do la cham ban).
    Khop 5 van co dinh o xung 500 = 0 do."""
    assert gioi_han_do(1) == pytest.approx((-25.0, 90.0))
    assert gioi_han_do(4) == pytest.approx((0.0, 0.0))


def test_gioi_han_lay_tu_GIOI_HAN_khong_chep_tay():
    """Moi khop deu phai khop voi GIOI_HAN trong dong_hoc_v2 (nguon su that duy nhat)."""
    from canhtay_arm.dong_hoc_v2 import GIOI_HAN
    for j, (lo, hi) in GIOI_HAN.items():
        assert gioi_han_do(j) == pytest.approx((np.degrees(lo), np.degrees(hi)))


def test_kep_do_cat_gia_tri_ngoai_han():
    assert kep_do(2, 999.0) == pytest.approx(45.0)      # joint_3 max = 45 do (hieu chinh lai 9/2026)
    assert kep_do(2, -999.0) == pytest.approx(-38.0)    # joint_3 min = -38 do
    assert kep_do(2, 10.0) == pytest.approx(10.0)       # trong han -> giu nguyen


def test_chuoi_diem_cuoi_tai_home():
    """q = 0 -> tool0 = (0.021, -0.370, 0.037) m = (2.1, -37.0, 3.7) cm."""
    s = chuoi_diem_cuoi(np.zeros(5))
    so = [float(x) for x in re.findall(r'[-+]\d+\.\d+', s)]
    assert so == pytest.approx([1.08, -40.05, 6.87], abs=1e-2)


def test_chuoi_diem_cuoi_doi_khi_xoay_khop_1():
    """Xoay joint_1 90 do -> tay quay sang truc X (co lech ngang 2.1 cm nen y khong ve 0). Don vi cm."""
    q = np.zeros(5)
    q[0] = np.pi / 2
    so = [float(x) for x in re.findall(r'[-+]\d+\.\d+', chuoi_diem_cuoi(q))]
    assert so == pytest.approx([40.05, 1.08, 6.87], abs=1e-2)


def test_khop_5_khong_doi_vi_tri_diem_cuoi():
    """joint_5 la roll quanh chinh truc dung cu -> keo slider q5 khong doi X/Y/Z.
    So sanh SO da tach ra, khong so sanh chuoi: sai so 1e-17 co the lat dau '+0.0000'/'-0.0000'."""
    q = np.zeros(5)
    q[4] = np.pi / 3
    so_q5 = [float(x) for x in re.findall(r'[-+]\d+\.\d+', chuoi_diem_cuoi(q))]
    so_0 = [float(x) for x in re.findall(r'[-+]\d+\.\d+', chuoi_diem_cuoi(np.zeros(5)))]
    assert so_q5 == pytest.approx(so_0, abs=1e-9)


def test_lenh_gui_di_du_ca_5_khop():
    """arm_controller dat allow_partial_joints_goal: false -> thieu khop la controller tu choi."""
    from canhtay_arm.ik_node import tao_trajectory
    from canhtay_arm.dong_hoc_v2 import TEN_KHOP
    traj = tao_trajectory([np.deg2rad([10.0, 0.0, 20.0, -30.0, 5.0])], [0.5])
    assert list(traj.joint_names) == TEN_KHOP
    assert len(traj.points) == 1
    assert len(traj.points[0].positions) == 5
    assert traj.points[0].positions[2] == pytest.approx(np.deg2rad(20.0))


def test_node_doc_duoc_joint_states():
    """cb_joint phai loc dung theo ten khop, bo qua cac joint mimic cua gripper."""
    import rclpy
    from sensor_msgs.msg import JointState
    from canhtay_arm.bang_khop import BangKhop

    rclpy.init()
    node = BangKhop()
    try:
        assert node.co_do is False
        msg = JointState()
        msg.name = ['joint_1', 'joint_3', 'joint_6', 'joint_ngon_1']   # co ca joint ngoai chuoi
        msg.position = [0.5, 1.0, 0.9, -0.9]
        node.cb_joint(msg)
        assert node.co_do is True
        assert node.q_do[0] == pytest.approx(0.5)
        assert node.q_do[2] == pytest.approx(1.0)
        assert node.q_do[1] == pytest.approx(0.0)      # joint_2 khong co trong msg -> giu 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='khong co man hinh X -> bo qua test GUI')
def test_dung_duoc_bang_5_slider():
    import tkinter as tk
    import rclpy
    from canhtay_arm.bang_khop import BangKhop, GiaoDien

    rclpy.init()
    root = tk.Tk()
    root.withdraw()                     # khong hien cua so that khi chay test
    node = BangKhop()
    try:
        gd = GiaoDien(node, root)
        assert len(gd.thanh) == 5, 'phai co dung 5 slider joint_1..joint_5'
        assert str(gd.thanh[1]['state']) == 'normal', 'joint_2 da mo khoa -> slider dung duoc'
        assert str(gd.thanh[4]['state']) == 'disabled', 'joint_5 van khoa -> slider phai disabled'

        # keo slider joint_1 sang 30 do -> q_lenh doi ra radian
        gd.bien[0].set(30.0)
        assert gd.q_lenh()[0] == pytest.approx(np.deg2rad(30.0))

        # khoi dong khong duoc gui lenh nao (robot phai dung yen)
        assert gd.q_gui == pytest.approx(np.zeros(5))
    finally:
        node.destroy_node()
        root.destroy()
        rclpy.shutdown()


@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='khong co man hinh X -> bo qua test GUI')
def test_dong_bo_lan_dau_khong_day_robot():
    """Lan dau nhan /joint_states: slider nhay ve tu the that, va KHONG gui lenh nguoc lai."""
    import tkinter as tk
    import rclpy
    from sensor_msgs.msg import JointState
    from canhtay_arm.bang_khop import BangKhop, GiaoDien

    rclpy.init()
    root = tk.Tk()
    root.withdraw()
    node = BangKhop()
    try:
        gd = GiaoDien(node, root)
        msg = JointState()
        msg.name = ['joint_1', 'joint_3']
        msg.position = [np.deg2rad(45.0), np.deg2rad(20.0)]
        node.cb_joint(msg)
        gd.dong_bo_lan_dau()
        assert gd.bien[0].get() == pytest.approx(45.0, abs=0.2)
        assert gd.q_gui[0] == pytest.approx(gd.q_lenh()[0])   # coi nhu da gui -> nhip se khong gui
        assert gd.da_dong_bo is True
    finally:
        node.destroy_node()
        root.destroy()
        rclpy.shutdown()


GOC_GOI = os.path.join(os.path.dirname(__file__), '..')


def test_setup_py_dang_ky_entry_point():
    """Khong co dong nay thi 'ros2 run canhtay_arm bang_khop' bao khong tim thay."""
    noi_dung = open(os.path.join(GOC_GOI, 'setup.py')).read()
    assert 'bang_khop = canhtay_arm.bang_khop:main' in noi_dung


def test_package_xml_khai_bao_tkinter():
    """tkinter khong phai thu vien chuan cai san moi noi -> phai khai bao python3-tk."""
    noi_dung = open(os.path.join(GOC_GOI, 'package.xml')).read()
    assert '<exec_depend>python3-tk</exec_depend>' in noi_dung


def test_readme_co_huong_dan_chay_bang():
    noi_dung = open(os.path.join(GOC_GOI, 'README.md')).read()
    assert 'ros2 run canhtay_arm bang_khop' in noi_dung


@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='khong co man hinh X -> bo qua test GUI')
def test_nut_mui_ten_tang_giam_1_do():
    """2 nut mui ten moi khop: buoc dung 1 do, kep vao gioi han, khop khoa thi khong nhuc nhich."""
    import tkinter as tk
    import rclpy
    from canhtay_arm.bang_khop import BangKhop, GiaoDien, BUOC_DO

    rclpy.init()
    root = tk.Tk()
    root.withdraw()
    node = BangKhop()
    try:
        gd = GiaoDien(node, root)
        assert BUOC_DO == 1.0
        assert len(gd.nut) == 5 and all(len(c) == 2 for c in gd.nut), 'moi khop 2 nut (giam, tang)'

        gd.bien[0].set(10.0)
        gd.buoc(0, +1)
        assert gd.bien[0].get() == pytest.approx(11.0)
        gd.buoc(0, -1)
        assert gd.bien[0].get() == pytest.approx(10.0)

        # cham tran thi dung lai, khong vuot GIOI_HAN
        gd.bien[0].set(90.0)                       # joint_1 max = +90
        gd.buoc(0, +1)
        assert gd.bien[0].get() == pytest.approx(90.0)
        gd.bien[2].set(-38.0)                      # joint_3 min = -38
        gd.buoc(2, -1)
        assert gd.bien[2].get() == pytest.approx(-38.0)

        # chi con khop 5 khoa cung -> nut bi disable va gia tri khong doi
        for j in (4,):
            gd.buoc(j, +1)
            assert gd.bien[j].get() == pytest.approx(0.0), j
            assert all(str(n['state']) == 'disabled' for n in gd.nut[j]), j
    finally:
        node.destroy_node()
        root.destroy()
        rclpy.shutdown()
