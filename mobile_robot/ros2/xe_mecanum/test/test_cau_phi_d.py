"""Cau phi_d: lenh publish vao xe mo phong (domain A) duoc chep sang xe that (domain B). Can source ROS.
Ca phan chon-loc thuan lan phan 2 domain that su (2 context rclpy trong 1 tien trinh)."""
import time

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float64MultiArray

from xe_mecanum.cau_phi_d import CauPhiD, loc_phi_d


def test_loc_phi_d_chi_cho_4_so_huu_han_trong_1():
    assert loc_phi_d([0.5, -0.5, -0.5, 0.5]) == [0.5, -0.5, -0.5, 0.5]
    assert loc_phi_d([1, -1, 0, 0]) == [1.0, -1.0, 0.0, 0.0]
    for hong in ([1.2, 0, 0, 0], [0, 0, 0, -1.0001], [0.5, 0.5, 0.5], [0, 0, 0, 0, 0],
                 [0, float('nan'), 0, 0], [float('inf'), 0, 0, 0]):
        assert loc_phi_d(hong) is None, hong


def _nut(ten, domain, ctx_list):
    ctx = Context()
    ctx.init(domain_id=domain)
    ctx_list.append(ctx)
    return rclpy.create_node(ten, context=ctx), ctx


def _cho(dieu_kien, ctxs, nodes, giay=15):
    exs = [SingleThreadedExecutor(context=c) for c in ctxs]
    for e, n in zip(exs, nodes):
        e.add_node(n)
    t0 = time.time()
    while time.time() - t0 < giay and not dieu_kien():
        for e in exs:
            e.spin_once(timeout_sec=0.02)
    return dieu_kien()


def test_hai_domain_that_su_chep_dung_va_bo_lenh_hong():
    NGUON, DICH = 211, 212          # domain it dung; moi domain 1 context rieng
    ctxs = []
    try:
        cau = CauPhiD(NGUON, DICH, '/xe_thu/cmd_vel', '/xe_that_thu/cmd_vel')
        gui, c_gui = _nut('gui_thu', NGUON, ctxs)
        nhan, c_nhan = _nut('nhan_thu', DICH, ctxs)
        ctxs = [cau.ctx_nguon, cau.ctx_dich, c_gui, c_nhan]
        got = []
        nhan.create_subscription(Float64MultiArray, '/xe_that_thu/cmd_vel', lambda m: got.append(list(m.data)), 10)
        pub = gui.create_publisher(Float64MultiArray, '/xe_thu/cmd_vel', 10)
        nodes = [cau.node_nguon, cau.node_dich, gui, nhan]
        # cho DDS ghep xong (nguon: gui -> cau; dich: cau -> nhan)
        assert _cho(lambda: pub.get_subscription_count() > 0
                    and cau.pub.get_subscription_count() > 0, ctxs, nodes)
        for lenh in ([0.5, -0.5, -0.5, 0.5], [1.5, 0, 0, 0], [0.0, 0.0, 0.0, 0.0]):
            pub.publish(Float64MultiArray(data=lenh))
        assert _cho(lambda: len(got) >= 2, ctxs, nodes)
        _cho(lambda: False, ctxs, nodes, giay=1.0)          # co thoi gian cho lenh 1.5 (khong duoc toi)
        assert got == [[0.5, -0.5, -0.5, 0.5], [0.0, 0.0, 0.0, 0.0]]
        assert cau.da_chep == 2 and cau.da_bo == 1
    finally:
        for c in ctxs:
            c.try_shutdown()
