"""
Test BO LOC /joint_states cua bang chinh khop.

Ghim lai su co ngay 20/09/2026: cot "Gazebo do ve" giat qua giat lai giua hai tu the.
Nguyen nhan KHONG phai Gazebo ma la mot nguoi phat THU HAI tren cung topic - do thay
`ros2 topic info -v /joint_states` bao `Publisher count: 2`:

    joint_state_broadcaster (Gazebo)  frame_id 'base_link'  sim time   joint_2 = -10.02 do
    joint_state_publisher   (ke la)   frame_id rong         wall time  joint_2 = -71.19 do

`_nhan()` cu ghi de q_do theo ban tin nao toi sau nen ~10 lan moi giay bang nhay sang
tu the cua ke la. Ke la lan do den tu MAY KHAC trong cung subnet (ROS khong dat
ROS_DOMAIN_ID, ROS_AUTOMATIC_DISCOVERY_RANGE = SUBNET), nhung chay rviz.launch.py kem
gazebo.launch.py cung ra dung loi nay vi file do bat joint_state_publisher_gui.

Khong mo cua so, khong can ROS dang chay: goi thang NutBam._nhan voi mot node gia.
"""
import types

import pytest
from sensor_msgs.msg import JointState

from canhtay_kit.bang_khop import KHUNG_GAZEBO, NutBam


def _node_gia():
    """Du truong cho _nhan() chay - khong dung rclpy."""
    return types.SimpleNamespace(khung_gazebo=KHUNG_GAZEBO, q_do={}, so_la=0,
                                 khung_la=set())


def _ban_tin(frame_id, q2):
    m = JointState()
    m.header.frame_id = frame_id
    m.name = ['joint_1', 'joint_2']
    m.position = [0.0, q2]
    return m


def test_nhan_ban_tin_cua_gazebo():
    n = _node_gia()
    NutBam._nhan(n, _ban_tin(KHUNG_GAZEBO, -0.17488))
    # Bang dung THANG goc URDF - khong con doi dau, giong het so tren /joint_states.
    assert n.q_do['joint_2'] == pytest.approx(-0.17488)
    assert n.so_la == 0


def test_ke_la_khong_de_duoc_len_goc_cua_gazebo():
    n = _node_gia()
    NutBam._nhan(n, _ban_tin(KHUNG_GAZEBO, -0.17488))      # Gazebo: -10.02 do
    NutBam._nhan(n, _ban_tin('', -1.24254))                # ke la:  -71.19 do
    assert n.q_do['joint_2'] == pytest.approx(-0.17488)
    assert n.so_la == 1


def test_dem_va_ghi_lai_frame_id_cua_ke_la_de_con_bao_len_bang():
    """Loc IM LANG la lam hong chan doan - phai dem duoc de bang con canh bao."""
    n = _node_gia()
    for _ in range(3):
        NutBam._nhan(n, _ban_tin('', -1.24254))
    NutBam._nhan(n, _ban_tin('odom', 0.5))
    assert n.so_la == 4
    assert n.khung_la == {'(rong)', 'odom'}
    assert n.q_do == {}


# ---------- nut +/- phai ra SO TRON, GIONG bang robot that ----------
#
# Hai bang phai cho ra cung mot con so thi moi doi chieu sim <-> that duoc, nen luat o
# day chep y het canhtay_moi/robot_that/bang_xung.py (xem test_bang_xung.py ben do).

from canhtay_kit.bang_khop import R2D, GiaoDien, chot_luoi, so_gon


class _O:
    """Thay cho tk.StringVar - chi can nho chu cuoi cung duoc dat."""

    def __init__(self):
        self.chu = None

    def set(self, chu):
        self.chu = chu


def _gd_gia(goc_do, don_vi='do'):
    """Du truong cho buoc()/_hien() chay - khong mo cua so."""
    g = types.SimpleNamespace(
        goc={'joint_2': goc_do / R2D},
        van={'joint_2': _O()},
        co_dinh=set(),
        don_vi=types.SimpleNamespace(get=lambda: don_vi),
    )
    g._dat = lambda ten, rad: g.goc.__setitem__(ten, rad)
    g._hien = lambda ten: GiaoDien._hien(g, ten)
    return g


def _goc_do(g):
    return g.goc['joint_2'] * R2D


def test_chot_luoi_giong_het_ben_bang_that():
    assert chot_luoi(-10.0160, 1.0) == -10.0
    assert chot_luoi(-9.6, 1.0) == -10.0
    assert chot_luoi(-0.1749, 0.01) == pytest.approx(-0.17)


def test_bam_tru_10_tu_base_ra_dung_tru_10_do():
    g = _gd_gia(0.0)
    GiaoDien.buoc(g, 'joint_2', 0)             # nut -10
    assert _goc_do(g) == pytest.approx(-10.0)


def test_bam_cong_10_tu_goc_le_thi_keo_ve_luoi():
    """Goc le -10.016 (so cu cua bang that gui sang) - bam +10 phai ra 0."""
    g = _gd_gia(-10.016)
    GiaoDien.buoc(g, 'joint_2', 3)             # nut +10
    assert _goc_do(g) == pytest.approx(0.0, abs=1e-9)


def test_nut_radian_nhay_theo_luoi_0_01():
    g = _gd_gia(-10.016, don_vi='rad')
    GiaoDien.buoc(g, 'joint_2', 2)             # nut +0.01 rad
    assert g.goc['joint_2'] == pytest.approx(-0.16)


def test_o_nhap_cat_duoi_khong_thua_nhung_giu_so_le_that():
    g = _gd_gia(-10.0)
    GiaoDien._hien(g, 'joint_2')
    assert g.van['joint_2'].chu == '-10'
    g = _gd_gia(-10.016)
    GiaoDien._hien(g, 'joint_2')
    assert g.van['joint_2'].chu == '-10.02'


def test_so_gon_giong_het_ben_bang_that():
    assert so_gon('%.2f', -10.0) == '-10'
    assert so_gon('%.2f', -10.016) == '-10.02'
    assert so_gon('%.4f', -0.17) == '-0.17'


# ---------- '-0' la dau am cua mot so BANG KHONG ----------
#
# Do that 20/09/2026: khop 1 trong Gazebo dao trong -2.369e-18 .. +1.116e-18 rad (nhieu so
# cua bo giai, nho hon 1 dem PCA9685 khoang 10^15 lan). Du de lat dau nen o "Gazebo do ve"
# nhay '-0' <-> '+0' ~98 lan moi giay. Cac khop khac dung yen o mot so khac 0 (vi du
# joint_2 = -6.563e-11) nen dau khong lat - dung mot minh khop 1 giat.

def test_so_gon_khong_de_lot_dau_am_cua_so_khong():
    assert so_gon('%+.2f', -0.0) == '+0'
    assert so_gon('%+.2f', -2.369e-18) == '+0'
    assert so_gon('%+.4f', -1e-18) == '+0'
    assert so_gon('%.2f', -0.0) == '0'


def test_so_gon_van_giu_dau_am_cua_so_khac_khong():
    assert so_gon('%+.2f', -0.02) == '-0.02'
    assert so_gon('%+.2f', -10.016) == '-10.02'


def test_nhieu_so_hai_dau_deu_ra_cung_mot_chu():
    """Ca cum gia tri quanh 0 phai in ra Y HET nhau thi o moi thoi nhay."""
    assert len({so_gon('%+.2f', x) for x in
                (-2.369e-18, +1.116e-18, -0.0, 0.0, -6.563e-11, +2.539e-10)}) == 1
