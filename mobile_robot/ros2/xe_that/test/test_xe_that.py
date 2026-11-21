"""nut_xe_that (gan giong test.py, publish -> phi_d -> control): ten topic giong Gazebo, chan/chieu giong test.py,
khong bao gio 2 chan mot banh cung len, phi ngoai -1..1 bi bo. Can source ROS (rclpy, xe_mecanum)."""
import os
import sys
import types

import pytest
from std_msgs.msg import Float64MultiArray

os.environ['XE_GIA_LAP'] = 'true'                       # import khong cham GPIO (may host khong co gpiozero)
import numpy as np                                      # noqa: E402
from xe_mecanum import dong_hoc as dh                   # noqa: E402
from xe_mecanum import hinh_hoc as hh                   # noqa: E402
from xe_mecanum.nut_xe import doc_topic                 # noqa: E402
from xe_that import nut_xe_that as x                    # noqa: E402

TEST_PY = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'test.py')   # code mau cua thay
CA = [[0.5, -0.5, -0.5, 0.5], [-0.5, 0.5, 0.5, -0.5], [-0.5, -0.5, 0.5, 0.5], [0.3, 0.3, 0.3, 0.3],
      [1, 0, -1, 0], [0.1, 0, 0, 0], [-1, 1, -1, 1], [1, -1, 1, -1], [0, 0, 0, 0]]
# (chan phi > 0, chan phi < 0) cua banh 1..4. User thu motor 17/10/2026: cau H SAU chay 2 banh TRUOC, cau H TRUOC
# chay 2 banh SAU; GPIO 24 -> sau-phai tien, 17 -> sau-trai lui, 26 -> truoc-phai tien, 12 -> truoc-trai lui
CHAN_DUONG_AM = [(13, 12), (16, 26), (23, 24), (27, 17)]
TEN_CHAN = (('in1_a', 13), ('in1_b', 12), ('in2_a', 26), ('in2_b', 16),     # in1..in4 = banh 1..4 (nhu Gazebo)
            ('in3_a', 24), ('in3_b', 23), ('in4_a', 27), ('in4_b', 17))


def test_ten_topic_giong_gazebo():
    tp = doc_topic()
    assert (tp['lenh']['phi'], tp['do']['phi'], tp['do']['vel_robot']) == (x.LENH, x.PHI, x.VEL_ROBOT)


def test_van_toc_robot_m_s_giong_gazebo():
    # cung don vi Gazebo phat (m/s, rad/s) va cung he so 100% xung -> ban be doi ra % giong het
    ts = hh.doc()
    d, pm = dh.DongHoc(ts), hh.phi_toi_da_rad_s(ts)
    assert [x.V_100, x.V_100, x.W_100] == pytest.approx(d.vr_100(pm), abs=1e-12)
    assert x.van_toc_robot(0.5, -0.5, -0.5, 0.5) == pytest.approx([0.50004, 0, 0])   # tien 50%
    assert x.van_toc_robot(-1, -1, -1, -1) == pytest.approx([0, 0, 7.449385], abs=1e-6)  # quay nguoc kim 100%
    for u in np.random.default_rng(7).uniform(-1, 1, (300, 4)):
        assert x.van_toc_robot(*u) == pytest.approx(d.vr_tu_phi(u * pm), abs=1e-12)
        assert np.divide(x.van_toc_robot(*u), d.vr_100(pm)) == pytest.approx(d.vr_phan_tram_tu_xung(u), abs=1e-12)


def test_phi_ngoai_khoang_bi_bo():
    assert x.phi_hop_le([1.0, -1.0, 0.0, 0.5])
    for sai in ([1.5, 0, 0, 0], [0, 0, 0, -1.01], [0.1, 0.1, 0.1], [float('nan'), 0, 0, 0], [float('inf'), 0, 0, 0]):
        assert not x.phi_hop_le(sai)


def test_publish_vao_phi_d(monkeypatch):
    loi = []
    nut_gia = types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(error=lambda m, **k: loi.append(m)))
    monkeypatch.setattr(x, 'nut', nut_gia)
    monkeypatch.setattr(x, 'phi_d', [0.0] * 4)
    x.nhan_phi(Float64MultiArray(data=[0.3, -0.3, -0.3, 0.3]))
    assert x.phi_d == [0.3, -0.3, -0.3, 0.3] and not loi
    x.nhan_phi(Float64MultiArray(data=[1.5, 0.0, 0.0, 0.0]))          # bo, bao loi, giu lenh cu
    assert x.phi_d == [0.3, -0.3, -0.3, 0.3] and len(loi) == 1 and 'LOI' in loi[0]


def test_het_han_chi_khi_bat(monkeypatch):
    # het_han_s > 0 (chay Nav2 qua Wi-Fi): mat lenh qua het_han_s giay thi dung; 0 = giu lenh mai nhu cu
    canh_bao = []
    nut_gia = types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(
        error=lambda m, **k: None, warn=lambda m, **k: canh_bao.append(m)))
    monkeypatch.setattr(x, 'nut', nut_gia)
    monkeypatch.setattr(x, 'phi_d', [0.0] * 4)
    monkeypatch.setattr(x.time, 'monotonic', lambda: 10.0)
    x.nhan_phi(Float64MultiArray(data=[0.2, -0.2, -0.2, 0.2]))
    assert x.t_lenh == 10.0
    monkeypatch.setattr(x, 'het_han_s', 0.0)
    x.kiem_het_han(100.0)
    assert x.phi_d == [0.2, -0.2, -0.2, 0.2] and not canh_bao       # mac dinh: giu lenh mai
    monkeypatch.setattr(x, 'het_han_s', 0.5)
    x.kiem_het_han(10.4)
    assert x.phi_d == [0.2, -0.2, -0.2, 0.2]
    x.kiem_het_han(10.6)
    assert x.phi_d == [0.0] * 4 and len(canh_bao) == 1
    x.kiem_het_han(20.0)
    assert len(canh_bao) == 1                                       # da dung: khong bao lai


class _Chan:
    """PWMLED gia: sau MOI lan ghi kiem ngay 2 chan cua banh do - khong duoc cung > 0."""
    CAP = {12: 13, 13: 12, 16: 26, 26: 16, 24: 23, 23: 24, 27: 17, 17: 27}

    def __init__(self, tat_ca, pin, frequency=100):
        self.tat_ca, self.pin, self.frequency, self._v = tat_ca, pin, frequency, 0.0
        tat_ca[pin] = self

    @property
    def value(self):
        return self._v

    @value.setter
    def value(self, v):
        self._v = float(v)
        ban = self.tat_ca.get(self.CAP[self.pin])
        assert not (self._v > 0 and ban is not None and ban._v > 0), 'GPIO %d va %d cung len' % (self.pin, ban.pin)


def _chan_gia(monkeypatch):
    tat_ca = {}
    monkeypatch.setattr(x.time, 'sleep', lambda s: None)
    for ten, pin in TEN_CHAN:
        monkeypatch.setattr(x, ten, _Chan(tat_ca, pin))
    return tat_ca


def test_control_dung_chan_dung_chieu_khong_bao_gio_1_1(monkeypatch):
    tat_ca = _chan_gia(monkeypatch)
    for phi in CA:
        x.control(*phi)
        for u, (duong, am) in zip(phi, CHAN_DUONG_AM):
            assert tat_ca[duong].value == pytest.approx(max(u, 0)) and tat_ca[am].value == pytest.approx(max(-u, 0))
    assert all(c.value == 0 for c in tat_ca.values())     # ca cuoi la [0, 0, 0, 0] -> dung la 0 0


@pytest.mark.skipif(not os.path.exists(TEST_PY), reason='thieu ros2/xe_that/test.py (code mau cua thay)')
def test_chan_va_chieu_giong_test_py(monkeypatch):
    """Chay test.py voi gpiozero gia: cung phi thi chan nao, bao nhieu % phai trung node."""
    chan_test = {}
    gia = types.ModuleType('gpiozero')
    gia.PWMLED = lambda pin, frequency=100: _Chan(chan_test, pin, frequency)
    monkeypatch.setitem(sys.modules, 'gpiozero', gia)
    nguon = open(TEST_PY).read().replace('while True:', 'for _lan in range(2):')
    dong_phi = 'phi_d = (np.linalg.inv(J2) @ J1 @ Vg / PHI_MAX).ravel()'
    assert dong_phi in nguon
    chan_node = _chan_gia(monkeypatch)
    monkeypatch.setattr('time.sleep', lambda s: None)
    for phi in CA:
        src = nguon.replace(dong_phi, 'phi_d = np.array(%r, dtype=float)' % phi)
        exec(compile(src, TEST_PY, 'exec'), {'__name__': 'test_py'})
        x.control(*phi)
        assert {p: c.value for p, c in chan_test.items()} == {p: c.value for p, c in chan_node.items()}, phi


@pytest.mark.skipif(not os.path.exists(TEST_PY), reason='thieu ros2/xe_that/test.py (code mau cua thay)')
def test_dong_hoc_nguoc_test_py_giong_gazebo(monkeypatch):
    """test.py: Vg -> phi_d phai bang Gazebo (DongHoc.phi_tu_vr / phi_toi_da); Vg ra phi ngoai -1..1 thi thoat."""
    gia = types.ModuleType('gpiozero')
    gia.PWMLED = lambda pin, frequency=100: _Chan({}, pin, frequency)
    monkeypatch.setitem(sys.modules, 'gpiozero', gia)
    nguon = open(TEST_PY).read().replace('while True:', 'if False:')
    assert 'Vg = np.array([[1], [0], [0]])' in nguon
    ts = hh.doc()
    d, pm = dh.DongHoc(ts), hh.phi_toi_da_rad_s(ts)
    for vg in ([1, 0, 0], [-0.5, 0, 0], [0, 0.7, 0], [0.3, -0.3, 0.5], [0, 0, -2]):
        g = {'__name__': 'test_py'}
        exec(compile(nguon.replace('Vg = np.array([[1], [0], [0]])', 'Vg = np.array(%r).reshape(3, 1)' % vg),
                     TEST_PY, 'exec'), g)
        assert g['phi_d'] == pytest.approx(np.array(d.phi_tu_vr(vg)) / pm, abs=1e-9), vg
    with pytest.raises(SystemExit):
        exec(compile(nguon.replace('Vg = np.array([[1], [0], [0]])', 'Vg = np.array([[1.5], [0], [0]])'),
                     TEST_PY, 'exec'), {'__name__': 'test_py'})
