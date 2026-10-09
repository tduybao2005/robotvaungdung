"""dong_hoc_nguoc.py (canhtay_nhom7, IK GIAI TICH): bang DH dung URDF, IK giai tich dung + khu hoi + bao loi,
bang khai bao toa_do_tdbao.py dung font, duong but, lay diem tren phuong trinh, lenh, cho tay dung, vong dung-tung-
manh qua DDS that voi 'Gazebo gia'."""
import math
import os
import re
import threading
import time

import numpy as np
import pytest

import dong_hoc_nguoc as dh
import toa_do_tdbao

THU_MUC = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(THU_MUC, '..', 'ros2', 'canhtay_nhom7', 'urdf', 'canhtay.urdf.xacro')


# ---------------------------------------------------------------------------
#  BUOC 1 - bang DH
# ---------------------------------------------------------------------------
def _urdf_chuoi():
    """(origin mm, truc) cua joint_1..6 + tcp_joint, dung thu tu trong file (moi rpy = 0)."""
    s = open(URDF).read()
    return [(np.array(o.split(), float) * 1000.0, np.array(a.split(), float))
            for o, a in re.findall(r'<joint name="\w+" type="revolute">.*?<origin xyz="([^"]+)"'
                                   r'.*?<axis xyz="([^"]+)"', s, re.S)]


def _quay(truc, g):
    k = truc / np.linalg.norm(truc)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(g) * K + (1 - math.cos(g)) * K @ K


def _fk_urdf(chuoi, q6):
    """Diem cuoi (mm) tinh thang tu URDF goc (khong qua DH)."""
    R, p = np.eye(3), np.zeros(3)
    for (o, a), qi in zip(chuoi, list(q6) + [0.0]):
        p = p + R @ o
        R = R @ _quay(a, qi)
    return p


def _Rx(g):
    c, s = math.cos(g), math.sin(g)
    return np.array([[1.0, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def _Rz(g):
    c, s = math.cos(g), math.sin(g)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]])


def _T(x=0.0, z=0.0):
    T = np.eye(4)
    T[0, 3], T[2, 3] = x, z
    return T


def test_bang_dh_khop_urdf_goc():
    chuoi = _urdf_chuoi()
    assert len(chuoi) == 7                                  # 6 khop + tcp_joint
    rng = np.random.default_rng(0)
    lech = 0.0
    for _ in range(3000):
        q = rng.uniform(-math.pi / 2, math.pi / 2, 6)
        lech = max(lech, np.linalg.norm(dh.khung_dh(q)[7][:3, 3] - _fk_urdf(chuoi, q)))
    assert lech < 0.05, lech                                # do 06/10 + 08/10/2026: 0.017 mm


def test_q0_la_dang_base_kim_chia_len():
    assert np.allclose(dh.diem_cuoi(np.zeros(4)), [33.242, 18.429, 428.230], atol=0.01)
    assert np.allclose(dh.khung_dh(np.zeros(6))[5][:3, 2], [0.0, 0.0, 1.0], atol=1e-6)   # z5 = huong kim


def test_bang_dhviz_go_vao_ra_dung_diem_cuoi():
    """bang_dhviz() (met, radian, 6 chu so) qua cong thuc Craig VIET LAI o day ra dung diem cuoi."""
    B = dh.bang_dhviz()
    assert B.shape == (7, 4)
    rng = np.random.default_rng(3)
    lech = 0.0
    for k in range(3001):
        q = np.zeros(6) if k == 0 else rng.uniform(-math.pi / 2, math.pi / 2, 6)
        T = np.eye(4)
        for (al, a, d, th), qi in zip(B, [*q, 0.0]):           # Craig: Rx(alpha) Tx(a) Rz(theta) Tz(d)
            T = T @ _Rx(al) @ _T(x=a) @ _Rz(th + qi) @ _T(z=d)
        if k == 0:
            assert np.allclose(T[:3, 3], [0.033242, 0.018429, 0.428230], atol=1e-6)
        lech = max(lech, np.linalg.norm(T[:3, 3] * 1000.0 - dh.khung_dh(q)[7][:3, 3]))
    assert lech < 0.001, lech


# ---------------------------------------------------------------------------
#  BUOC 2 - IK giai tich
# ---------------------------------------------------------------------------
def test_hang_so_ik_lay_tu_bang_dh():
    assert np.allclose([dh.D1, dh.A1, dh.A2, dh.A3], [92.597, 10.625, 77.7865, 101.986])
    assert np.allclose(dh.R_BUT, [22.341, -155.861, 2.866], atol=5e-4)
    assert abs(dh.E - 18.429) < 5e-4
    assert abs(dh._TH0[1:4].sum()) < 1e-12                  # tong theta_lech khop 2..4 = 0 -> phi = q2 + q3 + q4
    rng = np.random.default_rng(5)
    for _ in range(200):                                    # 4_T_7 khong doi theo q1..q4: dau but trong khung 4
        q = rng.uniform(-1.5, 1.5, 4)
        K = dh.khung_dh([*q, 0.0, 0.0])
        assert np.allclose(np.linalg.solve(K[4], K[7][:, 3])[:3], dh.R_BUT, atol=1e-9)


def test_he_phuong_trinh_cot_4_trung_fk():
    """3 phuong trinh x, y, z viet trong comment BUOC 2 (va GIAI_IK_TUNG_BUOC.md) = FK nhan ma tran DH."""
    rng = np.random.default_rng(6)
    for _ in range(2000):
        q = rng.uniform(-math.pi / 2, math.pi / 2, 4)
        t1, t2, t3, t4 = q + dh._TH0[:4]
        phi = t2 + t3 + t4
        rx, ry, _ = dh.R_BUT
        u = dh.A2 * math.cos(t2) + dh.A3 * math.cos(t2 + t3) + rx * math.cos(phi) - ry * math.sin(phi)
        v = dh.A2 * math.sin(t2) + dh.A3 * math.sin(t2 + t3) + rx * math.sin(phi) + ry * math.cos(phi)
        p = [math.cos(t1) * (dh.A1 + u) - math.sin(t1) * dh.E, math.sin(t1) * (dh.A1 + u) + math.cos(t1) * dh.E,
             dh.D1 - v]
        assert np.allclose(p, dh.diem_cuoi(q), atol=1e-9)


def test_ik_khu_hoi_ra_dung_goc():
    """Tu the ngau nhien thuoc nhanh code chon (rho = A1 + u > 0, theta3 > 0): IK(FK(q), phi = q2+q3+q4) = q."""
    rng = np.random.default_rng(7)
    so = 0
    while so < 2000:
        q = rng.uniform(-dh.GIOI_HAN, dh.GIOI_HAN, 4)
        t = q + dh._TH0[:4]
        K = dh.khung_dh([*q, 0.0, 0.0])
        if np.linalg.solve(K[1], K[7][:, 3])[0] <= 0 or t[2] <= 0:   # x trong khung 1 = A1 + u
            continue
        so += 1
        assert np.allclose(dh.dong_hoc_nguoc(dh.diem_cuoi(q), t[1:].sum()), q, atol=1e-9)


def test_ik_moi_diem_tdbao_dung_va_goc_but_151():
    for lenh in dh.tinh_ca_chu():
        for p, q in zip(lenh.P, lenh.Q):
            assert np.linalg.norm(dh.diem_cuoi(q) - p) < 1e-9
            assert abs(math.degrees(q[1:].sum()) - 151.0) < 1e-9
            assert np.abs(q).max() <= dh.GIOI_HAN


def test_ik_vi_du_manh_15():
    """Vi du trong spec + GIAI_IK_TUNG_BUOC.md: dau va cuoi manh #15 (chu D, cong bac 2)."""
    l = dh.tinh_ca_chu()[15]
    assert l.manh.bac == 2 and l.manh.vong == 2
    assert np.allclose(l.P_dau, [224.987, 32.570, 0.0])
    assert np.allclose(np.degrees(dh.dong_hoc_nguoc(l.P_dau)), [3.587, 47.994, 40.487, 62.519], atol=1e-3)
    assert np.allclose(l.P[-1], [224.561, 27.227, 0.0])
    assert np.allclose(np.degrees(l.Q[-1]), [2.240, 46.732, 42.459, 61.808], atol=1e-3)
    assert len(l.P) == 14 and abs(l.T - 0.358) < 1e-3


@pytest.mark.parametrize('p, chu', [((400.0, 0.0, 0.0), 'ngoai tam'),
                                    ((5.0, 5.0, 0.0), 'qua sat truc khop 1'),
                                    ((60.0, 0.0, 0.0), 'vuot')])
def test_ik_bao_loi_ro_rang(p, chu):
    with pytest.raises(ValueError, match=chu):
        dh.dong_hoc_nguoc(p)


# ---------------------------------------------------------------------------
#  BUOC 3 - bang khai bao + duong but
# ---------------------------------------------------------------------------
def test_bang_khai_bao_10_vong_96_manh_noi_lien_va_kin():
    C = toa_do_tdbao.CHU_TDBAO
    assert len(C) == 10 and [len(v) for v in C] == [8, 12, 10, 14, 9, 10, 8, 5, 11, 9]
    so = [len(m) for v in C for m in v]
    assert len(so) == 96 and so.count(2) == 34 and so.count(3) == 62
    for v in C:
        for i, m in enumerate(v):
            assert m[-1] == v[(i + 1) % len(v)][0]          # cuoi manh i = dau manh i+1, cuoi vong = dau vong


def test_bang_khai_bao_dung_cho_xoay_doc_xuoi():
    tat = np.vstack([dh.diem_tren_manh(np.array(m), 0.2) for v in toa_do_tdbao.CHU_TDBAO for m in v])
    assert np.allclose(tat.min(0), [194.5, -70.8], atol=0.1) and np.allclose(tat.max(0), [225.5, 70.8], atol=0.1)
    tam = [np.vstack([np.array(m) for m in v]).mean(0) for v in toa_do_tdbao.CHU_TDBAO]
    assert tam[0][1] > 40 and tam[-1][1] < -40               # T o phia +y, O o phia -y (doc xuoi khi dung sau robot)
    T = np.vstack([np.array(m) for m in toa_do_tdbao.CHU_TDBAO[0]])
    assert T[:, 0].max() - T[:, 0].min() > 29.0              # chu T cao 30 mm doc theo x (dau chu huong +x)


def test_tao_toa_do_sinh_lai_giong_het_file():
    import tao_toa_do_tdbao as tt
    if not os.path.isfile(tt.FONT_ARIAL):
        pytest.skip('may khong co font Arial')
    with open(os.path.join(THU_MUC, 'toa_do_tdbao.py'), encoding='utf-8') as f:
        assert tt.van_ban(tt.dat_cho(tt.manh_font())) == f.read()


def test_tao_toa_do_thieu_font_bao_ro(tmp_path):
    import tao_toa_do_tdbao as tt
    with pytest.raises(FileNotFoundError, match='ttf-mscorefonts-installer'):
        tt.manh_font(font=str(tmp_path / 'khong_co.ttf'))


def test_duong_but_125_manh():
    M = dh.duong_but()
    pha = [m.pha for m in M]
    assert len(M) == 125 and pha.count('di') == 9 and pha.count('ha') == 10 and pha.count('viet') == 96 \
        and pha.count('nhac') == 10
    for a, b in zip(M[:-1], M[1:]):
        assert np.allclose(a.C[-1], b.C[0])                  # noi tiep
    for m in M:
        z = m.C[:, 2]
        if m.pha == 'viet':
            assert np.all(z == dh.Z_VIET) and m.v == dh.V_VIET
        elif m.pha == 'di':
            assert np.all(z == dh.Z_NHAC) and m.v == dh.V_DI
        else:
            assert sorted(z) == [dh.Z_VIET, dh.Z_NHAC] and np.allclose(m.C[0, :2], m.C[1, :2])


# ---------------------------------------------------------------------------
#  BUOC 4 - lay diem + lenh
# ---------------------------------------------------------------------------
def test_bezier_cong_thuc():
    C = np.array([[0.0, 0.0], [2.0, 4.0], [4.0, 0.0]])
    s = np.array([0.0, 0.25, 0.5, 1.0])
    ky_vong = ((1 - s) ** 2)[:, None] * C[0] + (2 * s * (1 - s))[:, None] * C[1] + (s ** 2)[:, None] * C[2]
    assert np.allclose(dh.bezier(C, s), ky_vong)
    assert np.allclose(dh.bezier(C[[0, 2]], s), (1 - s)[:, None] * C[0] + s[:, None] * C[2])


def test_diem_tren_manh_dung_phuong_trinh_cach_toi_da_0_5():
    for m in dh.duong_but():
        P = dh.diem_tren_manh(m.C)
        assert np.array_equal(P[0], m.C[0]) and np.array_equal(P[-1], m.C[-1])
        assert np.linalg.norm(np.diff(P, axis=0), axis=1).max() <= 0.5 + 1e-12
        n = len(P) - 1
        assert np.allclose(P, dh.bezier(m.C, np.linspace(0, 1, n + 1)), atol=1e-12)


def test_tinh_ca_chu_126_lenh_thoi_gian_dung_toc_do():
    L = dh.tinh_ca_chu()
    assert len(L) == 126 and L[0].manh is None and L[0].T == dh.T_DAU
    assert np.allclose(L[0].P[-1], L[1].P_dau)
    assert sum(len(l.P) for l in L) == 2588
    for l in L[1:]:
        D = l.duong()
        assert np.all(np.diff(np.r_[0.0, l.t]) > 0)
        assert np.allclose(np.linalg.norm(np.diff(D, axis=0), axis=1) / np.diff(np.r_[0.0, l.t]), l.manh.v)
    for a, b in zip(L[1:-1], L[2:]):
        assert np.allclose(a.P[-1], b.P_dau)                 # lenh sau bat dau dung cho lenh truoc dung


def test_noi_thang_khop_giua_2_diem_lech_net_rat_nho():
    """Controller noi THANG trong khong gian khop giua 2 diem lien: dau but lech doan thang Descartes < 0.002 mm
    (do 09/10/2026: 0.0015 mm) -> di dung duong cong ma khong can van toc khop."""
    lech = 0.0
    for l in dh.tinh_ca_chu()[1:]:
        D = l.duong()
        Q = np.vstack([dh.dong_hoc_nguoc(D[0]), l.Q])
        for j in range(len(l.P)):
            X = np.array([dh.diem_cuoi(Q[j] + u * (Q[j + 1] - Q[j])) for u in (0.25, 0.5, 0.75)])
            lech = max(lech, dh.chieu_len_doan(X, D[j:j + 1], D[j + 1:j + 2]).max())
    assert lech < 0.002, lech


def test_tao_lenh_6_khop_chi_positions():
    L = dh.tinh_ca_chu()[15]
    m = dh.tao_lenh(L.Q, L.t)
    assert m.joint_names == ['joint_%d' % i for i in range(1, 7)] and len(m.points) == len(L.P)
    for d, q, t in zip(m.points, L.Q, L.t):
        assert np.allclose(d.positions, [*q, 0.0, 0.0]) and len(d.velocities) == 0
        assert abs(d.time_from_start.sec + d.time_from_start.nanosec * 1e-9 - t) < 1e-9


# ---------------------------------------------------------------------------
#  BUOC 5 - cho tay dung
# ---------------------------------------------------------------------------
def _mau(t0, t1, dt, p):
    t = np.arange(t0, t1 + 1e-9, dt)
    return np.column_stack([t, np.tile(p, (len(t), 1))])


def test_da_dung_dung_luc():
    dung = _mau(10.0, 11.0, 0.001, [1.0, 2.0, 3.0])
    assert dh.da_dung(dung, 10.0, 0.5)                       # qua T, dung yen 0.1 s
    assert not dh.da_dung(dung, 10.0, 1.5)                   # chua qua T (gio sim)
    chay = dung.copy()
    chay[:, 1] += np.linspace(0.0, 1.0, len(chay))           # dang chay 1 mm/s
    assert not dh.da_dung(chay, 10.0, 0.5)
    ngan = _mau(10.0, 10.05, 0.001, [1.0, 2.0, 3.0])
    assert not dh.da_dung(ngan, 10.0, 0.01)                  # chua du 0.1 s mau
    assert not dh.da_dung(np.empty((0, 4)), 0.0, 0.0)
    rung = dung.copy()
    rung[-50:, 2] += 0.006                                   # nhich 0.006 mm trong 0.1 s cuoi -> chua dung
    assert not dh.da_dung(rung, 10.0, 0.5)


# ---------------------------------------------------------------------------
#  BUOC 5 + 6 - qua DDS that voi "Gazebo gia"
# ---------------------------------------------------------------------------
class GazeboGia:
    """Node gia: nghe /arm_controller/joint_trajectory, phat /tcp_pose = FK diem cuoi cua lenh moi nhat, stamp
    (gio sim gia) tien 0.05 s moi lan phat (200 Hz gio that -> gio sim chay nhanh 10 lan). Ghi lai luc nhan moi lenh
    va luc lenh truoc da chay het (de kiem gui TUAN TU)."""

    def __init__(self, rclpy):
        from geometry_msgs.msg import PointStamped
        from rclpy.executors import SingleThreadedExecutor
        from trajectory_msgs.msg import JointTrajectory
        self.node = rclpy.create_node('gazebo_gia')
        self.pub = self.node.create_publisher(PointStamped, '/tcp_pose', 10)
        self.node.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory', self._lenh, 10)
        self.t_sim, self.p = 100.0, dh.diem_cuoi(np.radians([0.0, 45.0, 45.0, 45.0]))
        self.nhan = []                                         # (t_sim nhan, T lenh, dich mm)
        self._PS = PointStamped
        self.node.create_timer(0.005, self._phat)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self.node)
        self._luong = threading.Thread(target=self._ex.spin, daemon=True)
        self._luong.start()

    def _lenh(self, m):
        d = m.points[-1]
        dich = dh.diem_cuoi(np.array(d.positions[:4]))
        self.nhan.append((self.t_sim, d.time_from_start.sec + d.time_from_start.nanosec * 1e-9, dich))
        self.p = dich

    def _phat(self):
        self.t_sim += 0.05
        m = self._PS()
        m.header.frame_id = 'base_link'
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(int(round(self.t_sim * 1e9)), 1000000000)
        m.point.x, m.point.y, m.point.z = (float(c) / 1000.0 for c in self.p)
        self.pub.publish(m)

    def dong(self):
        self._ex.shutdown()
        self._luong.join(timeout=5.0)
        self.node.destroy_node()


@pytest.fixture
def ros():
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.try_shutdown()


def test_vong_chinh_gui_tung_manh_cho_dung_qua_dds(ros, capsys):
    gia = GazeboGia(ros)
    try:
        assert dh.main([]) == 0
    finally:
        gia.dong()
    L = dh.tinh_ca_chu()
    assert len(gia.nhan) == 126
    for (t_nhan, _, dich), l in zip(gia.nhan, L):
        assert np.allclose(dich, l.P[-1], atol=1e-6)        # lenh k dua tay toi dung dich cua lenh k
    for (t0, T0, _), (t1, _, _) in zip(gia.nhan[:-1], gia.nhan[1:]):
        # lenh sau CHI gui khi lenh truoc da chay het (gio sim). t_gui = mau cuoi TRUOC khi gui, co the som hon luc
        # Gazebo gia nhan lenh toi 1 nhip phat (0.05 s) -> chua 1 nhip.
        assert t1 >= t0 + T0 - 0.05 - 1e-9
    ra = capsys.readouterr().out
    assert ra.count('\nlenh ') == 126 and 'XONG: 126 lenh' in ra and 'sai so diem dung lon nhat 0.0000 mm' in ra


def test_ctrl_c_giua_chung_van_dong_ket_noi(ros, monkeypatch):
    """Ctrl+C luc dang cho tay dung: KeyboardInterrupt di ra ngoai, nhung KetNoiGazebo.dong() van chay (khong de luong
    spin ROS song luc Python thoat -> abort 134)."""
    gia = GazeboGia(ros)
    da_dong = []
    goc_dong = dh.KetNoiGazebo.dong

    def ngat(self, lenh, cho=None):
        raise KeyboardInterrupt

    def dong(self):
        da_dong.append(True)
        goc_dong(self)
    monkeypatch.setattr(dh.KetNoiGazebo, 'chay_lenh', ngat)
    monkeypatch.setattr(dh.KetNoiGazebo, 'dong', dong)
    try:
        with pytest.raises(KeyboardInterrupt):
            dh.main([])
    finally:
        gia.dong()
    assert da_dong == [True]


def test_khong_co_gazebo_thoat_1_khong_treo(ros, monkeypatch, capsys):
    monkeypatch.setattr(dh, 'CHO_TCP_S', 1.0)
    t0 = time.monotonic()
    assert dh.main([]) == 1
    assert time.monotonic() - t0 < 10.0
    assert 'KHONG GUI DUOC' in capsys.readouterr().out


# ---------------------------------------------------------------------------
#  main khong ROS
# ---------------------------------------------------------------------------
def test_main_chi_tinh_in_tom_tat(capsys):
    assert dh.main(['--chi-tinh']) == 0
    ra = capsys.readouterr().out
    assert 'E = 18.4290 mm' in ra and '126 lenh' in ra and '2588 diem IK' in ra and 'phi = q2+q3+q4 = 151.0' in ra


def test_main_luu_anh_phai_kem_ve():
    with pytest.raises(SystemExit) as e:
        dh.main(['--luu-anh', 'a.png'])
    assert e.value.code == 2


def test_main_diem_ngoai_tam_khong_gui(monkeypatch, capsys):
    monkeypatch.setattr(dh, 'GOC_BUT', math.radians(160.0))   # phi 160: goc chu T ngoai tam
    assert dh.main(['--chi-tinh']) == 1
    assert 'KHONG GUI' in capsys.readouterr().out
