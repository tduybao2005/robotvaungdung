"""dong_hoc_nguoc.py (canhtay_nhom7): bang DH kieu DHViz (Craig) dung voi URDF + bang Standard DH cu, IK dung +
trong gioi han, vien chu Arial = phuong trinh dung co/vi tri/chieu, quy dao tron, ban tin du 6 khop, gui that
qua DDS."""
import math
import os
import re
import threading
import time

import numpy as np
import pytest

import dong_hoc_nguoc as dh

URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ros2', 'canhtay_nhom7', 'urdf',
                    'canhtay.urdf.xacro')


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


# Bang Standard DH cu (06/10/2026: theta_lech do, d mm, a mm, alpha do; Rz Tz Tx Rx) - chep nguyen de chung minh
# bang Craig moi la CUNG canh tay (chi doi cach dat khung), khong phai canh tay khac.
BANG_CHUAN_CU = np.array([
    [0.000000, 92.5970, 10.6250, -90.0],
    [-89.796704, 0.0, 77.7865, 0.0],
    [-0.203296, 0.0, 101.9860, 0.0],
    [90.000000, 15.5630, 27.2950, 90.0],
    [-91.910309, 70.6860, 13.0722, 90.0],
    [100.490408, 5.0468, 86.6229, 0.0],
])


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


def test_bang_craig_cung_canh_tay_voi_bang_chuan_cu():
    rng = np.random.default_rng(2)
    lech = 0.0
    for _ in range(3000):
        q = rng.uniform(-math.pi / 2, math.pi / 2, 6)
        T = np.eye(4)
        for (th, d, a, al), qi in zip(BANG_CHUAN_CU, q):     # Standard: Rz(theta) Tz(d) Tx(a) Rx(alpha)
            T = T @ _Rz(math.radians(th) + qi) @ _T(z=d) @ _T(x=a) @ _Rx(math.radians(al))
        lech = max(lech, np.linalg.norm(dh.khung_dh(q)[7][:3, 3] - T[:3, 3]))
    assert lech < 1e-9, lech                                # do 08/10/2026: 1.3e-13 mm


def test_khung_craig_nam_tren_truc_khop_urdf():
    """Dung la bang Craig nhu DHViz ve: q = 0 -> z cua khung i CUNG CHIEU truc khop i (URDF, GOC_KHOP.md), goc khung
    i nam tren truc do (moi rpy URDF = 0 nen o q = 0 truc the gioi = <axis>, diem tren truc = tong <origin>)."""
    K = dh.khung_dh(np.zeros(6))
    diem = np.zeros(3)
    for i, (o, a) in enumerate(_urdf_chuoi()[:6], 1):
        diem = diem + o
        truc = a / np.linalg.norm(a)
        z, g = K[i][:3, 2], K[i][:3, 3]
        assert math.degrees(math.acos(min(1.0, z @ truc))) < 0.003, (i, z, truc)   # do 08/10: <= 0.0018 do
        w = g - diem
        assert np.linalg.norm(w - (w @ truc) * truc) < 0.005, i                    # do 08/10: <= 0.0012 mm


def test_bang_dhviz_go_vao_ra_dung_diem_cuoi():
    """Bang dh.bang_dhviz() (met, radian, 6 chu so) di qua cong thuc Craig VIET LAI o day (khong dung dh._A_dh) phai
    ra dung diem cuoi - tuc go dung bang nay vao DHViz la dung lai canhtay_nhom7."""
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
            assert np.allclose(T[:3, 3], [0.033242, 0.018429, 0.428230], atol=1e-6)   # dau hieu nhap dung (m)
        lech = max(lech, np.linalg.norm(T[:3, 3] * 1000.0 - dh.khung_dh(q)[7][:3, 3]))
    assert lech < 0.001, lech                               # do 08/10/2026: 0.00085 mm


def test_jacobi_khop_sai_phan():
    rng = np.random.default_rng(1)
    h = 1e-6
    for _ in range(20):
        q = rng.uniform(-1.4, 1.4, 4)
        so = np.column_stack([(dh.diem_cuoi(q + h * e) - dh.diem_cuoi(q - h * e)) / (2 * h) for e in np.eye(4)])
        assert np.allclose(dh.jacobi(q), so, atol=1e-4)


@pytest.mark.parametrize('z', [0.0, 15.0])
@pytest.mark.parametrize('y', [-16.0, 0.0, 16.0])
@pytest.mark.parametrize('x', [140.0, 175.0, 210.0, 245.0, 281.0])
def test_ik_dung_vi_tri_trong_gioi_han_quanh_vung_chu(x, y, z):
    q = dh.dong_hoc_nguoc([x, y, z], dh.Q_THAM_CHIEU)
    assert np.linalg.norm(dh.diem_cuoi(q) - [x, y, z]) < dh.SAI_SO_MM
    assert np.all(np.abs(q) <= dh.GIOI_HAN + 1e-9)


def test_ik_diem_ngoai_tam_bao_loi():
    """Khong toi duoc thi BAO LOI, khong tra goc sai (do 06/10/2026: lech 162 / 31 / 59 mm)."""
    for p in ([500.0, 0.0, 0.0], [0.0, 0.0, 0.0], [210.0, 0.0, -200.0]):
        with pytest.raises(ValueError, match='ngoai tam'):
            dh.dong_hoc_nguoc(p, dh.Q_THAM_CHIEU)


def test_vien_chu_arial_dung_co_va_vi_tri():
    v = dh.net_chu()
    assert len(v) == 10                                         # T1 D2 B3 A2 O2
    for x in v:
        assert np.linalg.norm(x[0] - x[-1]) < 1e-6              # vong kin
    tat = np.vstack(v)
    assert np.allclose((tat.min(0) + tat.max(0)) / 2, dh.TAM_CHU, atol=1e-6)
    assert np.isclose(np.ptp(v[0][:, 1]), dh.CAO_CHU_MM, atol=1e-6)   # vong 1 = chu T: day -> dinh
    assert 140.0 < np.ptp(tat[:, 0]) < 143.0                    # ca dong 141.5 mm (Arial, do 06/10/2026)


def test_chu_khong_lat_khong_nguoc():
    v = dh.net_chu()
    tam_x = [x[:, 0].mean() for x in v]
    assert tam_x[0] < tam_x[1] and tam_x[-1] > tam_x[3]         # T truoc (x nho), O sau: chay theo +x
    T = v[0]
    rong = lambda d: np.ptp(d[:, 0])                            # noqa: E731
    assert rong(T[T[:, 1] > T[:, 1].max() - 5]) > 20            # gach ngang T o TREN (+y): 23.8 mm
    assert rong(T[T[:, 1] < T[:, 1].min() + 5]) < 6             # chan T o duoi: 4.0 mm
    D = v[1]                                                    # vong ngoai chu D
    trai = D[D[:, 0] < D[:, 0].min() + 0.5]
    phai = D[D[:, 0] > D[:, 0].max() - 0.5]
    assert np.ptp(trai[:, 1]) > 28 and np.ptp(phai[:, 1]) < 15  # than thang ben TRAI, bung cong ben phai


def test_thieu_font_bao_ro(tmp_path):
    with pytest.raises(FileNotFoundError, match='ttf-mscorefonts-installer'):
        dh.net_chu(font=str(tmp_path / 'khong_co.ttf'))


def test_quy_dao_nhac_ha_but_va_van_toc(qd):
    P, t = qd.P, qd.t
    assert P[0][2] == dh.Z_NHAC and t[0] == dh.T_DAU and P[-1][2] == dh.Z_NHAC
    assert np.all(np.diff(t) > 0)
    assert np.all((P[:, 2] >= dh.Z_VIET - 1e-9) & (P[:, 2] <= dh.Z_NHAC + 1e-9))
    v = np.linalg.norm(np.diff(P, axis=0), axis=1) / np.diff(t)     # day cung / thoi gian <= toc do tren cung
    assert v.max() <= dh.V_DI + 1e-6
    cham = P[:, 2] <= dh.Z_VIET + 1e-9
    assert np.sum(cham[1:] & ~cham[:-1]) == 10                  # ha but dung 10 lan = 10 vong


def test_diem_cham_mat_nam_tren_vien_chu(qd):
    from scipy.spatial import cKDTree
    vien = np.vstack(dh.net_chu(buoc=0.1))
    d, _ = cKDTree(vien).query(qd.P[qd.P[:, 2] <= 1e-9, :2])
    assert d.max() < 0.06


def test_quy_dao_khop_tron_trong_gioi_han(qd):
    buoc = np.abs(np.diff(qd.Q, axis=0))
    assert buoc.max() < 0.15                                    # khong nhay nghiem (nut cach <= 5 mm)
    assert (buoc / np.diff(qd.t)[:, None]).max() < 1.0          # rad/s; URDF cho 2
    assert np.abs(qd.Qd).max() < 1.0


@pytest.fixture
def ros():
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.try_shutdown()


def test_gui_khong_ai_nghe_tra_false_khong_treo(ros):
    from trajectory_msgs.msg import JointTrajectory
    t0 = time.monotonic()
    assert dh.gui(JointTrajectory(), cho_s=0.5) is False
    assert time.monotonic() - t0 < 3.0


def test_gui_toi_nguoi_nghe_nhan_du_diem(ros, qd):
    from rclpy.executors import SingleThreadedExecutor
    from trajectory_msgs.msg import JointTrajectory
    nhan = []
    nghe = ros.create_node('nghe_thu')
    nghe.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory', nhan.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(nghe)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        assert dh.gui(dh.tao_lenh(qd.Q, qd.t, qd.Qd), cho_s=5.0) is True
        het = time.monotonic() + 5.0
        while not nhan and time.monotonic() < het:
            time.sleep(0.05)
        assert len(nhan) == 1 and len(nhan[0].points) == len(qd.Q) and len(nhan[0].points[5].velocities) == 6
    finally:
        ex.shutdown()
        nghe.destroy_node()


# ---- in bang manh + bang nut ra terminal ----
def test_in_manh_moi_manh_mot_dong(qd):
    import io
    ra = io.StringIO()
    dh.in_manh(qd, ra)
    dong = ra.getvalue().splitlines()
    assert dong[0].startswith('PHUONG TRINH MANH') and dong[1].split()[:3] == ['#manh', 'vong', 'pha']
    hang = [d for d in dong[2:] if re.match(r'^#\s*\d+\s+\d+\s+(di|ha|viet|nhac)\s+[12]\s', d)]
    assert len(hang) == len(qd.manh) == 125
    assert sum(1 for d in hang if d.split()[4] == '2') == 62    # cot 'bac': cong bac 2
    assert sum(int(d.split()[6]) for d in hang) == len(qd.P) - 1   # cot 'doan' cong lai = so doan
    assert hang[0].split()[1:5] == ['1', '1', 'ha', '1'] and 'P0=(' in hang[0] and 'P2=(' not in hang[0]


def test_in_bang_moi_nut_mot_dong(qd):
    import io
    ra = io.StringIO()
    dh.in_bang(qd, ra)
    dong = ra.getvalue().splitlines()
    hang = [d for d in dong if re.match(r'^\s*\d+\s+\d+\s+(di|ha|viet|nhac)\s', d)]
    assert len(hang) == len(qd.P)
    assert dong[0].split()[:3] == ['i', 'vong', 'pha'] and dong[0].split()[-1] == 'manh'
    assert sum(1 for d in dong if not d.strip()) == 9           # 1 dong trong giua 2 vong, 10 vong
    so = hang[0].replace('|', ' ').split()
    assert so[:3] == ['0', '1', 'di'] and float(so[3]) == pytest.approx(qd.t[0], abs=1e-3) and so[15] == '-'
    assert np.allclose([float(x) for x in so[4:7]], qd.P[0], atol=0.006)
    assert np.allclose([float(x) for x in so[7:11]], np.degrees(qd.Q[0]), atol=0.006)
    j = int(np.argmax(np.abs(qd.Qd).sum(axis=1)))               # 1 nut dang chay: cot van toc (do/s) + manh
    so = hang[j].replace('|', ' ').split()
    assert np.allclose([float(x) for x in so[11:15]], np.degrees(qd.Qd[j]), atol=0.006)
    assert int(so[15]) == qd.doan_manh[j - 1] + 1


def test_main_chi_tinh_in_bang_ra_terminal(qd, monkeypatch, capsys):
    monkeypatch.setattr(dh, 'lap_quy_dao', lambda manh: qd)     # da tinh trong fixture -> test nhanh
    assert dh.main(['--chi-tinh']) == 0
    ra = capsys.readouterr().out
    assert len(re.findall(r'(?m)^\s*\d+\s+\d+\s+(?:di|ha|viet|nhac)\s', ra)) == len(qd.P)
    assert len(re.findall(r'(?m)^#\s*\d+\s', ra)) == 125
    assert '96 manh vien (34 doan thang, 62 cong bac 2), 30 goc nhon' in ra
    assert 'IK (bang DH): lech toi da' in ra and 'NUT: 125 manh -> %d nut' % len(qd.P) in ra


def test_main_diem_ngoai_tam_khong_gui(monkeypatch, capsys):
    def hong(manh):
        raise ValueError('diem (500.0, 0.0, 15.0) mm ngoai tam canhtay_nhom7 (IK lech 162.00 mm)')
    monkeypatch.setattr(dh, 'lap_quy_dao', hong)
    monkeypatch.setattr(dh, 'gui', lambda lenh, cho_s=10.0: pytest.fail('khong duoc gui'))
    assert dh.main([]) == 1
    assert 'KHONG GUI: diem (500.0' in capsys.readouterr().out


# ---- 06/10/2026: --ve / --luu-anh ----
class _CuaSoGia:
    """Thay xem_sai_so.XemSaiSo trong test main: ghi thu tu goi, khong mo cua so, khong ROS."""
    goi = []

    def __init__(self, qd, ros=True):
        _CuaSoGia.goi.append(('tao', ros, len(qd.P)))

    def chay(self, luu_anh=None):
        _CuaSoGia.goi.append(('chay', luu_anh))
        return 0

    def dong(self):
        _CuaSoGia.goi.append(('dong',))


@pytest.fixture
def cua_so_gia(qd, monkeypatch):
    import xem_sai_so
    _CuaSoGia.goi = []
    monkeypatch.setattr(xem_sai_so, 'XemSaiSo', _CuaSoGia)
    monkeypatch.setattr(dh, 'lap_quy_dao', lambda manh: qd)
    return _CuaSoGia.goi


def test_main_ve_khong_ai_nghe_thi_thoat_1_va_dong(cua_so_gia, monkeypatch, capsys):
    monkeypatch.setattr(dh, 'gui', lambda lenh, cho_s=10.0: False)
    assert dh.main(['--ve']) == 1
    assert [g[0] for g in cua_so_gia] == ['tao', 'dong'] and cua_so_gia[0][1] is True
    assert 'KHONG GUI DUOC' in capsys.readouterr().out


def test_main_ve_tao_cua_so_truoc_khi_gui_roi_chay_va_dong(cua_so_gia, monkeypatch):
    def gui_gia(lenh, cho_s=10.0):
        cua_so_gia.append(('gui', len(lenh.points), len(lenh.points[1].velocities)))
        return True
    monkeypatch.setattr(dh, 'gui', gui_gia)
    assert dh.main(['--ve', '--luu-anh', 'x.png']) == 0
    n = cua_so_gia[0][2]
    assert cua_so_gia == [('tao', True, n), ('gui', n, 6), ('chay', 'x.png'), ('dong',)]


def test_main_luu_anh_phai_kem_ve():
    with pytest.raises(SystemExit) as e:
        dh.main(['--luu-anh', 'x.png'])
    assert e.value.code == 2


def test_main_chi_tinh_ve_luu_anh_khong_can_ros(qd, monkeypatch, tmp_path):
    monkeypatch.setattr(dh, 'lap_quy_dao', lambda manh: qd)
    f = tmp_path / 'mong_muon.png'
    assert dh.main(['--chi-tinh', '--ve', '--luu-anh', str(f)]) == 0
    assert f.stat().st_size > 20000


# ---- cach 1 (06/10/2026): vien chu = PHUONG TRINH Bezier cua font ----
def test_bezier_va_dao_ham():
    C1 = np.array([[0.0, 0.0], [10.0, 4.0]])                    # doan thang
    assert np.allclose(dh.bezier(C1, [0.0, 0.25, 1.0]), [[0, 0], [2.5, 1.0], [10, 4]])
    C2 = np.array([[0.0, 0.0], [5.0, 10.0], [10.0, 0.0]])       # cong bac 2
    assert np.allclose(dh.bezier(C2, 0.5), [[5.0, 5.0]])        # 1/4 C0 + 1/2 C1 + 1/4 C2
    s, h = np.linspace(0.05, 0.95, 7), 1e-6
    assert np.allclose(dh.dao_ham_bezier(C2, s), (dh.bezier(C2, s + h) - dh.bezier(C2, s - h)) / (2 * h), atol=1e-6)
    assert np.allclose(dh.dao_ham_bezier(C1, [0.0, 1.0]), [[10, 4], [10, 4]])
    sb, l = dh.bang_do_dai(C1)
    assert l[-1] == pytest.approx(np.hypot(10, 4)) and np.all(np.diff(l) > 0) and sb[0] == 0.0 and sb[-1] == 1.0
    _, l = dh.bang_do_dai(C2)                                   # so voi polyline 2 trieu doan
    x = np.linspace(0, 1, 2000001)
    assert l[-1] == pytest.approx(np.sum(np.linalg.norm(np.diff(dh.bezier(C2, x), axis=0), axis=1)), abs=1e-5)


def test_manh_chu_dung_phuong_trinh_font():
    vs = dh.manh_chu()
    assert [len(v) for v in vs] == [8, 12, 10, 14, 9, 10, 8, 5, 11, 9]   # do 06/10/2026 (bo 10 CLOSEPOLY dai 0)
    tat = [C for v in vs for C in v]
    assert sum(len(C) == 2 for C in tat) == 34 and sum(len(C) == 3 for C in tat) == 62   # thang / cong bac 2
    for v in vs:                                                # noi tiep, vong kin: trung diem TUYET DOI
        assert all(np.array_equal(a[-1], b[0]) for a, b in zip(v, v[1:] + v[:1]))
    T = vs[0]
    assert all(len(C) == 2 for C in T) and np.ptp(np.vstack(T)[:, 1]) == pytest.approx(dh.CAO_CHU_MM)


def test_net_chu_lay_tu_phuong_trinh_giu_dinh_goc():
    vs = dh.manh_chu()
    for v, x in zip(vs, dh.net_chu()):
        assert np.linalg.norm(np.diff(x, axis=0), axis=1).max() <= 0.2 + 1e-9
        for C in v:                                             # dau moi manh (ca dinh goc) nam trong net_chu
            assert np.min(np.linalg.norm(x - C[0], axis=1)) < 1e-12
    x = dh.net_chu(buoc=1.0)[1]
    assert np.linalg.norm(np.diff(x, axis=0), axis=1).max() <= 1.0 + 1e-9


def test_goc_nhon_tach_ro_khoi_cho_noi_tron():
    vs = dh.manh_chu()
    # 30 goc 67.7..152.8 do, 66 cho noi tron <= 0.48 do -> nguong 1 / 10 / 60 do cung ra 30
    assert [sum(dh.cho_gay(v, g).sum() for v in vs) for g in (1.0, dh.GOC_GAY_DO, 60.0)] == [30, 30, 30]
    assert dh.cho_gay(vs[0]).all()                              # chu T: 8 canh thang, 8 goc vuong
    assert dh.dinh_goc_nhon(vs).shape == (30, 2)


def test_duong_but_manh_noi_tiep_va_cho_dung():
    vs = dh.manh_chu()
    mb = dh.duong_but(vs)
    assert len(mb) == 125 and [m.pha for m in mb[:3]] == [dh.PHA_HA, dh.PHA_VIET, dh.PHA_VIET]
    so = {p: sum(m.pha == p for m in mb) for p in (dh.PHA_DI, dh.PHA_HA, dh.PHA_VIET, dh.PHA_NHAC)}
    assert so == {dh.PHA_DI: 9, dh.PHA_HA: 10, dh.PHA_VIET: 96, dh.PHA_NHAC: 10}
    for a, b in zip(mb, mb[1:]):                                # noi tiep + 2 ben cho noi cung dung / cung chay
        assert np.array_equal(a.diem(1.0), b.diem(0.0)) and a.dung_cuoi == b.dung_dau
    viet = [m for m in mb if m.pha == dh.PHA_VIET]
    assert all(np.all(m.C[:, 2] == dh.Z_VIET) for m in viet) and all(m.v == dh.V_VIET for m in viet)
    assert sum(m.dung_dau for m in viet) == 32                  # 10 dau vong + 22 goc nhon giua vong
    assert all(m.dung_dau and m.dung_cuoi for m in mb if m.pha != dh.PHA_VIET)
    assert mb[0].diem(0.0)[0].tolist() == [*vs[0][0][0], dh.Z_NHAC]
    assert mb[-1].diem(1.0)[0].tolist() == [*vs[-1][0][0], dh.Z_NHAC]


def test_hermite_khop_giong_spline_bac_3_cua_controller():
    q0, v0 = np.array([0.1, -0.2, 0.3, 0.0]), np.array([0.5, 0.0, -1.0, 2.0])
    q1, v1, T = np.array([0.4, 0.1, 0.2, 0.5]), np.array([0.0, 1.0, 0.3, -0.5]), 0.8
    H = lambda tau: dh.hermite_khop(q0, v0, q1, v1, T, tau)    # noqa: E731
    assert np.allclose(H([0.0, 1.0]), [q0, q1])                 # di qua 2 diem
    h = 1e-7                                                    # dung van toc 2 dau (rad/s)
    assert np.allclose((H(h) - H(0.0)) / (h * T), v0, atol=1e-5)
    assert np.allclose((H(1.0) - H(1.0 - h)) / (h * T), v1, atol=1e-5)
    assert np.allclose(dh.hermite_khop(q0, 0 * v0, q1, 0 * v1, T, 0.5), (q0 + q1) / 2)


@pytest.fixture(scope='module')
def qd():
    return dh.lap_quy_dao()


def test_lap_quy_dao_nut_tren_phuong_trinh_va_dung_sai(qd):
    N = len(qd.P)
    assert len(qd.t) == len(qd.Q) == len(qd.Qd) == N and len(qd.doan_manh) == len(qd.doan_s) == N - 1
    assert 300 < N < 600                                        # do 06/10/2026: 404 (cach cu 1163)
    assert np.all(np.linalg.norm(np.diff(qd.P, axis=0), axis=1) <= dh.BUOC_NUT_MM + 1e-9)
    for j, (k, (s0, s1)) in enumerate(zip(qd.doan_manh, qd.doan_s)):   # 2 dau doan nam DUNG tren manh
        assert np.allclose(qd.manh[k].diem([s0, s1]), qd.P[j:j + 2], atol=1e-12)
    assert np.all(np.diff(qd.doan_manh) >= 0) and set(qd.doan_manh) == set(range(len(qd.manh)))
    assert qd.lech_noi_suy <= dh.DUNG_SAI_MM
    for j in range(0, N - 1, 5):                                # kiem lai doc lap, day hon (41 thoi diem / doan)
        k, (s0, s1) = qd.doan_manh[j], qd.doan_s[j]
        e = dh.lech_noi_suy(qd.manh[k], s0, s1, qd.Q[j], qd.Qd[j], qd.Q[j + 1], qd.Qd[j + 1],
                            qd.t[j + 1] - qd.t[j], n=41)
        assert e <= dh.DUNG_SAI_MM * 1.2


def test_lap_quy_dao_dung_dung_dinh_goc_va_van_toc_khop(qd):
    viet = np.abs(qd.P[:, 2] - dh.Z_VIET) < 1e-12
    for c in dh.dinh_goc_nhon(dh.manh_chu()):                   # moi dinh goc nhon = 1 nut, van toc 0
        i = np.flatnonzero(viet & (np.linalg.norm(qd.P[:, :2] - c, axis=1) < 1e-9))
        assert len(i) >= 1 and np.all(qd.Qd[i] == 0.0)
    assert np.all(qd.Qd[0] == 0.0) and np.all(qd.Qd[-1] == 0.0)
    chay = [j for j in np.flatnonzero(np.any(qd.Qd != 0.0, axis=1)) if qd.doan_s[j - 1][1] < 1.0]
    for j in chay[::7]:                                         # nut giua manh: J(q) q_dot = v * tiep tuyen
        m = qd.manh[qd.doan_manh[j - 1]]
        h = m.tiep(qd.doan_s[j - 1][1])[0]
        assert np.allclose(dh.jacobi(qd.Q[j]) @ qd.Qd[j], m.v * h / np.linalg.norm(h), atol=1e-3)
    assert max(np.linalg.norm(dh.diem_cuoi(q) - p) for q, p in zip(qd.Q, qd.P)) < dh.SAI_SO_MM
    assert np.all(np.abs(qd.Q) <= dh.GIOI_HAN + 1e-9)


def test_lap_quy_dao_ngoai_tam_bao_loi():
    m = dh.Manh([[210.0, 0.0, 15.0], [500.0, 0.0, 15.0]], 1, dh.PHA_DI, dh.V_DI, True, True)
    with pytest.raises(ValueError, match='ngoai tam'):
        dh.lap_quy_dao([m])


def test_quy_dao_nhan_va_mau_day(qd):
    vong, pha = qd.nhan()
    assert len(vong) == len(pha) == len(qd.P) and vong[0] == 1 and pha[0] == dh.PHA_DI
    assert vong.max() == 10 and np.all(np.diff(vong) >= 0)
    so_lan = lambda p: sum(1 for j in range(1, len(pha)) if pha[j] == p and pha[j - 1] != p)   # noqa: E731
    assert so_lan(dh.PHA_HA) == so_lan(dh.PHA_NHAC) == 10
    X, doan, s = qd.mau_day(0.25)
    assert len(doan) == len(s) == len(X) - 1 and np.all(np.diff(doan) >= 0)
    for p in qd.P:                                              # nut nao cung co mat trong duong day
        assert np.min(np.linalg.norm(X - p, axis=1)) < 1e-12
    i = np.flatnonzero(np.isin(doan, [j for j, k in enumerate(qd.doan_manh) if len(qd.manh[k].C) == 3]))
    assert np.linalg.norm(X[i + 1] - X[i], axis=1).max() <= 0.25 + 1e-6
    for d in i[::50]:                                           # 2 dau moi doan day nam DUNG tren phuong trinh
        assert np.allclose(qd.manh[qd.doan_manh[doan[d]]].diem(s[d]), [X[d], X[d + 1]], atol=1e-12)


def test_tao_lenh_du_6_khop_kem_van_toc(qd):
    m = dh.tao_lenh(qd.Q, qd.t, qd.Qd)
    assert m.joint_names == ['joint_%d' % i for i in range(1, 7)]
    assert len(m.points) == len(qd.Q)
    for d, q, w, ti in zip(m.points[::20], qd.Q[::20], qd.Qd[::20], qd.t[::20]):
        assert len(d.positions) == 6 and d.positions[4] == 0.0 and d.positions[5] == 0.0
        assert np.allclose(d.positions[:4], q) and len(d.velocities) == 6 and np.allclose(d.velocities[:4], w)
        assert d.velocities[4] == d.velocities[5] == 0.0
        assert abs(d.time_from_start.sec + d.time_from_start.nanosec * 1e-9 - ti) < 1e-6
    assert list(m.points[-1].velocities) == [0.0] * 6           # controller tu choi van toc cuoi khac 0
    assert len(dh.tao_lenh(qd.Q, qd.t).points[0].velocities) == 0
