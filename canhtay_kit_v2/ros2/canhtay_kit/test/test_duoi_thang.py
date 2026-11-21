"""
Ghim tu the DUOI THANG NGANG (canhtay_kit/tu_the.py) vao dung hinh hoc cua URDF.

Test tu cai dat lai dong hoc thuan bang numpy - KHONG goi script da sinh ra con so - de
neu URDF doi (do CAD doi) ma quen chay lai canhtay_moi/script/duoi_thang.py thi test do.
"""
import math
import os
import re

import numpy as np

from canhtay_kit.tu_the import BASE, DUOI_THANG

FILE_URDF = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         'urdf', 'canhtay.urdf.xacro')


def _khop():
    txt = open(FILE_URDF).read()
    ra = []
    for m in re.finditer(r'<joint name="(joint_\d)".*?origin xyz="([^"]+)" rpy="([^"]+)"'
                         r'.*?axis xyz="([^"]+)"', txt, re.S):
        ra.append((m.group(1),
                   np.array([float(x) for x in m.group(2).split()]),
                   np.array([float(x) for x in m.group(3).split()]),
                   np.array([float(x) for x in m.group(4).split()])))
    return ra


def _R_rpy(rpy):
    """R = Rz(yaw).Ry(pitch).Rx(roll) - dung chuan URDF."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _vi_tri(q, khop):
    """[P1..P6] (m). q = 6 goc rad.

    <origin rpy> khac 0: no nuong san goc BASE vao URDF nen q = 0 ra dung diem base.
    Thu tu BAT BUOC la tinh tien -> ap rpy -> xoay q; lam khac la sai het tu the.
    """
    R, p, ra = np.eye(3), np.zeros(3), []
    for i, (_, o, rpy, a) in enumerate(khop):
        p = p + R @ o
        ra.append(p.copy())
        R = R @ _R_rpy(rpy)
        k = a / np.linalg.norm(a)
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = R @ (np.eye(3) + math.sin(q[i]) * K + (1 - math.cos(q[i])) * K @ K)
    return ra


def _q(bang):
    """Goc NGUOI DUNG trong bang -> goc URDF (rad).

    FK cuc bo trong file nay doc thang <axis> cua URDF (co y giu doc lap voi dong_hoc de
    con bat loi cheo), nen phai tu nhan dh.DAU - xem giai thich o dong_hoc.DAU.
    """
    from canhtay_kit.dong_hoc import DAU
    return np.deg2rad([bang['joint_%d' % i] for i in range(1, 7)]) * DAU


def _truc_the_gioi(khop, q, so_khop):
    """Huong truc quay cua khop `so_khop` (1..6) trong he the gioi, tai tu the q."""
    R = np.eye(3)
    for i, (_, o, rpy, a) in enumerate(khop):
        R = R @ _R_rpy(rpy)
        if i == so_khop - 1:
            return R @ (a / np.linalg.norm(a))
        k = a / np.linalg.norm(a)
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = R @ (np.eye(3) + math.sin(q[i]) * K + (1 - math.cos(q[i])) * K @ K)
    raise ValueError(so_khop)


def test_duoi_thang_lam_j2_den_j5_nam_ngang():
    """Tai tu the DUOI_THANG, 4 truc khop 2..5 phai cung mot do cao."""
    P = _vi_tri(_q(DUOI_THANG), _khop())
    z = [p[2] for p in P[1:5]]
    assert max(z) - min(z) < 1e-4, 'J2..J5 khong nam ngang, z = %s' % [round(x, 5) for x in z]


def test_duoi_thang_lam_j2_den_j5_thang_hang():
    """Ba doan J2->J3, J3->J4, J4->J5 phai CUNG MOT PHUONG NGANG (thang hang).

    Khong ghim chieu +u hay -u nua: chieu do phu thuoc goc khop 1, ma khop 1 gio da co
    goc base nuong san trong <origin rpy>. Cai thuc su phai dung la 3 doan song song
    nhau va deu nam ngang.
    """
    khop = _khop()
    q = _q(DUOI_THANG)
    # Do TRONG MAT PHANG QUAY: doan J2->J3 lech co dinh 49.5 mm ra ngoai mat phang (cau
    # tao that cua kit), nen huong 3 chieu cua no KHAC hai doan kia toi 26 do du ba doan
    # van "thang hang" theo nghia co hoc. Chi thanh phan trong mat phang moi so duoc.
    n = _truc_the_gioi(khop, q, 2)
    u = np.cross([0, 0, 1.0], n)
    u /= np.linalg.norm(u)
    P = _vi_tri(q, khop)
    dau = []
    for a, b in [(1, 2), (2, 3), (3, 4)]:
        d = P[b] - P[a]
        assert abs(d @ [0, 0, 1.0]) < 1e-4, 'doan J%d->J%d con nghieng' % (a + 1, b + 1)
        dau.append(np.sign(d @ u))
    assert dau[0] == dau[1] == dau[2], 'ba doan khong cung chieu trong mat phang: %s' % dau


def test_q0_la_DIEM_BASE_chu_khong_phai_duoi_thang():
    """q = 0 gio la DIEM BASE (canh tren dung, khuyu be 87 do), khong phai duoi thang."""
    P = _vi_tri(np.zeros(6), _khop())
    z = [p[2] for p in P[1:5]]
    assert max(z) - min(z) > 0.10, 'q = 0 da nam ngang roi? z = %s' % [round(x, 5) for x in z]


def _gioi_han_urdf():
    """{so_khop: (lower_do, upper_do)} theo GOC NGUOI DUNG, doc thang tu <limit> trong URDF.

    <limit> luu theo goc URDF; khop nao dh.DAU = -1 thi doi dau VA doi cho hai dau. Quen
    doi cho la ra tam rong bang 0 - bang chinh khop se kep het moi so ve mot diem.
    """
    from canhtay_kit.dong_hoc import DAU
    txt = open(FILE_URDF).read()
    ra = {}
    for m in re.finditer(r'<joint name="joint_(\d)".*?'
                         r'<limit lower="([^"]+)" upper="([^"]+)"', txt, re.S):
        k = int(m.group(1))
        lo, hi = math.degrees(float(m.group(2))), math.degrees(float(m.group(3)))
        ra[k] = (lo, hi) if DAU[k - 1] > 0 else (-hi, -lo)
    return ra


def test_gioi_han_da_la_so_THAT_chu_khong_con_tam_180():
    """Gioi han phai quy tu thong_so_motor.md, khong con de tam +-180 nua.

    goc = (xung - base_us) / us_moi_do tai hai dau tam xung servo. Khop 5, 6 chua do he
    so nen VAN de rong - thu hep som se chan chinh viec do tiep.
    """
    gh = _gioi_han_urdf()
    assert len(gh) == 6, gh
    # Khop 4 da LAT CHIEU 20/09/2026 nen tam goc doi CHO hai dau va doi dau; khop 1
    # lat roi TRA LAI 22/09/2026 nen tam cua no ve nhu cu. Do rong tam thi y nguyen
    # (170.4 va 167.3 do) vi phan cung khong doi gi.
    mong = {1: (-69.0, 101.4), 2: (-130.0, 21.1), 3: (-1.0, 178.9), 4: (-114.2, 53.1)}
    for i, (lo, hi) in mong.items():
        assert abs(gh[i][0] - lo) < 0.1 and abs(gh[i][1] - hi) < 0.1, (i, gh[i], (lo, hi))
    for i in (5, 6):
        assert gh[i][1] - gh[i][0] > 300.0, 'khop %d bi thu hep som: %s' % (i, gh[i])


def test_gioi_han_van_chua_duoc_DIEM_BASE():
    """q = 0 la base - gioi han ma cat mat no thi robot khong ve base duoc."""
    for i, (lo, hi) in _gioi_han_urdf().items():
        assert lo <= 0.0 <= hi, 'khop %d khong ve duoc base: (%.1f, %.1f)' % (i, lo, hi)


def test_KHONG_khop_nao_spawn_dung_tren_gioi_han():
    """Gazebo/DART KHOA CUNG khop nao spawn dung tren gioi han cua no - im lang, khong loi.

    Da mat cong truy mot lan: khop 3 tung de can duoi = 0.0 (dung, ve vat ly: base cua no
    la day tam xung 500 us) va roi bat dong hoan toan, moi lenh deu bi nuot, trong khi
    nam khop kia chay binh thuong. Phai chua khe.
    """
    for i, (lo, hi) in _gioi_han_urdf().items():
        assert lo < -0.5, 'khop %d co can duoi %.2f do - qua sat base, Gazebo se khoa' % (i, lo)
        assert hi > 0.5, 'khop %d co can tren %.2f do - qua sat base' % (i, hi)


def test_DUOI_THANG_nam_NGOAI_tam_that_cua_khop_2():
    """Ghim su that phu phang: robot THAT khong duoi thang ngang duoc.

    Tu the duoi thang can khop 2 = +90 do, ma tam that chi toi +21 do (user ghi thang
    trong thong_so_motor.md: 'motor 2: 90 do: khong the'). Giu DUOI_THANG lai vi no van
    la moc quy chieu hinh hoc, nhung dung tuong la ra lenh duoc.
    """
    gh = _gioi_han_urdf()
    assert DUOI_THANG['joint_2'] > gh[2][1] + 1.0, (DUOI_THANG['joint_2'], gh[2])
    for i in (1, 3, 4, 5, 6):
        lo, hi = gh[i]
        assert lo - 1e-6 <= DUOI_THANG['joint_%d' % i] <= hi + 1e-6, (i, gh[i])


# --------------------------------------------------------------- DIEM BASE

def _khoi_luong():
    """{ten_link: (m, com)} doc tu chinh URDF."""
    txt = open(FILE_URDF).read()
    ra = {}
    for m in re.finditer(r'ten="(\w+)".*?m="([\d.]+)" cx="(-?[\d.]+)" cy="(-?[\d.]+)" cz="(-?[\d.]+)"', txt):
        ra[m.group(1)] = (float(m.group(2)),
                          np.array([float(m.group(i)) for i in (3, 4, 5)]))
    return ra


def _momen_khop_2(bang):
    """Momen tinh (kgf.cm) trong luong gay ra tai truc khop 2."""
    khop = _khop()
    q = _q(bang)
    R, p, F = np.eye(3), np.zeros(3), []
    for i, (_, o, rpy, a) in enumerate(khop):
        p = p + R @ o
        R = R @ _R_rpy(rpy)
        k = a / np.linalg.norm(a)
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        # BAY: phai xoay TRUOC roi moi ghi lai. F[i] la he cua LINK CON (link_i+1), tuc
        # da gom ca phep quay cua khop i. Ghi truoc khi xoay la lay nham he cua link CHA,
        # lam momen khop 2 ra 5.66 thay vi 6.77 kgf.cm.
        R = R @ (np.eye(3) + math.sin(q[i]) * K + (1 - math.cos(q[i])) * K @ K)
        F.append((p.copy(), R.copy()))
    kl = _khoi_luong()
    n = _truc_the_gioi(khop, q, 2)
    P2 = F[1][0]
    tong = np.zeros(3)
    for i, ten in enumerate(['link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6']):
        if i < 1:
            continue
        m, c = kl[ten]
        p_i, R_i = F[i]
        tong = tong + np.cross(p_i + R_i @ c - P2, np.array([0, 0, -m * 9.81]))
    return abs(tong @ n) * 10.1972


def test_base_co_canh_tren_dung_thang():
    """Khop 2 o BASE phai dung THANG - do TRONG MAT PHANG QUAY.

    Doan J2->J3 luon lech 49.5 mm ra NGOAI mat phang (cau tao that cua kit, xoay khop
    khong khu duoc), nen khong the doi no thang dung tuyet doi. Cai phai bang 0 la thanh
    phan NGANG NAM TRONG mat phang.
    """
    khop = _khop()
    # Truc khop 2 trong he THE GIOI: phai lan theo ca chuoi (gom <origin rpy> cua khop 1)
    # chu khong duoc lay thang khop[1][3] - do moi la truc trong he THAN cua link_1.
    n = _truc_the_gioi(khop, _q(BASE), 2)
    u = np.cross([0, 0, 1.0], n)
    u /= np.linalg.norm(u)
    P = _vi_tri(_q(BASE), khop)
    d = P[2] - P[1]
    assert abs(d @ u) < 1e-3, 'J2->J3 khong dung trong mat phang, lech %.4f m' % (d @ u)
    assert d @ [0, 0, 1.0] > 0, 'J2->J3 chia XUONG chu khong phai len'
    # Lay TRI TUYET DOI: dau cua (d @ n) phu thuoc huong mui ten truc khop 2, ma huong
    # do la quy uoc (xem dong_hoc.DAU). Do lech 49.5 mm moi la dac tinh co khi that.
    assert abs(abs(d @ n) - 0.0495) < 1e-3, 'lech ngoai mat phang phai giu nguyen 49.5 mm'


def test_base_khong_co_khop_nao_chui_duoi_mat_thot():
    P = _vi_tri(_q(BASE), _khop())
    for i, p in enumerate(P, start=1):
        assert p[2] > 0, 'J%d o duoi mat thot: z = %.4f m' % (i, p[2])


def test_base_nhe_hon_han_tu_the_duoi_ngang():
    """LY DO doi base: nguon khong du dong nen khop 2 phai duoc nghi o base.

    Duoi ngang bat khop 2 ganh 6.77 kgf.cm; dung thang chi con ~0.1. Neu mot ngay ai do
    doi BASE lam so nay vot len thi servo se lai gong va nong - test nay chan viec do.
    Xem memory [[nguon-servo-yeu-khop-2]].
    """
    m_base = _momen_khop_2(BASE)
    m_ngang = _momen_khop_2(DUOI_THANG)
    assert m_ngang > 6.0, 'tu the duoi ngang phai nang, dang %.2f kgf.cm' % m_ngang
    # ~1.51 kgf.cm, KHONG phai 0.08 nhu tu the dung THANG HOAN TOAN: BASE co khuyu be 87
    # do nen cang tay chia ngang ra, keo lai mot phan momen. Van nhe hon duoi ngang 4.5 lan.
    # v2: 3.59 voi truc dung (test goc dung rpy lam truc nen thay 1.43)
    assert m_base < 4.0, 'BASE bat khop 2 ganh %.2f kgf.cm - qua nang cho nguon hien tai' % m_base
    assert m_ngang / m_base > 1.8, 'BASE phai nhe hon duoi ngang it nhat 1.8 lan'


def test_base_giu_nguyen_khop_4_nhu_tu_the_duoi_thang():
    """User khong doi xung khop 4 (1175 us ca 2 lan do) nen goc phai giu y nguyen."""
    assert BASE['joint_4'] == DUOI_THANG['joint_4']
