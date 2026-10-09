"""
Dong hoc nguoc canhtay_nhom7 + viet chu "TDBAO" (font Arial) len mat phang z = 0, di DUNG theo phuong trinh
duong cong cua font (Bezier) - khong bam vien chu thanh doan thang 1 mm.

Chay (cung ROS_DOMAIN_ID voi canhtay_nhom7 - mac dinh 2):
    unset RMW_IMPLEMENTATION CYCLONEDDS_URI
    source /opt/ros/jazzy/setup.bash          # hoac humble
    export ROS_DOMAIN_ID=2
    python3 dong_hoc_nguoc.py                 # tinh -> in bang manh + bang nut -> gui 1 quy dao -> thoat (~79 s)
    python3 dong_hoc_nguoc.py --ve            # nhu tren + mo cua so matplotlib (xem_sai_so.py): XANH = duong cong
                                              #   mong muon + nut dua vao IK, DO = /tcp_pose Gazebo; bam net ->
                                              #   doan A->B, goc + van toc khop, phuong trinh manh
    python3 dong_hoc_nguoc.py --chi-tinh      # chi tinh + in bang, khong gui
    python3 dong_hoc_nguoc.py --chi-tinh --ve # chi xem duong mong muon + goc khop (khong can Gazebo)

Cac buoc (moi buoc la 1 khoi "BUOC n" ben duoi):
  1. BANG DH kieu DHViz (Modified DH / Craig) -> dong hoc thuan (FK) + Jacobi.
  2. DONG HOC NGUOC 1 diem: least_squares tren khop 1..4 (khop 5 = khop 6 = 0 nhu quy uoc gui lenh).
  3. PHUONG TRINH vien chu "TDBAO" font Arial: 96 manh Bezier lay thang tu font (34 doan thang, 62 cong bac 2),
     chu hoa cao 30 mm, tam khung (210, 0) mm, chu chay theo +x, dau chu huong +y -> nhin tu tren (x phai,
     y len) doc xuoi. Duong but = cac manh 3D noi tiep: ha but -> cac manh vien (z = 0) -> nhac but -> di tren
     cao (z = 15) sang vong sau. Cho noi 2 manh lech huong > GOC_GAY_DO = goc nhon: tay DUNG (van toc 0).
  4. NUT tren tung manh (cach <= BUOC_NUT_MM, chen them o cho can) + IK + VAN TOC KHOP tai moi nut, sao cho
     spline khop ma controller noi giua 2 nut lech duong cong <= DUNG_SAI_MM. In bang manh + bang nut.
  5. Gui CA quy dao trong 1 ban tin JointTrajectory: moi diem co positions + velocities + time_from_start ->
     joint_trajectory_controller noi spline bac 3 (chi co positions thi no noi THANG trong khong gian khop).
     Ai gui lenh khac giua chung se de len quy dao nay.
Don vi: mm, rad (bang DH ghi do cho de doc). Goc gui di = goc URDF = goc trong bang DH.
"""
import argparse
import math
import os
import sys

import numpy as np
from scipy.optimize import least_squares

# ---------------------------------------------------------------------------
#  BANG DH KIEU DHViz (Modified DH / Craig) cua canhtay_nhom7
# ---------------------------------------------------------------------------
#   i-1_T_i = Rx(alpha_{i-1}) . Tx(a_{i-1}) . Rz(theta_i) . Tz(d_i),    theta_i = q_i + theta_lech_i
#   DHViz (dr-rodriguez-molina.com/dhviz) dung DUNG quy uoc nay, cot theo DUNG thu tu duoi day.
#
#  i | alpha(i-1) (do) | a(i-1) (mm) | d(i) (mm) | theta_lech(i) (do) | khop
# ---+-----------------+-------------+-----------+--------------------+---------------------------------
#  1 |        0        |    0        |  92.5970  |      0.000000      | joint_1 (de, quay quanh z)
#  2 |      -90        |   10.6250   |   0       |    -89.796704      | joint_2 (vai)
#  3 |        0        |   77.7865   |   0       |     -0.203296      | joint_3 (khuyu)
#  4 |        0        |  101.9860   |  15.5630  |     90.000000      | joint_4 (co tay gat len xuong)
#  5 |       90        |   27.2950   |  70.6860  |    -91.910309      | joint_5 (xoay kim)  - luon 0
#  6 |       90        |   13.0722   |   5.0468  |    100.490408      | joint_6 (servo kim) - luon 0
#  7 |        0        |   86.6229   |   0       |      0             | CO DINH: goc khung 7 = DIEM CUOI
#
# Khung 0 = base_link (goc = tam mat duoi de, z len). Khung i (1..6) nam TREN truc khop i: z_i = truc khop i,
# cung chieu <axis> URDF (va GOC_KHOP.md) -> goc gui di = goc URDF, khong doi dau. Truc z5 = truc khop 5 = huong
# kim (q = 0: chia thang len). Hang 7 co dinh (DHViz bat hang cuoi co dinh) dua goc khung 7 toi cho 2 ngon kim
# cham nhau. Go vao DHViz: bang_dhviz() (met, radian, 6 chu so; 3 chu so nhu DHViz hien -> lech toi 1.7 mm).
# Doi thang tu bang Standard DH cu (suy tu urdf/canhtay.urdf.xacro 06/10/2026, lam tron truc khop ve huong ly
# tuong: joint_2 lech 0.002 do, joint_5 lech 0.0014 do - nhieu CAD): (d, theta) giu hang, (alpha, a) doi xuong
# hang sau -> diem cuoi giong bang cu toi 1e-13 mm, lech URDF goc <= 0.017 mm (08/10/2026).
BANG_DH_DO = np.array([
    [0.0, 0.0, 92.5970, 0.000000],
    [-90.0, 10.6250, 0.0, -89.796704],
    [0.0, 77.7865, 0.0, -0.203296],
    [0.0, 101.9860, 15.5630, 90.000000],
    [90.0, 27.2950, 70.6860, -91.910309],
    [90.0, 13.0722, 5.0468, 100.490408],
    [0.0, 86.6229, 0.0, 0.0],
])
_AL = np.radians(BANG_DH_DO[:, 0])
_A = BANG_DH_DO[:, 1]
_D = BANG_DH_DO[:, 2]
_TH0 = np.radians(BANG_DH_DO[:, 3])

KHOP = ['joint_%d' % i for i in range(1, 7)]
GIOI_HAN = np.radians(88.0)                          # URDF +-90 do; chua 2 do de cong_lenh khong kep
Q_THAM_CHIEU = np.radians([0.0, 45.0, 45.0, 45.0])   # tu the giua tam: IK chon nghiem gan no nhat
LAM = 0.01                                           # trong so keo ve Q_THAM_CHIEU - nho, khong lech vi tri
SAI_SO_MM = 0.01                                     # IK lech hon muc nay = khong toi duoc -> bao loi

FONT_ARIAL = '/usr/share/fonts/truetype/msttcorefonts/Arial.ttf'
CHU = 'TDBAO'
CAO_CHU_MM = 30.0            # chieu cao chu hoa (chu T)
TAM_CHU = (210.0, 0.0)       # tam khung bao ca dong chu (mm)
Z_VIET, Z_NHAC = 0.0, 15.0   # mm: but cham mat / nhac but (trang 2D coi > 10 mm la nhac but)
GOC_GAY_DO = 10.0            # cho noi 2 manh lech huong > 10 do = GOC NHON -> tay dung. TDBAO (do 06/10/2026):
                             # 30 goc nhon 67.7..152.8 do, 66 cho noi tron lech <= 0.48 do -> 1..60 do deu tach dung
BUOC_NUT_MM = 5.0            # nut cach nhau toi da 5 mm doc moi manh (do dai cung)
DUNG_SAI_MM = 0.005          # spline khop giua 2 nut lech duong cong > 0.005 mm -> chia doi doan do
BUOC_NUT_MIN_MM = 0.05       # doan ngan nhat khi chia doi (chan lap vo han)
# Do 06/10/2026 (TDBAO, chi phan viet): nut cach DEU 1 / 2 / 5 mm -> spline lech toi da 0.004 / 0.015 / 0.11 mm
# (lech lon nam o doan sat goc nhon, noi van toc 0 -> spline cat vao trong); THICH NGHI 5 mm + 0.005 mm ->
# 404 nut ca quy dao, lech 0.0049 mm. Cach cu (1163 diem 1 mm, chi positions) cat goc nhon toi 0.363 mm.
V_VIET, V_HA, V_DI = 15.0, 15.0, 40.0    # mm/s: viet / ha-nhac but / di chuyen tren cao
# V_VIET 20 -> 15 (06/10/2026, kiem Gazebo): o 20 mm/s tieu chi (c) cua kiem_gazebo_tdbao.py chi dat 0.888
# DU tay bam hoan hao (ly tuong theo lenh cung 0.888): mau 1 < z < 5 mm toan la luc ha/nhac but (xy dung
# yen), luc dang viet 100% mau |z| <= 0.17 mm. Viet cham hon -> ti le ly tuong 0.913.
T_DAU = 3.0                  # s: tu tu the hien tai toi diem dau (nhac but tren vien dau)


# ===========================================================================
#  BUOC 1 - DONG HOC THUAN (FK) + JACOBI theo BANG DH
# ===========================================================================
def _A_dh(i, q):
    """Ma tran hang i+1 (Craig, nhu DHViz): Rx(alpha_{i-1}) Tx(a_{i-1}) Rz(theta_i) Tz(d_i), theta_i = _TH0[i] + q."""
    t = _TH0[i] + q
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(_AL[i]), np.sin(_AL[i])
    return np.array([[ct, -st, 0.0, _A[i]],
                     [st * ca, ct * ca, -sa, -sa * _D[i]],
                     [st * sa, ct * sa, ca, ca * _D[i]],
                     [0.0, 0.0, 0.0, 1.0]])


def khung_dh(q6):
    """8 khung 4x4 (mm): khung 0 (base_link), khung 1..6 (tren truc khop 1..6), khung 7 (diem cuoi)."""
    T = np.eye(4)
    ds = [T]
    for i, q in enumerate([*q6, 0.0]):                  # hang 7 co dinh: q = 0
        T = T @ _A_dh(i, q)
        ds.append(T)
    return ds


def diem_cuoi(q4):
    """Diem cuoi (mm) khi khop 1..4 = q4, khop 5 = khop 6 = 0."""
    return khung_dh([*q4, 0.0, 0.0])[7][:3, 3]


def jacobi(q4):
    """Jacobi vi tri 3x4 (mm/rad): cot i = z_i x (p - o_i), khung i (Craig) nam tren truc khop i, i = 1..4."""
    K = khung_dh([*q4, 0.0, 0.0])
    p = K[7][:3, 3]
    return np.column_stack([np.cross(K[i][:3, 2], p - K[i][:3, 3]) for i in range(1, 5)])


def bang_dhviz():
    """Bang DH de GO VAO DHViz: 7 hang [alpha(i-1) rad, a(i-1) m, d(i) m, theta(i) rad] (thu tu cot DHViz, q = 0),
    lam tron 6 chu so -> diem cuoi lech <= 0.001 mm (do 08/10/2026)."""
    B = BANG_DH_DO
    return np.column_stack([np.radians(B[:, 0]), B[:, 1] / 1000.0, B[:, 2] / 1000.0, np.radians(B[:, 3])]).round(6)


# ===========================================================================
#  BUOC 2 - DONG HOC NGUOC (IK) cho 1 diem
# ===========================================================================
def dong_hoc_nguoc(p, q_dau, q_tham_chieu=Q_THAM_CHIEU):
    """Goc khop 1..4 (rad) dua diem cuoi (theo BANG DH) toi p (mm); khop 5 = khop 6 = 0.
    4 khop cho 3 toa do -> vo so nghiem: chon nghiem gan q_tham_chieu nhat (trong so LAM rat nho nen
    vi tri van dung tuyet doi), trong gioi han +-GIOI_HAN. Bat dau tu q_dau (nghiem diem truoc) de quy
    dao tron. Khong toi duoc (lech > SAI_SO_MM) -> ValueError."""
    p = np.asarray(p, float)
    q0 = np.clip(np.asarray(q_dau, float), -GIOI_HAN, GIOI_HAN)
    kq = least_squares(lambda q: np.concatenate([diem_cuoi(q) - p, LAM * (q - q_tham_chieu)]), q0,
                       jac=lambda q: np.vstack([jacobi(q), LAM * np.eye(4)]),
                       bounds=(-GIOI_HAN, GIOI_HAN), xtol=1e-10, ftol=1e-10, gtol=1e-10)
    lech = np.linalg.norm(diem_cuoi(kq.x) - p)
    if lech > SAI_SO_MM:
        raise ValueError('diem (%.1f, %.1f, %.1f) mm ngoai tam canhtay_nhom7 (IK lech %.2f mm)'
                         % (p[0], p[1], p[2], lech))
    return kq.x


# ===========================================================================
#  BUOC 3 - PHUONG TRINH VIEN CHU (manh Bezier) + DUONG BUT
# ===========================================================================
#  Font TrueType (Arial) luu vien chu bang 2 loai MANH, moi manh la 1 duong Bezier voi diem dieu khien C[k]:
#     bac 1 (2 diem)  doan thang      C(s) = (1-s) C0 + s C1
#     bac 2 (3 diem)  cong bac 2      C(s) = (1-s)^2 C0 + 2s(1-s) C1 + s^2 C2           s = 0..1
#  Dao ham (huong + toc do di theo s): C'(s) = Bezier bac n-1 cua n (C[k+1] - C[k]).
#  Code ben duoi giu NGUYEN cac phuong trinh nay toi luc chon nut (BUOC 4): khong lay mau 1 mm roi noi thang.
PHA_DI, PHA_HA, PHA_VIET, PHA_NHAC = 'di', 'ha', 'viet', 'nhac'   # 4 kieu manh cua duong but


def bezier(C, s):
    """Diem tren duong Bezier bac n = len(C) - 1 tai tham so s (so hoac mang m gia tri trong 0..1):
        C(s) = sum_k comb(n, k) (1-s)^(n-k) s^k C[k]
    C: (n+1) x d diem dieu khien -> (m x d)."""
    C = np.asarray(C, float)
    n = len(C) - 1
    s = np.atleast_1d(np.asarray(s, float))[:, None]
    return sum(math.comb(n, k) * (1.0 - s) ** (n - k) * s ** k * C[k] for k in range(n + 1))


def dao_ham_bezier(C, s):
    """C'(s) = dC/ds: Bezier bac n-1 voi diem dieu khien n (C[k+1] - C[k]) -> (m x d). Doan thang: hang so."""
    C = np.asarray(C, float)
    return bezier((len(C) - 1) * np.diff(C, axis=0), s)


def bang_do_dai(C, n=4000):
    """Bang tra (s, l): l = do dai cung (mm) tu s = 0 toi s, tinh bang polyline n doan tren chinh phuong trinh
    (manh TDBAO dai <= 31 mm -> sai so do dai < 1e-6 mm). Dung de dat nut cach deu theo do dai."""
    s = np.linspace(0.0, 1.0, n + 1)
    return s, np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(bezier(C, s), axis=0), axis=1))])


def lay_mau_vien(vong, buoc):
    """Diem tren 1 vong vien (list manh) cach nhau <= buoc mm doc tung manh, KE CA 2 dau moi manh (dinh goc
    nhon nam dung tren diem lay mau) -> (n x d), diem dau = diem cuoi (vong kin)."""
    ra = [np.asarray(vong[0], float)[:1]]
    for C in vong:
        s, l = bang_do_dai(C)
        n = max(1, int(np.ceil(l[-1] / buoc)))
        ra.append(bezier(C, np.interp(np.linspace(0.0, l[-1], n + 1)[1:], l, s)))
    return np.vstack(ra)


def manh_chu(chu=CHU, cao=CAO_CHU_MM, tam=TAM_CHU, font=FONT_ARIAL):
    """PHUONG TRINH vien chu `chu` theo font `font`: list vong kin, moi vong = list manh (diem dieu khien,
    2 x 2 = doan thang, 3 x 2 = cong bac 2, mm), noi tiep nhau (cuoi manh i = dau manh i+1, cuoi manh cuoi =
    dau vong). Lay THANG tu font (matplotlib TextPath.iter_bezier): khong lay mau, khong xap xi. Dat len mat
    z = 0: chu hoa cao `cao` mm, tam khung bao = `tam`, chu chay theo +x, dau chu huong +y. Bo manh dai 0
    (font dong vong bang 1 CLOSEPOLY trung diem dau)."""
    if not os.path.isfile(font):
        raise FileNotFoundError('khong thay font Arial %s - cai: sudo apt install ttf-mscorefonts-installer'
                                % font)
    from matplotlib.font_manager import FontProperties
    from matplotlib.path import Path
    from matplotlib.textpath import TextPath
    fp = FontProperties(fname=font)
    em = cao / TextPath((0, 0), 'T', size=1, prop=fp).vertices[:, 1].max()   # T: day 0 -> dinh = chu hoa
    vongs = []
    for bez, code in TextPath((0, 0), chu, size=em, prop=fp).iter_bezier():
        if code == Path.MOVETO:                 # dau 1 vong moi
            vongs.append([])
            continue
        C = np.array(bez.control_points, float)
        if np.linalg.norm(np.diff(C, axis=0), axis=1).sum() > 1e-9:
            vongs[-1].append(C)
    vongs = [v for v in vongs if v]
    tat = np.vstack([lay_mau_vien(v, 0.2) for v in vongs])                    # khung bao (giong net_chu)
    dich = np.asarray(tam, float) - (tat.min(0) + tat.max(0)) / 2
    return [[C + dich for C in v] for v in vongs]


def net_chu(chu=CHU, cao=CAO_CHU_MM, tam=TAM_CHU, font=FONT_ARIAL, buoc=0.2):
    """Vien chu dang DIEM (de ve / so sanh): list vong kin (n x 2, mm), lay mau <= buoc mm tren chinh phuong
    trinh tung manh (manh_chu), giu dung dinh goc."""
    return [lay_mau_vien(v, buoc) for v in manh_chu(chu, cao, tam, font)]


def _huong(C, dau):
    """Vecto don vi tiep tuyen o DAU (dau=True) / CUOI manh: Bezier tiep xuc C1 - C0 o dau, C[n] - C[n-1] o cuoi."""
    C = np.asarray(C, float)
    d = C[1] - C[0] if dau else C[-1] - C[-2]
    if np.linalg.norm(d) < 1e-12:                       # diem dieu khien trung -> lay day cung
        d = C[-1] - C[0]
    return d / np.linalg.norm(d)


def cho_gay(vong, goc_do=GOC_GAY_DO):
    """gay[i] = True neu cho noi VAO manh i (cuoi manh i-1 -> dau manh i; i = 0: cuoi vong -> dau vong) lech
    huong > goc_do = GOC NHON: tay phai dung (van toc 0) dung tai dinh do moi khong cat goc."""
    return np.array([math.degrees(math.acos(np.clip(_huong(vong[i - 1], False) @ _huong(C, True), -1.0, 1.0)))
                     > goc_do for i, C in enumerate(vong)])


def dinh_goc_nhon(vongs):
    """Toa do (k x 2 mm) moi dinh goc nhon cua vien chu (TDBAO: 30)."""
    return np.array([C[0] for v in vongs for C, g in zip(v, cho_gay(v)) if g])


class Manh:
    """1 MANH cua duong but = 1 duong Bezier 3D (mm), tay di deu toc do v (mm/s) doc theo no.
      C                    diem dieu khien (n+1) x 3: 2 diem = doan thang, 3 diem = cong bac 2
      vong, pha            vong vien chu (1..) va kieu (PHA_DI / PHA_HA / PHA_VIET / PHA_NHAC)
      dung_dau, dung_cuoi  True = van toc 0 o dau / cuoi manh (goc nhon, ha / nhac but, het vong)
      dai                  do dai cung (mm)
    Toa do theo DO DAI CUNG l (0..dai) <-> tham so s (0..1) qua bang tra -> nut cach deu theo duong that."""

    def __init__(self, C, vong, pha, v, dung_dau, dung_cuoi):
        self.C = np.asarray(C, float)
        self.vong, self.pha, self.v = int(vong), pha, float(v)
        self.dung_dau, self.dung_cuoi = bool(dung_dau), bool(dung_cuoi)
        self._s, self._l = bang_do_dai(self.C)
        self.dai = float(self._l[-1])

    def diem(self, s):
        """C(s) -> (m x 3)."""
        return bezier(self.C, s)

    def tiep(self, s):
        """C'(s) -> (m x 3)."""
        return dao_ham_bezier(self.C, s)

    def s_tai(self, l):
        """Tham so s o do dai cung l (mm)."""
        return np.interp(l, self._l, self._s)

    def l_tai(self, s):
        """Do dai cung (mm) tu dau manh toi s."""
        return np.interp(s, self._s, self._l)


def duong_but(vongs):
    """Duong but = list Manh 3D noi tiep nhau, tu vien chu (manh_chu). Moi vong k:
        [di tren cao z = Z_NHAC tu tren cuoi vong truoc - vong 1 khong co] -> ha but thang dung -> cac manh vien
        (z = Z_VIET) -> nhac but thang dung (ve lai tren diem dau vong).
    Van toc 0 (dung) o: 2 dau moi manh di / ha / nhac, dau va cuoi vong, moi goc nhon (cho_gay). Con lai la cho
    noi tron giua 2 manh vien: tay chay lien, khong dung."""
    ra, tren = [], None
    for k, v in enumerate(vongs, 1):
        gay = cho_gay(v)
        dau, xuong = np.array([*v[0][0], Z_NHAC]), np.array([*v[0][0], Z_VIET])
        if tren is not None:
            ra.append(Manh([tren, dau], k, PHA_DI, V_DI, True, True))
        ra.append(Manh([dau, xuong], k, PHA_HA, V_HA, True, True))
        for i, C in enumerate(v):
            ra.append(Manh(np.column_stack([C, np.full(len(C), Z_VIET)]), k, PHA_VIET, V_VIET,
                           i == 0 or gay[i], i == len(v) - 1 or gay[(i + 1) % len(v)]))
        ra.append(Manh([xuong, dau], k, PHA_NHAC, V_HA, True, True))
        tren = dau
    return ra


# ===========================================================================
#  BUOC 4 - NUT + IK + VAN TOC KHOP, KIEM SPLINE KHOP + IN BANG RA TERMINAL
# ===========================================================================
#  Controller (joint_trajectory_controller) chi nhan DIEM trong khong gian khop. Giua 2 diem co ca positions
#  va velocities no noi SPLINE BAC 3 (Hermite) tung khop: q(tau) di qua q0, q1 voi dung van toc v0, v1.
#  Vi IK phi tuyen, spline khop -> FK khong nam dung tren duong cong -> moi doan giua 2 nut duoc KIEM: lech
#  > DUNG_SAI_MM thi chen nut o giua. Van toc khop tai nut = dao ham cua chinh nghiem IK doc duong cong.
def chieu_len_doan(X, A, B):
    """Chieu MOI diem X (n x k) len MOI doan A[m] -> B[m] (m x k); k = 2 (pixel man hinh) hoac 3 (mm).
    Tra (d, u, C): d (n x m) khoang cach, u (n x m) vi tri chieu tren doan (0 = A, 1 = B, da kep vao
    [0, 1]), C (n x m x k) diem chieu. Doan suy bien A = B (ha/nhac but thang dung nhin tu tren) -> u = 0."""
    X = np.atleast_2d(np.asarray(X, float))
    A, B = np.asarray(A, float), np.asarray(B, float)
    AB = B - A
    L2 = np.einsum('mk,mk->m', AB, AB)                         # binh phuong do dai tung doan
    AX = X[:, None, :] - A[None, :, :]                         # vecto A -> X cho moi cap (diem, doan)
    u = np.einsum('nmk,mk->nm', AX, AB) / np.where(L2 > 0, L2, 1.0)
    u = np.clip(np.where(L2 > 0, u, 0.0), 0.0, 1.0)            # chieu ra ngoai doan -> dau mut gan nhat
    C = A[None, :, :] + u[:, :, None] * AB[None, :, :]
    return np.linalg.norm(X[:, None, :] - C, axis=2), u, C


def hermite_khop(q0, v0, q1, v1, T, tau):
    """Spline bac 3 ma joint_trajectory_controller dung giua 2 diem co positions + velocities: q(tau),
    tau = t / T trong 0..1; q0, q1 (rad), v0, v1 (rad/s), T (s) -> (m x so khop)."""
    tau = np.atleast_1d(np.asarray(tau, float))[:, None]
    return ((2 * tau ** 3 - 3 * tau ** 2 + 1) * q0 + (tau ** 3 - 2 * tau ** 2 + tau) * T * v0
            + (-2 * tau ** 3 + 3 * tau ** 2) * q1 + (tau ** 3 - tau ** 2) * T * v1)


def lech_noi_suy(m, s0, s1, q0, v0, q1, v1, T, n=19):
    """SAI SO NOI SUY (mm) cua 1 doan: tay chay spline khop (hermite_khop) tu nut (q0, v0) toi nut (q1, v1) trong
    T giay thi DIEM CUOI (FK) cach duong cong m.C doan s0..s1 xa nhat bao nhieu. Xet n thoi diem giua, so voi
    polyline 400 diem tren chinh phuong trinh (doan <= 5 mm -> polyline lech duong cong < 1e-5 mm)."""
    X = np.array([diem_cuoi(q) for q in hermite_khop(q0, v0, q1, v1, T, np.linspace(0.0, 1.0, n + 2)[1:-1])])
    day = m.diem(np.linspace(max(0.0, s0 - 0.02), min(1.0, s1 + 0.02), 400))
    return float(chieu_len_doan(X, day[:-1], day[1:])[0].min(axis=1).max())


def van_toc_khop(p, q, huong, v, eps=1e-3):
    """Van toc khop (rad/s) de diem cuoi chay theo `huong` (vecto don vi) voi toc do v (mm/s) MA VAN BAM nghiem
    IK (4 khop / 3 toa do: ca phan xoay trong khong gian null ma IK chon): dao ham so trung tam doc huong
        q_dot = v (IK(p + eps huong) - IK(p - eps huong)) / (2 eps)."""
    return v * (dong_hoc_nguoc(p + eps * huong, q) - dong_hoc_nguoc(p - eps * huong, q)) / (2.0 * eps)


class QuyDao:
    """Ket qua BUOC 4 - moi thu se gui di va de xem lai (N nut, N - 1 doan; doan j = nut j -> nut j+1):
      P (N x 3 mm)      nut = diem MONG MUON dua vao IK, nam DUNG tren phuong trinh manh
      t (N,) s          thoi diem (nut 0 luc T_DAU)
      Q (N x 4) rad     goc khop 1..4 IK;   Qd (N x 4) rad/s  van toc khop gui kem (0 o cho dung)
      manh              list Manh (duong_but);  doan_manh (N-1,) doan j nam tren manh nao
      doan_s (N-1, 2)   tham so s dau / cuoi cua doan j tren manh do
      lech_noi_suy      mm, lon nhat tren moi doan (spline khop vs duong cong)"""

    def __init__(self, P, t, Q, Qd, manh, doan_manh, doan_s, lech_noi_suy=0.0):
        self.P, self.t = np.asarray(P, float), np.asarray(t, float)
        self.Q, self.Qd = np.asarray(Q, float), np.asarray(Qd, float)
        self.manh = list(manh)
        self.doan_manh = np.asarray(doan_manh, int)
        self.doan_s = np.asarray(doan_s, float).reshape(-1, 2)
        self.lech_noi_suy = float(lech_noi_suy)

    def nhan(self):
        """Nhan cua DOAN DI VAO moi nut: vong (N,) int va pha (list N); nut 0 = (1, PHA_DI) - doan tu tu the
        hien tai toi dau quy dao."""
        vong, pha = [1], [PHA_DI]
        for k in self.doan_manh:
            vong.append(self.manh[k].vong)
            pha.append(self.manh[k].pha)
        return np.array(vong), pha

    def mau_day(self, buoc=0.25):
        """Diem DAY doc duong mong muon de VE va tinh SAI SO, lay tu phuong trinh manh cua tung doan: doan thang
        chi 2 dau, doan cong cach <= buoc mm (polyline lech duong cong <= buoc^2 / (8 R) = 0.0023 mm voi ban
        kinh cong nho nhat TDBAO 3.47 mm). Tra (X (M x 3), doan (M-1,) doan j cua polyline X[i] -> X[i+1],
        s (M-1, 2) tham so s 2 dau polyline do tren manh cua doan j). Nut nao cung co mat trong X."""
        X, doan, s_doan = [self.P[:1]], [], []
        for j, (k, (s0, s1)) in enumerate(zip(self.doan_manh, self.doan_s)):
            m = self.manh[k]
            if len(m.C) == 2:
                s = np.array([s0, s1])
            else:
                l0, l1 = m.l_tai([s0, s1])
                s = m.s_tai(np.linspace(l0, l1, max(1, int(np.ceil((l1 - l0) / buoc))) + 1))
                s[0], s[-1] = s0, s1
            X.append(m.diem(s[1:]))
            doan += [j] * (len(s) - 1)
            s_doan += list(zip(s[:-1], s[1:]))
        return np.vstack(X), np.array(doan, int), np.array(s_doan, float).reshape(-1, 2)


def lap_quy_dao(manh=None, q_dau=Q_THAM_CHIEU, buoc=BUOC_NUT_MM, dung_sai=DUNG_SAI_MM):
    """Chon NUT tren tung manh cua duong but + IK + van toc khop -> QuyDao.
    Moi manh: chia deu theo do dai cung, moi doan <= buoc mm; doan nao spline khop (hermite_khop) lech duong
    cong > dung_sai thi chia doi (toi doan ngan nhat BUOC_NUT_MIN_MM). Nut dau = diem dau manh 1, luc T_DAU
    (controller tu noi tu tu the hien tai toi do). Van toc: 0 o cho dung (Manh.dung_*), con lai = van_toc_khop
    theo tiep tuyen (cho noi tron 2 manh: trung binh 2 tiep tuyen). Diem ngoai tam tay -> ValueError."""
    manh = duong_but(manh_chu()) if manh is None else manh
    p = manh[0].diem(0.0)[0]
    P, t, Q, Qd = [p], [T_DAU], [dong_hoc_nguoc(p, q_dau)], [np.zeros(4)]
    doan_manh, doan_s, lech_max = [], [], 0.0
    for k, m in enumerate(manh):
        sau = manh[k + 1] if k + 1 < len(manh) else None
        dung_cuoi = m.dung_cuoi or sau is None or sau.dung_dau
        n = max(1, int(np.ceil(m.dai / buoc)))
        cho = list(np.linspace(0.0, m.dai, n + 1)[1:][::-1])   # do dai cung cac nut sap dat (dinh = gan nhat)
        l0, s0 = 0.0, 0.0
        while cho:
            l1 = cho[-1]
            cuoi = len(cho) == 1                                # nut cuoi manh (l1 = m.dai)
            s1 = 1.0 if cuoi else float(m.s_tai(l1))
            p1 = m.diem(s1)[0]
            q1 = dong_hoc_nguoc(p1, Q[-1])
            if cuoi and dung_cuoi:
                v1 = np.zeros(4)
            else:
                h = m.tiep(s1)[0]
                h = h / np.linalg.norm(h)
                if cuoi:                                        # cho noi tron: trung binh 2 tiep tuyen
                    h2 = sau.tiep(0.0)[0]
                    h = h + h2 / np.linalg.norm(h2)
                    h = h / np.linalg.norm(h)
                v1 = van_toc_khop(p1, q1, h, m.v)
            T = (l1 - l0) / m.v
            e = lech_noi_suy(m, s0, s1, Q[-1], Qd[-1], q1, v1, T)
            if e > dung_sai and l1 - l0 > BUOC_NUT_MIN_MM:
                cho.append((l0 + l1) / 2.0)                     # lech qua: chen nut giua roi thu lai
                continue
            cho.pop()
            P.append(p1)
            t.append(t[-1] + T)
            Q.append(q1)
            Qd.append(v1)
            doan_manh.append(k)
            doan_s.append((s0, s1))
            lech_max = max(lech_max, e)
            l0, s0 = l1, s1
    return QuyDao(P, t, Q, Qd, manh, doan_manh, doan_s, lech_max)


def in_manh(qd, ra=None):
    """In MOI MANH (phuong trinh) cua duong but: so thu tu, vong, pha, bac (1 = thang, 2 = cong), do dai cung,
    so doan nut chia, dung (D) / chay lien (-) o 2 dau, diem dieu khien. Dong bat dau bang '#'."""
    ra = ra or sys.stdout
    print('PHUONG TRINH MANH (s = 0..1): bac 1  C(s) = (1-s) P0 + s P1   |   '
          'bac 2  C(s) = (1-s)^2 P0 + 2s(1-s) P1 + s^2 P2', file=ra)
    print('#%4s %4s %-4s %3s %8s %4s %-4s | %s' % ('manh', 'vong', 'pha', 'bac', 'dai mm', 'doan', 'dung',
                                                  'diem dieu khien (mm)'), file=ra)
    so_doan = np.bincount(qd.doan_manh, minlength=len(qd.manh))
    for k, m in enumerate(qd.manh):
        print('#%4d %4d %-4s %3d %8.2f %4d %-4s | %s'
              % (k + 1, m.vong, m.pha, len(m.C) - 1, m.dai, so_doan[k],
                 ('D' if m.dung_dau else '-') + '>' + ('D' if m.dung_cuoi else '-'),
                 '  '.join('P%d=(%7.2f, %7.2f, %6.2f)' % (i, c[0], c[1], c[2]) for i, c in enumerate(m.C))),
              file=ra)


def in_bang(qd, ra=None):
    """In MOI NUT quy dao: chi so, vong, pha, thoi diem, toa do MONG MUON (mm, nam dung tren phuong trinh manh)
    dua vao IK, goc khop 1..4 IK tinh ra (do) va van toc khop gui kem (do/s; khop 5 = khop 6 = 0 nen khong in),
    manh chua doan di VAO nut. Giua 2 vong co 1 dong trong cho de doc."""
    ra = ra or sys.stdout
    vong, pha = qd.nhan()
    print('%6s %4s %-4s %8s | %8s %8s %8s | %8s %8s %8s %8s | %8s %8s %8s %8s | %4s'
          % ('i', 'vong', 'pha', 't (s)', 'x mm', 'y mm', 'z mm', 'q1 do', 'q2 do', 'q3 do', 'q4 do',
             'w1 do/s', 'w2 do/s', 'w3 do/s', 'w4 do/s', 'manh'), file=ra)
    for i, (p, ti, q, w) in enumerate(zip(qd.P, qd.t, np.degrees(qd.Q), np.degrees(qd.Qd))):
        if i and vong[i] != vong[i - 1]:
            print(file=ra)
        print('%6d %4d %-4s %8.3f | %8.2f %8.2f %8.2f | %8.2f %8.2f %8.2f %8.2f | %8.2f %8.2f %8.2f %8.2f | %4s'
              % (i, vong[i], pha[i], ti, p[0], p[1], p[2], q[0], q[1], q[2], q[3], w[0], w[1], w[2], w[3],
                 qd.doan_manh[i - 1] + 1 if i else '-'), file=ra)


# ===========================================================================
#  BUOC 5 - GUI QUY DAO QUA ROS 2
# ===========================================================================
def tao_lenh(Q, t, Qd=None):
    """1 ban tin JointTrajectory: du 6 ten khop, khop 5 = khop 6 = 0, time_from_start = t (s).
    Qd (N x 4 rad/s) -> moi diem them velocities (khop 5, 6 = 0) -> controller noi spline bac 3 giua 2 diem;
    Qd = None -> chi positions -> controller noi thang trong khong gian khop."""
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    m = JointTrajectory()
    m.joint_names = list(KHOP)
    for i, (q, ti) in enumerate(zip(Q, t)):
        d = JointTrajectoryPoint()
        d.positions = [float(x) for x in q] + [0.0, 0.0]
        if Qd is not None:
            d.velocities = [float(x) for x in Qd[i]] + [0.0, 0.0]
        giay = int(ti)
        d.time_from_start = Duration(sec=giay, nanosec=min(int(round((ti - giay) * 1e9)), 999999999))
        m.points.append(d)
    return m


def gui(lenh, cho_s=10.0):
    """Gui `lenh` vao /arm_controller/joint_trajectory: doi toi khi canhtay_nhom7 (node cong_lenh) dang
    nghe, gui 1 lan, doi DDS bao da nhan (ban tin lon, chuong trinh thoat ngay sau do). Khong ai nghe
    sau cho_s giay hoac khong nhan du -> False."""
    import time
    import rclpy
    from rclpy.duration import Duration
    from trajectory_msgs.msg import JointTrajectory
    tu_init = not rclpy.ok()
    if tu_init:
        rclpy.init()
    node = rclpy.create_node('dong_hoc_nguoc_tdbao')
    try:
        pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        het = time.monotonic() + cho_s
        while pub.get_subscription_count() == 0:
            if time.monotonic() > het:
                return False
            time.sleep(0.1)
        pub.publish(lenh)
        return bool(pub.wait_for_all_acked(Duration(seconds=10.0)))
    finally:
        node.destroy_node()
        if tu_init:
            rclpy.shutdown()


# ===========================================================================
#  CHUONG TRINH CHINH
# ===========================================================================
def main(argv=None):
    ap = argparse.ArgumentParser(description='IK canhtay_nhom7: viet "%s" (Arial) len mat z = 0' % CHU)
    ap.add_argument('--chi-tinh', action='store_true', help='chi tinh IK + in bang, khong gui')
    ap.add_argument('--ve', action='store_true',
                    help='mo cua so matplotlib: XANH = duong cong mong muon + nut dua vao IK, DO = /tcp_pose Gazebo')
    ap.add_argument('--luu-anh', metavar='PNG',
                    help='cung --ve: khong mo cua so - ghi toi khi tay viet xong roi luu anh PNG')
    a = ap.parse_args(argv)
    if a.luu_anh and not a.ve:
        ap.error('--luu-anh chi dung cung --ve')
    if a.luu_anh:
        import matplotlib
        matplotlib.use('Agg')                   # luu anh: khong can man hinh
    # BUOC 3: phuong trinh vien chu -> duong but (cac manh MONG MUON)
    vongs = manh_chu()
    tat = np.vstack(net_chu())
    so_manh = [len(C) for v in vongs for C in v]
    print('chu "%s" Arial, chu hoa cao %.0f mm: %d vong, %d manh vien (%d doan thang, %d cong bac 2), %d goc nhon'
          % (CHU, CAO_CHU_MM, len(vongs), len(so_manh), so_manh.count(2), so_manh.count(3),
             len(dinh_goc_nhon(vongs))))
    print('khung chu (z = 0): x %.1f..%.1f mm, y %.1f..%.1f mm'
          % (tat[:, 0].min(), tat[:, 0].max(), tat[:, 1].min(), tat[:, 1].max()))
    # BUOC 4: nut + IK + van toc khop, roi in bang manh + bang nut
    try:
        qd = lap_quy_dao(duong_but(vongs))
    except ValueError as e:
        print('KHONG GUI: %s' % e)
        return 1
    in_manh(qd)
    in_bang(qd)
    lech = max(np.linalg.norm(diem_cuoi(q) - p) for q, p in zip(qd.Q, qd.P))
    print('IK (bang DH): lech toi da %.1e mm; goc khop 1..4 (do) tu %s den %s'
          % (lech, np.round(np.degrees(qd.Q.min(0)), 1), np.round(np.degrees(qd.Q.max(0)), 1)))
    print('NUT: %d manh -> %d nut (cach <= %.0f mm, chen them khi spline khop lech > %.3f mm); spline khop lech '
          'duong cong toi da %.4f mm; tay viet het %.0f s'
          % (len(qd.manh), len(qd.P), BUOC_NUT_MM, DUNG_SAI_MM, qd.lech_noi_suy, qd.t[-1]))
    if a.chi_tinh:
        if a.ve:                            # chi xem duong mong muon + goc khop, khong ROS
            import xem_sai_so
            return xem_sai_so.chay(qd, ros=False, luu_anh=a.luu_anh)
        return 0
    # BUOC 5: gui quy dao (--ve: mo nghe /tcp_pose TRUOC khi gui de khong sot mau dau)
    xem = None
    if a.ve:
        import xem_sai_so
        xem = xem_sai_so.XemSaiSo(qd, ros=True)
    try:
        if not gui(tao_lenh(qd.Q, qd.t, qd.Qd)):
            print('KHONG GUI DUOC: khong thay canhtay_nhom7 nghe /arm_controller/joint_trajectory '
                  '(ROS_DOMAIN_ID = %s - nhom7 la 2; Gazebo da chay?)' % os.environ.get('ROS_DOMAIN_ID', '0'))
            return 1
        print('DA GUI %d diem (kem van toc). canhtay_nhom7 dang viet "%s", xong sau ~%.0f s.'
              % (len(qd.Q), CHU, qd.t[-1]))
        if xem is None:
            return 0
        print('Mo cua so so sanh: XANH = mong muon (dua vao IK), DO = Gazebo /tcp_pose. Bam vao net de xem.')
        return xem.chay(luu_anh=a.luu_anh)
    finally:
        if xem is not None:
            xem.dong()


if __name__ == '__main__':
    sys.exit(main())
