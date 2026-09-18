"""
Quy dao Descartes de kiem chung dong hoc + noi suy khop. Thuan numpy (khong dung thu vien
robot nao). Ba hinh: so 6 (quy_dao_so_6.py), doan thang, duong tron.

Mat phang ve Z_VE = -0.130 m (ban cu: 0.015). GOC base_link da doi tu MAT BAN sang MAT TREN
THOT GO, ca canh tay tut xuong 145 mm -> moi so z trong khung nay deu tru 0.145. TU THE KHOP
va do chinh xac da hieu chinh tren robot that GIU NGUYEN Y HET ban cu, chi doi moc do z.

Vi sao khong phai 0: tool0 la TAM MA KEP, ma kep cao 14 mm nen mep duoi thap hon tool0 7 mm.
Ve qua thap se lam ma kep DAM MAT BAN trong Gazebo: da do duoc o z_cu = 0.008 (ho 1 mm) tay
bam hoan hao toi luc ha xuong ve roi DUNG CUNG (q4 ghim 80.4 do). Do lai voi gain da on dinh
(1.0): z_cu = 0.008 -> 434 mm, z_cu = 0.015 -> 0.013 mm, tuc day dung la va cham chu khong
phai loi dieu khien. z_cu = 0.015 (= Z_VE moi) cho ma kep ho 8 mm.

Vung voi toi tren mat phang ngang rat mong nen len cao phai thu nho hinh: o Z_VE ca 3 hinh
(thang 0.18, tron r 0.05, so 6 0.10 x 0.10) deu giai duoc het, con du toi z = -0.128.

CANH BAO (khung v6, da xac nhan voi chu robot): de bat THANG len thot go, KHONG ke gi.
He qua: KHONG CO mat phang ve vat ly nao con voi toi - ca mat thot (z = 0) lan mat ban
(z = -0.040) deu ngoai vung. Z_VE duoi day la MAT PHANG AO chi de kiem chung dong hoc.
Muon ve that tren mat thot: ke them DOAN_NANG_CAN = 59 mm giua thot va tam nhom den
(do lai 18/09/2026 sau khi lay so DH tu CAD; truoc do la 130 mm).
"""
import numpy as np

from canhtay_arm.dong_hoc_nguoc import giai_quy_dao

# ===== MAT PHANG VE =====
# KHUNG V6: tam nhom den bat THANG len thot go -> khop 1 cao 77.2 mm (da tinh chan de cua kit).
# Do bang IK (khong phai uoc luong) sau khi lay so DH tu CAD 18/09/2026: tai (0, -0.24) voi but
# THANG DUNG van con phai ke them 59 mm nua moi cham duoc mat thot (z = 0).
# => KHONG CON mat phang ve VAT LY nao. Muon ve that phai ke them DOAN_NANG_CAN.
VE_DUOC_TREN_MAT_THAT = False
DOAN_NANG_CAN = 0.059   # (m) doan ke can them giua mat thot go va day tam nhom den (do lai 18/09/2026 theo DH tu CAD) de ve duoc tren mat thot
Z_VE = -0.130           # MAT PHANG AO - chi de kiem chung dong hoc + noi suy, KHONG phai mat ve.
                        # No lo lung duoi mat ban 90 mm. Dung tin day la be mat that.


def noi_suy(P, buoc=0.01):
    """Chen diem giua cac goc de duong ve day dac (moi diem cach nhau ~buoc met)."""
    P = np.asarray(P, dtype=float)
    duong = [P[0]]
    for A, B in zip(P[:-1], P[1:]):
        n = max(int(np.linalg.norm(B - A) / buoc), 1)
        for k in range(1, n + 1):
            duong.append(A + (B - A) * k / n)
    return np.array(duong)


def noi_suy_khop(q0, q1, n):
    """
    Noi suy quintic giua 2 tu the khop (van toc + gia toc hai dau = 0) - thay jtraj cua
    roboticstoolbox. Ham hinh dang s(t) = 10t^3 - 15t^4 + 6t^5.
    """
    q0, q1 = np.asarray(q0, dtype=float), np.asarray(q1, dtype=float)
    t = np.linspace(0.0, 1.0, n).reshape(-1, 1)
    return q0 + (q1 - q0) * (10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5)


def duong_thang(a=(-0.06, -0.24), b=(0.06, -0.24), z=Z_VE, n=40):
    """Doan thang tren mat phang ve: quet ngang truoc mat robot (r = 0.360..0.371 m)."""
    a, b = np.array([a[0], a[1], z]), np.array([b[0], b[1], z])
    return np.array([a + (b - a) * k / (n - 1) for k in range(n)])


def duong_tron(tam=(0.0, -0.24), r=0.04, z=Z_VE, n=60):
    """Duong tron tren mat phang ve (r = 0.340..0.440 m tinh tu truc khop 1)."""
    g = np.linspace(0.0, 2 * np.pi, n)
    return np.array([[tam[0] + r * np.sin(a), tam[1] + r * np.cos(a), z] for a in g])


def khoang_cach_toi_duong(P, duong):
    """
    Khoang cach tu moi diem P (M,3) toi DUONG GAP KHUC di qua duong (N,3) - tra ve (M,).
    Dung do "sai so hinh hoc": net ve lech duong mau bao nhieu, KHONG phu thuoc thoi gian
    (khac voi sai so bam, von bi anh huong boi tre khoi dong quy dao).
    """
    P = np.asarray(P, dtype=float)
    A, B = np.asarray(duong, dtype=float)[:-1], np.asarray(duong, dtype=float)[1:]
    AB = B - A                                             # (N-1, 3)
    dai2 = np.einsum('ij,ij->i', AB, AB)
    dai2 = np.where(dai2 > 0, dai2, 1.0)
    AP = P[:, None, :] - A[None, :, :]                     # (M, N-1, 3)
    t = np.clip(np.einsum('mij,ij->mi', AP, AB) / dai2, 0.0, 1.0)
    gan = A[None, :, :] + t[:, :, None] * AB[None, :, :]
    return np.linalg.norm(P[:, None, :] - gan, axis=2).min(axis=1)


def tao_kich_ban(duong_ve, n_chuyen=40, q_dau=None, q_cuoi=None):
    """
    q_dau -> (di chuyen) -> ve het duong -> (di chuyen) -> q_cuoi.
    q_dau MAC DINH la HOME, nhung node nen truyen TU THE DO DUOC de quy dao khong bat dau
    bang mot buoc nhay khong the thuc hien (neu tay dang o cho khac).
    Tra ve: ds_q (M,5) goc J1..J5, dang_ve (M,) bool, duong_ve (N,3) diem tham chieu.
    """
    duong_ve = np.asarray(duong_ve, dtype=float)
    q_dau = np.zeros(5) if q_dau is None else np.asarray(q_dau, dtype=float)
    q_cuoi = np.zeros(5) if q_cuoi is None else np.asarray(q_cuoi, dtype=float)
    q_ve = giai_quy_dao(duong_ve, q_bat_dau=q_dau)
    q_xuong = noi_suy_khop(q_dau, q_ve[0], n_chuyen)
    q_len = noi_suy_khop(q_ve[-1], q_cuoi, n_chuyen)
    ds_q = np.vstack([q_xuong, q_ve, q_len])
    dang_ve = np.array([False] * n_chuyen + [True] * len(q_ve) + [False] * n_chuyen)
    return ds_q, dang_ve, duong_ve
