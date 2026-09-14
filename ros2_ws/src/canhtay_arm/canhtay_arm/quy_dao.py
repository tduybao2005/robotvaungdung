"""
Quy dao Descartes de kiem chung dong hoc + noi suy khop. Thuan numpy (khong dung thu vien
robot nao). Ba hinh: so 6 (quy_dao_so_6.py), doan thang, duong tron.

Mat phang ve Z_VE = 0.008 m CHU KHONG PHAI 0: tool0 la TAM MA KEP, ma kep cao 14 mm nen
mep duoi thap hon tool0 7 mm. Ve o z = 0 se lam ma kep dam 7 mm vao mat ban trong Gazebo
-> sinh luc va cham lam hong phep do sai so bam.
"""
import numpy as np

from canhtay_arm.dong_hoc_nguoc import giai_quy_dao

Z_VE = 0.008          # do cao mat phang ve (m) - xem docstring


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


def duong_thang(a=(-0.09, -0.36), b=(0.09, -0.36), z=Z_VE, n=40):
    """Doan thang tren mat phang ve: quet ngang truoc mat robot (r = 0.360..0.371 m)."""
    a, b = np.array([a[0], a[1], z]), np.array([b[0], b[1], z])
    return np.array([a + (b - a) * k / (n - 1) for k in range(n)])


def duong_tron(tam=(0.0, -0.39), r=0.06, z=Z_VE, n=60):
    """Duong tron tren mat phang ve (r = 0.330..0.450 m tinh tu truc khop 1)."""
    g = np.linspace(0.0, 2 * np.pi, n)
    return np.array([[tam[0] + r * np.sin(a), tam[1] + r * np.cos(a), z] for a in g])


def tao_kich_ban(duong_ve, n_chuyen=40, q_home=None):
    """
    HOME -> (di chuyen) -> ve het duong -> (di chuyen) -> HOME.
    Tra ve: ds_q (M,5) goc J1..J5, dang_ve (M,) bool, duong_ve (N,3) diem tham chieu.
    """
    duong_ve = np.asarray(duong_ve, dtype=float)
    q_home = np.zeros(5) if q_home is None else np.asarray(q_home, dtype=float)
    q_ve = giai_quy_dao(duong_ve, q_bat_dau=q_home)
    q_xuong = noi_suy_khop(q_home, q_ve[0], n_chuyen)
    q_len = noi_suy_khop(q_ve[-1], q_home, n_chuyen)
    ds_q = np.vstack([q_xuong, q_ve, q_len])
    dang_ve = np.array([False] * n_chuyen + [True] * len(q_ve) + [False] * n_chuyen)
    return ds_q, dang_ve, duong_ve
