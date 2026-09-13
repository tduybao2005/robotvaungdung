"""
Quy dao ve so 6 kieu LED 7 doan (net lien: TR -> TL -> ML -> BL -> BR -> MR -> ML)
tren mat phang z = 0, dat trong tam voi cua canh tay v2 (tay nam ngang doc -Y).
DH v4 (J5 thap hon J4 25 mm, tool0 = tam ma kep cach J5 141.75): trong gioi han khop,
vung voi toi tren mat ban con vanh r = 0.315..0.465 -> hinh 6 0.12 x 0.12, tam (0, -0.39).
"""
import numpy as np
from roboticstoolbox import jtraj

from canhtay_arm.dong_hoc_v2 import giai_dong_hoc_nguoc, q_day_du


def diem_so_6(tam=(0.0, -0.39), w=0.12, h=0.12, z=0.0):
    """7 diem goc cua so 6. tam = (x, y) tam hinh; w ngang theo X; h cao theo Y."""
    x0, y0 = tam[0] - w / 2, tam[1] - h / 2
    BL = (x0,     y0)
    BR = (x0 + w, y0)
    ML = (x0,     y0 + h / 2)
    MR = (x0 + w, y0 + h / 2)
    TL = (x0,     y0 + h)
    TR = (x0 + w, y0 + h)
    net_ve = [TR, TL, ML, BL, BR, MR, ML]
    return np.array([(x, y, z) for x, y in net_ve])


def noi_suy(P, buoc=0.01):
    """Chen diem giua cac goc de duong ve day dac (moi diem cach nhau ~buoc met)."""
    duong = [P[0]]
    for A, B in zip(P[:-1], P[1:]):
        n = max(int(np.linalg.norm(B - A) / buoc), 1)
        for k in range(1, n + 1):
            duong.append(A + (B - A) * k / n)
    return np.array(duong)


def tao_kich_ban(robot, khoa_khop_2=True, buoc=0.01, n_chuyen=40):
    """
    HOME -> (nhac but) -> ve so 6 (ha but) -> (nhac but) -> HOME.
    Tra ve: ds_q (M,5) goc J1..J5, ha_but (M,) bool, duong_ve (N,3) diem tham chieu.
    """
    duong_ve = noi_suy(diem_so_6(), buoc=buoc)
    q_ik = giai_dong_hoc_nguoc(robot, duong_ve)          # (N, robot.n)
    q_home = np.zeros(robot.n)
    q_xuong = jtraj(q_home, q_ik[0], n_chuyen).q
    q_len = jtraj(q_ik[-1], q_home, n_chuyen).q
    ds_q_ik = np.vstack([q_xuong, q_ik, q_len])
    ha_but = np.array([False] * n_chuyen + [True] * len(q_ik) + [False] * n_chuyen)
    ds_q = np.array([q_day_du(q, khoa_khop_2) for q in ds_q_ik])
    return ds_q, ha_but, duong_ve
