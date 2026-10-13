"""Dong hoc xe mecanum theo Siegwart & Nourbakhsh, "Introduction to Autonomous Mobile Robots",
muc 3.2 (rang buoc banh xe), banh Thuy Dien (Swedish wheel) 45 do - viet theo quy uoc note.md.
Giai thich + kiem tung y cua note.md: mobile_robot/dong_hoc.md.

  Vr = R(theta) Vi,   Vi = R(theta)^-1 Vr = R(theta)^T Vr
  Rang buoc lan cua banh Swedish i:
      [sin(a+b+g)   -cos(a+b+g)   -l cos(b+g)] . Vr = r phi_dot_i cos(g)
  -> phi_dot = J Vr,  hang i cua J = [sin(a+b+g), -cos(a+b+g), -l cos(b+g)] / (r cos g)
  Dong hoc thuan: Vr = J+ phi_dot (J+ = gia nghich dao: 4 banh, 3 bac tu do).

  a (alpha) = goc tu x_R toi doan l (tam xe -> tam banh), nguoc kim dong ho la duong
  b (beta)  = goc tu doan l toi TRUC banh huong RA NGOAI. Chieu duong theo note.md (nguoc kim dong
              ho nhin tu ngoai) = quay theo quy tac ban tay phai quanh truc huong ra ngoai -> banh
              lan theo huong (sin(a+b), -cos(a+b)).
  g (gamma) = goc tu huong lan do toi truc con lan cham san (+-45 do voi mecanum).
Don vi: m, rad, giay. Ham tra list[float] (de dua thang vao message ROS).
"""
import math

import numpy as np

from xe_mecanum import hinh_hoc as hh


def _ds(v):
    return [float(x) for x in v]


def R(theta):
    """Ma tran quay trong sach: Vr = R(theta) Vi."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])


def toan_cuc_sang_robot(vi, theta):
    return _ds(R(theta) @ np.asarray(vi, dtype=float))


def robot_sang_toan_cuc(vr, theta):
    return _ds(R(theta).T @ np.asarray(vr, dtype=float))


def goc_goi(a):
    """Dua goc ve (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def goc_yaw(qx, qy, qz, qw):
    """Goc quay quanh z (theta) tu quaternion."""
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def goc_banh(ts, so):
    """(alpha, beta, gamma, l) cua banh `so` - rad, m."""
    x, y = (v / 1000.0 for v in hh.tam_banh(ts, so)[:2])
    alpha, l = math.atan2(y, x), math.hypot(x, y)
    tx, ty, _ = hh.truc_khop(so)                          # truc khop chi RA NGOAI
    beta = goc_goi(math.atan2(ty, tx) - alpha)
    huong_lan = alpha + beta - math.pi / 2                # = huong (sin(a+b), -cos(a+b))
    dx, dy, _ = hh.huong_con_lan_cham_san(hh.loai(ts, so))
    gamma = goc_goi(math.atan2(dy, dx) - huong_lan)
    # truc con lan la duong thang: gamma va gamma +- pi la mot -> dua ve (-pi/2, pi/2]
    if gamma > math.pi / 2:
        gamma -= math.pi
    elif gamma <= -math.pi / 2:
        gamma += math.pi
    return alpha, beta, gamma, l


def hang_rang_buoc(alpha, beta, gamma, l):
    """He so cua [x_dot_R, y_dot_R, theta_dot] trong rang buoc lan banh Swedish."""
    return np.array([math.sin(alpha + beta + gamma), -math.cos(alpha + beta + gamma),
                     -l * math.cos(beta + gamma)])


def ma_tran_J(ts):
    """J (4 x 3): [phi_dot_1..4] = J [x_dot_R, y_dot_R, theta_dot]."""
    r = hh.ban_kinh_m(ts)
    hang = []
    for so in sorted(hh.BANH):
        a, b, g, l = goc_banh(ts, so)
        hang.append(hang_rang_buoc(a, b, g, l) / (r * math.cos(g)))
    return np.array(hang)


class DongHoc:
    """Dong hoc thuan / nguoc cua mot xe; J tinh mot lan tu thong_so.yaml."""

    def __init__(self, ts):
        self.J = ma_tran_J(ts)
        self.J_cong = np.linalg.pinv(self.J)

    def phi_tu_vr(self, vr):
        """Dong hoc nguoc: Vr (x_dot_R, y_dot_R, theta_dot) -> [phi_dot_1..4] rad/s."""
        return _ds(self.J @ np.asarray(vr, dtype=float))

    def vr_tu_phi(self, phi):
        """Dong hoc thuan: [phi_dot_1..4] -> Vr (binh phuong toi thieu khi 4 banh khong khop nhau)."""
        return _ds(self.J_cong @ np.asarray(phi, dtype=float))

    def phi_tu_vi(self, vi, theta):
        return self.phi_tu_vr(toan_cuc_sang_robot(vi, theta))

    def vi_tu_phi(self, phi, theta):
        return robot_sang_toan_cuc(self.vr_tu_phi(phi), theta)
