"""Hinh hoc xe mecanum tinh tu config/thong_so.yaml (mm) - THUAN Python (chi math + yaml), khong
import rclpy hay FreeCAD, de FreeCAD (mobile_robot/cad/dung_xe.py), dong_hoc.py va test dung chung.

He base_link (kich_thuoc.md): goc tren MAT SAN ngay duoi tam xe, x = huong xe tien, y = sang trai,
z = len. Danh so banh (user chot 13/10/2026, nhin tu tren, theo chieu kim dong ho):
1 truoc-trai, 2 truoc-phai, 3 sau-phai, 4 sau-trai.
Chieu duong khop banh (note.md): nhin tu NGOAI vao banh, quay nguoc chieu kim dong ho la duong
-> truc khop banh trai = +y, banh phai = -y.
"""
import math
import os

import yaml

# realpath: colcon --symlink-install tro ve cay nguon -> ../config/thong_so.yaml van dung
THONG_SO = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'thong_so.yaml')
# so banh -> (ten, dau x, dau y)
BANH = {
    1: ('truoc_trai', 1, 1),
    2: ('truoc_phai', 1, -1),
    3: ('sau_phai', -1, -1),
    4: ('sau_trai', -1, 1),
}


def doc(duong_dan=THONG_SO):
    with open(duong_dan) as f:
        return yaml.safe_load(f)


def tam_banh(ts, so):
    """Tam banh `so` trong he base_link (mm)."""
    _, sx, sy = BANH[so]
    r = ts['banh']['duong_kinh'] / 2
    x = ts['khe_hai_banh_x'] / 2 + r
    y = ts['mica']['ngang_y'] / 2 + ts['dau_motor_lo_ra'] + ts['banh']['day'] / 2
    return (sx * x, sy * y, r)


def truc_khop(so):
    """Truc khop banh chi RA NGOAI -> quay duong = nguoc kim dong ho nhin tu ngoai (note.md)."""
    return (0.0, float(BANH[so][2]), 0.0)


def loai(ts, so):
    """'A' hoac 'B' cua banh `so` (loai_banh trong thong_so.yaml)."""
    return ts['loai_banh'][so - 1]


def huong_con_lan_cham_san(loai_banh):
    """Truc con lan DANG CHAM SAN, he base_link, vector don vi. A: doc (1, -1); B: doc (1, 1)."""
    s = {'A': -1.0, 'B': 1.0}[loai_banh]
    return (1 / math.sqrt(2), s / math.sqrt(2), 0.0)


def fdir1(loai_banh):
    """Huong CO ma sat (mu = 1) cua banh trong Gazebo = truc con lan cham san: con lan chi lan tu do
    theo phuong VUONG GOC truc cua no (phuong do mu2 = 0). A = (1, -1, 0) giong banh truoc-trai cua
    gz-sim8/worlds/mecanum_drive.sdf."""
    return (1.0, -1.0, 0.0) if loai_banh == 'A' else (1.0, 1.0, 0.0)


def _quay_y(v, phi):
    x, y, z = v
    c, s = math.cos(phi), math.sin(phi)
    return (c * x + s * z, y, -s * x + c * z)


def con_lan(ts, loai_banh):
    """[(tam, huong)] cua tung con lan trong he BANH (goc = tam banh, truc banh = y), mm.
    Con lan 0 nam duoi day (cham san khi khop = 0); cac con lan khac quay deu quanh truc y."""
    n = int(ts['banh']['so_con_lan'])
    rc = ts['banh']['duong_kinh'] / 2 - ts['banh']['con_lan_dk'] / 2
    d0 = huong_con_lan_cham_san(loai_banh)
    kq = []
    for i in range(n):
        phi = 2 * math.pi * i / n
        kq.append((_quay_y((0.0, 0.0, -rc), phi), _quay_y(d0, phi)))
    return kq


def khe_ho(ts):
    """Khe ho (mm) giua cac khoi theo cach lap trong kich_thuoc.md - phai > 0 het.
    Motor dong tam banh (JGA25 truc o giua), hop so ap mat trong chan dung ke L."""
    b, m, mo, ke = ts['banh'], ts['mica'], ts['motor'], ts['ke_L']
    r = b['duong_kinh'] / 2
    return {
        'ke_cach_san': m['z_duoi'] - ke['chan_dung'],
        'motor_cach_san': r - mo['hop_so_dk'] / 2,
        'motor_cach_ke_ngang': m['z_duoi'] - ke['day'] - (r + mo['hop_so_dk'] / 2),
        'hai_motor_cach_nhau': 2 * (m['ngang_y'] / 2 - ke['day'] - mo['hop_so_dai'] - mo['than_dai']),
        'banh_cach_mica_y': ts['dau_motor_lo_ra'],
    }


def kiem_cheo(ts):
    """Cac cau bao lech giua so TONG do tren xe va so thanh phan; rong = khop het."""
    b, m, k = ts['banh'], ts['mica'], ts['kiem_cheo']
    loi = []

    def so_sanh(ten, tinh, do):
        if abs(tinh - do) > 0.05:
            loi.append('%s: tinh ra %.2f mm, do %.2f mm' % (ten, tinh, do))

    so_sanh('ngang_ngoai_banh_y', m['ngang_y'] + 2 * ts['dau_motor_lo_ra'] + 2 * b['day'],
            k['ngang_ngoai_banh_y'])
    so_sanh('doc_ngoai_banh_x', 2 * b['duong_kinh'] + ts['khe_hai_banh_x'], k['doc_ngoai_banh_x'])
    so_sanh('z_tren_mica', m['z_duoi'] + m['day'], k['z_tren_mica'])
    if 2 * tam_banh(ts, 1)[0] + b['duong_kinh'] > m['doc_x'] + 0.05:
        loi.append('banh loi ra truoc/sau mica: chieu doc xe khong con la chieu doc mica')
    lb = ts['loai_banh']
    if not (len(lb) == 4 and set(lb) == {'A', 'B'} and lb[0] == lb[2] and lb[1] == lb[3]):
        loi.append('loai_banh phai dang [X, Y, X, Y] voi {X, Y} = {A, B} (banh 1 = 3, banh 2 = 4)')
    return loi


def khoi_luong_kg(ts):
    """(base_link, moi banh) kg; tong = khoi_luong_g.ca_xe."""
    kl = ts['khoi_luong_g']
    return (kl['ca_xe'] - 4 * kl['moi_banh']) / 1000.0, kl['moi_banh'] / 1000.0


def ban_kinh_m(ts):
    return ts['banh']['duong_kinh'] / 2000.0


def l_cong_w_m(ts):
    """l_x + l_y (m): nua khoang cach truc truoc-sau + nua khoang cach tam banh trai-phai."""
    x, y, _ = tam_banh(ts, 1)
    return (x + y) / 1000.0
