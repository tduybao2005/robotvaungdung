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

# realpath: colcon --symlink-install tro ve cay nguon -> ../config/thong_so.yaml van dung. colcon build thuong (goi
# gui thay 07/11/2026): module o install/xe_mecanum/lib/pythonX/site-packages/xe_mecanum, file o share/xe_mecanum/config
_GOI = os.path.dirname(os.path.realpath(__file__))
_NGUON = os.path.join(_GOI, '..', 'config', 'thong_so.yaml')
_SHARE = os.path.join(_GOI, '..', '..', '..', '..', 'share', 'xe_mecanum', 'config', 'thong_so.yaml')
THONG_SO = _NGUON if os.path.isfile(_NGUON) or not os.path.isfile(_SHARE) else os.path.normpath(_SHARE)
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


def kich_thuoc_mica_tren(ts):
    """(doc_x, ngang_y) mm cua mica tren: mica duoi tru le 2 ben (kich_thuoc.md 20/10/2026)."""
    m, t = ts['mica'], ts['mica_tren']
    return (m['doc_x'] - 2 * t['le_doc_x'], m['ngang_y'] - 2 * t['le_ngang_y'])


def z_mica_tren(ts):
    """(mat duoi, mat tren) mm cua mica tren: mat tren cach mat tren mica duoi cao_tren_mica_duoi."""
    m, t = ts['mica'], ts['mica_tren']
    tren = m['z_duoi'] + m['day'] + t['cao_tren_mica_duoi']
    return (tren - t['day'], tren)


def goc_mica_tren(ts):
    """Goc link mica_tren trong base_link (mm) = tam MAT TREN mica tren (cho dat lidar)."""
    return (0.0, 0.0, z_mica_tren(ts)[1])


def tam_ong_dong(ts):
    """{so: (x, y)} mm tam 4 ong dong, danh so nhu banh (1 truoc-trai ... 4 sau-trai)."""
    doc, ngang = kich_thuoc_mica_tren(ts)
    c = ts['ong_dong']['cach_mep']
    return {so: (sx * (doc / 2 - c), sy * (ngang / 2 - c)) for so, (_, sx, sy) in BANH.items()}


def goc_lidar(ts):
    """Goc link lidar trong base_link (mm) = tam MAT DAY lidar, ngoi tren mat mica tren, giua theo y,
    mep truoc lidar trung mep truoc mica tren (user 20/10/2026)."""
    return (kich_thuoc_mica_tren(ts)[0] / 2 - ts['lidar']['doc_x'] / 2, 0.0, z_mica_tren(ts)[1])


def goc_mat_quet(ts):
    """Goc khung lidar_quet trong base_link (mm) = goc lidar nang len cao_mat_quet: tam mat phang quet, frame
    cua LaserScan (Gazebo va xe that)."""
    x, y, z = goc_lidar(ts)
    return (x, y, z + ts['lidar']['cao_mat_quet'])


def quet_lidar(ts):
    """Thong so quet RPLIDAR C1 theo don vi SI cho Gazebo gpu_lidar. goc_max = pi - 1 buoc: 500 tia chia deu 360 do,
    khong trung tia -pi / pi."""
    li = ts['lidar']
    n = int(li['diem_moi_vong'])
    return {'tan_so_hz': float(li['quet_hz']), 'so_diem': n, 'goc_min': -math.pi,
            'goc_max': math.pi - 2 * math.pi / n, 'tam_gan_m': li['tam_gan'] / 1000.0,
            'tam_xa_m': li['tam_xa'] / 1000.0, 'nhieu_m': li['nhieu'] / 1000.0}


def khe_ho(ts):
    """Khe ho (mm) giua cac khoi theo cach lap trong kich_thuoc.md - phai > 0 het.
    Motor dong tam banh (JGA25 truc o giua), hop so ap mat trong chan dung ke L.
    Ong dong tinh theo ban kinh ngoai luc giac (chieu nao cung du)."""
    b, m, mo, ke = ts['banh'], ts['mica'], ts['motor'], ts['ke_L']
    r = b['duong_kinh'] / 2
    r_ong = ts['ong_dong']['luc_giac'] / math.sqrt(3)
    doc, ngang = kich_thuoc_mica_tren(ts)
    x_ong, y_ong = tam_ong_dong(ts)[1]
    bg = ts['mica_tren']['bo_goc']
    return {
        'ke_cach_san': m['z_duoi'] - ke['chan_dung'],
        'motor_cach_san': r - mo['hop_so_dk'] / 2,
        'motor_cach_ke_ngang': m['z_duoi'] - ke['day'] - (r + mo['hop_so_dk'] / 2),
        'hai_motor_cach_nhau': 2 * (m['ngang_y'] / 2 - ke['day'] - mo['hop_so_dai'] - mo['than_dai']),
        'banh_cach_mica_y': ts['dau_motor_lo_ra'],
        # dau vit ong truoc nam tren mat mica tren canh lidar
        'ong_dong_cach_lidar_y': y_ong - r_ong - ts['lidar']['ngang_y'] / 2,
        # ong nam trong cung bo goc mica tren (tam cung lui vao bo_goc ca 2 chieu)
        'ong_dong_cach_mep_mica_tren': bg - math.hypot(x_ong - (doc / 2 - bg), y_ong - (ngang / 2 - bg)) - r_ong,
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
    li = ts['lidar']
    doc, ngang = kich_thuoc_mica_tren(ts)
    if li['doc_x'] > doc + 0.05 or li['ngang_y'] > ngang + 0.05:
        loi.append('lidar %.1f x %.1f lon hon mica tren %.1f x %.1f' % (li['doc_x'], li['ngang_y'], doc, ngang))
    if not (0 < li['de_cao'] < li['cao'] and li['dau_dk'] <= min(li['doc_x'], li['ngang_y'])):
        loi.append('lidar: can 0 < de_cao < cao va dau_dk <= canh de')
    if ts['mica_tren']['day'] >= ts['mica_tren']['cao_tren_mica_duoi']:
        loi.append('mica_tren: day phai nho hon cao_tren_mica_duoi (ong dong dai = hieu 2 so)')
    lb = ts['loai_banh']
    if not (len(lb) == 4 and set(lb) == {'A', 'B'} and lb[0] == lb[2] and lb[1] == lb[3]):
        loi.append('loai_banh phai dang [X, Y, X, Y] voi {X, Y} = {A, B} (banh 1 = 3, banh 2 = 4)')
    return loi


def khoi_luong_kg(ts):
    """(base_link, moi banh) kg; base_link + 4 banh = khoi_luong_g.xe_duoi (xe chua co tang tren)."""
    kl = ts['khoi_luong_g']
    return (kl['xe_duoi'] - 4 * kl['moi_banh']) / 1000.0, kl['moi_banh'] / 1000.0


def khoi_luong_tang_tren_kg(ts):
    """(link mica_tren = mica tren + 4 ong dong, link lidar) kg - cong them vao xe duoi (user 20/10/2026)."""
    kl = ts['khoi_luong_g']
    return (kl['mica_tren'] + 4 * kl['moi_ong_dong']) / 1000.0, kl['lidar'] / 1000.0


def tong_khoi_luong_kg(ts):
    return ts['khoi_luong_g']['xe_duoi'] / 1000.0 + sum(khoi_luong_tang_tren_kg(ts))


def ban_kinh_m(ts):
    return ts['banh']['duong_kinh'] / 2000.0


def l_cong_w_m(ts):
    """l_x + l_y (m): nua khoang cach truc truoc-sau + nua khoang cach tam banh trai-phai."""
    x, y, _ = tam_banh(ts, 1)
    return (x + y) / 1000.0


def phi_toi_da_rad_s(ts):
    """Toc do goc banh (rad/s) ung voi xung PWM = +-1, tuc cmd_vel / phi = +-1."""
    return float(ts['gioi_han']['phi_toi_da_rad_s'])


def xung_dan_duong(ts):
    """Xung lon nhat (0..1) node doi_xung gui khi Nav2 / teleop dieu khien xe."""
    return float(ts['gioi_han']['xung_dan_duong'])


def xung_phim(ts):
    """{mac_dinh, buoc, thap, cao} xung (0..1) khi lai bang phim trong app_xe."""
    return {k: float(v) for k, v in ts['gioi_han']['xung_phim'].items()}


def momen_ket_n_m(ts):
    """Mo-men truc banh (N.m) luc dung yen khi xung PWM = +-1: nut_xe gui momen_ket x xung vao Gazebo."""
    return float(ts['gioi_han']['momen_ket_n_m'])


def giam_chan_khop(ts):
    """He so giam chan khop banh (N.m.s/rad) = back-EMF cua motor DC: momen_ket / phi_toi_da."""
    return momen_ket_n_m(ts) / phi_toi_da_rad_s(ts)
