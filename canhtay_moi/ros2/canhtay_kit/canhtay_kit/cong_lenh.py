"""
CONG LENH - loc moi lenh khop truoc khi toi arm_controller trong Gazebo.

    ros2 run <goi> cong_lenh          (gazebo.launch.py tu chay)

Moi nguoi van gui vao /arm_controller/joint_trajectory nhu cu (bang_khop, ros2 topic pub, may
ban qua Tailscale). arm_controller KHONG nghe topic do nua: gazebo.launch.py doi ten dau vao
cua no thanh TOPIC_RA (dau '_' = topic an, `ros2 topic list` khong hien). Node nay dung giua,
voi moi lenh:

  1. Kep goc vao [lower, upper] cua URDF - vuot gioi han thi khop chi toi DUNG gioi han.
  2. Quet quang duong (noi suy thang trong khong gian khop - cach JTC chay lenh 1 diem) xem
     link nao cham mat thot / san (doc tu worlds/ban_ve.sdf). Cham thi CAT lenh tai cho moi
     link con cach mat >= BIEN_SAN: tay dung ngay tren san, khong di het gia tri. Dang o sat
     san ma dich an toan thi cho di HET - lenh keo tay ve khong bao gio bi chan.
     Dang ti san ma lenh chi ep xuong them -> BO lenh, tay dung yen (khong lun dan: san
     tuyet doi BIEN_SAN - DUNG_SAI_SAN). Chi nghe lenh khi da noi toi arm_controller.
  3. Lenh sai ten khop / khong co diem -> chuyen NGUYEN XI (controller tu xu nhu truoc).
     Lenh co NaN/inf -> BO (gui toi Gazebo la no tung khop).
  Loi bat ky o buoc 2 -> van gui lenh DA KEP (buoc 1): cong hong khong duoc lam tay "ket".

Vi sao (tai hien 27/09/2026, Jazzy: DART 6.13.2, bo giai Dantzig mac dinh):
  - Khop NAM TREN gioi han vi tri thi DART bo lenh servo; trong luc de khop dinh luon o do,
    moi lenh sau khong nhuc nhich (khop 4 nhom7 len +90 do roi ket; khop 2, 3, 5 cung vay).
    Kep lui vao trong 1e-3 rad KHONG du: tay nang di dong van vot qua dich 0.06 do. Chong:
    gazebo.launch.py spawn vao Gazebo URDF NOI RONG gioi han BIEN_VAT_LY (noi_rong_gioi_han),
    con lenh bi kep o gioi han THAT -> khop khong bao gio cham chan vat ly cua DART.
  - Mesh link dam xuong thot/san lam Dantzig abort (dLCP::transfer_i_from_C_to_N -> abort,
    exit 134, Gazebo tat). Chong 2 lop: node nay chan truoc khi cham; world dung bo giai PGS
    (khong abort) phong khi van cham - vd ai goi action follow_joint_trajectory (khong qua cong).

Mo hinh va cham: dinh VO LOI mesh collision cua moi link sau khop quay + vat can static trong
world. Khoang ho tinh ra -0.7 .. +0.0 mm o dung nhung tu the Gazebo that dung vi cham san
(test_cong_lenh.py ghim lai).

BAN SAO Y HET: canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py va
canhtay_moi/ros2/canhtay_kit/canhtay_kit/cong_lenh.py (ca kiem_cong_lenh.py). Sua ben nay thi
chep sang ben kia - test_cong_lenh.py::test_hai_ban_sao_y_het cua canhtay_nhom7 chan lech.
"""
import copy
import math
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

GOI = __name__.split('.')[0]          # canhtay_nhom7 / canhtay_kit - cung mot file cho ca hai
TOPIC_VAO = '/arm_controller/joint_trajectory'
TOPIC_RA = '/arm_controller/_lenh_da_loc'
KHUNG_GAZEBO = 'base_link'            # frame_id cua joint_state_broadcaster - bo ke la tren LAN
BIEN_VAT_LY = math.radians(5.0)       # Gazebo cho khop qua gioi han URDF toi chung nay
BIEN_SAN = 0.002                      # m - tay dung cach mat thot/san chung nay
DUNG_SAI_SAN = 0.0005                 # m - dang sat san: xuong toi BIEN_SAN - DUNG_SAI_SAN, khong hon
BUOC_KIEM = math.radians(1.0)         # buoc quet quang duong (khop di xa nhat moi buoc)


def _so(chuoi, mac_dinh='0 0 0'):
    return np.array([float(x) for x in (chuoi or mac_dinh).split()])


def R_rpy(rpy):
    """R = Rz(yaw).Ry(pitch).Rx(roll) - chuan URDF."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rodrigues(truc, goc):
    k = np.asarray(truc, dtype=float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(goc) * K + (1 - math.cos(goc)) * K @ K


def doc_urdf(goi=GOI):
    """URDF GOC (xacro da khai trien, use_gazebo=false) cua goi."""
    import xacro
    from ament_index_python.packages import get_package_share_directory
    return xacro.process_file(os.path.join(get_package_share_directory(goi), 'urdf',
                                           'canhtay.urdf.xacro')).toxml()


def doc_chuoi(urdf_xml):
    """{ten_link_con: dict(ten, loai, cha, xyz, rpy, truc, lo, hi)} - moi joint cua URDF."""
    ra = {}
    for j in ET.fromstring(urdf_xml).findall('joint'):
        o, a, gh = j.find('origin'), j.find('axis'), j.find('limit')
        ra[j.find('child').get('link')] = dict(
            ten=j.get('name'), loai=j.get('type'), cha=j.find('parent').get('link'),
            xyz=_so(None if o is None else o.get('xyz')),
            rpy=_so(None if o is None else o.get('rpy')),
            truc=_so(None if a is None else a.get('xyz'), '1 0 0'),
            lo=None if gh is None else float(gh.get('lower', '0')),
            hi=None if gh is None else float(gh.get('upper', '0')))
    return ra


def khung(chuoi, q):
    """{ten_link: (R 3x3, p 3)} trong he the gioi. q = {ten_joint: rad}, khop thieu = 0."""
    T = {}

    def lay(link):
        if link not in T:
            j = chuoi.get(link)
            if j is None:                                    # goc cay ('world')
                T[link] = (np.eye(3), np.zeros(3))
            else:
                R, p = lay(j['cha'])
                R2 = R @ R_rpy(j['rpy'])
                if j['loai'] in ('revolute', 'continuous'):
                    R2 = R2 @ rodrigues(j['truc'], q.get(j['ten'], 0.0))
                T[link] = (R2, p + R @ j['xyz'])
        return T[link]

    for link in chuoi:
        lay(link)
    return T


def doc_stl(duong):
    """STL nhi phan -> (n, 3) dinh, don vi GOC cua file (mesh CAD la mm)."""
    with open(duong, 'rb') as f:
        raw = f.read()
    n = struct.unpack('<I', raw[80:84])[0]
    if len(raw) != 84 + 50 * n:
        raise ValueError('%s khong phai STL nhi phan' % duong)
    v = np.frombuffer(raw, dtype=np.uint8, count=50 * n, offset=84).reshape(n, 50)[:, 12:48].copy()
    return v.view('<f4').reshape(n * 3, 3).astype(float)


def dinh_vo_loi(P):
    """Dinh vo loi: it hon mesh ~100 lan. Diem thap nhat (mat phang) van y het mesh goc."""
    from scipy.spatial import ConvexHull
    return P[ConvexHull(P).vertices]


def doc_vat_can(sdf_duong):
    """[('mat', z) | ('tru', cx, cy, z_tren, r)] - collision cua moi model static trong world.

    Chi hieu mat phang NAM NGANG va tru DUNG (du cho ban_ve.sdf). Gap hinh khac thi bao loi chu
    khong bo qua im lang - bo qua la cong lenh thung ma khong ai biet.
    """
    world = ET.parse(sdf_duong).getroot().find('world')
    ra = []
    for m in world.findall('model'):
        if (m.findtext('static') or '').strip() != 'true':
            continue
        for l in m.findall('link'):
            for c in l.findall('collision'):
                tu_the = [_so(e.findtext('pose'), '0 0 0 0 0 0') for e in (m, l, c)]
                if any(np.abs(t[3:]).max() > 1e-9 for t in tu_the):
                    raise ValueError('vat can %s bi xoay - chua ho tro' % m.get('name'))
                x, y, z = sum(t[:3] for t in tu_the)
                g = c.find('geometry')
                if g.find('plane') is not None:
                    if not np.allclose(_so(g.find('plane').findtext('normal')), [0, 0, 1]):
                        raise ValueError('mat phang %s khong nam ngang' % m.get('name'))
                    ra.append(('mat', float(z)))
                elif g.find('cylinder') is not None:
                    tru = g.find('cylinder')
                    ra.append(('tru', float(x), float(y),
                               float(z) + float(tru.findtext('length')) / 2,
                               float(tru.findtext('radius'))))
                else:
                    raise ValueError('vat can %s: hinh %s chua ho tro'
                                     % (m.get('name'), [e.tag for e in g]))
    return ra


def khoang_ho(W, vat_can):
    """Khoang cach NHO NHAT (m) tu cac diem W (n, 3) toi vat can; am = da lun vao."""
    d = math.inf
    for v in vat_can:
        if v[0] == 'mat':
            d = min(d, float((W[:, 2] - v[1]).min()))
            continue
        _, cx, cy, z_tren, r = v
        dr = np.hypot(W[:, 0] - cx, W[:, 1] - cy) - r        # > 0: ngoai mep tru
        dz = W[:, 2] - z_tren                                  # > 0: tren mat tru
        tren_hoac_trong = np.where(dz >= 0, dz, np.maximum(dz, dr))
        ngoai = np.where(dz <= 0, dr, np.hypot(dr, dz))
        d = min(d, float(np.where(dr <= 0, tren_hoac_trong, ngoai).min()))
    return d


class MoHinh:
    """Chuoi khop + gioi han + dinh vo loi moi link + vat can: du de kep lenh va do khoang ho."""

    def __init__(self, urdf_xml, thu_muc_mesh, sdf_duong):
        self.chuoi = doc_chuoi(urdf_xml)
        # khop dieu khien = revolute co tam > 0 (tcp_joint 0..0 chi de Gazebo khong lump link tcp)
        self.gioi_han = {j['ten']: (j['lo'], j['hi']) for j in self.chuoi.values()
                         if j['loai'] == 'revolute' and j['hi'] > j['lo']}
        self.vat_can = doc_vat_can(sdf_duong)
        self.dinh = {}              # chi link co mesh va nam SAU mot khop quay (base_link dung yen)
        for l in ET.fromstring(urdf_xml).findall('link'):
            mesh = l.find('collision/geometry/mesh')
            if mesh is None or not self._sau_khop_quay(l.get('name')):
                continue
            P = doc_stl(os.path.join(thu_muc_mesh, os.path.basename(mesh.get('filename'))))
            self.dinh[l.get('name')] = dinh_vo_loi(P * _so(mesh.get('scale'), '1 1 1'))

    @classmethod
    def tu_goi(cls, goi=GOI):
        from ament_index_python.packages import get_package_share_directory
        d = get_package_share_directory(goi)
        return cls(doc_urdf(goi), os.path.join(d, 'meshes'), os.path.join(d, 'worlds', 'ban_ve.sdf'))

    def _sau_khop_quay(self, link):
        while link in self.chuoi:
            if self.chuoi[link]['ten'] in self.gioi_han:
                return True
            link = self.chuoi[link]['cha']
        return False

    def kep(self, ten, goc):
        lo, hi = self.gioi_han[ten]
        return min(max(float(goc), lo), hi)

    def khoang_ho(self, q):
        """q {ten_joint: rad} -> khoang ho nho nhat (m) cua moi link toi thot/san."""
        T = khung(self.chuoi, q)
        return khoang_ho(np.vstack([P @ T[l][0].T + T[l][1] for l, P in self.dinh.items()]),
                         self.vat_can)

    def phan_an_toan(self, ten, q_dau, q_cuoi):
        """Phan s thuoc [0, 1] cua doan thang q_dau -> q_cuoi (khong gian khop) duoc di.

        - Dang xa san (khoang ho dau >= BIEN_SAN + DUNG_SAI_SAN): di toi khi moi link con cach
          mat BIEN_SAN.
        - Dang sat san (vua bi cat lan truoc, hay bi day vao): dich AN TOAN (>= BIEN_SAN) thi
          cho di HET - lenh keo tay ra khoi san LUON chay, khong bao gio ket; duong thang co set
          qua mat thi bo giai PGS lo. Dich van duoi san thi chi cho nhac len / truot ngang,
          khong xuong duoi min(khoang ho dau, BIEN_SAN - DUNG_SAI_SAN) - san TUYET DOI: gui lai
          lenh dam san bao nhieu lan cung khong lun dan (tru theo khoang ho dau thi moi lan lun
          them DUNG_SAI_SAN, 30 lan la 12.5 mm vao thot - bat duoc 27/09/2026).
        Quet tung BUOC_KIEM roi chia doi 12 lan o doan dau tien thung nguong.
        """
        a, b = np.asarray(q_dau, dtype=float), np.asarray(q_cuoi, dtype=float)

        def ho(s):
            return self.khoang_ho(dict(zip(ten, a + s * (b - a))))

        ho_dau = ho(0.0)
        if ho_dau >= BIEN_SAN + DUNG_SAI_SAN:
            nguong = BIEN_SAN
        elif ho(1.0) >= BIEN_SAN:
            return 1.0
        else:
            nguong = min(ho_dau, BIEN_SAN - DUNG_SAI_SAN)
        n = max(1, int(math.ceil(float(np.abs(b - a).max()) / BUOC_KIEM)))
        s_ok = 0.0
        for i in range(1, n + 1):
            s = i / n
            if ho(s) < nguong:
                lo, hi = s_ok, s
                for _ in range(12):
                    giua = (lo + hi) / 2
                    lo, hi = (giua, hi) if ho(giua) >= nguong else (lo, giua)
                return lo
            s_ok = s
        return 1.0


def _giay(d):
    return d.sec + d.nanosec * 1e-9


def _thoi_luong(giay):
    ns = int(round(giay * 1e9))
    return Duration(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def loc_lenh(mo_hinh, msg, q_hien):
    """(lenh gui tiep | None, [ghi chu]). q_hien = {ten: rad} Gazebo dang o (/joint_states).

    None = bo lenh (co NaN/inf, hoac tay dang ti san ma lenh chi ep xuong them - tay dung yen).
    Ba buoc: xem docstring module. Lenh goc KHONG bi sua.
    """
    ten = list(msg.joint_names)
    if sorted(ten) != sorted(mo_hinh.gioi_han) or not msg.points or \
            any(len(d.positions) != len(ten) for d in msg.points):
        return msg, ['chuyen nguyen xi: ten %s, %d diem - de controller tu xu' % (ten, len(msg.points))]
    if not all(math.isfinite(g) for d in msg.points for g in d.positions):
        return None, ['BO lenh co NaN/inf: %s' % [list(d.positions) for d in msg.points]]
    ra, ghi = copy.deepcopy(msg), []
    for d in ra.points:
        kep = [mo_hinh.kep(t, g) for t, g in zip(ten, d.positions)]
        ghi += ['%s: %.2f do ngoai gioi han -> kep ve %.2f do' % (t, math.degrees(g), math.degrees(k))
                for t, g, k in zip(ten, d.positions, kep) if abs(g - k) > 1e-12]
        d.positions = kep
    try:
        q_truoc, t_truoc = np.array([q_hien.get(t, 0.0) for t in ten]), 0.0
        for k, d in enumerate(ra.points):
            q, t = np.array(d.positions), _giay(d.time_from_start)
            s = mo_hinh.phan_an_toan(ten, q_truoc, q)
            if s <= 0.0:
                # Dang ti san ma lenh chi ep xuong: BO diem nay, JTC giu dich cu. Gui 'dung tai cho'
                # la ra lenh toi goc DO DUOC (da vong vi trong luc ~0.006 do) -> moi lan gui lai
                # tut them ~0.01 mm (do tren Gazebo 27/09/2026).
                ra.points = ra.points[:k]
                ghi.append('cham thot/san: khong di them duoc tu diem %d - giu lenh truoc' % k)
                if not ra.points:
                    return None, ghi
                ra.points[-1].velocities, ra.points[-1].accelerations, ra.points[-1].effort = [], [], []
                break
            if s < 1.0:
                q_dung = q_truoc + s * (q - q_truoc)
                d.positions = [float(x) for x in q_dung]
                d.velocities, d.accelerations, d.effort = [], [], []
                d.time_from_start = _thoi_luong(t_truoc + s * (t - t_truoc))
                ra.points = ra.points[:k + 1]
                ghi.append('cham thot/san: dung o %s do (%.0f%% quang duong toi diem %d)'
                           % ([round(math.degrees(x), 2) for x in q_dung], 100 * s, k))
                break
            q_truoc, t_truoc = q, t
    except Exception as e:           # cong hong van cho lenh DA KEP di qua - khong de tay ket
        ghi.append('LOI kiem san (%r) - chi kep gioi han, KHONG chan san' % e)
    return ra, ghi


def noi_rong_gioi_han(urdf_xml, bien=BIEN_VAT_LY):
    """URDF cho RIENG model spawn vao Gazebo: moi khop quay co tam > 0 noi rong `bien` moi dau.

    robot_state_publisher / ros2_control / cong lenh van dung URDF GOC. Lenh bi kep o gioi han
    goc nen khop khong bao gio cham chan vat ly cua DART (cham la DART bo lenh servo, trong luc
    de khop dinh luon - xem docstring module).
    """
    goc = ET.fromstring(urdf_xml)
    for j in goc.findall('joint'):
        gh = j.find('limit')
        if j.get('type') != 'revolute' or gh is None:
            continue
        lo, hi = float(gh.get('lower')), float(gh.get('upper'))
        if hi > lo:
            gh.set('lower', repr(lo - bien))
            gh.set('upper', repr(hi + bien))
    return ET.tostring(goc, encoding='unicode')


class CongLenh(Node):
    def __init__(self, mo_hinh, **kw):
        super().__init__('cong_lenh', **kw)
        self.mo_hinh, self.q_hien, self.sub = mo_hinh, {}, None
        self.pub = self.create_publisher(JointTrajectory, TOPIC_RA, 10)
        self.create_subscription(JointState, '/joint_states', self._q, 10)
        # Chi nghe TOPIC_VAO khi pub da NOI toi arm_controller: cong vua bat ma nhan lenh ngay thi
        # ban chuyen tiep roi mat vi DDS chua noi xong (mat lenh dau 1/8 lan, do 27/09/2026). Nguoi
        # gui (ros2 topic pub --once, kiem_*) tu doi toi khi co subscriber. Dong ho STEADY: /clock
        # (sim) co luc khong ve - timer theo sim time se khong bao gio chay, cong ket.
        self.cho_noi = self.create_timer(0.1, self._doi_controller,
                                         clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
        self.get_logger().info('%s -> %s | %d khop, kiem %d link, vat can %s | doi arm_controller...'
                               % (TOPIC_VAO, TOPIC_RA, len(mo_hinh.gioi_han),
                                  len(mo_hinh.dinh), mo_hinh.vat_can))

    def _doi_controller(self):
        if self.sub is None and self.pub.get_subscription_count() > 0:
            self.cho_noi.cancel()
            self.sub = self.create_subscription(JointTrajectory, TOPIC_VAO, self._lenh, 10)
            self.get_logger().info('da noi arm_controller - nhan lenh o %s' % TOPIC_VAO)

    def _q(self, msg):
        if msg.header.frame_id == KHUNG_GAZEBO:
            self.q_hien.update(zip(msg.name, msg.position))

    def _lenh(self, msg):
        ra, ghi = loc_lenh(self.mo_hinh, msg, self.q_hien)
        for g in ghi:
            self.get_logger().warn(g)
        if ra is not None:
            self.pub.publish(ra)


def main():
    rclpy.init()
    node = CongLenh(MoHinh.tu_goi())
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
