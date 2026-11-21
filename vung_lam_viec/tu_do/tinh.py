"""
Vung lam viec TU DO (user chot 04/10/2026: khong san, khong vat can, giong CT3) cua 2 canh tay:
    canhtay_kit_v2 (goi canhtay_kit, canhtay_kit_v2/ws)  -  canhtay_nhom7 (canhtay_nhom7/ros2)
Toi duoc = joint_1..4 trong gioi han URDF, joint_5 = joint_6 = 0 (ket_noi_tu_xa/README.md dan gui 0);
diem = goc link 'tcp' (= poses[0] PosePublisher). Gazebo khong kiem va cham giua cac khau nen o day
cung khong.

Cach tinh (khong lay mau mu): truc joint_1 THANG DUNG QUA GOC (kiem trong code) -> quay joint_1 chi
doi goc phuong vi. Quet luoi joint_2..4 (BUOC) voi joint_1 = 0 -> moi tu the cho (r, z, phi0); tu the
do quet het cung phi0 + [lo1, hi1]. Danh dau cung bang mang hieu (+1 dau cung, -1 cuoi cung) tren luoi
tru (r, z, phi) roi cumsum theo phi -> chiem cho CHINH XAC theo phi. Lap lo <= 2 o trong mat (r, z) do
luoi goc (binary_closing). Cuoi cung lay mau sang luoi Descartes O_XYZ.

CHAY: unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
      source /opt/ros/jazzy/setup.bash
      source ~/learnspaces/robot/canhtay_kit_v2/ws/install/setup.bash
      source ~/learnspaces/robot/canhtay_nhom7/ros2/install/setup.bash
      python3 ~/learnspaces/robot/vung_lam_viec/tu_do/tinh.py
  -> vung_lam_viec/tu_do/du_lieu/canhtay_kit_v2.npz, canhtay_nhom7.npz
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

THU_MUC = os.path.dirname(os.path.abspath(__file__))
DL = os.path.join(THU_MUC, 'du_lieu')
CANH_TAY = [('canhtay_kit_v2', 'canhtay_kit'), ('canhtay_nhom7', 'canhtay_nhom7')]
BUOC = math.radians(1.0)          # luoi goc joint_2..4
O_RZ = 0.003                      # m - o luoi mat (r, z)
SO_PHI = 720                      # 0.5 do / o
O_XYZ = 0.004                     # m - luoi Descartes luu ra npz
KHOP_QUET = ('joint_1', 'joint_2', 'joint_3', 'joint_4')


def urdf_cua(goi):
    import xacro
    from ament_index_python.packages import get_package_share_directory
    return xacro.process_file(os.path.join(get_package_share_directory(goi), 'urdf', 'canhtay.urdf.xacro'),
                              mappings={'use_gazebo': 'true'}).toxml()


def _so(s, md='0 0 0'):
    return np.array([float(x) for x in (s or md).split()])


def _R_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def doc_chuoi(urdf_xml, den='tcp'):
    """Chuoi joint tu goc cay toi link `den`, theo thu tu goc -> ngon."""
    cua_con = {}
    for j in ET.fromstring(urdf_xml).findall('joint'):
        o, a, gh = j.find('origin'), j.find('axis'), j.find('limit')
        cua_con[j.find('child').get('link')] = dict(
            ten=j.get('name'), loai=j.get('type'), cha=j.find('parent').get('link'),
            xyz=_so(None if o is None else o.get('xyz')), rpy=_so(None if o is None else o.get('rpy')),
            truc=_so(None if a is None else a.get('xyz'), '1 0 0'),
            lo=None if gh is None else float(gh.get('lower', '0')),
            hi=None if gh is None else float(gh.get('upper', '0')))
    chuoi, link = [], den
    while link in cua_con:
        chuoi.append(cua_con[link])
        link = cua_con[link]['cha']
    return chuoi[::-1]


def _rod_lo(k, g):
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3)[None] + np.sin(g)[:, None, None] * K[None] + (1 - np.cos(g))[:, None, None] * (K @ K)[None]


def fk_tcp(chuoi, q):
    """Diem cuoi (N, 3) m cua N tu the; q = {ten_joint: (N,) rad}, khop thieu = 0."""
    N = len(next(iter(q.values())))
    R = np.broadcast_to(np.eye(3), (N, 3, 3)).copy()
    p = np.zeros((N, 3))
    for j in chuoi:
        p = p + R @ j['xyz']
        R = R @ _R_rpy(*j['rpy'])
        if j['loai'] in ('revolute', 'continuous') and j['ten'] in q:
            R = R @ _rod_lo(j['truc'], np.asarray(q[j['ten']], float))
    return p


def _kiem_truc_j1(chuoi):
    R, p = np.eye(3), np.zeros(3)
    for j in chuoi:
        p = p + R @ j['xyz']
        R = R @ _R_rpy(*j['rpy'])
        if j['ten'] == 'joint_1':
            truc = R @ (j['truc'] / np.linalg.norm(j['truc']))
            if not (np.allclose(truc, [0, 0, 1], atol=1e-9) and np.allclose(p[:2], 0, atol=1e-9)):
                raise SystemExit('truc joint_1 khong thang dung qua goc - cach tinh toa do tru khong dung')
            return
    raise SystemExit('khong thay joint_1')


def tinh_vung(chuoi):
    from scipy import ndimage
    _kiem_truc_j1(chuoi)
    gh = {j['ten']: (j['lo'], j['hi']) for j in chuoi if j['ten'] in KHOP_QUET}
    luoi = [np.arange(gh[t][0], gh[t][1] + 1e-12, BUOC) for t in KHOP_QUET[1:]]
    for k, t in enumerate(KHOP_QUET[1:]):                    # luon gom ca 2 dau gioi han
        if luoi[k][-1] < gh[t][1] - 1e-12:
            luoi[k] = np.append(luoi[k], gh[t][1])
    G = np.stack(np.meshgrid(*luoi, indexing='ij'), -1).reshape(-1, 3)
    P = np.vstack([fk_tcp(chuoi, {'joint_2': G[a:a + 200000, 0], 'joint_3': G[a:a + 200000, 1],
                                  'joint_4': G[a:a + 200000, 2]}) for a in range(0, len(G), 200000)])
    r, z, phi0 = np.hypot(P[:, 0], P[:, 1]), P[:, 2], np.arctan2(P[:, 1], P[:, 0])
    z0 = z.min() - 2 * O_RZ
    ir = np.floor(r / O_RZ).astype(int)
    iz = np.floor((z - z0) / O_RZ).astype(int)
    nr, nz = ir.max() + 3, iz.max() + 3
    lo1, hi1 = gh['joint_1']
    if hi1 - lo1 >= 2 * math.pi:
        raise SystemExit('joint_1 quay >= 360 do - chua ho tro')
    dphi = 2 * math.pi / SO_PHI
    a = np.floor((phi0 + lo1 + math.pi) / dphi).astype(int)          # o dau cung (co the < 0 / >= SO_PHI)
    b = np.ceil((phi0 + hi1 + math.pi) / dphi).astype(int)           # o cuoi cung (khong gom)
    D = np.zeros((nr, nz, 3 * SO_PHI + 1), np.int32)                 # 3 vong de khong phai cat cung
    np.add.at(D, (ir, iz, a + SO_PHI), 1)
    np.add.at(D, (ir, iz, b + SO_PHI), -1)
    C = np.cumsum(D, axis=2, dtype=np.int32)[..., :-1] > 0
    del D
    tru = C[..., :SO_PHI] | C[..., SO_PHI:2 * SO_PHI] | C[..., 2 * SO_PHI:]   # gap ve 1 vong
    del C
    # dem 0 quanh (r, z) truoc khi dong: binary_closing coi ngoai mang = 0 nen se AN MAT o sat bien
    # (r = 0 la truc khop 1) - dem roi cat lai thi chi lap lo, khong an gi
    dem = 2 * 2
    tru = ndimage.binary_closing(np.pad(tru, ((dem, dem), (dem, dem), (0, 0))),
                                 structure=np.ones((3, 3, 1), bool), iterations=2)[dem:-dem, dem:-dem]
    rmax = (nr + 1) * O_RZ
    x = np.arange(-rmax, rmax + O_XYZ, O_XYZ)
    zz = np.arange(z0, z0 + nz * O_RZ, O_XYZ)
    X, Y, Z = np.meshgrid(x + O_XYZ / 2, x + O_XYZ / 2, zz + O_XYZ / 2, indexing='ij')
    jr = np.floor(np.hypot(X, Y) / O_RZ).astype(int)
    jz = np.floor((Z - z0) / O_RZ).astype(int)
    jp = np.floor((np.arctan2(Y, X) + math.pi) / dphi).astype(int) % SO_PHI
    trong = (jr < nr) & (jz >= 0) & (jz < nz)
    o = np.zeros(X.shape, bool)
    o[trong] = tru[jr[trong], jz[trong], jp[trong]]
    q0 = {t: np.zeros(1) for t in KHOP_QUET}
    return dict(o=o, goc=np.array([x[0], x[0], zz[0]]), buoc=O_XYZ,
                gioi_han={t: gh[t] for t in KHOP_QUET}, tcp_base=fk_tcp(chuoi, q0)[0], so_tu_the=len(G))


def luu(ten, goi, v, duong):
    np.savez_compressed(duong, o=np.packbits(v['o']), hinh=np.array(v['o'].shape), goc=v['goc'],
                        buoc=v['buoc'], tcp_base=v['tcp_base'], so_tu_the=v['so_tu_the'], ten=ten, goi=goi,
                        gioi_han=np.array([v['gioi_han'][t] for t in KHOP_QUET]))


def doc(duong):
    d = np.load(duong)
    hinh = tuple(int(x) for x in d['hinh'])
    return dict(o=np.unpackbits(d['o'])[:np.prod(hinh)].reshape(hinh).astype(bool), goc=d['goc'],
                buoc=float(d['buoc']), tcp_base=d['tcp_base'], so_tu_the=int(d['so_tu_the']),
                ten=str(d['ten']), goi=str(d['goi']),
                gioi_han=dict(zip(KHOP_QUET, map(tuple, d['gioi_han']))))


def main():
    import time
    os.makedirs(DL, exist_ok=True)
    for ten, goi in CANH_TAY:
        t = time.time()
        v = tinh_vung(doc_chuoi(urdf_cua(goi)))
        luu(ten, goi, v, os.path.join(DL, ten + '.npz'))
        idx = np.argwhere(v['o'])
        P = v['goc'] + (idx + 0.5) * v['buoc']
        print('%s: %d tu the, %d o %.0f mm, x %.0f..%.0f y %.0f..%.0f z %.0f..%.0f mm, %.1f s'
              % (ten, v['so_tu_the'], len(idx), v['buoc'] * 1000, *(1000 * np.ravel(
                  [[P[:, k].min(), P[:, k].max()] for k in range(3)])), time.time() - t))


if __name__ == '__main__':
    main()
