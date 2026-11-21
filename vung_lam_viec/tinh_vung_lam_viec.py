"""
CU (29/09/2026, con san) - cong_lenh nhom7 da bo san 04/10/2026 nen script nay KHONG chay duoc nua. Dung vung_lam_viec/tu_do/.

Vung lam viec (cac diem diem cuoi TOI DUOC) cua 2 canh tay dang chay trong Gazebo:
    canhtay_moi   (goi canhtay_kit,   ROS_DOMAIN_ID=1)
    canhtay_nhom7 (goi canhtay_nhom7, ROS_DOMAIN_ID=2)

CHI DOC: URDF / mesh / world lay tu thu muc install ma 2 canh tay dang chay, va dung LAI chinh
lop MoHinh cua node cong_lenh (cong kep gioi han + chan cham thot/san) - nen "toi duoc" o day
dung nghia voi Gazebo that:
  - goc joint_1..joint_4 trong gioi han URDF (cong kep lenh vao day), joint_5 = joint_6 = 0
    (ca hai goi deu dan ban be gui 0 cho 2 khop nay);
  - moi link cach mat thot / san >= BIEN_SAN (2 mm) - duoi muc do cong CAT lenh;
  - diem cuoi = goc link 'tcp' = dung cai PosePublisher phat (poses[0] / /tcp_pose).
Gazebo KHONG kiem va cham giua cac khau voi nhau -> cot `j4_trong_tam_cad` cua nhom7 danh dau tu the
co joint_4 trong tam khong va cham quet tren MO HINH CAD (khong phai so do tren tay that).

Quet luoi 5 do tren 4 khop (~1.4-1.9 trieu tu the). Tinh theo LO bang nhan ma tran, roi DOI
CHIEU tung so voi MoHinh.khoang_ho + cong_lenh.khung goc tren tu the ngau nhien (in ra).

CHAY (chi doc, khong dung phien Gazebo nao). canhtay_kit lay tu install source SAU CUNG - 29/09/2026
dung ban ws_thu user chay o domain 78 (he truc link xoay; dong hoc phai trung ban repo - xem
muc trung_ban_repo trong <canh_tay>_tom_tat.json):
    unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
    source /opt/ros/jazzy/setup.bash
    source ~/learnspaces/robot/canhtay_nhom7/ros2/install/setup.bash
    source /tmp/claude-1000/-home-ncd-learnspaces-robot-canhtay-moi/17772b70-a529-47d9-b623-60fd38fa5f63/scratchpad/ws_thu/install/setup.bash
    python3 ~/learnspaces/robot/vung_lam_viec/tinh_vung_lam_viec.py
  -> vung_lam_viec/du_lieu/<canh_tay>_diem.csv, _tom_tat.json, _toan_bo.npz
"""
import csv
import importlib
import json
import math
import os
import sys
import time

import numpy as np

THU_MUC = os.path.dirname(os.path.abspath(__file__))
RA = os.path.join(THU_MUC, 'du_lieu')
BUOC = math.radians(5.0)          # buoc luoi goc khop
O_LUOI = 0.010                    # m - o vuong 10 mm: moi o giu 1 tu the dai dien
KHOP = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
CANH_TAY = [('canhtay_moi', 'canhtay_kit', 1), ('canhtay_nhom7', 'canhtay_nhom7', 2)]
KIT_REPO = os.path.join(os.path.dirname(THU_MUC), 'canhtay_moi', 'ros2', 'canhtay_kit')  # ban domain 1
# nhom7: quet va cham tren MO HINH CAD, buoc 10 do (canhtay_nhom7/goi_gui_ban/gazebo_ros2/topic/
# GOC_KHOP.md) - joint_4 chi -60..+10 do thi holder motor 5 khong dam cang chu U. Khong phai so do
# tren tay that. Gazebo khong kiem va cham giua cac khau nen van cho +-90.
J4_TAM_CAD_NHOM7 = (-60.0, 10.0)


def mo_canh_tay(goi):
    import xacro
    from ament_index_python.packages import get_package_share_directory
    d = get_package_share_directory(goi)
    cl = importlib.import_module(goi + '.cong_lenh')
    xml = xacro.process_file(os.path.join(d, 'urdf', 'canhtay.urdf.xacro'),
                             mappings={'use_gazebo': 'true'}).toxml()
    mh = cl.MoHinh(xml, os.path.join(d, 'meshes'), os.path.join(d, 'worlds', 'ban_ve.sdf'))
    return cl, mh, d


def mo_hinh_tu_nguon(cl, thu_muc_goi, goi):
    """MoHinh doc THANG thu muc nguon cua goi, khong qua ament index: $(find goi) trong xacro thay
    bang thu_muc_goi - de doc ban repo trong luc ament index dang tro toi ban ws_thu."""
    import xacro
    with open(os.path.join(thu_muc_goi, 'urdf', 'canhtay.urdf.xacro')) as f:
        doc = xacro.parse(f.read().replace('$(find %s)' % goi, thu_muc_goi))
    xacro.process_doc(doc, mappings={'use_gazebo': 'true'})
    return cl.MoHinh(doc.toxml(), os.path.join(thu_muc_goi, 'meshes'),
                     os.path.join(thu_muc_goi, 'worlds', 'ban_ve.sdf'))


def so_ban_repo(cl, mh, mh_repo, n=300, seed=5):
    """(tcp lech max, khoang ho lech max) m giua 2 MoHinh tren n tu the ngau nhien (khop 1..4)."""
    rng = np.random.default_rng(seed)
    lt = lh = 0.0
    for _ in range(n):
        q = {k: float(rng.uniform(*mh.gioi_han[k])) for k in KHOP}
        lt = max(lt, float(np.abs(cl.khung(mh.chuoi, q)['tcp'][1]
                                  - cl.khung(mh_repo.chuoi, q)['tcp'][1]).max()))
        lh = max(lh, abs(mh.khoang_ho(q) - mh_repo.khoang_ho(q)))
    return lt, lh


def van_tay(share, *them):
    """sha1 (12 ky tu) cua urdf/*.xacro, meshes/*.stl, worlds/*.sdf trong share + cac file them -
    doi khi goi bi build lai (29/09/2026 phien Claude khac dang sua cong lenh ban ws_thu)."""
    import hashlib
    h = hashlib.sha1()
    tep = [os.path.join(share, d, f) for d, duoi in (('urdf', '.xacro'), ('meshes', '.stl'), ('worlds', '.sdf'))
           for f in sorted(os.listdir(os.path.join(share, d))) if f.endswith(duoi)]
    for duong in tep + list(them):
        h.update(os.path.basename(duong).encode())
        with open(duong, 'rb') as f:
            h.update(f.read())
    return h.hexdigest()[:12]


def rodrigues_lo(truc, goc):
    """(Q,3,3) phep quay quanh truc (3,) goc (Q,)."""
    k = np.asarray(truc, float) / np.linalg.norm(truc)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    s, c = np.sin(goc)[:, None, None], np.cos(goc)[:, None, None]
    return np.eye(3)[None] + s * K[None] + (1 - c) * (K @ K)[None]


def khung_lo(cl, chuoi, qd):
    """{link: (R (Q,3,3), p (Q,3))} - y cong_lenh.khung nhung cho Q tu the cung luc."""
    Q = len(next(iter(qd.values())))
    T = {}

    def lay(link):
        if link not in T:
            j = chuoi.get(link)
            if j is None:
                T[link] = (np.broadcast_to(np.eye(3), (Q, 3, 3)), np.zeros((Q, 3)))
            else:
                R, p = lay(j['cha'])
                R2 = R @ cl.R_rpy(j['rpy'])
                if j['loai'] in ('revolute', 'continuous') and j['ten'] in qd:
                    R2 = R2 @ rodrigues_lo(j['truc'], qd[j['ten']])
                T[link] = (R2, p + np.einsum('qij,j->qi', R, j['xyz']))
        return T[link]

    for link in chuoi:
        lay(link)
    return T


def khoang_ho_lo(mh, T):
    """((Q,) khoang ho, (Q,) co_dung): cung cong thuc cong_lenh.khoang_ho, tinh theo lo.
    Diem co z >= 0 thi khoang ho cua no >= z (mat thot o z = 0, san thap hon) -> z thap nhat la
    CAN DUOI. Tu the co z thap nhat >= 7 mm: tra can duoi (du de quyet cong cho qua, vi nguong
    chi 2 mm), co_dung = False. Con lai tinh DAY DU, co_dung = True."""
    Q = T['link_1'][1].shape[0]
    zmin = np.full(Q, np.inf)
    for link, V in mh.dinh.items():
        R, p = T[link]
        zmin = np.minimum(zmin, (V @ R[:, 2, :].T).min(axis=0) + p[:, 2])
    ra = zmin.copy()
    tat_ca = np.where(zmin < 0.007)[0]
    for a in range(0, len(tat_ca), 1000):          # khoi 1000 tu the: W ~ 1000 x 1500 x 3
        thap = tat_ca[a:a + 1000]
        d = np.full(len(thap), np.inf)
        for link, V in mh.dinh.items():
            R, p = T[link]
            W = np.einsum('nj,qij->qni', V, R[thap]) + p[thap][:, None, :]
            for v in mh.vat_can:
                if v[0] == 'mat':
                    d = np.minimum(d, (W[..., 2] - v[1]).min(axis=1))
                    continue
                _, cx, cy, z_tren, r = v
                dr = np.hypot(W[..., 0] - cx, W[..., 1] - cy) - r
                dz = W[..., 2] - z_tren
                tren_hoac_trong = np.where(dz >= 0, dz, np.maximum(dz, dr))
                ngoai = np.where(dz <= 0, dr, np.hypot(dr, dz))
                d = np.minimum(d, np.where(dr <= 0, tren_hoac_trong, ngoai).min(axis=1))
        ra[thap] = d
    co_dung = np.zeros(Q, bool)
    co_dung[tat_ca] = True
    return ra, co_dung


def luoi(lo, hi):
    n = int(math.ceil((hi - lo) / BUOC)) + 1
    return np.linspace(lo, hi, n)


def doi_chieu(cl, mh, n=300, seed=4):
    """Lo vs ham goc tren n tu the ngau nhien (ca tu the sat thot). Tra (lech ho, lech tcp) m."""
    rng = np.random.default_rng(seed)
    q = {k: rng.uniform(*mh.gioi_han[k], n) for k in KHOP}
    T = khung_lo(cl, mh.chuoi, q)
    (ho, dung), tcp = khoang_ho_lo(mh, T), T['tcp'][1]
    lh = lt = 0.0
    sai_quyet = sai_can = 0
    for i in range(n):
        qi = {k: float(q[k][i]) for k in KHOP}
        goc = mh.khoang_ho(qi)
        if dung[i]:
            lh = max(lh, abs(ho[i] - goc))
        sai_can += ho[i] > goc + 1e-12                          # can duoi phai <= gia tri that
        sai_quyet += (ho[i] >= cl.BIEN_SAN) != (goc >= cl.BIEN_SAN)
        lt = max(lt, float(np.abs(tcp[i] - cl.khung(mh.chuoi, qi)['tcp'][1]).max()))
    return lh, lt, int(dung.sum()), int(sai_quyet), int(sai_can)


def quet(cl, mh):
    g = [luoi(*mh.gioi_han[k]) for k in KHOP]
    G = np.stack(np.meshgrid(*g, indexing='ij'), -1).reshape(-1, 4)
    tcp, ho = np.empty((len(G), 3)), np.empty(len(G))
    for a in range(0, len(G), 20000):
        b = min(a + 20000, len(G))
        T = khung_lo(cl, mh.chuoi, {k: G[a:b, i] for i, k in enumerate(KHOP)})
        tcp[a:b], ho[a:b] = T['tcp'][1], khoang_ho_lo(mh, T)[0]
    return G, tcp, ho, [len(x) for x in g]


def main():
    raise SystemExit('Ban cu (con san) - dung vung_lam_viec/tu_do/tinh.py')
    os.makedirs(RA, exist_ok=True)
    for ten, goi, dom in CANH_TAY:
        t0 = time.time()
        cl, mh, share = mo_canh_tay(goi)
        lh, lt, n_thap, sai_quyet, sai_can = doi_chieu(cl, mh)
        print('%s (%s): doi chieu lo vs ham goc cong_lenh tren 300 tu the ngau nhien: tcp lech %.1e m; '
              '%d tu the sat thot tinh day du lech %.1e m; quyet dinh cho qua/cat sai %d; can duoi sai %d'
              % (ten, share, lt, n_thap, lh, sai_quyet, sai_can))
        if lh > 1e-9 or lt > 1e-9 or sai_quyet or sai_can:
            raise SystemExit('tinh theo lo KHONG khop ham goc - dung')
        trung = None
        if goi == 'canhtay_kit':
            lt_r, lh_r = so_ban_repo(cl, mh, mo_hinh_tu_nguon(cl, KIT_REPO, goi))
            trung = {'tcp_lech_m': lt_r, 'khoang_ho_lech_m': lh_r, 'repo': KIT_REPO}
            print('   so voi ban repo %s: tcp lech %.1e m, khoang ho lech %.1e m -> %s'
                  % (KIT_REPO, lt_r, lh_r, 'TRUNG' if max(lt_r, lh_r) <= 1e-6 else 'KHAC'))
        G, tcp, ho, so = quet(cl, mh)
        ok = ho >= cl.BIEN_SAN
        print('   luoi %s = %d tu the, cong cho qua %d (%.1f%%)  [%.0fs]'
              % ('x'.join(map(str, so)), len(G), ok.sum(), 100 * ok.mean(), time.time() - t0))
        G, tcp, ho = G[ok], tcp[ok], ho[ok]
        gd = np.degrees(G)
        bien = np.min(np.minimum(gd - np.degrees([mh.gioi_han[k][0] for k in KHOP]),
                                 np.degrees([mh.gioi_han[k][1] for k in KHOP]) - gd), axis=1)
        # moi o 10 mm giu tu the xa gioi han khop nhat (roi xa thot nhat) - de ban be dung lam dich
        o = np.floor(tcp / O_LUOI).astype(int)
        thu_tu = np.lexsort((-ho, -bien, o[:, 2], o[:, 1], o[:, 0]))
        o_s = o[thu_tu]
        dau = np.ones(len(o_s), bool)
        dau[1:] = np.any(o_s[1:] != o_s[:-1], axis=1)
        chon = thu_tu[dau]
        ho_dung = {int(i): mh.khoang_ho({k: float(G[i, j]) for j, k in enumerate(KHOP)}) for i in chon}
        f = os.path.join(RA, '%s_diem.csv' % ten)
        with open(f, 'w', newline='') as fh:
            w = csv.writer(fh)
            cot = ['x_mm', 'y_mm', 'z_mm', 'joint_1_do', 'joint_2_do', 'joint_3_do', 'joint_4_do',
                   'cach_thot_mm', 'cach_gioi_han_khop_do']
            if goi == 'canhtay_nhom7':
                cot.append('j4_trong_tam_cad')
            w.writerow(cot)
            for i in chon:
                hang = ['%.1f' % v for v in tcp[i] * 1000] + ['%.1f' % v for v in gd[i]] + \
                       ['%.1f' % (ho_dung[int(i)] * 1000), '%.1f' % bien[i]]
                if goi == 'canhtay_nhom7':
                    hang.append(int(J4_TAM_CAD_NHOM7[0] <= gd[i, 3] <= J4_TAM_CAD_NHOM7[1]))
                w.writerow(hang)
        r = np.hypot(tcp[:, 0], tcp[:, 1])
        tt = {
            'canh_tay': ten, 'goi': goi, 'ROS_DOMAIN_ID': dom, 'share': share,
            'gioi_han_do': {k: [round(math.degrees(v), 2) for v in mh.gioi_han[k]] for k in KHOP},
            'buoc_luoi_do': math.degrees(BUOC), 'so_tu_the_quet': int(len(ok)),
            'so_tu_the_toi_duoc': int(ok.sum()), 'so_o_10mm': int(len(chon)),
            'x_mm': [round(float(tcp[:, 0].min() * 1000), 1), round(float(tcp[:, 0].max() * 1000), 1)],
            'y_mm': [round(float(tcp[:, 1].min() * 1000), 1), round(float(tcp[:, 1].max() * 1000), 1)],
            'z_mm': [round(float(tcp[:, 2].min() * 1000), 1), round(float(tcp[:, 2].max() * 1000), 1)],
            'ban_kinh_ngang_mm': [round(float(r.min() * 1000), 1), round(float(r.max() * 1000), 1)],
            'doi_chieu_ham_goc': {'khoang_ho_lech_m': lh, 'tcp_lech_m': lt},
            'cong_lenh_py': cl.__file__, 'van_tay': van_tay(share, cl.__file__),
            'bien_san_mm': cl.BIEN_SAN * 1000,
            'vat_can': [list(v) for v in mh.vat_can],
            'j4_tam_cad_do': list(J4_TAM_CAD_NHOM7) if goi == 'canhtay_nhom7' else None,
            'trung_ban_repo': trung,
        }
        json.dump(tt, open(os.path.join(RA, '%s_tom_tat.json' % ten), 'w'), indent=1, ensure_ascii=False)
        np.savez_compressed(os.path.join(RA, '%s_toan_bo.npz' % ten), q_do=gd.astype(np.float32),
                            tcp_mm=(tcp * 1000).astype(np.float32))
        print('   %d o 10 mm -> %s | x %s y %s z %s mm, ban kinh ngang %s mm  [%.0fs]'
              % (len(chon), f, tt['x_mm'], tt['y_mm'], tt['z_mm'], tt['ban_kinh_ngang_mm'], time.time() - t0))
        sys.stdout.flush()


if __name__ == '__main__':
    main()
