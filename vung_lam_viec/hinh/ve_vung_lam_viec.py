"""
CU (29/09/2026, con san) - cong_lenh nhom7 da bo san 04/10/2026 nen script nay KHONG chay duoc nua. Dung vung_lam_viec/tu_do/.

Ve vung lam viec (cac diem TCP TOI DUOC) cua 2 canh tay trong ket_noi_tu_xa/README.md:
    ROS_DOMAIN_ID=1  canhtay_moi   (goi canhtay_kit,   ros2_ws/install)
    ROS_DOMAIN_ID=2  canhtay_nhom7 (goi canhtay_nhom7, canhtay_nhom7/ros2/install)

"Toi duoc" dung nghia cong_lenh trong Gazebo: joint_1..4 trong gioi han URDF, joint_5 = joint_6 = 0
(README dan gui 0), moi link cach thot/san >= BIEN_SAN. Diem = goc link 'tcp' (= /tcp_pose).

Truc joint_1 thang dung qua goc (kiem trong code) -> quay joint_1 chi xoay moi dinh quanh z, z khong
doi. Nen dong hoc chi tinh 1 lan tren luoi joint_2..4 (j1 = 0), giu cac dinh THAP (duoi mat tru +
BIEN_SAN), roi voi tung goc joint_1 chi xoay cac dinh thap do de do khoang ho toi thot.
DOI CHIEU voi cong_lenh.khung + MoHinh.khoang_ho goc tren cap (tu the, j1) ngau nhien - lech thi dung.

CHAY:
    source /opt/ros/jazzy/setup.bash
    source ~/learnspaces/robot/ros2_ws/install/setup.bash
    source ~/learnspaces/robot/canhtay_nhom7/ros2/install/setup.bash
    python3 ~/learnspaces/robot/vung_lam_viec/hinh/ve_vung_lam_viec.py
  -> vung_lam_viec/hinh/domain1_canhtay_moi.png, domain2_canhtay_nhom7.png
"""
import importlib
import math
import os
import time

import matplotlib
matplotlib.use('Agg')
# may nay: matplotlib 3.10 o ~/.local nhung mpl_toolkits cu cua apt (/usr/lib/python3) che mat ban di
# kem -> projection='3d' bao "Unknown projection". Uu tien mpl_toolkits canh matplotlib dang dung.
import mpl_toolkits                                                # noqa: E402
mpl_toolkits.__path__.insert(0, os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)),
                                             'mpl_toolkits'))
import matplotlib.pyplot as plt                                    # noqa: E402
import numpy as np                                                 # noqa: E402
from matplotlib.colors import LinearSegmentedColormap, ListedColormap  # noqa: E402
from matplotlib.patches import Circle, Rectangle                  # noqa: E402

THU_MUC = os.path.dirname(os.path.abspath(__file__))
BUOC = math.radians(2.5)          # buoc luoi goc khop
O = 4.0                           # mm - o luoi khi to vung
O3 = 6.0                          # mm - o luoi 3D luu cho xem_3d.py
CANH_TAY = [(1, 'canhtay_moi', 'canhtay_kit'), (2, 'canhtay_nhom7', 'canhtay_nhom7')]

# mau (bang tham chieu dataviz): vung = xanh, tu the base = cam, thot = xam
XANH_NHAT, XANH_VIEN, XANH_DAM = '#86b6ef', '#1c5cab', '#0d366b'
CAM = '#eb6834'
XAM_THOT, XAM_VIEN = '#dddcd6', '#8a8983'
CHU, CHU_PHU = '#0b0b0b', '#52514e'


def mo_canh_tay(goi):
    import xacro
    from ament_index_python.packages import get_package_share_directory
    d = get_package_share_directory(goi)
    cl = importlib.import_module(goi + '.cong_lenh')
    xml = xacro.process_file(os.path.join(d, 'urdf', 'canhtay.urdf.xacro'),
                             mappings={'use_gazebo': 'true'}).toxml()
    return cl, cl.MoHinh(xml, os.path.join(d, 'meshes'), os.path.join(d, 'worlds', 'ban_ve.sdf')), d


def rodrigues_lo(truc, goc):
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


def luoi(lo, hi):
    return np.linspace(lo, hi, int(math.ceil((hi - lo) / BUOC)) + 1)


def kiem_truc_j1(cl, mh):
    link = next(l for l, j in mh.chuoi.items() if j['ten'] == 'joint_1')
    j = mh.chuoi[link]
    R, p = cl.khung(mh.chuoi, {})[j['cha']]
    truc = R @ cl.R_rpy(j['rpy']) @ (j['truc'] / np.linalg.norm(j['truc']))
    goc = p + R @ j['xyz']
    if not (np.allclose(truc, [0, 0, 1], atol=1e-9) and np.allclose(goc[:2], 0, atol=1e-9)):
        raise SystemExit('truc joint_1 khong thang dung qua goc - cach xoay khong dung')


def d_tru(x, y, z, v):
    """Y het cong_lenh.khoang_ho cho 1 vat can tru, tung dinh."""
    _, cx, cy, z_tren, r = v
    dr = np.hypot(x - cx, y - cy) - r
    dz = z - z_tren
    tren_hoac_trong = np.where(dz >= 0, dz, np.maximum(dz, dr))
    ngoai = np.where(dz <= 0, dr, np.hypot(dr, dz))
    return np.where(dr <= 0, tren_hoac_trong, ngoai)


def tinh(cl, mh):
    kiem_truc_j1(cl, mh)
    B = cl.BIEN_SAN
    g1 = luoi(*mh.gioi_han['joint_1'])
    G = np.stack(np.meshgrid(*[luoi(*mh.gioi_han[k]) for k in ('joint_2', 'joint_3', 'joint_4')],
                             indexing='ij'), -1).reshape(-1, 3)
    N = len(G)
    mat = [v[1] for v in mh.vat_can if v[0] == 'mat']
    tru = [v for v in mh.vat_can if v[0] == 'tru']
    tcp0 = np.empty((N, 3))
    ok_mat = np.ones(N, bool)
    thap = [[] for _ in tru]                     # moi tru: list (idx, x, y, z) cac dinh thap
    for a in range(0, N, 4000):
        b = min(a + 4000, N)
        T = khung_lo(cl, mh.chuoi, {'joint_1': np.zeros(b - a), 'joint_2': G[a:b, 0],
                                    'joint_3': G[a:b, 1], 'joint_4': G[a:b, 2]})
        tcp0[a:b] = T['tcp'][1]
        # z moi dinh = 1 phep GEMM; x, y chi tinh cho dinh thap cua tu the khong cham san
        Z = {l: (V @ T[l][0][:, 2, :].T).T + T[l][1][:, 2:3] for l, V in mh.dinh.items()}
        for zm in mat:
            for z in Z.values():
                ok_mat[a:b] &= z.min(axis=1) - zm >= B
        for link, V in mh.dinh.items():
            R, p = T[link]
            z = Z[link]
            for t, v in enumerate(tru):
                q, n = np.nonzero((z < v[3] + B) & ok_mat[a:b, None])
                if len(q):
                    x = np.einsum('kj,kj->k', V[n], R[q, 0, :]) + p[q, 0]
                    y = np.einsum('kj,kj->k', V[n], R[q, 1, :]) + p[q, 1]
                    thap[t].append(np.column_stack([q + a, x, y, z[q, n]]))
    # dinh thap cua tu the da cham san thi bo (tu the do hong o moi j1)
    nhom = []
    for t, v in enumerate(tru):
        A = np.concatenate(thap[t]) if thap[t] else np.empty((0, 4))
        A = A[ok_mat[A[:, 0].astype(int)]]
        A = A[np.argsort(A[:, 0], kind='stable')]
        idx = A[:, 0].astype(int)
        dau = np.r_[0, np.nonzero(np.diff(idx))[0] + 1] if len(idx) else np.empty(0, int)
        nhom.append((v, idx, A[:, 1], A[:, 2], A[:, 3], dau))

    def ok_tai(c, s):
        ok = ok_mat.copy()
        for v, idx, x, y, z, dau in nhom:
            if len(idx):
                d = np.minimum.reduceat(d_tru(c * x - s * y, s * x + c * y, z, v), dau)
                ok[idx[dau]] &= d >= B
        return ok

    ok = np.empty((len(g1), N), bool)
    for k, a1 in enumerate(g1):
        ok[k] = ok_tai(math.cos(a1), math.sin(a1))
    return g1, G, tcp0, ok, sum(len(n[1]) for n in nhom)


def doi_chieu(cl, mh, g1, G, tcp0, ok, n=400, seed=4):
    """(tcp lech m, so quyet dinh sai) tren n cap (tu the, j1): nua ngau nhien, nua sat thot."""
    rng = np.random.default_rng(seed)
    kk = rng.integers(len(g1), size=n)
    ii = rng.integers(len(G), size=n)
    # nua sau: tu the co it nhat 1 j1 bi cat va 1 j1 cho qua -> sat bien quyet dinh
    bien = np.nonzero(ok.any(axis=0) & ~ok.all(axis=0))[0]
    if len(bien):
        ii[n // 2:] = rng.choice(bien, n - n // 2)
    lech, sai = 0.0, 0
    for k, i in zip(kk, ii):
        q = {'joint_1': float(g1[k]), 'joint_2': float(G[i, 0]), 'joint_3': float(G[i, 1]),
             'joint_4': float(G[i, 2])}
        c, s = math.cos(g1[k]), math.sin(g1[k])
        p = np.array([c * tcp0[i, 0] - s * tcp0[i, 1], s * tcp0[i, 0] + c * tcp0[i, 1], tcp0[i, 2]])
        lech = max(lech, float(np.abs(p - cl.khung(mh.chuoi, q)['tcp'][1]).max()))
        sai += bool(ok[k, i]) != (mh.khoang_ho(q) >= cl.BIEN_SAN)
    return lech, sai


def luoi_o(lo, hi):
    lo, hi = math.floor(lo / O) * O - 2 * O, math.ceil(hi / O) * O + 2 * O
    return np.arange(lo, hi + O / 2, O)


def to_vung(ax, bx, by, H):
    """To o co diem (H > 0) + vien ngoai."""
    ax.pcolormesh(bx, by, (H > 0).T.astype(float), cmap=ListedColormap(['none', XANH_NHAT]),
                  vmin=0, vmax=1, shading='flat', rasterized=True, zorder=1)
    cx, cy = (bx[:-1] + bx[1:]) / 2, (by[:-1] + by[1:]) / 2
    ax.contour(cx, cy, (H > 0).T.astype(float), levels=[0.5], colors=XANH_VIEN, linewidths=1.0,
               zorder=2)


def trang_tri(ax, tieu_de, xl, yl):
    ax.set_title(tieu_de, fontsize=11, color=CHU, loc='left')
    ax.set_xlabel(xl, color=CHU_PHU)
    ax.set_ylabel(yl, color=CHU_PHU)
    ax.set_aspect('equal')
    ax.grid(True, color='#e6e5e0', linewidth=0.6, zorder=0)
    ax.tick_params(colors=CHU_PHU, labelsize=8)
    for s in ax.spines.values():
        s.set_color('#c3c2b7')


def luu_3d(dom, ten, goi, cl, mh, V3, goc3, tcp_base, thot, so):
    """domain<N>_<ten>_3d.npz cho xem_3d.py. Dong (closing 3x3x3) lap khe < 2 o giua cac diem luoi
    goc khop - chi de hien thi, so lieu tren hinh PNG van tinh tu diem that."""
    from scipy.ndimage import binary_closing
    P = np.pad(V3, 2)
    V3 = binary_closing(P, structure=np.ones((3, 3, 3), bool))[2:-2, 2:-2, 2:-2]
    np.savez_compressed(
        os.path.join(THU_MUC, 'domain%d_%s_3d.npz' % (dom, ten)),
        o=np.packbits(V3), hinh=V3.shape, goc=goc3, buoc=O3, dom=dom, ten=ten, goi=goi,
        tcp_base=tcp_base, thot=thot, so=np.array(so, float), bien_san=cl.BIEN_SAN * 1000,
        gioi_han=np.degrees([mh.gioi_han[k] for k in ('joint_1', 'joint_2', 'joint_3', 'joint_4')]))


def ve(dom, ten, goi, share, mh, cl, g1, G, tcp0, ok, lech, sai, n_thap):
    mm0 = tcp0 * 1000
    vao = ok.any(axis=0)
    # tat ca diem (j1, tu the) toi duoc - quay tcp0 theo j1
    kk, ii = (v.astype(np.int32) for v in np.nonzero(ok))
    a1 = g1.astype(np.float32)[kk]
    c, s = np.cos(a1), np.sin(a1)
    X = c * mm0[ii, 0].astype(np.float32) - s * mm0[ii, 1].astype(np.float32)
    Y = s * mm0[ii, 0].astype(np.float32) + c * mm0[ii, 1].astype(np.float32)
    Z = mm0[ii, 2].astype(np.float32)
    del c, s
    Rn = np.hypot(mm0[vao, 0], mm0[vao, 1])
    tcp_base = cl.khung(mh.chuoi, {})['tcp'][1] * 1000
    tru = [v for v in mh.vat_can if v[0] == 'tru'][0]
    z_san = [v[1] for v in mh.vat_can if v[0] == 'mat'][0] * 1000
    tcx, tcy, tr = tru[1] * 1000, tru[2] * 1000, tru[4] * 1000

    fig = plt.figure(figsize=(17, 6.4), facecolor='white')
    gs = fig.add_gridspec(1, 3, width_ratios=[1.15, 1, 1], left=0.02, right=0.98, top=0.80,
                          bottom=0.17, wspace=0.18)

    # (a) 3D: mau theo z
    ax = fig.add_subplot(gs[0], projection='3d')
    rng = np.random.default_rng(0)
    m = rng.choice(len(X), min(45000, len(X)), replace=False)
    cmap = LinearSegmentedColormap.from_list('xanh', ['#b7d3f6', '#3987e5', '#104281'])
    sc = ax.scatter(X[m], Y[m], Z[m], c=Z[m], cmap=cmap, s=0.6, alpha=0.55, linewidths=0,
                    rasterized=True)
    t = np.linspace(0, 2 * np.pi, 120)
    ax.plot(tcx + tr * np.cos(t), tcy + tr * np.sin(t), 0 * t, color=XAM_VIEN, lw=1.2)
    ax.scatter(*tcp_base, color=CAM, s=40, edgecolors='white', linewidths=1.2, depthshade=False,
               zorder=5)
    ax.set_box_aspect((np.ptp(X[m]), np.ptp(Y[m]), np.ptp(Z[m])))
    ax.view_init(elev=24, azim=-58)
    ax.set_xlabel('x (mm)', color=CHU_PHU, fontsize=8)
    ax.set_ylabel('y (mm)', color=CHU_PHU, fontsize=8)
    ax.set_zlabel('z (mm)', color=CHU_PHU, fontsize=8)
    ax.tick_params(labelsize=7, colors=CHU_PHU)
    ax.set_title('(a) 3D - màu theo độ cao z', fontsize=11, color=CHU, loc='left')
    cb = fig.colorbar(sc, ax=ax, shrink=0.55, pad=0.06, aspect=22)
    cb.set_label('z (mm)', color=CHU_PHU, fontsize=8)
    cb.solids.set_alpha(1)
    cb.ax.tick_params(labelsize=7, colors=CHU_PHU)

    # (b) nhin tu tren x-y: to theo toa do cuc de khong ho giua cac buoc j1
    ax = fig.add_subplot(gs[1])
    bx, by = luoi_o(min(X.min(), tcx - tr), max(X.max(), tcx + tr)), \
        luoi_o(min(Y.min(), tcy - tr), max(Y.max(), tcy + tr))
    ax.add_patch(Circle((tcx, tcy), tr, facecolor=XAM_THOT, edgecolor=XAM_VIEN, lw=1, zorder=0.5))
    ax.text(tcx, tcy - tr * 0.62, 'mép thớt', ha='center', fontsize=8, color=CHU_PHU, zorder=3)
    phi = np.arctan2(mm0[:, 1], mm0[:, 0]).astype(np.float32)[ii]
    r = np.hypot(mm0[:, 0], mm0[:, 1]).astype(np.float32)[ii]
    Hxy = np.zeros((len(bx) - 1, len(by) - 1))
    # luoi 3D o O3 mm cho xem_3d.py - lap day nua buoc j1 giong hinh (b)
    rmax = float(r.max())
    goc3 = np.array([-rmax, -rmax, float(Z.min())]) - 2 * O3
    V3 = np.zeros(np.ceil((np.array([rmax, rmax, float(Z.max())]) - goc3) / O3).astype(int) + 3,
                  bool)
    iz = ((Z - goc3[2]) / O3).astype(np.int64)
    for d in np.linspace(-BUOC / 2, BUOC / 2, 7):          # lap day nua buoc j1 hai ben
        g = np.clip(a1 + np.float32(d), g1[0], g1[-1]) + phi
        xx, yy = r * np.cos(g), r * np.sin(g)
        Hxy += np.histogram2d(xx, yy, bins=[bx, by])[0]
        V3[((xx - goc3[0]) / O3).astype(np.int64), ((yy - goc3[1]) / O3).astype(np.int64), iz] = True
    del phi, r, g, xx, yy, iz
    luu_3d(dom, ten, goi, cl, mh, V3, goc3, tcp_base, (tcx, tcy, tr, z_san),
           (X.min(), X.max(), Y.min(), Y.max(), Z.min(), Z.max(), Rn.max(), len(X), ok.size))
    to_vung(ax, bx, by, Hxy)
    ax.add_patch(Circle((tcx, tcy), tr, fill=False, edgecolor=CHU_PHU, lw=1.1, ls='--', zorder=3))
    ax.plot(0, 0, marker='+', color=CHU, ms=10, mew=1.5, zorder=4)
    ax.annotate('trục khớp 1', (0, 0), (6, -14), textcoords='offset points', fontsize=8,
                color=CHU)
    ax.plot(tcp_base[0], tcp_base[1], 'o', color=CAM, ms=7, mec='white', mew=1.2, zorder=5)
    trang_tri(ax, '(b) Nhìn từ trên (x–y)', 'x (mm)', 'y (mm)')

    # (c) mat cat doc r-z (gop moi goc khop 1)
    ax = fig.add_subplot(gs[2])
    br, bz = luoi_o(0, Rn.max()), luoi_o(min(z_san, mm0[vao, 2].min()), mm0[vao, 2].max())
    br = br[br >= 0]
    ax.add_patch(Rectangle((0, z_san), tr, -z_san, facecolor=XAM_THOT, edgecolor=XAM_VIEN, lw=1,
                           zorder=0.5))
    ax.text(tr / 2, z_san / 2, 'thớt', ha='center', va='center', fontsize=8, color=CHU_PHU, zorder=3)
    ax.axhline(z_san, color=XAM_VIEN, lw=1, ls='--', zorder=0.6)
    ax.text(br[-1], z_san, 'sàn ', ha='right', va='bottom', fontsize=8, color=CHU_PHU, zorder=4)
    to_vung(ax, br, bz, np.histogram2d(Rn, mm0[vao, 2], bins=[br, bz])[0])
    ax.axvline(0, color=CHU, lw=1.2, zorder=3)
    ax.plot(math.hypot(*tcp_base[:2]), tcp_base[2], 'o', color=CAM, ms=7, mec='white', mew=1.2,
            zorder=5)
    ax.annotate('tư thế base (q = 0)', (math.hypot(*tcp_base[:2]), tcp_base[2]), (9, -13),
                textcoords='offset points', fontsize=8, color=CHU)
    trang_tri(ax, '(c) Mặt cắt dọc (r–z), gộp mọi góc khớp 1',
              'r = khoảng cách ngang tới trục khớp 1 (mm)', 'z (mm)')

    gh = mh.gioi_han
    fig.text(0.02, 0.955, 'Vùng làm việc  %s  ·  ROS_DOMAIN_ID=%d  (gói %s)' % (ten, dom, goi),
             fontsize=15, color=CHU, weight='bold')
    fig.text(0.02, 0.905, 'Điểm = gốc link tcp (/tcp_pose). Khớp 1–4 quét bước 2.5° trong giới hạn '
             'URDF, khớp 5 = khớp 6 = 0, mọi khâu cách thớt/sàn ≥ %.0f mm (đúng cổng lệnh Gazebo).'
             % (cl.BIEN_SAN * 1000), fontsize=10, color=CHU_PHU)
    fig.text(0.02, 0.87, 'Giới hạn:  ' + '   '.join(
        '%s %.1f…%.1f°' % (k, math.degrees(gh[k][0]), math.degrees(gh[k][1]))
        for k in ('joint_1', 'joint_2', 'joint_3', 'joint_4')), fontsize=10, color=CHU_PHU)
    fig.text(0.02, 0.085,
             'x %.0f…%.0f mm   ·   y %.0f…%.0f mm   ·   z %.0f…%.0f mm   ·   tầm với ngang tối đa '
             '%.0f mm   ·   %d / %d tư thế tới được (%.1f%%)'
             % (X.min(), X.max(), Y.min(), Y.max(), Z.min(), Z.max(), Rn.max(), len(X), ok.size,
                100 * len(X) / ok.size), fontsize=10.5, color=CHU)
    fig.text(0.02, 0.045,
             '● cam = TCP ở tư thế base (q = 0): (%.1f, %.1f, %.1f) mm.   Mô hình: %s   ·   '
             'đối chiếu với cong_lenh: TCP lệch %.0e m, quyết định sai %d/400'
             % (*tcp_base, share, lech, sai), fontsize=8.5, color=CHU_PHU)
    ra = os.path.join(THU_MUC, 'domain%d_%s.png' % (dom, ten))
    fig.savefig(ra, dpi=150, facecolor='white')
    plt.close(fig)
    return ra, (X, Y, Z, Rn)


def main():
    raise SystemExit('Ban cu (con san) - dung vung_lam_viec/tu_do/tinh.py')
    for dom, ten, goi in CANH_TAY:
        t0 = time.time()
        cl, mh, share = mo_canh_tay(goi)
        g1, G, tcp0, ok, n_thap = tinh(cl, mh)
        lech, sai = doi_chieu(cl, mh, g1, G, tcp0, ok)
        print('%s: %d x %d = %d tu the, toi duoc %d (%.1f%%), dinh thap %d; doi chieu: tcp lech %.1e m, '
              'quyet dinh sai %d/400  [%.0fs]'
              % (ten, len(g1), len(G), ok.size, ok.sum(), 100 * ok.mean(), n_thap, lech, sai,
                 time.time() - t0), flush=True)
        if lech > 1e-9 or sai:
            raise SystemExit('KHONG khop cong_lenh - dung')
        ra, (X, Y, Z, Rn) = ve(dom, ten, goi, share, mh, cl, g1, G, tcp0, ok, lech, sai, n_thap)
        print('   x %.0f..%.0f y %.0f..%.0f z %.0f..%.0f mm, r max %.0f mm -> %s  [%.0fs]'
              % (X.min(), X.max(), Y.min(), Y.max(), Z.min(), Z.max(), Rn.max(), ra,
                 time.time() - t0), flush=True)


if __name__ == '__main__':
    main()
