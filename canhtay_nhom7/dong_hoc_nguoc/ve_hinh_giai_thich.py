"""
ve_hinh_giai_thich.py - ve 4 hinh cho GIAI_THICH_DONG_HOC_NGUOC.md tu DUNG du lieu cua dong_hoc_nguoc.py
(khong so nao go tay; doi code roi chay lai thi hinh doi theo):
  h1_tu_the_tay.png      tu the tay tai nut 340 theo bang DH Craig (goc 8 khung o0..o7): nhin ngang + nhin tu tren
  h2_duong_but_nut.png   duong but TDBAO lay tu phuong trinh + nut dua vao IK + goc nhon
  h3_manh_102.png        manh chua doan vi du (nut 339 -> 340, chu O): P0 P1 P2, nut, tiep tuyen, day cung
  h4_van_toc_khop.png    van toc khop 1..4 luc viet vong 9: spline bac 3 (gui kem velocities) vs noi thang
Chay:
    python3 ve_hinh_giai_thich.py              # ghi vao hinh_giai_thich/ (tinh quy dao mat ~3-20 s)
"""
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                          # noqa: E402
import numpy as np                                       # noqa: E402
from matplotlib.lines import Line2D                      # noqa: E402

import dong_hoc_nguoc as dh                              # noqa: E402

XANH = '#1f6fd1'                                         # duong mong muon + nut (giong xem_sai_so.py)
CAM = '#eb6834'                                          # goc nhon / day cung / huong but
XAM = '0.55'
MAU_KHOP = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100']  # khop 1..4, thu tu co dinh (kiem CVD 07/10/2026)
NUT_VD = 340                                             # vi du xuyen suot file .md: doan #340 = nut 339 -> 340
TEN = ['h1_tu_the_tay.png', 'h2_duong_but_nut.png', 'h3_manh_102.png', 'h4_van_toc_khop.png']
THU_MUC = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'hinh_giai_thich')


def ve_h1(qd, ra):
    """Hinh 1: tu the tay tai nut NUT_VD - goc 8 khung DH Craig (o0..o7 = khung_dh) noi lai; truc z5 = huong but."""
    q = qd.Q[NUT_VD]
    K = dh.khung_dh([*q, 0.0, 0.0])
    O = np.array([T[:3, 3] for T in K])
    z5 = K[5][:3, 2]
    u = O[7, :2] / np.linalg.norm(O[7, :2])                  # huong ngang tu truc khop 1 toi dau but
    r = O[:, :2] @ u                                          # nhin ngang: toa do doc huong u
    ten = ['o₀ = gốc base_link', 'o₁ (trên trục khớp 1)', 'o₂ (trục khớp 2)', 'o₃ (trục khớp 3)',
           'o₄ (trục khớp 4)', 'o₅ (trục khớp 5)', 'o₆ (trục khớp 6)', 'o₇ = đầu bút']
    lech = [(-9, 4, 'right'), (-9, 4, 'right'), (8, -13, 'left'), (8, 6, 'left'), (8, 6, 'left'),
            (-10, -6, 'right'), (9, 5, 'left'), (9, 5, 'left')]  # (dx, dy) diem anh + canh chu: o5/o6 sat nhau
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 5.8), gridspec_kw={'width_ratios': [1.25, 1]})
    a1.axhspan(-20, 0, color='0.93', zorder=0)
    a1.axhline(0, color='0.6', lw=1, zorder=1)
    a1.text(5, -12, 'mặt bàn z = 0', color='0.4', fontsize=9)
    a1.plot(r, O[:, 2], '-', color='0.25', lw=2.5, zorder=2)
    a1.plot(r[:-1], O[:-1, 2], 'o', mfc='white', mec='0.25', ms=8, mew=1.5, zorder=3)
    a1.plot(r[-1], O[-1, 2], 'o', color=XANH, ms=9, zorder=4)
    for i in range(8):
        a1.annotate(ten[i], (r[i], O[i, 2]), xytext=lech[i][:2], textcoords='offset points', ha=lech[i][2],
                    fontsize=8.5)
    a1.annotate('', (r[5] + 50 * (z5[:2] @ u), O[5, 2] + 50 * z5[2]), (r[5], O[5, 2]),
                arrowprops=dict(arrowstyle='->', color=CAM, lw=1.8))
    a1.text(r[5] - 14, O[5, 2] - 20, 'z₅ = hướng bút\nnghiêng %.1f° so với\nphương thẳng đứng'
            % np.degrees(np.arccos(-z5[2])), color=CAM, fontsize=9, ha='right', va='top')
    a1.set_aspect('equal')
    a1.set_xlim(-95, 335)
    a1.set_ylim(-20, 175)
    a1.set_xlabel('khoảng cách ngang từ trục khớp 1 (mm)')
    a1.set_ylabel('z (mm)')
    a1.grid(True, alpha=0.3)
    a1.set_title('Nhìn ngang', fontsize=10)
    for v in dh.net_chu():
        a2.plot(v[:, 0], v[:, 1], color='0.8', lw=1)
    a2.plot(O[:, 0], O[:, 1], '-', color='0.25', lw=2.5)
    a2.plot(O[:-1, 0], O[:-1, 1], 'o', mfc='white', mec='0.25', ms=7, mew=1.5)
    a2.plot(O[-1, 0], O[-1, 1], 'o', color=XANH, ms=9)
    a2.set_aspect('equal')
    a2.set_xlim(-20, 300)
    a2.set_ylim(-60, 60)
    a2.set_xlabel('x (mm)')
    a2.set_ylabel('y (mm)')
    a2.grid(True, alpha=0.3)
    a2.set_title('Nhìn từ trên xuống (xám: viền chữ)', fontsize=10)
    fig.suptitle('Hình 1 – Tư thế tay tại nút %d: q = [%.2f, %.2f, %.2f, %.2f]° (khớp 5 = khớp 6 = 0), '
                 'đầu bút (%.2f, %.2f, %.2f) mm' % (NUT_VD, *np.degrees(q), *O[7]))
    fig.tight_layout()
    fig.savefig(ra, dpi=150)
    plt.close(fig)


def ve_h2(qd, ra):
    """Hinh 2: nhin tu tren - net viet (z = 0) ve tu phuong trinh, doan di tren cao, nut, goc nhon."""
    X = qd.mau_day(0.25)[0]
    viet = np.abs(X[:, 2] - dh.Z_VIET) < 1e-9
    cao = np.abs(X[:, 2] - dh.Z_NHAC) < 1e-9
    goc = dh.dinh_goc_nhon(dh.manh_chu())
    k = int(qd.doan_manh[NUT_VD - 1])
    fig, ax = plt.subplots(figsize=(11, 4.8))
    ax.plot(np.where(cao, X[:, 0], np.nan), np.where(cao, X[:, 1], np.nan), color=XAM, lw=1, ls='--',
            label='đi trên cao (z = %g mm)' % dh.Z_NHAC)
    ax.plot(np.where(viet, X[:, 0], np.nan), np.where(viet, X[:, 1], np.nan), color=XANH, lw=1.6,
            label='nét viết (z = 0), vẽ từ phương trình')
    ax.plot(qd.P[:, 0], qd.P[:, 1], 'o', color=XANH, ms=3, label='%d nút đưa vào IK' % len(qd.P))
    ax.plot(goc[:, 0], goc[:, 1], 'o', mfc='none', mec=CAM, ms=9, mew=1.5,
            label='%d góc nhọn (tay dừng, v = 0)' % len(goc))
    c = qd.manh[k].diem(0.5)[0]
    ax.annotate('mảnh #%d (hình 3)' % (k + 1), c[:2], xytext=(c[0] - 6, c[1] + 18), fontsize=9,
                arrowprops=dict(arrowstyle='->', color='0.25'))
    ax.set_aspect('equal')
    ax.set_xlim(132, 288)
    ax.set_ylim(-24, 30)
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('y (mm)')
    ax.grid(True, alpha=0.3)
    ax.set_title('Hình 2 – Đường bút "TDBAO" nhìn từ trên xuống: %d mảnh, %d nút' % (len(qd.manh), len(qd.P)))
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.17), ncol=4, frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(ra, dpi=150)
    plt.close(fig)


def ve_h3(qd, ra):
    """Hinh 3: manh chua doan vi du - diem dieu khien, C(s), cac nut tren manh (kem s), tiep tuyen tai nut
    NUT_VD, day cung nut NUT_VD - 1 -> NUT_VD (neu noi thang nhu cach cu)."""
    k = int(qd.doan_manh[NUT_VD - 1])
    m = qd.manh[k]
    doan = np.flatnonzero(qd.doan_manh == k)
    nut = np.concatenate([[doan[0]], doan + 1])               # nut dau manh + nut cuoi tung doan
    s_nut = np.concatenate([[qd.doan_s[doan[0], 0]], qd.doan_s[doan, 1]])
    C = m.diem(np.linspace(0.0, 1.0, 400))
    a, b = qd.P[NUT_VD - 1], qd.P[NUT_VD]
    lech_day = np.linalg.norm(m.diem(np.linspace(0.0, 1.0, 200001)) - (a + b) / 2, axis=1).min()
    h = m.tiep(qd.doan_s[NUT_VD - 1, 1])[0]
    h = h / np.linalg.norm(h)
    fig, ax = plt.subplots(figsize=(7.6, 7.2))
    ax.plot(m.C[:, 0], m.C[:, 1], '--', color=XAM, lw=1)
    ax.plot(m.C[:, 0], m.C[:, 1], 's', color=XAM, ms=7, label='điểm điều khiển P₀, P₁, P₂ (lấy từ font)')
    for i, c in enumerate(m.C):
        ax.annotate('P%s' % '₀₁₂'[i], c[:2], xytext=(-10, -4), textcoords='offset points', ha='right',
                    color='0.3', fontsize=11)
    ax.plot(C[:, 0], C[:, 1], color=XANH, lw=2.2, label='C(s) = (1 − s)²P₀ + 2s(1 − s)P₁ + s²P₂')
    ax.plot([a[0], b[0]], [a[1], b[1]], color=CAM, lw=1.4,
            label='dây cung nút %d → %d: giữa dây cách C(s) %.3f mm' % (NUT_VD - 1, NUT_VD, lech_day))
    ax.plot(qd.P[nut, 0], qd.P[nut, 1], 'o', color=XANH, ms=7, zorder=4, label='nút (nằm đúng trên C(s))')
    for i, s in zip(nut, s_nut):
        ax.annotate('nút %d  (s = %.3f)' % (i, s), qd.P[i, :2], xytext=(12, -2), textcoords='offset points',
                    va='center', fontsize=9)
    ax.annotate('', b[:2] + 2.0 * h[:2], b[:2], arrowprops=dict(arrowstyle='->', color='0.15', lw=1.6))
    ax.annotate('h (tiếp tuyến)', b[:2] + 2.0 * h[:2], xytext=(-10, 4), textcoords='offset points', ha='right',
                fontsize=9)
    ax.set_aspect('equal')
    ax.margins(0.12)
    ax.set_xlim(250.5, 260.5)
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('y (mm)')
    ax.grid(True, alpha=0.3)
    ax.set_title('Hình 3 – Mảnh #%d (vòng %d, viền ngoài chữ O): cong bậc 2, dài %.2f mm' % (k + 1, m.vong, m.dai))
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.1), frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(ra, dpi=150)
    plt.close(fig)


def _toc_do_hermite(q0, v0, q1, v1, T, tau):
    """dq/dt cua spline hermite_khop: dao ham 4 ham co so theo tau roi chia T -> (m x so khop)."""
    tau = np.atleast_1d(np.asarray(tau, float))[:, None]
    return ((6 * tau ** 2 - 6 * tau) * q0 / T + (3 * tau ** 2 - 4 * tau + 1) * v0
            + (-6 * tau ** 2 + 6 * tau) * q1 / T + (3 * tau ** 2 - 2 * tau) * v1)


def ve_h4(qd, ra):
    """Hinh 4: van toc khop 1..4 (do/s) theo t luc viet vong chua NUT_VD: spline bac 3 controller chay khi co
    velocities (lien, di qua dung van toc gui kem) vs noi thang khi chi co positions (nhay bac o moi nut)."""
    vong, pha = qd.nhan()
    v = vong[NUT_VD]
    nut = [i for i in range(1, len(qd.P)) if vong[i] == v and pha[i] == dh.PHA_VIET]
    doan = range(nut[0] - 1, nut[-1])                        # doan j: nut j -> nut j + 1
    tau = np.linspace(0.0, 1.0, 60)
    fig, axs = plt.subplots(4, 1, figsize=(11, 9), sharex=True)
    for i, ax in enumerate(axs):
        for j in doan:
            T = qd.t[j + 1] - qd.t[j]
            w = np.degrees(_toc_do_hermite(qd.Q[j], qd.Qd[j], qd.Q[j + 1], qd.Qd[j + 1], T, tau)[:, i])
            ax.plot(qd.t[j] + tau * T, w, color=MAU_KHOP[i], lw=1.8)
            ax.plot(qd.t[j:j + 2], [np.degrees((qd.Q[j + 1, i] - qd.Q[j, i]) / T)] * 2, color=XAM, lw=1)
        ax.plot(qd.t[nut[0] - 1:nut[-1] + 1], np.degrees(qd.Qd[nut[0] - 1:nut[-1] + 1, i]), 'o',
                color=MAU_KHOP[i], ms=4)
        ax.axvline(qd.t[NUT_VD], color='0.3', lw=0.8, ls=':')
        ax.set_ylabel('khớp %d (độ/s)' % (i + 1))
        ax.grid(True, alpha=0.3)
    axs[0].annotate('nút %d' % NUT_VD, (qd.t[NUT_VD], 1.0), xycoords=('data', 'axes fraction'),
                    xytext=(4, -12), textcoords='offset points', fontsize=9)
    axs[-1].set_xlabel('t (s)')
    fig.legend(handles=[Line2D([], [], color='0.2', lw=1.8, label='spline bậc 3 (positions + velocities): liền'),
                        Line2D([], [], color=XAM, lw=1, label='nối thẳng (chỉ positions): nhảy bậc ở mỗi nút'),
                        Line2D([], [], color='0.2', marker='o', ls='', ms=4, label='vận tốc gửi kèm tại nút')],
               loc='upper center', ncol=3, frameon=False, fontsize=9, bbox_to_anchor=(0.5, 0.96))
    fig.suptitle('Hình 4 – Vận tốc khớp lúc viết vòng %d (viền ngoài chữ O), nút %d → %d'
                 % (v, nut[0] - 1, nut[-1]))
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(ra, dpi=150)
    plt.close(fig)


def ve_tat_ca(qd, thu_muc=THU_MUC):
    """Ve 4 hinh vao thu_muc -> list duong dan (dung thu tu TEN)."""
    os.makedirs(thu_muc, exist_ok=True)
    ra = [os.path.join(thu_muc, t) for t in TEN]
    for ham, f in zip((ve_h1, ve_h2, ve_h3, ve_h4), ra):
        ham(qd, f)
    return ra


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    for f in ve_tat_ca(dh.lap_quy_dao(), argv[0] if argv else THU_MUC):
        print(f)
    return 0


if __name__ == '__main__':
    sys.exit(main())
