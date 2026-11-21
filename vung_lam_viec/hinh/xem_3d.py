"""
XEM 3D, XOAY BANG CHUOT: vung lam viec cua 2 canh tay trong ket_noi_tu_xa/README.md - mo 2 cua so:
    Figure 1: ROS_DOMAIN_ID=1  canhtay_moi   (goi canhtay_kit)
    Figure 2: ROS_DOMAIN_ID=2  canhtay_nhom7 (goi canhtay_nhom7)

Khong can ROS, mo trong vai giay:
    python3 ~/learnspaces/robot/vung_lam_viec/hinh/xem_3d.py

Luon hien DAY DU khoi 3D; chuot trai keo = xoay 360 do, chuot phai keo = phong to / thu nho.
Khe trong tren khoi la phan khop 1 khong quay toi (gioi han joint_1 URDF), khong phai bi cat.

Diem ve = VO (mat bien) cua vung TCP toi duoc, o luoi 6 mm, mau theo do cao z. Du lieu
domain*_3d.npz do ve_vung_lam_viec.py ghi (tinh day du, doi chieu voi cong_lenh) - URDF / world
doi thi chay lai file do truoc.
"""
import os
import sys

import numpy as np
import matplotlib
# may nay: matplotlib 3.10 o ~/.local nhung mpl_toolkits cu cua apt (/usr/lib/python3) che mat ban di
# kem -> projection='3d' bao "Unknown projection". Uu tien mpl_toolkits canh matplotlib dang dung.
import mpl_toolkits                                                # noqa: E402
mpl_toolkits.__path__.insert(0, os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)),
                                             'mpl_toolkits'))
import matplotlib.pyplot as plt                                    # noqa: E402
from matplotlib.colors import LinearSegmentedColormap              # noqa: E402

THU_MUC = os.path.dirname(os.path.abspath(__file__))
FILE = ['domain1_canhtay_moi_3d.npz', 'domain2_canhtay_nhom7_3d.npz']
XANH = LinearSegmentedColormap.from_list('xanh', ['#b7d3f6', '#3987e5', '#104281'])
CAM, XAM, CHU, CHU_PHU = '#eb6834', '#8a8983', '#0b0b0b', '#52514e'


def doc(ten_file):
    d = np.load(os.path.join(THU_MUC, ten_file))
    hinh = tuple(int(v) for v in d['hinh'])
    o = np.unpackbits(d['o'])[:np.prod(hinh)].reshape(hinh).astype(bool)
    return o, {k: d[k] for k in d.files if k not in ('o', 'hinh')}


def vo(o):
    """Cac o co it nhat 1 lang gieng (6 huong) trong -> mat bien cua khoi."""
    P = np.pad(o, 1)
    trong = P[1:-1, 1:-1, 1:-1] & P[2:, 1:-1, 1:-1] & P[:-2, 1:-1, 1:-1] & \
        P[1:-1, 2:, 1:-1] & P[1:-1, :-2, 1:-1] & P[1:-1, 1:-1, 2:] & P[1:-1, 1:-1, :-2]
    return o & ~trong


def diem_vo(o, tt):
    i = np.argwhere(vo(o))
    return tt['goc'] + (i + 0.5) * float(tt['buoc'])


def mo_cua_so(so_fig, o, tt):
    ten, dom, goi = str(tt['ten']), int(tt['dom']), str(tt['goi'])
    tcx, tcy, tr, z_san = (float(v) for v in tt['thot'])
    tcp = tt['tcp_base']
    xmin, xmax, ymin, ymax, zmin, zmax, rmax, n_toi, n_tong = tt['so']
    fig = plt.figure(num='Figure %d - domain %d  %s' % (so_fig, dom, ten), figsize=(11, 8.5),
                     facecolor='white')
    ax = fig.add_axes([0.0, 0.08, 0.86, 0.80], projection='3d')
    P = diem_vo(o, tt)
    sc = ax.scatter(P[:, 0], P[:, 1], P[:, 2], c=P[:, 2], cmap=XANH, s=2.5, alpha=0.55,
                    linewidths=0, vmin=zmin, vmax=zmax)
    # thot (tru) + san + truc khop 1 + TCP o tu the base
    t = np.linspace(0, 2 * np.pi, 90)
    for z in (0.0, z_san):
        ax.plot(tcx + tr * np.cos(t), tcy + tr * np.sin(t), z + 0 * t, color=XAM, lw=1.3)
    for a in np.linspace(0, 2 * np.pi, 12, endpoint=False):
        ax.plot([tcx + tr * np.cos(a)] * 2, [tcy + tr * np.sin(a)] * 2, [z_san, 0], color=XAM, lw=0.8)
    ax.plot([0, 0], [0, 0], [z_san, zmax], color=CHU, lw=1, ls='--')
    ax.text(0, 0, z_san - 30, 'trục khớp 1', color=CHU, fontsize=9, ha='center', va='top')
    ax.scatter(*tcp, color=CAM, s=90, edgecolors='white', linewidths=1.5, depthshade=False, zorder=10)
    ax.text(tcp[0], tcp[1], tcp[2] + 20, 'TCP tư thế base (q = 0)', color=CHU, fontsize=9)
    ax.set_xlim(xmin - 10, xmax + 10)
    ax.set_ylim(ymin - 10, ymax + 10)
    ax.set_zlim(min(z_san, zmin) - 10, zmax + 30)
    ax.set_box_aspect((xmax - xmin + 20, ymax - ymin + 20, zmax + 40 - min(z_san, zmin)))
    ax.view_init(elev=22, azim=-60)
    for f, nhan in ((ax.set_xlabel, 'x (mm)'), (ax.set_ylabel, 'y (mm)'), (ax.set_zlabel, 'z (mm)')):
        f(nhan, color=CHU_PHU)
    ax.tick_params(labelsize=8, colors=CHU_PHU)
    cb = fig.colorbar(sc, cax=fig.add_axes([0.88, 0.25, 0.018, 0.45]))
    cb.set_label('z (mm)', color=CHU_PHU)
    cb.solids.set_alpha(1)
    cb.ax.tick_params(labelsize=8, colors=CHU_PHU)

    gh = tt['gioi_han']
    fig.text(0.02, 0.955, 'Vùng làm việc  %s  ·  ROS_DOMAIN_ID=%d  (gói %s)' % (ten, dom, goi),
             fontsize=15, weight='bold', color=CHU)
    fig.text(0.02, 0.918, 'Vỏ vùng TCP tới được (ô 6 mm, màu theo z). Khớp 1–4 trong giới hạn URDF, '
             'khớp 5 = khớp 6 = 0, mọi khâu cách thớt/sàn ≥ %.0f mm.' % float(tt['bien_san']),
             fontsize=9.5, color=CHU_PHU)
    fig.text(0.02, 0.89, 'Giới hạn:  ' + '   '.join(
        'joint_%d %.1f…%.1f°' % (k + 1, gh[k][0], gh[k][1]) for k in range(4)),
        fontsize=9.5, color=CHU_PHU)
    fig.text(0.02, 0.045, 'x %.0f…%.0f  ·  y %.0f…%.0f  ·  z %.0f…%.0f mm  ·  tầm với ngang tối đa %.0f mm'
             '  ·  %.1f%% tư thế tới được' % (xmin, xmax, ymin, ymax, zmin, zmax, rmax,
                                                  100 * n_toi / n_tong), fontsize=10, color=CHU)
    fig.text(0.02, 0.015, 'Chuột trái kéo: xoay 360°   ·   chuột phải kéo: phóng to/thu nhỏ   ·   '
             'khe trống = phần khớp 1 không quay tới (giới hạn joint_1), không phải bị cắt',
             fontsize=9, color=CHU_PHU)
    return fig, len(P)


def main():
    thieu = [f for f in FILE if not os.path.exists(os.path.join(THU_MUC, f))]
    if thieu:
        raise SystemExit('Chua co %s - chay ve_vung_lam_viec.py truoc (xem dau file do).' % thieu)
    figs = []
    for k, f in enumerate(FILE, 1):
        o, tt = doc(f)
        fig, n = mo_cua_so(k, o, tt)
        figs.append(fig)
        print('Figure %d: %s - %d diem vo' % (k, str(tt['ten']), n))
    if '--luu' in sys.argv:                    # chup PNG thay vi mo cua so (kiem tra khong man hinh)
        ra = sys.argv[sys.argv.index('--luu') + 1]
        for k, fig in enumerate(figs, 1):
            fig.savefig(os.path.join(ra, 'xem_3d_fig%d.png' % k), dpi=90)
            fig.axes[0].view_init(elev=22, azim=120)          # nhin tu phia sau
            fig.savefig(os.path.join(ra, 'xem_3d_fig%d_sau.png' % k), dpi=90)
        return
    plt.show()


if __name__ == '__main__':
    main()
