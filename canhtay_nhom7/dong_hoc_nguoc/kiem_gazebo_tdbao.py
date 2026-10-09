"""
Kiem dong_hoc_nguoc.py tren Gazebo THAT: ghi /tcp_pose trong luc canhtay_nhom7 viet "TDBAO", so voi vien
chu Arial. Chay script nay TRUOC dong_hoc_nguoc.py, cung ROS_DOMAIN_ID:
    python3 kiem_gazebo_tdbao.py &         # doi tay viet xong (toi da --het-gio giay)
    python3 dong_hoc_nguoc.py
    python3 kiem_gazebo_tdbao.py --tu-file kiem_chung/tdbao_tcp.npy   # cham lai mau da luu, khong can ROS
Chi xet mau tu luc but cham mat lan dau (bo doan tay di tu tu the cu toi chu). Vien chu = phuong trinh font
(dong_hoc_nguoc.manh_chu) lay mau dung tren tung manh. Tieu chi (DAT = exit 0):
  (a) moi mau z < 5 mm cach vien chu <= 1.5 mm          (khong ve lung tung ngoai net)
  (b) moi diem vien chu (lay mau 1 mm, ke ca dinh goc) co mau z < 3 mm cach <= 1.5 mm   (khong bo sot net)
  (c) >= 90% mau z < 5 mm co |z| <= 1 mm                 (viet dung mat z = 0)
  (d) z lon nhat trong [13, 18] mm                       (nhac but ~15 mm)
  (e) moi dinh goc nhon (30) co mau z < 1 mm cach <= 0.10 mm   (khong cat goc; cach cu 1 mm: 0.369 mm)
Luu kiem_chung/tdbao_gazebo.png (net Gazebo de len vien Arial) va kiem_chung/tdbao_tcp.npy (--tu-file: khong luu).
"""
import argparse
import os
import sys
import time

import numpy as np

import dong_hoc_nguoc as dh

KIEM_CHUNG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'kiem_chung')


def ghi(het_gio):
    """Mau /tcp_pose (mm) tu luc chay toi khi tay dung yen 2 s o diem cuoi quy dao (sau khi da viet)."""
    import rclpy
    from geometry_msgs.msg import PointStamped
    dich = dh.duong_but(dh.manh_chu())[-1].diem(1.0)[0]   # nhac but tren cuoi vong O trong
    mau = []

    def nhan(m):
        if m.header.frame_id == 'base_link':
            mau.append((m.point.x * 1000.0, m.point.y * 1000.0, m.point.z * 1000.0))

    rclpy.init()
    node = rclpy.create_node('kiem_gazebo_tdbao')
    node.create_subscription(PointStamped, '/tcp_pose', nhan, 1000)
    bat_dau, da_viet, dung_tu = time.monotonic(), False, None
    try:
        while time.monotonic() - bat_dau < het_gio:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not mau:
                continue
            p = np.array(mau[-1])
            da_viet = da_viet or p[2] < 1.0
            if da_viet and np.linalg.norm(p - dich) < 1.0:
                dung_tu = dung_tu or time.monotonic()
                if time.monotonic() - dung_tu > 2.0:
                    return np.array(mau), True
            else:
                dung_tu = None
        return np.array(mau).reshape(-1, 3), False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def so_sanh(mau):
    from scipy.spatial import cKDTree
    vien = np.vstack(dh.net_chu(buoc=0.2))
    can = np.vstack(dh.net_chu(buoc=1.0))
    dinh = dh.dinh_goc_nhon(dh.manh_chu())
    thap, sat, cham = mau[mau[:, 2] < 5.0], mau[mau[:, 2] < 3.0], mau[mau[:, 2] < 1.0]
    goc = cKDTree(cham[:, :2]).query(dinh)[0] if len(cham) else np.full(len(dinh), np.inf)
    return {'a': cKDTree(vien).query(thap[:, :2])[0].max() if len(thap) else np.inf,
            'b': cKDTree(sat[:, :2]).query(can)[0].max() if len(sat) else np.inf,
            'c': float(np.mean(np.abs(thap[:, 2]) <= 1.0)) if len(thap) else 0.0,
            'd': float(mau[:, 2].max()),
            'e': float(goc.max()), 'e_tb': float(goc.mean())}


def ve_anh(mau, duong):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(11, 3.6), dpi=150)
    for v in dh.net_chu():
        ax.plot(v[:, 0], v[:, 1], color='0.8', lw=4, zorder=1)
    cao, thap = mau[mau[:, 2] >= 5.0], mau[mau[:, 2] < 5.0]
    ax.plot(cao[:, 0], cao[:, 1], '.', ms=0.4, color='0.55', zorder=2)
    sc = ax.scatter(thap[:, 0], thap[:, 1], c=thap[:, 2], s=0.4, cmap='coolwarm', vmin=-2, vmax=2, zorder=3)
    fig.colorbar(sc, ax=ax, label='z (mm)')
    ax.set_xlim(125, 295)
    ax.set_ylim(-30, 30)
    ax.set_aspect('equal')
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('y (mm)')
    ax.set_title('canhtay_nhom7 viet "TDBAO" tren Gazebo: xam day = vien Arial, mau = /tcp_pose z < 5 mm')
    fig.savefig(duong, bbox_inches='tight')
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description='kiem dong_hoc_nguoc.py tren Gazebo that')
    ap.add_argument('--het-gio', type=float, default=600.0)
    ap.add_argument('--tu-file', metavar='NPY', help='cham lai mau /tcp_pose da luu (mm, n x 3), khong can ROS')
    a = ap.parse_args(argv)
    if a.tu_file:
        mau, xong = np.load(a.tu_file).reshape(-1, 3), True
        print('doc %d mau tu %s' % (len(mau), a.tu_file))
    else:
        mau, xong = ghi(a.het_gio)
        print('ghi %d mau /tcp_pose; %s' % (len(mau), 'tay da viet xong' if xong else 'HET GIO truoc khi viet xong'))
    dau = np.flatnonzero(mau[:, 2] < 1.0) if len(mau) else []
    if len(dau) == 0:
        print('KET QUA: HONG - khong thay but cham mat lan nao')
        return 1
    mau = mau[dau[0]:]
    kq = so_sanh(mau)
    dat = {'xong': xong, 'a': kq['a'] <= 1.5, 'b': kq['b'] <= 1.5, 'c': kq['c'] >= 0.9,
           'd': 13.0 <= kq['d'] <= 18.0, 'e': kq['e'] <= 0.10}
    print('(a) mau gan mat xa vien chu nhat %.3f mm (<= 1.5)  %s' % (kq['a'], 'OK' if dat['a'] else 'FAIL'))
    print('(b) diem vien chu xa mau nhat     %.3f mm (<= 1.5)  %s' % (kq['b'], 'OK' if dat['b'] else 'FAIL'))
    print('(c) ti le |z| <= 1 mm khi viet    %.3f    (>= 0.9)  %s' % (kq['c'], 'OK' if dat['c'] else 'FAIL'))
    print('(d) z lon nhat sau khi bat dau    %.2f mm ([13,18]) %s' % (kq['d'], 'OK' if dat['d'] else 'FAIL'))
    print('(e) dinh goc nhon xa mau nhat     %.3f mm (<= 0.10, TB %.3f)  %s'
          % (kq['e'], kq['e_tb'], 'OK' if dat['e'] else 'FAIL'))
    if not a.tu_file:
        os.makedirs(KIEM_CHUNG, exist_ok=True)
        np.save(os.path.join(KIEM_CHUNG, 'tdbao_tcp.npy'), mau)
        ve_anh(mau, os.path.join(KIEM_CHUNG, 'tdbao_gazebo.png'))
    print('KET QUA: %s' % ('DAT' if all(dat.values()) else 'HONG'))
    return 0 if all(dat.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
