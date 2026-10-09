"""
xem_3d.py - cua so matplotlib 3D cho dong_hoc_nguoc.py (khong chay truc tiep: python3 dong_hoc_nguoc.py --ve).
  Khung TRAI  "ca canh tay": que xam noi goc 8 khung DH (FK theo bang DH voi goc IK cua lenh vua chay), cham do
               = dau but, chu tren mat z = 0.
  Khung PHAI  "phong vao chu": XANH = duong mong muon (cac diem dua vao IK, vach san tu dau; net lien = viet,
               net dut = nhac but), cham xanh = cuoi moi manh, net vang = manh vua chay; DO = vet /tcp_pose
               Gazebo, them SAU MOI LAN TAY DUNG, cham do = diem dung.
  Chuot (mac dinh matplotlib 3D): keo trai = xoay, keo phai = phong to / thu nho, keo giua = dich.
  BAM (an + nha chuot trai, khong keo) vao cham cuoi lenh o khung phai -> o chu phai duoi + terminal: lenh thu
  may, toa do mong muon da khai bao, toa do /tcp_pose doc ve luc tay dung o do, 4 goc khop gui vao Gazebo.
Hinh chi them sau khi tay dung; trong luc tay chay, cho() chay vong su kien GUI nen van xoay duoc. Cua so chi
duoc dua len tren cung 1 lan luc hien (va 1 lan luc chay xong) - chuyen sang terminal thi no o yen phia sau.
"""
import math
import os
import time

import numpy as np

import dong_hoc_nguoc as dh

XANH = '#1f6fd1'        # duong MONG MUON: toa do dua vao dong hoc nguoc
DO = '#d62728'          # duong THUC TE: /tcp_pose cua Gazebo
VANG = '#f2b705'        # manh vua chay
BUOC_VE_MM = 0.05       # vet Gazebo: bo mau cach mau giu truoc < 0.05 mm (/tcp_pose ~1000 Hz, tay dung yen)
CHAM_PX = 8.0           # bam cach cham cuoi lenh <= 8 pixel moi tinh la bam trung
BAM_PX = 3.0            # an -> nha chuot trai lech <= 3 pixel = BAM; lech hon = keo de xoay
HUONG_DAN_BAM = ('BAM (khong keo) vao cham xanh / do o khung phai: xem lenh thu may,\n'
                 'toa do mong muon da khai bao, toa do /tcp_pose doc ve va 4 goc khop gui Gazebo.\n'
                 '\n'
                 'Keo chuot trai: xoay  |  keo chuot phai: phong to / thu nho  |  keo giua: dich\n'
                 'XANH = diem dua vao IK   DO = /tcp_pose (ve sau moi lan tay dung)   VANG = manh vua chay')


def nap_3d():
    """Goi TRUOC khi import matplotlib.pyplot. May co 2 ban matplotlib (apt python3-matplotlib 3.6 + pip 3.10): goi
    mpl_toolkits cua apt co __init__.py nen DE goi mpl_toolkits (namespace) cua pip -> mplot3d 3.6 import loi voi
    matplotlib 3.10 -> 'Unable to import Axes3D', khong co projection '3d' (gap 09/10/2026). Chen thu muc mpl_toolkits
    CUNG CHO voi matplotlib dang dung len dau roi dang ky Axes3D neu chua co."""
    import matplotlib
    import mpl_toolkits
    p = os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)), 'mpl_toolkits')
    if os.path.isdir(p) and p not in list(mpl_toolkits.__path__):
        try:
            mpl_toolkits.__path__.insert(0, p)
        except AttributeError:                  # __path__ kieu namespace khong co insert: da dung cho, bo qua
            pass
    from matplotlib import projections
    from mpl_toolkits.mplot3d import Axes3D
    try:
        projections.get_projection_class('3d')
    except (KeyError, ValueError):
        projections.register_projection(Axes3D)


nap_3d()
import matplotlib.pyplot as plt  # noqa: E402  (phai sau nap_3d)


def _ngat(X, giu):
    """Polyline X (n x 3) -> (x, y, z) chi noi 2 diem lien tiep CUNG giu[i]; cho ngat = NaN (1 Line3D, ve nhanh)."""
    X = np.asarray(X, float)
    giu = np.asarray(giu, bool)
    Y = np.where(giu[:, None], X, np.nan)
    return Y[:, 0], Y[:, 1], Y[:, 2]


def _ti_le_bang(ax, lo, hi):
    """Gioi han truc = hop [lo, hi] va hop ve co ti le DUNG theo mm (chu khong meo)."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(hi - lo)


def _loc(X, buoc=BUOC_VE_MM):
    """Giu mau cach mau giu truoc >= buoc (mm), luon giu mau dau + cuoi."""
    X = np.asarray(X, float).reshape(-1, 3)
    if len(X) < 3:
        return X
    giu, cuoi = [0], X[0]
    for i in range(1, len(X) - 1):
        if np.linalg.norm(X[i] - cuoi) >= buoc:
            giu.append(i)
            cuoi = X[i]
    giu.append(len(X) - 1)
    return X[giu]


class Xem3D:
    """Cua so 2 khung 3D. cac_lenh = dong_hoc_nguoc.tinh_ca_chu()."""

    def __init__(self, cac_lenh):
        self.cac_lenh = cac_lenh
        self._tuong_tac = plt.get_backend().lower() != 'agg'   # Agg (--luu-anh, test): khong ve lai moi lenh
        self._da_hien = False                                  # cua so da show() lan dau chua (xem cho())
        self.fig = plt.figure(figsize=(15, 8.6))
        if getattr(self.fig.canvas, 'manager', None) is not None:
            self.fig.canvas.manager.set_window_title('IK giai tich - canhtay_nhom7')
        self.ax_tay = self.fig.add_axes([0.0, 0.25, 0.45, 0.67], projection='3d')
        self.ax_chu = self.fig.add_axes([0.45, 0.25, 0.55, 0.67], projection='3d')
        self.trang_thai = self.fig.text(0.01, 0.985, 'chua chay lenh nao', fontsize=10, va='top', weight='bold')
        # o chu trai duoi = lenh vua chay; phai duoi = diem vua bam (chon())
        self.o_chu = self.fig.text(0.01, 0.235, '', va='top', ha='left', fontsize=8,
                                   family=['monospace', 'DejaVu Sans'])
        self.o_bam = self.fig.text(0.53, 0.235, HUONG_DAN_BAM, va='top', ha='left', fontsize=9,
                                   family=['monospace', 'DejaVu Sans'])
        self._diem = np.array([l.P[-1] for l in cac_lenh])    # cham cuoi moi lenh = cho tay dung (bam duoc)
        self._do = {}                                         # so lenh -> diem /tcp_pose luc tay dung (mm)
        self._an = None                                       # pixel luc an chuot trai tren khung phai
        # ---- duong MONG MUON (xanh), ve 1 lan tu cac diem dua vao IK cua moi lenh 1..125 ----
        X = np.vstack([l.duong() for l in cac_lenh[1:]])
        cham = np.abs(X[:, 2] - dh.Z_VIET) <= 1e-9
        khac = ~cham
        khac[1:] |= ~cham[:-1]
        khac[:-1] |= ~cham[1:]
        self.X = X
        for ax, lw in ((self.ax_tay, 1.0), (self.ax_chu, 2.0)):
            ax.plot(*_ngat(X, cham), color=XANH, lw=lw, label='mong muon - viet')
            ax.plot(*_ngat(X, khac), color=XANH, lw=lw * 0.6, ls='--', alpha=0.6, label='mong muon - nhac but')
        cuoi = np.array([l.P[-1] for l in cac_lenh[1:]])
        self.ax_chu.plot(cuoi[:, 0], cuoi[:, 1], cuoi[:, 2], 'o', color=XANH, ms=2.5, label='cuoi moi manh')
        # ---- vet DO (Gazebo), manh vua chay (vang), que tay ----
        self._vet = np.empty((0, 3))
        self._dung = np.empty((0, 3))
        self.l_vet_tay, = self.ax_tay.plot([], [], [], color=DO, lw=1.0)
        self.l_vet, = self.ax_chu.plot([], [], [], color=DO, lw=1.2, label='Gazebo /tcp_pose')
        self.l_dung, = self.ax_chu.plot([], [], [], 'o', color=DO, ms=3, label='diem dung')
        self.l_manh, = self.ax_chu.plot([], [], [], color=VANG, lw=5, alpha=0.6, label='manh vua chay')
        self.l_tay, = self.ax_tay.plot([], [], [], '-o', color='0.35', lw=3, ms=5, label='que canh tay (FK)')
        self.l_but, = self.ax_tay.plot([], [], [], 'o', color=DO, ms=7, label='dau but')
        self.l_chon, = self.ax_chu.plot([], [], [], 'o', mfc='none', mec='k', ms=13, mew=2, zorder=10)
        # ---- khung + ti le: trai = de + moi tu the tay + chu; phai = chu ----
        goc = np.vstack([np.array([K[:3, 3] for K in dh.khung_dh([*l.Q[-1], 0.0, 0.0])]) for l in cac_lenh])
        tat = np.vstack([goc, X, np.zeros((1, 3))])
        _ti_le_bang(self.ax_tay, tat.min(0) - 20.0, tat.max(0) + 20.0)
        _ti_le_bang(self.ax_chu, X.min(0) - 5.0, X.max(0) + 5.0)
        self.ax_tay.set_title('ca canh tay (que = FK bang DH voi goc IK)', fontsize=10)
        self.ax_chu.set_title('phong vao chu: XANH = mong muon, DO = Gazebo', fontsize=10)
        for ax in (self.ax_tay, self.ax_chu):
            ax.set_xlabel('x (mm)')
            ax.set_ylabel('y (mm)')
            ax.set_zlabel('z (mm)')
        self.ax_tay.view_init(elev=25, azim=-150)
        self.ax_chu.view_init(elev=60, azim=-180)
        self.ax_chu.legend(loc='upper right', fontsize=8)
        self.dat_tay(cac_lenh[0].Q[-1])
        self.fig.canvas.mpl_connect('button_press_event', self._an_chuot)
        self.fig.canvas.mpl_connect('button_release_event', self._nha_chuot)

    def dat_tay(self, q4):
        """Que tay = goc 8 khung DH (khop 5 = khop 6 = 0) o tu the q4; cham do = goc khung 7 = dau but."""
        G = np.array([K[:3, 3] for K in dh.khung_dh([*q4, 0.0, 0.0])])
        self.l_tay.set_data_3d(G[:, 0], G[:, 1], G[:, 2])
        self.l_but.set_data_3d(G[-1:, 0], G[-1:, 1], G[-1:, 2])

    def ve_lenh(self, lenh, vet, chu, trang_thai):
        """Sau khi tay DUNG o cuoi lenh: to vang duong mong muon cua lenh, them vet DO (vet = n x 4 [stamp, x, y, z mm]
        hoac None khi chi tinh) + cham do o diem dung, dat que tay vao goc IK cuoi lenh, hien chu + trang thai."""
        D = lenh.duong()
        self.l_manh.set_data_3d(D[:, 0], D[:, 1], D[:, 2])
        if vet is not None and lenh.manh is not None:     # lenh 0 di tu tu the bat ky: khong ve vet
            V = _loc(np.asarray(vet, float)[:, 1:])
            self._vet = np.vstack([self._vet, np.full((1, 3), np.nan), V])
            self._dung = np.vstack([self._dung, V[-1:]])
            for l in (self.l_vet, self.l_vet_tay):
                l.set_data_3d(self._vet[:, 0], self._vet[:, 1], self._vet[:, 2])
            self.l_dung.set_data_3d(self._dung[:, 0], self._dung[:, 1], self._dung[:, 2])
        if vet is not None:
            self._do[lenh.so] = np.asarray(vet, float)[-1, 1:].copy()
        self.dat_tay(lenh.Q[-1])
        self.o_chu.set_text(chu)
        self.trang_thai.set_text(trang_thai)
        self._ve_lai()

    # ---------------- bam vao cham cuoi lenh (khung phai) ----------------
    def _an_chuot(self, ev):
        """Nho pixel luc an chuot TRAI trong khung phai (khi thanh cong cu khong o che do phong to / keo)."""
        tb = getattr(self.fig.canvas, 'toolbar', None)
        ok = ev.inaxes is self.ax_chu and ev.button == 1 and not (tb is not None and getattr(tb, 'mode', ''))
        self._an = (ev.x, ev.y) if ok else None

    def _nha_chuot(self, ev):
        """Nha chuot trai gan cho da an (<= BAM_PX) = BAM -> chon(); keo xa hon = xoay (Axes3D tu lo), bo qua."""
        an, self._an = self._an, None
        if an is not None and ev.button == 1 and math.hypot(ev.x - an[0], ev.y - an[1]) <= BAM_PX:
            self.chon(ev.x, ev.y)

    def chon(self, px, py):
        """Bam tai pixel (px, py) (nhu MouseEvent.x/.y): cham cuoi lenh gan nhat (chieu 3D -> man hinh theo goc nhin
        hien tai) trong CHAM_PX -> danh dau + hien o chu phai duoi + in terminal thong tin MOI lenh dung o diem do.
        Khong trung -> xoa danh dau, tra ''."""
        from mpl_toolkits.mplot3d import proj3d
        P = self._diem
        x, y, _ = proj3d.proj_transform(P[:, 0], P[:, 1], P[:, 2], self.ax_chu.get_proj())
        d = np.hypot(*(self.ax_chu.transData.transform(np.column_stack([x, y])) - [px, py]).T)
        k = int(np.argmin(d))
        if d[k] > CHAM_PX:
            self.l_chon.set_data_3d([], [], [])
            self.o_bam.set_text(HUONG_DAN_BAM)
            self._ve_lai()
            return ''
        cung = np.flatnonzero(np.linalg.norm(P - P[k], axis=1) < 1e-6)   # vd ha but + het vong kin: 2 lenh
        chu = '\n\n'.join(self._chu_bam(i) for i in cung)
        self.l_chon.set_data_3d([P[k, 0]], [P[k, 1]], [P[k, 2]])
        self.o_bam.set_text(chu)
        print(chu + '\n', flush=True)
        self._ve_lai()
        return chu

    def _chu_bam(self, i):
        """Lenh i: so lenh, toa do mong muon (khai bao) cua diem cuoi, /tcp_pose doc ve luc tay dung o do + sai so,
        4 goc khop gui vao Gazebo de toi diem do (diem cuoi cua ban tin JointTrajectory, do + rad)."""
        l = self.cac_lenh[i]
        p, q = l.P[-1], l.Q[-1]
        d = [dh.chu_lenh(l).splitlines()[0],
             '  mong muon (khai bao) (%8.3f, %8.3f, %7.3f) mm' % tuple(p)]
        if i in self._do:
            g = self._do[i]
            d.append('  /tcp_pose doc ve     (%8.3f, %8.3f, %7.3f) mm   sai so %.4f mm'
                     % (g[0], g[1], g[2], np.linalg.norm(g - p)))
        else:
            d.append('  /tcp_pose doc ve     chua chay toi (tay chua dung o day)')
        d.append('  goc gui Gazebo  %s do' % dh._goc(q))
        d.append('                  [%s] rad   (q5 = q6 = 0)' % ', '.join('%7.4f' % v for v in q))
        return '\n'.join(d)

    def _ve_lai(self):
        if self._tuong_tac:
            self.fig.canvas.draw_idle()

    def cho(self, giay):
        """Giu cua so song (xoay duoc) trong `giay` giay - dong_hoc_nguoc goi lien tuc (~50 lan/s) luc cho tay dung.
        KHONG dung plt.pause: moi lan pause goi show() -> rcParams['figure.raise_window'] keo cua so len tren cung
        va lay focus -> chuyen sang terminal la cua so nhay len lai (user bao 09/10/2026). Chi show() 1 lan dau,
        sau do chay vong su kien GUI bang canvas.start_event_loop (van xu ly chuot, khong keo cua so len)."""
        if not self._tuong_tac:
            time.sleep(giay)
            return
        if not self._da_hien:
            plt.show(block=False)              # hien cua so (dua len truoc) DUNG 1 LAN
            self._da_hien = True
        if self.fig.stale:
            self.fig.canvas.draw_idle()
        self.fig.canvas.start_event_loop(giay)

    def ket_thuc(self, luu_anh=None):
        """Chay xong: luu_anh -> luu PNG; khong thi giu cua so toi khi user dong."""
        if luu_anh:
            self.fig.savefig(luu_anh, dpi=110)
        else:
            plt.show()

    def dong(self):
        plt.close(self.fig)
