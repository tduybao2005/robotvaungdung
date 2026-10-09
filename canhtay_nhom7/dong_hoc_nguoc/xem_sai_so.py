"""
xem_sai_so.py - cua so matplotlib so sanh 2 duong cua canhtay_nhom7, nhin tu tren xuong (x phai, y len, mm):
  XANH = DUONG MONG MUON: duong cong ve tu PHUONG TRINH tung manh (dong_hoc_nguoc.QuyDao.mau_day) + cham
         xanh = cac NUT P[i] (mm) dua vao dong hoc nguoc
  DO   = DUONG THUC TE  : diem cuoi tay tren Gazebo, doc tu topic /tcp_pose
Net lien = but cham mat (viet), net dut = nhac but. Bam chuot trai vao 1 net -> hien toa do, doan A -> B cua
quy dao (2 nut), goc + van toc khop IK tai A, B, goc xoay A -> B va PHUONG TRINH manh chua doan do; bam vao
net DO thi hien them sai so toi duong XANH.

Khong chay file nay truc tiep - goi qua dong_hoc_nguoc.py:
    python3 dong_hoc_nguoc.py --ve                  # tinh IK, in bang, gui quy dao, mo cua so nay
    python3 dong_hoc_nguoc.py --chi-tinh --ve       # chi xem duong mong muon + goc khop (khong Gazebo)
    python3 dong_hoc_nguoc.py --ve --luu-anh a.png  # khong mo cua so: ghi toi khi viet xong roi luu anh

LUONG DU LIEU
    dong_hoc_nguoc.py : QuyDao = manh (phuong trinh) + nut P (N x 3 mm) --IK--> Q, Qd (N x 4 rad, rad/s)
                        --JointTrajectory (positions + velocities)--> arm_controller (Gazebo)
    Gazebo            : /tcp_pose (PointStamped, met, ~1000 Hz) --> GhiTcp (luong ROS nen) --> GhiMau
    Cua so            : hen gio 250 ms --> XemSaiSo.cap_nhat(): doc GhiMau, tinh sai so mau moi, ve lai DO
    Chuot             : XemSaiSo.chon() --> diem gan nhat tren duong XANH day --> doan j, manh, tham so s
                        --> o chu thong tin + in ra terminal

CAC PHAN TRONG FILE
    PHAN 1  hinh hoc thuan (chi numpy): chieu diem len doan thang, doan gan nhat, sai so, tach net lien/dut
    PHAN 2  ghi mau Gazebo: GhiMau (loc mau, "di toi diem dau" / "theo quy dao", viet xong), GhiTcp (ROS)
    PHAN 3  cua so: XemSaiSo (ve, cap nhat, bam chuot, o tick an/hien) va chay()
QUY UOC: doan j = phan duong cong tu nut P[j] toi nut P[j+1] = "net A -> B" voi A = P[j], B = P[j+1], nam tren
manh qd.doan_manh[j] tu s = qd.doan_s[j][0] toi qd.doan_s[j][1]; goc / van toc khop IK tai A, B la Q[j], Q[j+1] /
Qd[j], Qd[j+1] (khop 1..4; khop 5 = khop 6 = 0). Nhan vong/pha cua doan j = nhan cua nut j+1 (QuyDao.nhan).
"""
import threading
import time

import numpy as np

import dong_hoc_nguoc as dh

XANH = '#1f6fd1'        # duong MONG MUON: toa do dua vao dong hoc nguoc
DO = '#d62728'          # duong THUC TE: /tcp_pose cua Gazebo
NHAC_Z_MM = 5.0         # mau Gazebo z >= 5 mm coi la nhac but (nhu kiem_gazebo_tdbao.py)
BUOC_MAU_MM = 0.05      # mau Gazebo cach mau ghi truoc < 0.05 mm thi bo (/tcp_pose ~1000 Hz, tay dung yen)
BAT_DAU_MM = 2.0        # tay da toi cach P[0] <= 2 mm roi bat dau roi xa P[0] -> tu day moi "theo quy dao"
XONG_MM, XONG_S = 1.0, 2.0      # da theo quy dao + dung cach P[-1] <= 1 mm lien 2 s = viet xong
CHAM_PX = 8.0           # bam cach duong <= 8 pixel moi tinh la bam trung duong
BUOC_VE_MM = 0.25       # duong XANH day: doan cong lay diem <= 0.25 mm tu phuong trinh (lech duong cong <= 0.0023 mm)
KIEU_MANH = {2: 'đoạn thẳng', 3: 'cong bậc 2'}                      # so diem dieu khien -> ten
PHUONG_TRINH = {2: 'C(s) = (1 − s)·P₀ + s·P₁', 3: 'C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂'}
CHU_PHA = {dh.PHA_DI: 'đi trên cao', dh.PHA_HA: 'hạ bút', dh.PHA_VIET: 'viết', dh.PHA_NHAC: 'nhấc bút'}
HUONG_DAN = ('Bấm chuột trái vào một nét (xanh hoặc đỏ) để xem toạ độ, đoạn A → B, góc khớp IK và phương '
             'trình mảnh.\n'
             'Thanh công cụ: kính lúp = phóng to vùng chọn, mũi tên 4 chiều = kéo, ngôi nhà = về khung đầu.\n'
             'Ô tick góc phải dưới: ẩn/hiện từng màu (nét đang ẩn thì không bấm trúng).')


# ===========================================================================
#  PHAN 1 - HINH HOC THUAN (chi numpy, khong ROS / matplotlib -> test de)
# ===========================================================================
_chieu = dh.chieu_len_doan  # chieu diem len doan thang - CUNG 1 ham voi dong_hoc_nguoc.lech_noi_suy


def doan_gan_nhat(x, P):
    """Doan j (P[j] -> P[j+1]) gan diem x nhat. x co k = 2 hoac 3 thanh phan -> dung k cot dau cua P.
    Tra (j, u, c, d): u vi tri tren doan (0 = A, 1 = B), c diem gan nhat tren doan, d khoang cach."""
    x = np.asarray(x, float)
    P = np.asarray(P, float)[:, :len(x)]
    d, u, C = _chieu(x, P[:-1], P[1:])
    j = int(np.argmin(d[0]))
    return j, float(u[0, j]), C[0, j], float(d[0, j])


def kc_toi_duong(X, P, khoi=256):
    """SAI SO: khoang cach 3D tu moi mau X (n x 3 mm) toi duong mong muon (polyline P, N x 3 mm).
    Tinh tung khoi `khoi` mau -> bo nho chi ~khoi x N x 3 so du X rat dai."""
    X, P = np.asarray(X, float).reshape(-1, 3), np.asarray(P, float)
    ra = [_chieu(X[i:i + khoi], P[:-1], P[1:])[0].min(axis=1) for i in range(0, len(X), khoi)]
    return np.concatenate(ra) if ra else np.empty(0)


def tach_cham(X, cham):
    """Tach polyline X (n x 3) thanh 2 duong de ve, moi duong la (x, y) co NaN o cho bi ngat:
      net_cham: chi noi 2 diem lien tiep CUNG cham (cham[i] True)            -> ve net lien
      net_khac: cac doan con lai, ke ca doan chuyen tiep cham <-> khong cham  -> ve net dut
    NaN lam matplotlib ngat duong nhung van la 1 Line2D: ve nhanh va net dut chay lien mach."""
    X = np.asarray(X, float).reshape(-1, 3)
    cham = np.asarray(cham, bool)
    ngoai = ~cham
    khac = ngoai.copy()
    khac[1:] |= ngoai[:-1]                                     # diem ngay SAU 1 diem khong cham
    khac[:-1] |= ngoai[1:]                                     # diem ngay TRUOC 1 diem khong cham
    return ((np.where(cham, X[:, 0], np.nan), np.where(cham, X[:, 1], np.nan)),
            (np.where(khac, X[:, 0], np.nan), np.where(khac, X[:, 1], np.nan)))


# ===========================================================================
#  PHAN 2 - GHI MAU GAZEBO
# ===========================================================================
class GhiMau:
    """Kho mau /tcp_pose (mm). Luong ROS goi them(), luong cua so goi lay() -> moi truy cap qua _khoa.
    Chia 2 giai doan:
      'truoc' : tay dang di tu tu the cu TOI diem dau quy dao P[0] -> KHONG tinh sai so (ve xam cham)
      'theo'  : tay da toi gan P[0] (<= BAT_DAU_MM) va bat dau ROI XA P[0] (da qua diem gan P[0] nhat)
                tro di -> tinh sai so (ve DO). Doi qua diem gan nhat de vai mm cuoi cua doan di toi (khong
                nam tren duong mong muon) khong lot vao sai so.
    xong = True khi da 'theo' va dau tay dung cach P[-1] <= XONG_MM lien XONG_S giay."""

    def __init__(self, P):
        P = np.asarray(P, float)
        self.dau, self.cuoi = P[0], P[-1]
        self._khoa = threading.Lock()
        self.truoc, self.theo = [], []          # list mau [x, y, z] mm
        self.hien_tai = None                    # mau moi nhat (ke ca mau bi loc) - vong tron tren cua so
        self.xong = False
        self._da_theo = False
        self._gan_dau_nhat = np.inf             # khoang cach nho nhat toi P[0] tu dau toi gio (mm)
        self._mau_cuoi = None                   # mau ghi gan nhat (de loc mau trung)
        self._gan_cuoi_tu = None                # luc bat dau dung gan P[-1]

    def them(self, p, bay_gio):
        """1 mau p = (x, y, z) mm luc bay_gio (giay, dong ho tang dan). Tra True neu mau duoc ghi."""
        p = np.asarray(p, float)
        with self._khoa:
            self.hien_tai = p
            if not self._da_theo:                              # cho tay toi P[0] roi bat dau roi P[0]
                kc = np.linalg.norm(p - self.dau)
                if self._gan_dau_nhat <= BAT_DAU_MM and kc > self._gan_dau_nhat + 0.01:
                    self._da_theo, self._mau_cuoi = True, None # da qua diem gan P[0] nhat: mau nay luon ghi
                self._gan_dau_nhat = min(self._gan_dau_nhat, kc)
            if self._da_theo:                                  # dem gio dung o diem cuoi (ke ca mau bi loc)
                if np.linalg.norm(p - self.cuoi) <= XONG_MM:
                    if self._gan_cuoi_tu is None:
                        self._gan_cuoi_tu = bay_gio
                    self.xong = self.xong or bay_gio - self._gan_cuoi_tu >= XONG_S
                else:
                    self._gan_cuoi_tu = None
            if self._mau_cuoi is not None and np.linalg.norm(p - self._mau_cuoi) < BUOC_MAU_MM:
                return False                                   # tay gan nhu dung yen: bo
            (self.theo if self._da_theo else self.truoc).append(p)
            self._mau_cuoi = p
            return True

    def lay(self):
        """Ban sao an toan cho luong cua so."""
        with self._khoa:
            return {'truoc': np.array(self.truoc, float).reshape(-1, 3),
                    'theo': np.array(self.theo, float).reshape(-1, 3),
                    'hien_tai': None if self.hien_tai is None else self.hien_tai.copy(),
                    'xong': self.xong}


class GhiTcp:
    """Nghe /tcp_pose (geometry_msgs/PointStamped, met, frame base_link) o 1 luong nen -> GhiMau (mm).
    Ban tin frame khac bo. rclpy chua init thi tu init, va dong() tu shutdown."""

    def __init__(self, ghi):
        import rclpy
        from geometry_msgs.msg import PointStamped
        from rclpy.executors import SingleThreadedExecutor
        self.ghi = ghi
        self._tu_init = not rclpy.ok()
        if self._tu_init:
            rclpy.init()
        self.node = rclpy.create_node('xem_sai_so')
        self.node.create_subscription(PointStamped, '/tcp_pose', self._nhan, 1000)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self.node)
        self._luong = threading.Thread(target=self._ex.spin, daemon=True)
        self._luong.start()

    def _nhan(self, m):
        if m.header.frame_id == 'base_link':
            self.ghi.them((m.point.x * 1000.0, m.point.y * 1000.0, m.point.z * 1000.0), time.monotonic())

    def dong(self):
        import rclpy
        self._ex.shutdown()
        # Executor.shutdown() cua rclpy Jazzy tra ve NGAY (khong doi viec dang chay) trong khi luong spin con
        # o trong code C++ (cho ban tin / chay callback, /tcp_pose ~1000 Hz). Luong do con song luc Python
        # thoat -> bi pthread_exit giua code C++ -> 'terminate called without an active exception', ma thoat
        # 134 (06/10/2026: 1/6 lan). Doi luong thoat (do duoc < 1 ms) truoc khi huy node.
        self._luong.join(timeout=5.0)
        self.node.destroy_node()
        if self._tu_init:
            rclpy.try_shutdown()


# ===========================================================================
#  PHAN 3 - CUA SO MATPLOTLIB
# ===========================================================================
def _goc(q, dau=False):
    """Mang goc (do) -> chu '[   8.00,   16.00, ...]'; dau=True luon co dau +/- (dung cho goc xoay)."""
    return '[' + ', '.join(('%+7.2f' if dau else '%7.2f') % v for v in q) + ']'


def chu_trang_thai(d, sai_so, co_ros):
    """Dong trang thai tren cua so: d = GhiMau.lay(), sai_so (mm) = sai so cua cac mau d['theo']."""
    if not co_ros:
        return 'Chỉ đường mong muốn (--chi-tinh): không nối Gazebo, không có đường đỏ.'
    if d['hien_tai'] is None:
        return 'Chưa nhận /tcp_pose — Gazebo canhtay_nhom7 đã chạy chưa? Cùng ROS_DOMAIN_ID chưa?'
    if not len(d['theo']):
        return 'Tay đang đi từ tư thế cũ tới điểm đầu quỹ đạo (đoạn này không tính sai số)…'
    chu = '%s · %d mẫu Gazebo · sai số tới đường mong muốn: TB %.3f mm, lớn nhất %.3f mm' % (
        'ĐÃ VIẾT XONG' if d['xong'] else 'đang viết', len(sai_so), sai_so.mean(), sai_so.max())
    cham = d['theo'][:, 2] < NHAC_Z_MM
    if cham.any():
        chu += ' (lúc z < 5 mm: lớn nhất %.3f mm)' % sai_so[cham].max()
    return chu


class XemSaiSo:
    """Cua so so sanh. qd = dong_hoc_nguoc.QuyDao: manh (phuong trinh), nut P (N x 3 mm) dua vao IK, t (N, s),
    goc Q (N x 4 rad) va van toc Qd (N x 4 rad/s) khop IK. ros=True: nghe /tcp_pose NGAY khi tao (tao TRUOC
    khi gui quy dao de khong sot mau dau); ros=False: chi ve duong mong muon."""

    def __init__(self, qd, ros=True):
        import matplotlib.pyplot as plt
        from matplotlib.widgets import CheckButtons
        self.qd = qd
        self.P, self.t, self.Q, self.Qd = qd.P, qd.t, qd.Q, qd.Qd
        self.vong, self.pha = qd.nhan()                     # nhan cua doan di VAO moi nut
        self.X, self.doan_X, self.s_X = qd.mau_day(BUOC_VE_MM)   # duong XANH day, lay tu phuong trinh manh
        self.ghi = GhiMau(self.P)
        self.co_ros = bool(ros)
        self.tcp = GhiTcp(self.ghi) if ros else None
        self.sai_so = np.empty(0)                           # sai so (mm) tung mau 'theo', cung thu tu
        self._da_tinh = 0                                   # so mau 'theo' da tinh sai so
        self._hen = None                                    # hen gio cap nhat (chi khi co ROS)

        # ---- bo cuc: tren = mat z = 0 nhin tu tren; duoi trai = o chu (toi 10 dong); duoi phai = chu giai + o tick ----
        self.fig = plt.figure(figsize=(13, 9))
        if getattr(self.fig.canvas, 'manager', None) is not None:
            self.fig.canvas.manager.set_window_title('xem sai so - canhtay_nhom7')
        # khung ve tu y = 0.42: so truc + chu 'x (mm)' chiem ~0.05 ben duoi -> khong de len dong trang thai
        ax = self.ax = self.fig.add_axes([0.05, 0.42, 0.93, 0.51])
        self.ax_chu = self.fig.add_axes([0.01, 0.01, 0.77, 0.33])
        self.ax_chu.axis('off')
        self.chu_tt = self.fig.text(0.01, 0.345, '', fontsize=9, color='0.2')   # ngay tren o chu (dinh 0.34)
        # o chu: font dong deu cho cot so thang hang. DejaVu Sans Mono (monospace mac dinh) THIEU mot so chu
        # Viet co dau (a/e/o co mu kem dau sac/huyen/hoi/nga, vd U+1EBF U+1EC3 U+1ED1 -> hien o vuong) ->
        # matplotlib lay chu thieu tu DejaVu Sans (cung kieu net, rong ~0.61 em so voi 0.60 em -> cot so van
        # thang; di kem matplotlib nen may nao cung co).
        self.o_chu = self.ax_chu.text(0.0, 1.0, HUONG_DAN, va='top', ha='left',
                                      family=['monospace', 'DejaVu Sans'],
                                      fontsize=9, transform=self.ax_chu.transAxes)

        # ---- duong XANH (mong muon): ve 1 lan TU PHUONG TRINH (self.X day); net lien = but cham mat (z = Z_VIET),
        #      net dut = nhac but; cham xanh = nut dua vao IK (controller noi spline bac 3 giua 2 nut) ----
        (xv, yv), (xn, yn) = tach_cham(self.X, np.abs(self.X[:, 2] - dh.Z_VIET) <= 1e-9)
        self.l_m_viet, = ax.plot(xv, yv, color=XANH, lw=2.6, zorder=2, label='Mong muốn – viết (phương trình)')
        self.l_m_nhac, = ax.plot(xn, yn, color=XANH, lw=1.0, ls='--', alpha=0.6, zorder=2,
                                 label='Mong muốn – nhấc bút')
        self.l_nut, = ax.plot(self.P[:, 0], self.P[:, 1], 'o', color=XANH, ms=2.5, zorder=3,
                              label='Nút đưa vào IK (%d)' % len(self.P))
        # ---- duong DO (Gazebo): rong luc dau, cap_nhat() do du lieu vao; mong hon XANH va nam tren ----
        self.l_g_truoc, = ax.plot([], [], color='0.6', lw=0.8, ls=':', zorder=3,
                                  label='Gazebo – tới điểm đầu (không tính)')
        self.l_g_viet, = ax.plot([], [], color=DO, lw=1.0, zorder=4, label='Gazebo – z < 5 mm')
        self.l_g_nhac, = ax.plot([], [], color=DO, lw=0.6, ls='--', alpha=0.7, zorder=4,
                                 label='Gazebo – nhấc bút (z ≥ 5 mm)')
        self.l_hien_tai, = ax.plot([], [], 'o', mfc='none', mec=DO, ms=10, mew=1.5, zorder=5,
                                   label='đầu tay hiện tại')
        # ---- danh dau lan bam: vet doan A -> B, cham + chu A/B, dau x cho bam, vecto sai so (den) ----
        self.l_ab, = ax.plot([], [], color=XANH, lw=8, alpha=0.3, solid_capstyle='round', zorder=1)
        self.l_diem_ab, = ax.plot([], [], 'o', color=XANH, ms=6, zorder=6)
        self.chu_a = ax.annotate('A', (0, 0), xytext=(5, 5), textcoords='offset points', color=XANH,
                                 fontweight='bold', visible=False, zorder=7)
        self.chu_b = ax.annotate('B', (0, 0), xytext=(5, 5), textcoords='offset points', color=XANH,
                                 fontweight='bold', visible=False, zorder=7)
        self.l_bam, = ax.plot([], [], 'x', color='k', ms=10, mew=2, zorder=8)
        self.l_loi, = ax.plot([], [], color='k', lw=1.2, zorder=8)

        # ---- khung: vua ca duong mong muon + le 8 mm; thanh cong cu matplotlib de phong to / keo ----
        lo, hi = self.X[:, :2].min(axis=0) - 8.0, self.X[:, :2].max(axis=0) + 8.0
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect('equal', adjustable='datalim')
        ax.grid(True, alpha=0.3)
        ax.set_xlabel('x (mm)')
        ax.set_ylabel('y (mm)')
        ax.set_title('canhtay_nhom7 nhìn từ trên xuống — XANH: đường cong mong muốn (phương trình) + nút đưa vào '
                     'động học ngược · ĐỎ: toạ độ thực tế Gazebo /tcp_pose', fontsize=10)
        self.chu_giai = self.fig.legend(handles=[self.l_m_viet, self.l_m_nhac, self.l_nut, self.l_g_viet,
                                                 self.l_g_nhac, self.l_g_truoc, self.l_hien_tai],
                                        loc='upper right', bbox_to_anchor=(0.995, 0.34), fontsize=8)
        # ---- o tick an/hien tung mau (duoi chu giai) + bat su kien chuot ----
        self.ax_nut = self.fig.add_axes([0.80, 0.02, 0.19, 0.12])
        self.nut = CheckButtons(self.ax_nut, ['Mong muốn (xanh)', 'Gazebo (đỏ)'], [True, True])
        self.nut.on_clicked(self._bat_tat)
        self.fig.canvas.mpl_connect('button_press_event', self._bam)

    # ---------------- cap nhat duong DO (hen gio 250 ms goi) ----------------
    def cap_nhat(self):
        """Do mau Gazebo vao duong DO, tinh sai so cho phan MOI (khong tinh lai mau cu), dong trang thai."""
        d = self.ghi.lay()
        G = d['theo']
        if len(G) > self._da_tinh:
            self.sai_so = np.concatenate([self.sai_so, kc_toi_duong(G[self._da_tinh:], self.X)])
            self._da_tinh = len(G)
        (xv, yv), (xn, yn) = tach_cham(G, G[:, 2] < NHAC_Z_MM)
        self.l_g_viet.set_data(xv, yv)
        self.l_g_nhac.set_data(xn, yn)
        self.l_g_truoc.set_data(d['truoc'][:, 0], d['truoc'][:, 1])
        h = d['hien_tai']
        self.l_hien_tai.set_data(([h[0]], [h[1]]) if h is not None else ([], []))
        self.chu_tt.set_text(chu_trang_thai(d, self.sai_so, self.co_ros))
        self.fig.canvas.draw_idle()

    # ---------------- bam chuot ----------------
    def _bam(self, ev):
        """Chuot trai trong khung ve, khi thanh cong cu KHONG o che do phong to/keo -> chon()."""
        if ev.inaxes is not self.ax or ev.button != 1:
            return
        tb = getattr(self.fig.canvas, 'toolbar', None)
        if tb is not None and getattr(tb, 'mode', ''):
            return
        self.chon(ev.x, ev.y)

    def chon(self, px, py):
        """Bam tai (px, py) = toa do PIXEL tren canvas (nhu MouseEvent.x/.y). Uu tien mau DO (Gazebo) gan
        nhat trong CHAM_PX px; khong co thi doan XANH gan nhat. Duong dang an khong bam trung.
        Tra chu thong tin vua hien ('' = khong trung duong nao, xoa danh dau)."""
        mau = self.ghi.lay()['theo']
        if self.l_g_viet.get_visible() and len(mau):
            G = self.ax.transData.transform(mau[:, :2])            # mm -> pixel
            dg = np.hypot(G[:, 0] - px, G[:, 1] - py)
            k = int(np.argmin(dg))
            if dg[k] <= CHAM_PX:
                return self._chon_gazebo(mau[k])
        if self.l_m_viet.get_visible():
            i, u, _, d = doan_gan_nhat([px, py], self.ax.transData.transform(self.X[:, :2]))
            if d <= CHAM_PX:
                return self._chon_mong_muon(i, u)
        self._xoa_danh_dau()
        return ''

    def _tren_duong(self, i, u):
        """Doan polyline day X[i] -> X[i+1], vi tri u (0..1) tren no -> (doan j, tham so s, diem C(s) DUNG tren
        phuong trinh manh cua doan j)."""
        j = int(self.doan_X[i])
        s = float(self.s_X[i, 0] + u * (self.s_X[i, 1] - self.s_X[i, 0]))
        return j, s, self.qd.manh[self.qd.doan_manh[j]].diem(s)[0]

    def _chon_mong_muon(self, i, u):
        j, s, c = self._tren_duong(i, u)                              # diem bam tren duong cong cua doan A -> B
        self._danh_dau(j, c, None)
        return self._hien(self._chu_doan(j) +
                          '\nĐiểm bấm trên đường mong muốn = (%.3f, %.3f, %.3f) mm   (s = %.3f)' % (*c, s))

    def _chon_gazebo(self, g):
        i, u, _, _ = doan_gan_nhat(g, self.X)                         # 3D: cho duong XANH gan mau DO nhat
        j, s, c = self._tren_duong(i, u)
        e = g - c
        self._danh_dau(j, g, c)
        return self._hien(self._chu_doan(j) +
                          '\nGazebo (mẫu bấm) = (%.3f, %.3f, %.3f) mm' % tuple(g) +
                          '\n  điểm gần nhất trên đường mong muốn = (%.3f, %.3f, %.3f) mm   (s = %.3f)' % (*c, s) +
                          '\n  sai số = %.3f mm  (dx %+.3f, dy %+.3f, dz %+.3f mm)'
                          % (np.linalg.norm(e), e[0], e[1], e[2]))

    def _chu_doan(self, j):
        """Thong tin doan j = net A -> B: toa do A, B (mm), goc khop IK tai A, B, goc xoay A -> B (do), van toc khop
        gui kem tai A, B (do/s) va PHUONG TRINH manh chua doan (diem dieu khien, s dau / cuoi cua doan)."""
        A, B = self.P[j], self.P[j + 1]
        qa, qb = np.degrees(self.Q[j]), np.degrees(self.Q[j + 1])
        k = int(self.qd.doan_manh[j])
        m, (s0, s1) = self.qd.manh[k], self.qd.doan_s[j]
        return ('Đoạn #%d: điểm %d → %d · vòng %d · %s · t = %.2f → %.2f s\n'
                '  A = (%8.3f, %8.3f, %8.3f) mm   q_A = %s độ\n'
                '  B = (%8.3f, %8.3f, %8.3f) mm   q_B = %s độ\n'
                '  góc khớp xoay A → B: Δq = %s độ   (khớp 1..4; khớp 5 = khớp 6 = 0)\n'
                '  vận tốc khớp gửi kèm: ω_A = %s độ/s   ω_B = %s độ/s\n'
                'Mảnh #%d (%s, dài %.2f mm; đoạn này s = %.3f → %.3f): %s\n  %s'
                % (j + 1, j, j + 1, self.vong[j + 1], CHU_PHA[self.pha[j + 1]], self.t[j], self.t[j + 1],
                   A[0], A[1], A[2], _goc(qa), B[0], B[1], B[2], _goc(qb), _goc(qb - qa, dau=True),
                   _goc(np.degrees(self.Qd[j])), _goc(np.degrees(self.Qd[j + 1])),
                   k + 1, KIEU_MANH[len(m.C)], m.dai, s0, s1, PHUONG_TRINH[len(m.C)],
                   '   '.join('P%s = (%.3f, %.3f, %.3f)' % ('₀₁₂'[i], c[0], c[1], c[2]) for i, c in enumerate(m.C))))

    def _danh_dau(self, j, bam, loi):
        """Vet day doan A -> B (theo duong cong), cham + chu A/B, dau x o cho bam; loi (diem tren duong XANH) ->
        vecto sai so."""
        A, B = self.P[j], self.P[j + 1]
        i = np.flatnonzero(self.doan_X == j)                          # cac doan polyline day cua doan j
        self.l_ab.set_data(self.X[i[0]:i[-1] + 2, 0], self.X[i[0]:i[-1] + 2, 1])
        self.l_diem_ab.set_data([A[0], B[0]], [A[1], B[1]])
        for chu, p in ((self.chu_a, A), (self.chu_b, B)):
            chu.xy = (p[0], p[1])
            chu.set_visible(True)
        self.l_bam.set_data([bam[0]], [bam[1]])
        if loi is None:
            self.l_loi.set_data([], [])
        else:
            self.l_loi.set_data([bam[0], loi[0]], [bam[1], loi[1]])

    def _xoa_danh_dau(self):
        for l in (self.l_ab, self.l_diem_ab, self.l_bam, self.l_loi):
            l.set_data([], [])
        self.chu_a.set_visible(False)
        self.chu_b.set_visible(False)
        self.o_chu.set_text(HUONG_DAN)
        self.fig.canvas.draw_idle()

    def _hien(self, chu):
        """Hien chu thong tin o duoi cua so + in ra terminal (de chep lai)."""
        self.o_chu.set_text(chu)
        print(chu + '\n', flush=True)
        self.fig.canvas.draw_idle()
        return chu

    def _bat_tat(self, _nhan=None):
        """O tick: an/hien tung mau. Duong dang an thi chon() bo qua."""
        mm, gz = self.nut.get_status()
        for l in (self.l_m_viet, self.l_m_nhac, self.l_nut):
            l.set_visible(mm)
        for l in (self.l_g_viet, self.l_g_nhac, self.l_g_truoc, self.l_hien_tai):
            l.set_visible(gz)
        self.fig.canvas.draw_idle()

    # ---------------- chay / dong ----------------
    def chay(self, luu_anh=None, het_gio=600.0):
        """Mo cua so, chan toi khi user dong -> 0. luu_anh='a.png': KHONG mo cua so - co ROS thi cho toi khi
        tay viet xong (toi da het_gio s), luu anh, in dong trang thai; tra 0 neu xong (hoac khong ROS), 1 neu het gio."""
        import matplotlib.pyplot as plt
        if self.co_ros:
            self._hen = self.fig.canvas.new_timer(interval=250)
            self._hen.add_callback(self.cap_nhat)
            self._hen.start()
        self.cap_nhat()
        if luu_anh is None:
            plt.show()
            return 0
        if self.co_ros:
            het = time.monotonic() + het_gio
            while not self.ghi.xong and time.monotonic() < het:
                time.sleep(0.25)
            self.cap_nhat()
        self.fig.savefig(luu_anh, dpi=150)
        print(self.chu_tt.get_text(), flush=True)
        return 0 if (not self.co_ros or self.ghi.xong) else 1

    def dong(self):
        """Tat hen gio, dung nghe ROS, dong cua so. Goi nhieu lan khong sao."""
        import matplotlib.pyplot as plt
        if self._hen is not None:
            self._hen.stop()
            self._hen = None
        if self.tcp is not None:
            self.tcp.dong()
            self.tcp = None
        plt.close(self.fig)


def chay(qd, ros=True, luu_anh=None):
    """Tao cua so -> chay -> dong. Dung cho --chi-tinh --ve (khong can tao truoc khi gui quy dao)."""
    xem = XemSaiSo(qd, ros=ros)
    try:
        return xem.chay(luu_anh)
    finally:
        xem.dong()
