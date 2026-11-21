"""Cua so matplotlib CHON DIEM tren ban do (user 07/11/2026): ve ban do .yaml cua map_saver nhu RViz (anh xam, he
toa do ban do, m), bam chuot trai ra (x, y) - cung he voi /<ten>/pose_ban_do va dich 2D Goal Pose. Chi doc file, khong
noi ROS: chay duoc ca khi Nav2 chua mo. Bam GIU roi keo ve mot huong (nhu 2D Goal Pose cua RViz, user 10/11/2026) ra them
theta (rad, nguoc chieu kim dong ho tu truc x, nhu pose_ban_do); tha chuot thi in ra terminal.

    ros2 run xe_mecanum chon_diem                          # share/xe_mecanum/ban_do/phong_lop.yaml
    ros2 run xe_mecanum chon_diem duong/dan/ban_do.yaml

Chuot trai: dat diem (thay diem cu); giu + keo: mui ten huong, theta; tha: in ra terminal. Kinh lup / mui ten 4 huong tren thanh cong cu: zoom / keo,
luc do bam chuot khong dat diem. Viet cho matplotlib 3.6 (ban apt tren may thay).
"""
import math
import os
import signal
import sys
import types

from ament_index_python.packages import get_package_share_directory
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator

from xe_mecanum.app_tinh import anh_ban_do, o_di_duoc
from xe_mecanum.tu_dinh_vi import doc_ban_do_yaml

LUOI_M = 0.5                    # m giua 2 vach luoi
CHU_KY_TIN_HIEU_MS = 200        # Tk (matplotlib 3.6) khong nhan Ctrl+C trong mainloop: nhip nay cho Python xu ly
MUI_TEN_M = 0.4                 # m: do dai mui ten truc x (do), y (xanh la) tai goc (0, 0)
MAU_DIEM = 'magenta'


def pham_vi(luoi, res, goc):
    """(xmin, xmax, ymin, ymax) m cua ban do: luoi cao x rong, o (0, 0) tai goc."""
    cao, rong = luoi.shape
    return (goc[0], goc[0] + rong * res, goc[1], goc[1] + cao * res)


def mo_ta_diem(luoi, res, goc, x, y, theta=None):
    """'x = 1.234 m, y = -0.567 m (o trong | vat can | chua quet | ngoai ban do)'; co theta (rad) thi them
    ', theta = 1.571 rad (90.0 do)' sau y."""
    c = math.floor((x - goc[0]) / res)                 # cung cach tinh o voi app_tinh.o_di_duoc
    h = math.floor((y - goc[1]) / res)
    if not (0 <= h < luoi.shape[0] and 0 <= c < luoi.shape[1]):
        loai = 'ngoài bản đồ'
    elif o_di_duoc(luoi, res, goc, x, y):
        loai = 'ô trống'
    elif luoi[h, c] < 0:
        loai = 'chưa quét'
    else:
        loai = 'vật cản'
    huong = '' if theta is None else ', theta = %.3f rad (%.1f°)' % (theta, math.degrees(theta))
    return 'x = %.3f m, y = %.3f m%s (%s)' % (x, y, huong, loai)


def ve(duong_dan_yaml):
    """Ve ban do -> (fig, ax, chuot); chuot.bam / chuot.keo / chuot.tha xu ly button_press / motion_notify /
    button_release (da noi vao canvas). Keo xa hon 1 o ban do moi tinh huong (rung tay khi bam khong ra theta)."""
    luoi, res, goc = doc_ban_do_yaml(duong_dan_yaml)
    cao, rong = luoi.shape
    ten = os.path.splitext(os.path.basename(duong_dan_yaml))[0]
    fig, ax = plt.subplots(figsize=(9, 7))
    if fig.canvas.manager is not None:
        fig.canvas.manager.set_window_title('chon_diem - ' + ten)
    # anh_ban_do: hang 0 = tren cung (y lon nhat) -> origin upper + extent dung he ban do nhu RViz
    ax.imshow(anh_ban_do(luoi, rong, cao), cmap='gray', vmin=0, vmax=255, origin='upper',
              extent=pham_vi(luoi, res, goc), interpolation='nearest')
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title(ten)
    for truc in (ax.xaxis, ax.yaxis):                   # so moi 1 m (0.5 m chu de len nhau), luoi moi 0.5 m
        truc.set_major_locator(MultipleLocator(2 * LUOI_M))
        truc.set_minor_locator(MultipleLocator(LUOI_M))
    ax.grid(True, which='both', color='0.6', linewidth=0.5, alpha=0.6)
    for dx, dy, mau in ((MUI_TEN_M, 0.0, 'red'), (0.0, MUI_TEN_M, 'green')):
        ax.annotate('', xy=(dx, dy), xytext=(0.0, 0.0),
                    arrowprops=dict(arrowstyle='->', color=mau, linewidth=2))
    # diem dang hien: ve = [dau +, chu thich, mui ten huong]; xy, theta; dang_keo = dang giu chuot trai
    tt = {'ve': [], 'mui_ten': None, 'chu': None, 'xy': None, 'theta': None, 'dang_keo': False}

    def _mo_ta():
        return mo_ta_diem(luoi, res, goc, tt['xy'][0], tt['xy'][1], tt['theta'])

    def bam(su_kien):
        if su_kien.inaxes is not ax or su_kien.button != 1 or su_kien.xdata is None:
            return
        cong_cu = getattr(fig.canvas, 'toolbar', None)
        if cong_cu is not None and str(getattr(cong_cu, 'mode', '')):   # dang zoom / keo
            return
        for a in tt['ve']:
            a.remove()
        x, y = float(su_kien.xdata), float(su_kien.ydata)
        tt.update(xy=(x, y), theta=None, mui_ten=None, dang_keo=True)
        tt['ve'] = ax.plot([x], [y], marker='+', color=MAU_DIEM, markersize=16, markeredgewidth=2)
        tt['chu'] = ax.annotate(_mo_ta(), xy=(x, y), xytext=(8, 8), textcoords='offset points', color=MAU_DIEM,
                                fontsize=10, bbox=dict(boxstyle='round', facecolor='white', alpha=0.85))
        tt['ve'].append(tt['chu'])
        fig.canvas.draw_idle()

    def keo(su_kien):
        if not tt['dang_keo'] or su_kien.inaxes is not ax or su_kien.xdata is None:
            return                                      # ra ngoai truc: giu huong cu
        x, y = tt['xy']
        dx, dy = float(su_kien.xdata) - x, float(su_kien.ydata) - y
        if math.hypot(dx, dy) < res:
            return
        tt['theta'] = math.atan2(dy, dx)
        if tt['mui_ten'] is not None:
            tt['mui_ten'].remove()
            tt['ve'].remove(tt['mui_ten'])
        tt['mui_ten'] = ax.annotate('', xy=(x + dx, y + dy), xytext=(x, y),
                                    arrowprops=dict(arrowstyle='->', color=MAU_DIEM, linewidth=2.5))
        tt['ve'].append(tt['mui_ten'])
        tt['chu'].set_text(_mo_ta())
        fig.canvas.draw_idle()

    def tha(su_kien):
        if not tt['dang_keo']:
            return
        tt['dang_keo'] = False
        print(_mo_ta(), flush=True)

    fig.canvas.mpl_connect('button_press_event', bam)
    fig.canvas.mpl_connect('motion_notify_event', keo)
    fig.canvas.mpl_connect('button_release_event', tha)
    fig.tight_layout()
    return fig, ax, types.SimpleNamespace(bam=bam, keo=keo, tha=tha)


def main():
    from rclpy.utilities import remove_ros_args          # launch them --ros-args: bo di
    doi = remove_ros_args(sys.argv)[1:]
    f = doi[0] if doi else os.path.join(get_package_share_directory('xe_mecanum'), 'ban_do', 'phong_lop.yaml')
    f = os.path.abspath(os.path.expanduser(f))
    if not os.path.isfile(f):
        sys.exit('khong co file ban do %s' % f)
    fig, _, _ = ve(f)
    for s in (signal.SIGINT, signal.SIGTERM):         # Ctrl+C, launch tat: dong cua so, plt.show() tra ve
        signal.signal(s, lambda *_: plt.close('all'))
    nhip = fig.canvas.new_timer(interval=CHU_KY_TIN_HIEU_MS)
    nhip.add_callback(lambda: None)
    nhip.start()
    print('chon_diem: ban do %s - bam chuot trai lay (x, y); bam giu roi keo ve mot huong lay them theta' % f,
          flush=True)
    plt.show()
