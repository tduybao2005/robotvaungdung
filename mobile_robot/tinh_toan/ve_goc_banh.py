"""Ve alpha, beta, gamma, l cua 4 banh xe mecanum (nhin tu TREN xuong, x_R sang phai, y_R len tren -> banh 1, 4 o
tren, alpha duong; banh 2, 3 o duoi, alpha am). So va HUONG lay tu xe_mecanum/dong_hoc.py goc_banh - cung ham Gazebo va
xe that dung, nen hinh khong lech voi code:

    cd mobile_robot && source ros2/install/setup.bash && python3 tinh_toan/ve_goc_banh.py   # -> tinh_toan/anh_goc_banh/*.png

Goc duong = nguoc chieu kim dong ho (note.md). alpha: tu x_R toi doan l. beta: tu doan l (keo dai) toi truc banh
huong RA NGOAI. gamma: tu huong lan cua banh (khi phi > 0) toi truc con lan dang cham san.
Con lan CHAM SAN (duoi day banh, net lien, dung cho gamma) cheo NGUOC con lan tren DINH banh (net dut): nhin tu tren
thay con lan dinh tao chu X, con lan cham san tao hinh thoi.
"""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                     # noqa: E402
from matplotlib.lines import Line2D                 # noqa: E402
from matplotlib.patches import FancyArrowPatch, Rectangle   # noqa: E402
import numpy as np                                  # noqa: E402

from xe_mecanum import dong_hoc as dh               # noqa: E402
from xe_mecanum import hinh_hoc as hh               # noqa: E402

TS = hh.doc()
TEN = {1: 'trước-trái', 2: 'trước-phải', 3: 'sau-phải', 4: 'sau-trái'}
THU_MUC = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'anh_goc_banh')
MAU = {'l': '#1f6fd1', 'a': '#d1361f', 'b': '#7b2fbf', 'g': '#c77c02', 'truc': '#7b2fbf', 'lan': '#c77c02',
       'con_lan': '#6b4a1e', 'dinh': '#2a9d8f', 'kt': '#444'}
plt.rcParams['font.family'] = 'DejaVu Sans'


def thong_tin(so):
    a, b, g, l = dh.goc_banh(TS, so)
    cx, cy = hh.tam_banh(TS, so)[:2]
    tx, ty, _ = hh.truc_khop(so)
    dx, dy, _ = hh.huong_con_lan_cham_san(hh.loai(TS, so))
    return dict(a=a, b=b, g=g, l=l * 1000, c=(cx, cy), truc=math.atan2(ty, tx), lan=a + b - math.pi / 2,
                con_lan=math.atan2(dy, dx))


def mui_ten(ax, p0, goc, dai, mau, rong=1.6, nhan=None, lech=(0, 0), **k):
    p1 = (p0[0] + dai * math.cos(goc), p0[1] + dai * math.sin(goc))
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle='-|>', mutation_scale=12, color=mau, lw=rong, zorder=5))
    if nhan:
        ax.text(p1[0] + lech[0], p1[1] + lech[1], nhan, color=mau, fontsize=9, ha='center', va='center',
                clip_on=True, **k)


def cung(ax, c, r, a0, a1, mau, nhan, r_nhan):
    """Cung tron tu goc a0 toi a1 (rad, di dung chieu dau cua a1 - a0) co mui ten o dau cuoi."""
    t = np.linspace(a0, a1, 80)
    x, y = c[0] + r * np.cos(t), c[1] + r * np.sin(t)
    ax.plot(x[:-4], y[:-4], color=mau, lw=1.8, zorder=6)
    ax.add_patch(FancyArrowPatch((x[-6], y[-6]), (x[-1], y[-1]), arrowstyle='-|>', mutation_scale=11, color=mau,
                                 lw=1.8, zorder=6))
    tm = (a0 + a1) / 2
    ax.text(c[0] + r_nhan * math.cos(tm), c[1] + r_nhan * math.sin(tm), nhan, color=mau, fontsize=10.5,
            ha='center', va='center', fontweight='bold', zorder=7,
            bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.85))


def do_dai(ax, p0, p1, nhan, lech):
    """Duong kich thuoc giua 2 tam banh, dich ra ngoai mot doan `lech` (mm)."""
    a = (p0[0] + lech[0], p0[1] + lech[1])
    b = (p1[0] + lech[0], p1[1] + lech[1])
    for p, q in ((p0, a), (p1, b)):
        ax.plot([p[0], q[0]], [p[1], q[1]], color=MAU['kt'], lw=0.7, ls=':', zorder=2)
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle='<|-|>', mutation_scale=9, color=MAU['kt'], lw=1.1, zorder=5))
    goc = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    goc = goc - 180 if goc > 90 else goc + 180 if goc < -90 else goc
    ax.text((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, nhan, color=MAU['kt'], fontsize=9, ha='center', va='center',
            rotation=goc, zorder=7, clip_on=True, bbox=dict(boxstyle='round,pad=0.12', fc='white', ec='none'))


def ve_xe(ax, noi_bat=None, nhan_banh=True):
    m = TS['mica']
    ax.add_patch(Rectangle((-m['doc_x'] / 2, -m['ngang_y'] / 2), m['doc_x'], m['ngang_y'], fc='#eef1f4',
                           ec='#8a96a3', lw=1.2, zorder=1))
    d, w = TS['banh']['duong_kinh'], TS['banh']['day']
    for so in sorted(hh.BANH):
        t = thong_tin(so)
        cx, cy = t['c']
        chon = so == noi_bat
        ax.add_patch(Rectangle((cx - d / 2, cy - w / 2), d, w, fc='#fde9c9' if chon else '#d5d9de',
                               ec='#333' if chon else '#777', lw=1.8 if chon else 1.0, zorder=2))
        k = 0.42 * d
        for goc, kieu in ((-t['con_lan'], '--'), (t['con_lan'], '-')):   # dinh banh (doi xung qua x), cham san
            ax.plot([cx - k * math.cos(goc), cx + k * math.cos(goc)], [cy - k * math.sin(goc), cy + k * math.sin(goc)],
                    color=MAU['dinh'] if kieu == '--' else MAU['con_lan'], ls=kieu,
                    lw=1.6 if chon else 1.0, alpha=1 if chon else 0.7, zorder=3)
        if nhan_banh:
            ax.text(cx, cy + (1 if cy > 0 else -1) * (w / 2 + 9), 'bánh %d' % so, ha='center', va='center',
                    fontsize=9.5, fontweight='bold' if chon else 'normal', color='#222' if chon else '#666',
                    clip_on=True)
    if nhan_banh:                                      # khung phong to: khong ve kich thuoc / truc xe
        c1, c2, c4 = thong_tin(1)['c'], thong_tin(2)['c'], thong_tin(4)['c']
        do_dai(ax, c4, c1, 'tâm 1 – tâm 4: %.2f mm' % math.dist(c1, c4), (0, 33))
        do_dai(ax, c1, c2, 'tâm 1 – tâm 2: %.2f mm' % math.dist(c1, c2), (52, 0))
        ax.legend(handles=[Line2D([], [], color=MAU['dinh'], ls='--',
                                  label='con lăn trên ĐỈNH bánh (nhìn từ trên: chữ X)'),
                           Line2D([], [], color=MAU['con_lan'], label='con lăn CHẠM SÀN (dưới đáy, dùng cho γ)')],
                  loc='upper center', bbox_to_anchor=(0.5, -0.09), ncol=2, fontsize=8.5, frameon=False)
        ax.plot(0, 0, 'ko', ms=4, zorder=6)
        mui_ten(ax, (0, 0), 0.0, 55, '#222', 1.4, 'x_R (tới trước)', (0, -8))
        mui_ten(ax, (0, 0), math.pi / 2, 35, '#222', 1.4, 'y_R', (-10, 0))


def ve_banh(so):
    t = thong_tin(so)
    cx, cy = t['c']
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 6.2), gridspec_kw={'width_ratios': [1.25, 1]})
    fig.suptitle('Bánh %d (%s):  α = %+.2f°   β = %+.2f°   γ = %+.2f°   l = %.2f mm'
                 % (so, TEN[so], math.degrees(t['a']), math.degrees(t['b']), math.degrees(t['g']), t['l']),
                 fontsize=14, fontweight='bold')

    # --- khung trai: ca xe, l va alpha
    ve_xe(ax1, so)
    ax1.plot([0, cx], [0, cy], color=MAU['l'], lw=2.4, zorder=4)
    ben = t['a'] + math.copysign(math.pi / 2, t['a'])        # phia KHONG co cung alpha
    ax1.text(cx * 0.55 + 11 * math.cos(ben), cy * 0.55 + 11 * math.sin(ben),
             'l = %.2f mm' % t['l'], color=MAU['l'], fontsize=10, fontweight='bold', ha='center', va='center',
             rotation=math.degrees(t['a']) if abs(t['a']) < math.pi / 2 else math.degrees(t['a']) - 180,
             bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.85), zorder=7)
    cung(ax1, (0, 0), 26, 0.0, t['a'], MAU['a'], 'α = %+.2f°' % math.degrees(t['a']),
         40 if abs(t['a']) < math.pi / 2 else 50)
    ax1.set_title('Nhìn từ trên: α đo từ x_R tới đoạn l (ngược kim đồng hồ = dương)', fontsize=10.5)
    ax1.set_xlim(-125, 135)
    ax1.set_ylim(-122, 132)

    # --- khung phai: phong to banh, beta va gamma
    ve_xe(ax2, so, nhan_banh=False)
    keo_dai = 40
    ax2.plot([cx - 30 * math.cos(t['a']), cx + keo_dai * math.cos(t['a'])],
             [cy - 30 * math.sin(t['a']), cy + keo_dai * math.sin(t['a'])], color=MAU['l'], lw=1.6, ls='--',
             zorder=4)
    ax2.text(cx + (keo_dai + 5) * math.cos(t['a']), cy + (keo_dai + 5) * math.sin(t['a']), 'l kéo dài',
             color=MAU['l'], fontsize=9, ha='center', va='center')
    nb = t['truc'] + math.copysign(math.pi / 2, t['b'])          # phia doi dien cung beta
    mui_ten(ax2, (cx, cy), t['truc'], 36, MAU['truc'], 2.0, 'trục bánh\n(ra ngoài)',
            (13 * math.cos(nb), 13 * math.sin(nb)))
    ng = t['lan'] - math.copysign(math.pi / 2, t['g'])           # phia doi dien cung gamma
    mui_ten(ax2, (cx, cy), t['lan'], 34, MAU['lan'], 2.0, 'hướng lăn\nkhi φ̇ > 0', (9 * math.cos(ng), 9 * math.sin(ng)))
    cung(ax2, (cx, cy), 24, t['a'], t['a'] + t['b'], MAU['b'], 'β = %+.2f°' % math.degrees(t['b']), 31)
    cung(ax2, (cx, cy), 15, t['lan'], t['lan'] + t['g'], MAU['g'], 'γ = %+.2f°' % math.degrees(t['g']), 22)
    ax2.text(cx - 26 * math.cos(t['con_lan']) * (1 if cx > 0 else -1), cy - 26 * math.sin(t['con_lan']) *
             (1 if cx > 0 else -1), 'trục con lăn\nchạm sàn', color=MAU['con_lan'], fontsize=8.5, ha='center',
             va='center')
    ax2.set_title('Phóng to bánh %d: β (l kéo dài → trục bánh), γ (hướng lăn → trục con lăn)' % so, fontsize=10.5)
    ax2.set_xlim(cx - 55, cx + 55)
    ax2.set_ylim(cy - 50, cy + 50)
    for ax in (ax1, ax2):
        ax.set_aspect('equal')
        ax.set_xlabel('x_R (mm)')
        ax.set_ylabel('y_R (mm)')
        ax.grid(alpha=0.25)
    fig.text(0.5, 0.012, 'Số tính từ kích thước đo trong kich_thuoc.md (thong_so.yaml) bằng xe_mecanum/dong_hoc.py '
             '(goc_banh) — cùng hàm Gazebo dùng. Góc dương = ngược chiều kim đồng hồ.', ha='center', fontsize=8.5,
             color='#555')
    fig.subplots_adjust(left=0.05, right=0.985, top=0.86, bottom=0.16, wspace=0.18)
    duong_dan = os.path.join(THU_MUC, 'banh_%d.png' % so)
    fig.savefig(duong_dan, dpi=130)
    plt.close(fig)
    return duong_dan


def ve_tong_hop():
    fig, (ax, bang) = plt.subplots(1, 2, figsize=(14, 6.2), gridspec_kw={'width_ratios': [1.15, 1]})
    ve_xe(ax)
    for so in sorted(hh.BANH):
        t = thong_tin(so)
        cx, cy = t['c']
        ax.plot([0, cx], [0, cy], color=MAU['l'], lw=1.8, zorder=4)
        cung(ax, (0, 0), 18 + 4 * so, 0.0, t['a'], MAU['a'], 'α%d' % so,
             34 + 4 * so if so in (1, 2) else 30 + 4 * so)
    ax.text(-62, -30, 'tâm 1 – tâm 3 (chéo):\n%.2f mm = 2·l' % math.dist(thong_tin(1)['c'], thong_tin(3)['c']),
            color=MAU['l'], fontsize=9, ha='center', va='center',
            bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.85), zorder=7)
    ax.set_title('Cả 4 bánh: đoạn l và α (bánh 1, 4 ở trên: α > 0; bánh 2, 3 ở dưới: α < 0)', fontsize=10.5)
    ax.set_xlim(-125, 135)
    ax.set_ylim(-122, 132)
    ax.set_aspect('equal')
    ax.grid(alpha=0.25)
    ax.set_xlabel('x_R (mm)')
    ax.set_ylabel('y_R (mm)')
    bang.axis('off')
    hang = [['Bánh', 'α (°)', 'β (°)', 'γ (°)', 'l (mm)']]
    for so in sorted(hh.BANH):
        t = thong_tin(so)
        hang.append(['%d %s' % (so, TEN[so]), '%+.2f' % math.degrees(t['a']), '%+.2f' % math.degrees(t['b']),
                     '%+.2f' % math.degrees(t['g']), '%.2f' % t['l']])
    b = bang.table(cellText=hang[1:], colLabels=hang[0], loc='center', cellLoc='center')
    b.auto_set_font_size(False)
    b.set_fontsize(12)
    b.scale(1, 2.2)
    for (r, c), o in b.get_celld().items():
        if r == 0:
            o.set_facecolor('#dfe6ee')
            o.set_text_props(fontweight='bold')
    c = {so: thong_tin(so)['c'] for so in sorted(hh.BANH)}
    bang.text(0.5, 0.1, 'Khoảng cách tâm bánh:\n1–4 (trước–sau) = %.2f mm,   1–2 (trái–phải) = %.2f mm,\n'
              '1–3 (chéo) = %.2f mm = 2·l.   r = %.3f m.\nGóc dương = ngược chiều kim đồng hồ'
              % (math.dist(c[1], c[4]), math.dist(c[1], c[2]), math.dist(c[1], c[3]), hh.ban_kinh_m(TS)),
              ha='center', va='center', fontsize=10, color='#444', transform=bang.transAxes)
    fig.suptitle('Tham số α, β, γ, l của 4 bánh (tính từ kích thước đo, cùng hàm Gazebo dùng)', fontsize=14,
                 fontweight='bold')
    fig.subplots_adjust(left=0.05, right=0.985, top=0.88, bottom=0.15, wspace=0.05)
    duong_dan = os.path.join(THU_MUC, 'tong_hop.png')
    fig.savefig(duong_dan, dpi=130)
    plt.close(fig)
    return duong_dan


if __name__ == '__main__':
    os.makedirs(THU_MUC, exist_ok=True)
    for so in sorted(hh.BANH):
        print(ve_banh(so))
    print(ve_tong_hop())
