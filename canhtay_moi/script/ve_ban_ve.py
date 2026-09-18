"""
STAGE 2: doc canhtay_moi/script/du_lieu_kit.json -> ve 1 file PNG cho MOI chi tiet, dat ten dung ten chi tiet.
Thuan Pillow (khong can FreeCAD), nen test duoc bang pytest binh thuong.

CHAY TU GOC REPO:  canhtay/venv/bin/python canhtay_moi/script/ve_ban_ve.py
  -> canhtay_moi/ban_ve/<ten chi tiet>.png  +  canhtay_moi/ban_ve/BANG_DO_DAC.md

Moi PNG gom 4 khung nhin (truoc / tren / phai / iso), moi khung co kich thuoc rong x cao (mm)
ghi ngay tren hinh, cong 1 bang tom tat + cho trong de ghi so do thuc te.
"""
import json
import os
import sys

from PIL import Image, ImageDraw, ImageFont

JSON_VAO = 'canhtay_moi/script/du_lieu_kit.json'
THU_MUC_RA = 'canhtay_moi/ban_ve'
FONT_TTF = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
FONT_TTF_DAM = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'

W, H = 1480, 1200                 # kich thuoc anh
LE = 28                           # le ngoai
CAO_TIEU_DE = 76
CAO_CHAN = 340                    # khoi thong tin + cho ghi so do
CHAN_DAU, CHAN_DONG = 40, 23      # chua tieu de + buoc dong; dung de kiem tran (xem test)
MAU_NEN = (255, 255, 255)
MAU_NET = (20, 20, 20)
MAU_KHUNG = (170, 175, 185)
MAU_KT = (196, 62, 29)            # mau duong kich thuoc
MAU_NHAN = (60, 64, 72)
MAU_TIEU_DE = (24, 38, 64)
TEN_HUONG = {'truoc': 'NHIN TRUOC', 'tren': 'NHIN TREN', 'phai': 'NHIN PHAI', 'iso': 'PHOI CANH (ISO)'}
THU_TU = ['truoc', 'tren', 'phai', 'iso']


def nap_font(co, dam=False):
    try:
        return ImageFont.truetype(FONT_TTF_DAM if dam else FONT_TTF, co)
    except Exception:
        return ImageFont.load_default()


def bbox_duong(duong):
    """[[(x,y),...],...] -> (xmin, ymin, xmax, ymax); None neu rong."""
    xs, ys = [], []
    for d in duong:
        for x, y in d:
            xs.append(x)
            ys.append(y)
    if not xs:
        return None
    return (min(xs), min(ys), max(xs), max(ys))


def ty_le(bb, rong_px, cao_px):
    """So pixel tren 1 mm de hinh vua khung (giu dung ty le 2 truc)."""
    if bb is None:
        return 1.0
    rong_mm = max(bb[2] - bb[0], 1e-6)
    cao_mm = max(bb[3] - bb[1], 1e-6)
    return min(rong_px / rong_mm, cao_px / cao_mm)


def mui_ten(dr, p, q, mau, dai=9, rong=4):
    """Ve 1 mui ten dac tai p, huong tu q toi p."""
    import math
    goc = math.atan2(p[1] - q[1], p[0] - q[0])
    a = (p[0] - dai * math.cos(goc), p[1] - dai * math.sin(goc))
    n = (-math.sin(goc), math.cos(goc))
    dr.polygon([p, (a[0] + rong * n[0], a[1] + rong * n[1]),
                (a[0] - rong * n[0], a[1] - rong * n[1])], fill=mau)


def ve_khung_nhin(dr, ct_duong, o, ten, f_nho, f_nhan):
    """Ve 1 khung nhin trong o = (x0, y0, x1, y1), kem duong kich thuoc rong/cao."""
    x0, y0, x1, y1 = o
    dr.rectangle(o, outline=MAU_KHUNG, width=1)
    dr.text((x0 + 10, y0 + 7), ten, font=f_nhan, fill=MAU_NHAN)

    bb = bbox_duong(ct_duong)
    if bb is None:
        dr.text((x0 + 14, y0 + 40), '(khong chieu duoc)', font=f_nho, fill=(150, 150, 150))
        return
    # chua cho duong kich thuoc: trai 58 px, duoi 52 px, tren 34 px (nhan)
    ve_x0, ve_y0 = x0 + 64, y0 + 36
    ve_x1, ve_y1 = x1 - 18, y1 - 56
    s = ty_le(bb, ve_x1 - ve_x0, ve_y1 - ve_y0)
    rong_mm, cao_mm = bb[2] - bb[0], bb[3] - bb[1]
    # can giua trong vung ve
    ox = ve_x0 + ((ve_x1 - ve_x0) - rong_mm * s) / 2
    oy = ve_y0 + ((ve_y1 - ve_y0) - cao_mm * s) / 2

    def px(p):
        return (ox + (p[0] - bb[0]) * s, oy + (bb[3] - p[1]) * s)     # lat truc y

    for d in ct_duong:
        if len(d) < 2:
            continue
        dr.line([px(p) for p in d], fill=MAU_NET, width=2, joint='curve')

    tr, ph = ox, ox + rong_mm * s
    tren, duoi = oy, oy + cao_mm * s
    # --- kich thuoc NGANG (duoi hinh) ---
    yk = duoi + 26
    dr.line([(tr, duoi + 4), (tr, yk + 7)], fill=MAU_KT, width=1)
    dr.line([(ph, duoi + 4), (ph, yk + 7)], fill=MAU_KT, width=1)
    dr.line([(tr, yk), (ph, yk)], fill=MAU_KT, width=1)
    mui_ten(dr, (tr, yk), (tr + 14, yk), MAU_KT)
    mui_ten(dr, (ph, yk), (ph - 14, yk), MAU_KT)
    t = '%.2f' % rong_mm
    w_t = dr.textlength(t, font=f_nho)
    dr.rectangle([(tr + ph) / 2 - w_t / 2 - 3, yk - 9, (tr + ph) / 2 + w_t / 2 + 3, yk + 9], fill=MAU_NEN)
    dr.text(((tr + ph) / 2 - w_t / 2, yk - 8), t, font=f_nho, fill=MAU_KT)
    # --- kich thuoc DOC (ben trai) ---
    xk = tr - 30
    dr.line([(tr - 4, tren), (xk - 7, tren)], fill=MAU_KT, width=1)
    dr.line([(tr - 4, duoi), (xk - 7, duoi)], fill=MAU_KT, width=1)
    dr.line([(xk, tren), (xk, duoi)], fill=MAU_KT, width=1)
    mui_ten(dr, (xk, tren), (xk, tren + 14), MAU_KT)
    mui_ten(dr, (xk, duoi), (xk, duoi - 14), MAU_KT)
    t = '%.2f' % cao_mm
    w_t = dr.textlength(t, font=f_nho)
    dr.rectangle([xk - w_t / 2 - 3, (tren + duoi) / 2 - 9, xk + w_t / 2 + 3, (tren + duoi) / 2 + 9], fill=MAU_NEN)
    dr.text((xk - w_t / 2, (tren + duoi) / 2 - 8), t, font=f_nho, fill=MAU_KT)


def dong_thong_tin(ct):
    """Cac dong (nhan, gia tri) trong khoi chan - tach rieng de test duoc."""
    kt, tu = ct['kich_thuoc'], ct['kich_thuoc_toi_uu']
    d = [('Kich thuoc bao (he truc rieng)', '%.2f x %.2f x %.2f mm' % tuple(kt)),
         ('Kich thuoc thuc (bao nho nhat)', '%.2f x %.2f x %.2f mm' % tuple(tu)),
         ('The tich', '%.1f mm3' % ct['the_tich']),
         ('So luong trong bo lap rap', '%d cai' % ct['so_luong'])]
    if ct['lo']:
        d.append(('Duong kinh lo tron (Ø)', ', '.join('Ø%g (x%d)' % (x[0], x[1]) for x in ct['lo'][:4])))
        if len(ct['lo']) > 4:
            d.append(('', ', '.join('Ø%g (x%d)' % (x[0], x[1]) for x in ct['lo'][4:8])))
    kc = ct.get('kc_lo') or {}
    if kc:
        muc = ['Ø%s: %s' % (dk, ' / '.join('%.2f' % x for x in v[:3]))
               for dk, v in list(kc.items())[:3]]
        d.append(('Khoang cach tam lo (tam den tam)', ';  '.join(muc[:2])))
        if len(muc) > 2:
            d.append(('', ';  '.join(muc[2:])))
    if ct.get('so_mon_trong_cum', 1) > 1:
        d.append(('Ghi chu', 'la CUM gom %d chi tiet dinh lien' % ct['so_mon_trong_cum']))
    if ct.get('dung_o'):
        d.append(('Lap o vi tri', ct['dung_o'][0]))
        for x in ct['dung_o'][1:2]:
            d.append(('', x))
        if len(ct['dung_o']) > 2:
            d.append(('', '... va %d cho khac' % (len(ct['dung_o']) - 2)))
    return d


def ve_chan(dr, ct, o, f_nho, f_nhan, f_dam):
    """Khoi thong tin + cho ghi so do thuc te."""
    x0, y0, x1, y1 = o
    dr.rectangle(o, outline=MAU_KHUNG, width=1)
    dong = dong_thong_tin(ct)

    y = y0 + 14
    dr.text((x0 + 16, y), 'SO LIEU TU FILE STEP CUA KIT', font=f_dam, fill=MAU_TIEU_DE)
    y = y0 + CHAN_DAU
    rong_toi_da = 760 - 292 - 24          # cot trai dung truoc vach ngan
    for nhan, gt in dong:
        while gt and dr.textlength(gt, font=f_nhan) > rong_toi_da:
            gt = (gt.rsplit(';', 1)[0] if ';' in gt else
                  gt.rsplit(',', 1)[0] if ',' in gt else gt[:-2])
        dr.text((x0 + 16, y), nhan, font=f_nho, fill=MAU_NHAN)
        dr.text((x0 + 292, y), gt, font=f_nhan, fill=MAU_NET)
        y += CHAN_DONG

    # cot phai: cho ghi so do thuc te
    xr = x0 + 760
    dr.line([(xr - 22, y0 + 12), (xr - 22, y1 - 12)], fill=MAU_KHUNG, width=1)
    dr.text((xr, y0 + 14), 'DO THUC TE ROI DIEN VAO DAY', font=f_dam, fill=MAU_KT)
    yy = y0 + 42
    for nhan in ('Dai  (mm)', 'Rong (mm)', 'Day  (mm)', 'Lo Ø (mm)',
                 'K.cach tam lo', 'Khop kit?'):
        dr.text((xr, yy), nhan, font=f_nho, fill=MAU_NHAN)
        dr.line([(xr + 108, yy + 15), (xr + 300, yy + 15)], fill=(120, 120, 130), width=1)
        yy += 30


def ve_chi_tiet(ct):
    """1 chi tiet -> PIL.Image."""
    img = Image.new('RGB', (W, H), MAU_NEN)
    dr = ImageDraw.Draw(img)
    f_tieu_de = nap_font(30, dam=True)
    f_dam = nap_font(15, dam=True)
    f_nhan = nap_font(14, dam=True)
    f_nho = nap_font(14)

    dr.rectangle([0, 0, W, CAO_TIEU_DE], fill=(238, 241, 246))
    dr.line([(0, CAO_TIEU_DE), (W, CAO_TIEU_DE)], fill=MAU_KHUNG, width=2)
    dr.text((LE, 16), ct['ten'], font=f_tieu_de, fill=MAU_TIEU_DE)
    phu = 'don vi: mm  |  dung %d cai trong bo lap rap' % ct['so_luong']
    dr.text((LE, 50), phu, font=f_nho, fill=MAU_NHAN)

    top = CAO_TIEU_DE + 14
    day = H - CAO_CHAN - 10
    rong_o = (W - 2 * LE - 14) // 2
    cao_o = (day - top - 14) // 2
    for i, h in enumerate(THU_TU):
        cx = LE + (i % 2) * (rong_o + 14)
        cy = top + (i // 2) * (cao_o + 14)
        ve_khung_nhin(dr, ct['hinh'].get(h, []), (cx, cy, cx + rong_o, cy + cao_o),
                      TEN_HUONG[h], f_nho, f_nhan)
    ve_chan(dr, ct, (LE, H - CAO_CHAN, W - LE, H - 16), f_nho, f_nhan, f_dam)
    return img


def ten_file(ten):
    """Giu nguyen ten chi tiet lam ten file, chi bo ky tu khong hop le."""
    return ten.replace('/', '-').strip() + '.png'


def bang_do_dac(ds):
    """Sinh noi dung BANG_DO_DAC.md de user dien so do thuc te."""
    d = ['# Bảng đo đạc thực tế — kit 6 DOF\n',
         'Sinh tự động từ `canhtay_moi/nguon/2. 6 DOF ARM ASSEMBLY.step` (bản xuất đầy đủ: 246 solid,',
         '198 món, 23 loại chi tiết, đủ 6 servo và toàn bộ ốc/tán/long đen).\n',
         'Mỗi chi tiết có 1 ảnh cùng tên trong thư mục này. Bạn cầm thước kẹp đo món thật rồi',
         'điền vào cột **Đo thực tế**.\n',
         'Cột "Kit" là số lấy từ file STEP — chưa chắc đúng với robot của bạn, đó là việc cần kiểm.\n',
         '| # | Chi tiết | SL | Kit: Dài × Rộng × Dày (mm) | Lỗ Ø (mm) | K.cách tâm lỗ (mm) | Đo thực tế | Khớp? |',
         '|---|---|---|---|---|---|---|---|']
    for i, ct in enumerate(ds, 1):
        lo = ', '.join('Ø%g' % x[0] for x in ct['lo'][:4]) or '—'
        kc = ct.get('kc_lo') or {}
        skc = '; '.join('Ø%s: %s' % (dk, '/'.join('%.1f' % x for x in v[:2]))
                        for dk, v in list(kc.items())[:2]) or '—'
        d.append('| %d | `%s` | %d | %.2f × %.2f × %.2f | %s | %s |  |  |'
                 % (i, ct['ten'], ct['so_luong'], *ct['kich_thuoc_toi_uu'], lo, skc))

    servo = [c for c in ds if c['ten'] == 'Servo 3']
    if servo and servo[0].get('dung_o'):
        d += ['', '## 6 servo ứng với 6 khớp', '',
              'Cùng một loại servo (`Servo 3`) dùng 6 lần. Tên trong file STEP ↔ khớp trong bảng DH:',
              '', '| Tên trong file STEP | Khớp |', '|---|---|']
        for x in sorted(servo[0]['dung_o']):
            khop, _, ten = x.partition(' | ')
            d.append('| `%s` | %s |' % (ten or khop, khop if ten else '—'))

    d += ['',
          '## Cách đo cho khớp với số trong bảng',
          '',
          '- Cột "Kit" là **kích thước bao nhỏ nhất** (oriented bounding box) — tức chiều dài/rộng/dày',
          '  thật của món đó, không phụ thuộc nó nằm nghiêng thế nào trong bộ lắp ráp.',
          '- Đo bằng thước kẹp, lấy tới 0.1 mm. Đo 2–3 lần ở vị trí khác nhau rồi lấy số hay lặp lại nhất.',
          '- Lỗ tròn: đo bằng hàm trong của thước kẹp, hoặc lùa mũi khoan vào thử.',
          '- **Khoảng cách tâm lỗ** là số dễ đo và quan trọng nhất: đo mép-tới-mép giữa 2 lỗ cùng cỡ',
          '  rồi cộng 1 đường kính lỗ, hoặc đo trực tiếp từ tâm nếu có mũi nhọn. Số này quyết định',
          '  chiều dài đốt trong bảng DH, sai 1 mm là lệch cả cánh tay.',
          '- Cột "Khớp?" ghi `OK` nếu lệch dưới 0.5 mm, ghi số lệch nếu khác.',
          '',
          '## Xong rồi thì làm gì',
          '',
          'Nhắn cho Claude bảng này đã điền. Những số lệch sẽ được sửa vào',
          '`cad/khung_robot/thong_so.py` và `ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro`',
          '(xem `docs/HUONG_DAN_XEM_VA_SUA_KICH_THUOC.md`), rồi mới sửa bảng DH + số xung khớp',
          'bên ROS2.']
    return '\n'.join(d) + '\n'


def main():
    goc = os.getcwd()
    with open(os.path.join(goc, JSON_VAO)) as f:
        du_lieu = json.load(f)
    ra = os.path.join(goc, THU_MUC_RA)
    os.makedirs(ra, exist_ok=True)
    ds = du_lieu['chi_tiet']
    for ct in ds:
        img = ve_chi_tiet(ct)
        p = os.path.join(ra, ten_file(ct['ten']))
        img.save(p)
        print('PNG|%-34s| %d KB' % (ten_file(ct['ten']), os.path.getsize(p) // 1024))
    with open(os.path.join(ra, 'BANG_DO_DAC.md'), 'w') as f:
        f.write(bang_do_dac(ds))
    print('DA VE %d file PNG + BANG_DO_DAC.md trong %s' % (len(ds), THU_MUC_RA))


if __name__ == '__main__':
    main()
