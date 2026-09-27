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

TI_LE = 3                         # phong to ca ban ve: net day hon, chu to hon, in ra doc duoc
W, H = 1480 * TI_LE, 1200 * TI_LE  # kich thuoc anh
LE = 28 * TI_LE                   # le ngoai
CAO_TIEU_DE = 76 * TI_LE
CAO_CHAN = 364 * TI_LE            # khoi thong tin + cho ghi so do (du 13 dong: `Servo 3` dai nhat)
CHAN_DAU, CHAN_DONG = 40 * TI_LE, 23 * TI_LE   # chua tieu de + buoc dong; kiem tran (xem test)
MAU_NEN = (255, 255, 255)
MAU_NET = (20, 20, 20)
MAU_KHUNG = (170, 175, 185)
MAU_KT = (196, 62, 29)            # mau duong kich thuoc
MAU_NHAN = (60, 64, 72)
MAU_TIEU_DE = (24, 38, 64)
MAU_LO = (18, 104, 60)            # mau nhan duong kinh lo + dau tam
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


def mui_ten(dr, p, q, mau, dai=9 * TI_LE, rong=4 * TI_LE):
    """Ve 1 mui ten dac tai p, huong tu q toi p."""
    import math
    goc = math.atan2(p[1] - q[1], p[0] - q[0])
    a = (p[0] - dai * math.cos(goc), p[1] - dai * math.sin(goc))
    n = (-math.sin(goc), math.cos(goc))
    dr.polygon([p, (a[0] + rong * n[0], a[1] + rong * n[1]),
                (a[0] - rong * n[0], a[1] - rong * n[1])], fill=mau)


def loc_lo_ve(lo2d, bb):
    """Bo cac muc KHONG phai lo that truoc khi ghi Ø len hinh.

    Hai thu phai bo, neu khong ban ve se noi doi:
      - goc luon / vanh ngoai: mat tru nhung Ø gan bang ca chi tiet (vi du Ø53.79 tren
        `5. holder` chinh la ban kinh bo tron than ngon kim, khong phai lo khoan duoc).
      - lo cua chi tiet khac dinh kem, tam roi ra ngoai duong bao hinh chieu.
    """
    if not lo2d or bb is None:
        return []
    gioi_han = 0.85 * min(bb[2] - bb[0], bb[3] - bb[1])
    ra = []
    for d, x, y in lo2d:
        if d > gioi_han:
            continue
        if not (bb[0] - 0.5 <= x <= bb[2] + 0.5 and bb[1] - 0.5 <= y <= bb[3] + 0.5):
            continue
        ra.append((float(d), float(x), float(y)))
    return ra


def gom_theo_duong_kinh(lo):
    """{Ø: [(x, y), ...]} sap theo Ø giam dan - de ghi nhan kieu '4x Ø3.00' nhu ban ve co khi."""
    g = {}
    for d, x, y in lo:
        g.setdefault(d, []).append((x, y))
    return dict(sorted(g.items(), key=lambda kv: -kv[0]))


def cap_gan_nhat(diem, d=0.0):
    """Cap 2 tam gan nhau nhat + khoang cach - dung so DE DO NHAT bang thuoc kep.

    Bo cap cach nhau duoi 0.9 duong kinh (dung nguong voi `doc_kit.khoang_cach_lo`):
    do khong phai 2 lo canh nhau ma la 2 lo NAM CHONG LEN NHAU theo huong nhin, chieu
    xuong thi trung cho. Khong bo thi hinh ghi "0.50" trong khi bang ghi 9.55/9.90/10.26.
    """
    toi_thieu = 0.9 * d
    tot = None
    for i in range(len(diem)):
        for j in range(i + 1, len(diem)):
            k = ((diem[i][0] - diem[j][0]) ** 2 + (diem[i][1] - diem[j][1]) ** 2) ** 0.5
            if k < toi_thieu:
                continue
            if tot is None or k < tot[2]:
                tot = (diem[i], diem[j], k)
    return tot


def _cham(hop, ds):
    return any(not (hop[2] < h[0] or hop[0] > h[2] or hop[3] < h[1] or hop[1] > h[3]) for h in ds)


def _doan_cat(p1, p2, ds, n=24):
    """Doan thang p1->p2 co di xuyen o chu nao khong (lay mau n diem - du cho viec nay).

    Nhan Ø dat xong roi nhung DUONG GIONG van co the cat ngang chu kich thuoc, lam so
    bi dut khuc. Kiem ca doan chu khong chi kiem diem cuoi."""
    for i in range(n + 1):
        t = i / n
        x, y = p1[0] + (p2[0] - p1[0]) * t, p1[1] + (p2[1] - p1[1]) * t
        if any(h[0] <= x <= h[2] and h[1] <= y <= h[3] for h in ds):
            return True
    return False


def _ra_khoi_hop(p, v, hop):
    """Do dai can di tu p theo huong v de ra khoi hinh chu nhat `hop` (px).

    Ra khoi hcn la cat MOT bien, nen lay `min` cua hai truc. Lay `max` la doi tia phai
    vuot ca hai bien: voi huong gan nam ngang no day nhan di xa gap 5 lan, van ra ngoai
    khung nhin roi bi bo -> mat sach nhan Ø (dung loi da gap o hinh `2. Base`).
    """
    ts = []
    if v[0] > 1e-9:
        ts.append((hop[2] - p[0]) / v[0])
    elif v[0] < -1e-9:
        ts.append((hop[0] - p[0]) / v[0])
    if v[1] > 1e-9:
        ts.append((hop[3] - p[1]) / v[1])
    elif v[1] < -1e-9:
        ts.append((hop[1] - p[1]) / v[1])
    ts = [t for t in ts if t > 0]
    return min(ts) if ts else 0.0


def ve_lo(dr, lo, bb, px, s, vung, f_nho, da_chiem=()):
    """Dau tam moi lo + nhan 'nx Ø..' co duong giong + kich thuoc tam-tam.

    Nhan luon dat NGOAI duong bao chi tiet roi moi giong vao lo: dat de len hinh thi
    chu lan vao net ve, doc khong ra - dung cai loi ma ban ve cu mac phai.

    `px` doi mm -> pixel, `s` = px tren 1 mm, `vung` = (x0,y0,x1,y1) gioi han duoc ve.
    """
    nhom = gom_theo_duong_kinh(lo)
    if not nhom:
        return
    cx, cy = (bb[0] + bb[2]) / 2.0, (bb[1] + bb[3]) / 2.0
    g1, g2 = px((bb[0], bb[1])), px((bb[2], bb[3]))
    bao = (min(g1[0], g2[0]), min(g1[1], g2[1]), max(g1[0], g2[0]), max(g1[1], g2[1]))
    da_dat = list(da_chiem)        # duong kich thuoc da ve truoc: nhan Ø phai tranh, khong thi
    r_dau = 3.0 * TI_LE            # chu chong len nhau thanh "4 25.00 0" doc khong ra

    for d, diem in nhom.items():
        for x, y in diem:                                   # dau tam chu thap tren MOI lo
            p = px((x, y))
            r = max(r_dau, min(d * s / 2.0, 7.0 * TI_LE))
            dr.line([(p[0] - r, p[1]), (p[0] + r, p[1])], fill=MAU_LO, width=TI_LE)
            dr.line([(p[0], p[1] - r), (p[0], p[1] + r)], fill=MAU_LO, width=TI_LE)

        # nhan: giong toi lo nam xa tam chi tiet nhat (huong do thoang nhat)
        x, y = max(diem, key=lambda q: (q[0] - cx) ** 2 + (q[1] - cy) ** 2)
        t = ('%dx Ø%.2f' % (len(diem), d)) if len(diem) > 1 else ('Ø%.2f' % d)
        w_t, h_t = dr.textlength(t, font=f_nho), 15 * TI_LE
        p = px((x, y))
        pc = px((cx, cy))
        vx, vy = p[0] - pc[0], p[1] - pc[1]
        if (vx * vx + vy * vy) ** 0.5 < 1e-6:
            vx, vy = 1.0, -1.0
        n = (vx * vx + vy * vy) ** 0.5
        vx, vy = vx / n, vy / n
        L0 = _ra_khoi_hop(p, (vx, vy), bao) + 6 * TI_LE     # ra khoi duong bao chi tiet truoc da
        r0 = max(d * s / 2.0, r_dau)
        dat = None
        for nghiem_ngat in (True, False):     # vong 2 chap nhan duong giong cat chu, con hon bo han
            for buoc in range(16):
                L = L0 + buoc * 11 * TI_LE
                ax, ay = p[0] + vx * L, p[1] + vy * L
                hop = (ax - w_t / 2 - 3 * TI_LE, ay - h_t / 2, ax + w_t / 2 + 3 * TI_LE, ay + h_t / 2)
                if not (hop[0] >= vung[0] and hop[2] <= vung[2]
                        and hop[1] >= vung[1] and hop[3] <= vung[3]) or _cham(hop, da_dat):
                    continue
                if nghiem_ngat and _doan_cat((p[0] + vx * r0, p[1] + vy * r0), (ax, ay), da_dat):
                    continue
                dat = (ax, ay, hop)
                break
            if dat is not None:
                break
        if dat is None:
            continue                                        # het cho -> thoi, so van con o khoi chan
        ax, ay, hop = dat
        da_dat.append(hop)
        dr.line([(p[0] + vx * max(d * s / 2.0, r_dau), p[1] + vy * max(d * s / 2.0, r_dau)),
                 (ax - vx * 2 * TI_LE, ay - vy * 2 * TI_LE)], fill=MAU_LO, width=TI_LE)
        dr.rectangle(hop, fill=MAU_NEN)
        dr.text((ax - w_t / 2, ay - h_t / 2 + TI_LE), t, font=f_nho, fill=MAU_LO)

    # kich thuoc tam-tam: chi ve cho co lo DONG NHAT (nhieu lo nhat) de khoi roi hinh
    ung_vien = [(d, v, cap_gan_nhat(v, d)) for d, v in nhom.items() if len(v) >= 2]
    ung_vien = [x for x in ung_vien if x[2] is not None]
    if not ung_vien:
        return
    d, diem, (a, b, kc) = max(ung_vien, key=lambda kv: len(kv[1]))
    pa, pb = px(a), px(b)
    dr.line([pa, pb], fill=MAU_KT, width=TI_LE)
    mui_ten(dr, pa, pb, MAU_KT)
    mui_ten(dr, pb, pa, MAU_KT)
    t = '%.2f' % kc
    w_t = dr.textlength(t, font=f_nho)
    mx, my = (pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2
    # day chu ra vuong goc voi duong kich thuoc neu cho do da co chu khac
    ux, uy = pb[0] - pa[0], pb[1] - pa[1]
    n = (ux * ux + uy * uy) ** 0.5 or 1.0
    nx, ny = -uy / n, ux / n
    for k in (0, 1, -1, 2, -2, 3, -3):
        ax, ay = mx + nx * k * 15 * TI_LE, my + ny * k * 15 * TI_LE
        hop = (ax - w_t / 2 - 3 * TI_LE, ay - 9 * TI_LE, ax + w_t / 2 + 3 * TI_LE, ay + 9 * TI_LE)
        if not _cham(hop, da_dat):
            break
    dr.rectangle(list(hop), fill=MAU_NEN)
    dr.text((ax - w_t / 2, ay - 8 * TI_LE), t, font=f_nho, fill=MAU_KT)


def ve_khung_nhin(dr, ct_duong, ct_lo, o, ten, f_nho, f_nhan):
    """Ve 1 khung nhin trong o = (x0, y0, x1, y1), kem duong kich thuoc rong/cao."""
    x0, y0, x1, y1 = o
    dr.rectangle(o, outline=MAU_KHUNG, width=TI_LE)
    dr.text((x0 + 10 * TI_LE, y0 + 7 * TI_LE), ten, font=f_nhan, fill=MAU_NHAN)

    bb = bbox_duong(ct_duong)
    if bb is None:
        dr.text((x0 + 14 * TI_LE, y0 + 40 * TI_LE), '(khong chieu duoc)', font=f_nho, fill=(150, 150, 150))
        return
    # chua cho duong kich thuoc + nhan Ø: trai/duoi rong hon, tren chua ten khung nhin
    ve_x0, ve_y0 = x0 + 78 * TI_LE, y0 + 44 * TI_LE
    ve_x1, ve_y1 = x1 - 46 * TI_LE, y1 - 64 * TI_LE
    # chua vanh trong quanh hinh de nhan Ø dat ngoai duong bao ma van trong khung
    co = 0.70 if ct_lo else 1.0
    s = ty_le(bb, (ve_x1 - ve_x0) * co, (ve_y1 - ve_y0) * co)
    rong_mm, cao_mm = bb[2] - bb[0], bb[3] - bb[1]
    # can giua trong vung ve
    ox = ve_x0 + ((ve_x1 - ve_x0) - rong_mm * s) / 2
    oy = ve_y0 + ((ve_y1 - ve_y0) - cao_mm * s) / 2

    def px(p):
        return (ox + (p[0] - bb[0]) * s, oy + (bb[3] - p[1]) * s)     # lat truc y

    for d in ct_duong:
        if len(d) < 2:
            continue
        dr.line([px(p) for p in d], fill=MAU_NET, width=2 * TI_LE, joint='curve')

    tr, ph = ox, ox + rong_mm * s
    tren, duoi = oy, oy + cao_mm * s
    # --- kich thuoc NGANG (duoi hinh) ---
    yk = duoi + 26 * TI_LE
    dr.line([(tr, duoi + 4 * TI_LE), (tr, yk + 7 * TI_LE)], fill=MAU_KT, width=TI_LE)
    dr.line([(ph, duoi + 4 * TI_LE), (ph, yk + 7 * TI_LE)], fill=MAU_KT, width=TI_LE)
    dr.line([(tr, yk), (ph, yk)], fill=MAU_KT, width=TI_LE)
    mui_ten(dr, (tr, yk), (tr + 14 * TI_LE, yk), MAU_KT)
    mui_ten(dr, (ph, yk), (ph - 14 * TI_LE, yk), MAU_KT)
    t = '%.2f' % rong_mm
    w_t = dr.textlength(t, font=f_nho)
    hop_ngang = ((tr + ph) / 2 - w_t / 2 - 3 * TI_LE, yk - 9 * TI_LE,
                 (tr + ph) / 2 + w_t / 2 + 3 * TI_LE, yk + 9 * TI_LE)
    dr.rectangle(list(hop_ngang), fill=MAU_NEN)
    dr.text(((tr + ph) / 2 - w_t / 2, yk - 8 * TI_LE), t, font=f_nho, fill=MAU_KT)
    # --- kich thuoc DOC (ben trai) ---
    xk = tr - 30 * TI_LE
    dr.line([(tr - 4 * TI_LE, tren), (xk - 7 * TI_LE, tren)], fill=MAU_KT, width=TI_LE)
    dr.line([(tr - 4 * TI_LE, duoi), (xk - 7 * TI_LE, duoi)], fill=MAU_KT, width=TI_LE)
    dr.line([(xk, tren), (xk, duoi)], fill=MAU_KT, width=TI_LE)
    mui_ten(dr, (xk, tren), (xk, tren + 14 * TI_LE), MAU_KT)
    mui_ten(dr, (xk, duoi), (xk, duoi - 14 * TI_LE), MAU_KT)
    t = '%.2f' % cao_mm
    w_t = dr.textlength(t, font=f_nho)
    hop_doc = (xk - w_t / 2 - 3 * TI_LE, (tren + duoi) / 2 - 9 * TI_LE,
               xk + w_t / 2 + 3 * TI_LE, (tren + duoi) / 2 + 9 * TI_LE)
    dr.rectangle(list(hop_doc), fill=MAU_NEN)
    dr.text((xk - w_t / 2, (tren + duoi) / 2 - 8 * TI_LE), t, font=f_nho, fill=MAU_KT)

    # ghi Ø lo SAU CUNG, tranh dung hai o chu kich thuoc vua dat
    ve_lo(dr, loc_lo_ve(ct_lo, bb), bb, px, s,
          (x0 + 4 * TI_LE, y0 + 22 * TI_LE, x1 - 4 * TI_LE, y1 - 4 * TI_LE), f_nho,
          da_chiem=(hop_ngang, hop_doc))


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
        if len(ct['lo']) > 8:              # noi ro la con nua, khong de nguoi doc tuong hinh sai
            d.append(('', '... va %d co nua: %s'
                      % (len(ct['lo']) - 8, ', '.join('Ø%g' % x[0] for x in ct['lo'][8:14]))))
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
    dr.rectangle(o, outline=MAU_KHUNG, width=TI_LE)
    dong = dong_thong_tin(ct)

    y = y0 + 14 * TI_LE
    dr.text((x0 + 16 * TI_LE, y), 'SO LIEU TU FILE STEP CUA KIT', font=f_dam, fill=MAU_TIEU_DE)
    y = y0 + CHAN_DAU
    rong_toi_da = (760 - 292 - 24) * TI_LE          # cot trai dung truoc vach ngan
    for nhan, gt in dong:
        while gt and dr.textlength(gt, font=f_nhan) > rong_toi_da:
            gt = (gt.rsplit(';', 1)[0] if ';' in gt else
                  gt.rsplit(',', 1)[0] if ',' in gt else gt[:-2])
        dr.text((x0 + 16 * TI_LE, y), nhan, font=f_nho, fill=MAU_NHAN)
        dr.text((x0 + 292 * TI_LE, y), gt, font=f_nhan, fill=MAU_NET)
        y += CHAN_DONG

    # cot phai: cho ghi so do thuc te
    xr = x0 + 760 * TI_LE
    dr.line([(xr - 22 * TI_LE, y0 + 12 * TI_LE), (xr - 22 * TI_LE, y1 - 12 * TI_LE)],
            fill=MAU_KHUNG, width=TI_LE)
    dr.text((xr, y0 + 14 * TI_LE), 'DO THUC TE ROI DIEN VAO DAY', font=f_dam, fill=MAU_KT)
    yy = y0 + 42 * TI_LE
    for nhan in ('Dai  (mm)', 'Rong (mm)', 'Day  (mm)', 'Lo Ø (mm)',
                 'K.cach tam lo', 'Khop kit?'):
        dr.text((xr, yy), nhan, font=f_nho, fill=MAU_NHAN)
        dr.line([(xr + 108 * TI_LE, yy + 15 * TI_LE), (xr + 300 * TI_LE, yy + 15 * TI_LE)],
                fill=(120, 120, 130), width=TI_LE)
        yy += 30 * TI_LE


def ve_chi_tiet(ct):
    """1 chi tiet -> PIL.Image."""
    img = Image.new('RGB', (W, H), MAU_NEN)
    dr = ImageDraw.Draw(img)
    f_tieu_de = nap_font(30 * TI_LE, dam=True)
    f_dam = nap_font(15 * TI_LE, dam=True)
    f_nhan = nap_font(14 * TI_LE, dam=True)
    f_nho = nap_font(14 * TI_LE)

    dr.rectangle([0, 0, W, CAO_TIEU_DE], fill=(238, 241, 246))
    dr.line([(0, CAO_TIEU_DE), (W, CAO_TIEU_DE)], fill=MAU_KHUNG, width=2 * TI_LE)
    dr.text((LE, 16 * TI_LE), ct['ten'], font=f_tieu_de, fill=MAU_TIEU_DE)
    phu = ('don vi: mm  |  dung %d cai trong bo lap rap  |  do = kich thuoc  |  xanh la = Ø lo, '
           'so "4x" la so lo NHIN THANG VAO O KHUNG DO (khoi chan duoi dem ca chi tiet)'
           % ct['so_luong'])
    dr.text((LE, 50 * TI_LE), phu, font=f_nho, fill=MAU_NHAN)

    lo_tat = ct.get('hinh_lo') or {}
    top = CAO_TIEU_DE + 14 * TI_LE
    day = H - CAO_CHAN - 10 * TI_LE
    rong_o = (W - 2 * LE - 14 * TI_LE) // 2
    cao_o = (day - top - 14 * TI_LE) // 2
    for i, h in enumerate(THU_TU):
        cx = LE + (i % 2) * (rong_o + 14 * TI_LE)
        cy = top + (i // 2) * (cao_o + 14 * TI_LE)
        # khung iso chi de dinh huong: lo o do hien ra hinh ELIP nen ghi Ø vao se sai lech
        ve_khung_nhin(dr, ct['hinh'].get(h, []), [] if h == 'iso' else lo_tat.get(h, []),
                      (cx, cy, cx + rong_o, cy + cao_o), TEN_HUONG[h], f_nho, f_nhan)
    ve_chan(dr, ct, (LE, H - CAO_CHAN, W - LE, H - 16 * TI_LE), f_nho, f_nhan, f_dam)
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
          '- Trên hình, **Ø ghi màu xanh lá** kèm dấu tâm chữ thập chỉ đúng lỗ nào. Số `4x` là số lỗ',
          '  **nhìn thẳng vào ở khung nhìn đó**, còn cột trong bảng này đếm **cả chi tiết** — hai số',
          '  khác nhau là bình thường (lỗ trên mặt bên không hiện ở hình nhìn trước).',
          '- **Đường đỏ nối hai tâm lỗ** trên hình chính là số ở cột "K.cách tâm lỗ" — đặt thước kẹp',
          '  đúng hai lỗ đó mà đo.',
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
