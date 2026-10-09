"""
Sinh BANG KHAI BAO toa_do_tdbao.py tu font Arial - CHAY 1 LAN (khi muon doi chu / co chu / cho dat chu).
dong_hoc_nguoc.py KHONG import file nay: chuong trinh chinh chi doc bang da sinh san.

    python3 tao_toa_do_tdbao.py          # ghi de toa_do_tdbao.py
    python3 tao_toa_do_tdbao.py --in     # chi in bang ra man hinh, khong ghi file

Cach lay: matplotlib TextPath.iter_bezier tra THANG cac manh Bezier ma font luu (khong lay mau, khong xap xi):
2 diem = doan thang, 3 diem = cong bac 2. Dat len mat z = 0: chu hoa cao CAO_CHU_MM, tam khung bao = TAM_CHU,
roi XOAY -90 do quanh TAM_CHU: chu chay theo -y (T o phia +y, O o phia -y), dau chu huong +x (ra xa de) ->
dung sau robot nhin ra thi doc xuoi. Vi sao xoay: GIAI_IK_TUNG_BUOC.md muc 8 (chu chay theo +x thi khong co
goc but co dinh nao viet het chu).
"""
import argparse
import os
import sys

import numpy as np

FONT_ARIAL = '/usr/share/fonts/truetype/msttcorefonts/Arial.ttf'
CHU = 'TDBAO'
CAO_CHU_MM = 30.0            # chieu cao chu hoa (chu T)
TAM_CHU = (210.0, 0.0)       # tam khung bao ca dong chu (mm)
SO_VONG = [('T', 1), ('D', 2), ('B', 3), ('A', 2), ('O', 2)]   # moi chu co may duong vien kin (thu tu cua font)
RA = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'toa_do_tdbao.py')


def manh_font(chu=CHU, cao=CAO_CHU_MM, font=FONT_ARIAL):
    """Vien chu theo font: list vong kin, moi vong = list manh (mang 2 x 2 = doan thang, 3 x 2 = cong bac 2, mm),
    goc toa do o dau dong chu (chua dat cho). Bo manh dai 0 (font dong vong bang 1 CLOSEPOLY trung diem dau)."""
    if not os.path.isfile(font):
        raise FileNotFoundError('khong thay font Arial %s - cai: sudo apt install ttf-mscorefonts-installer' % font)
    from matplotlib.font_manager import FontProperties
    from matplotlib.path import Path
    from matplotlib.textpath import TextPath
    fp = FontProperties(fname=font)
    em = cao / TextPath((0, 0), 'T', size=1, prop=fp).vertices[:, 1].max()   # T: day 0 -> dinh = chu hoa
    vongs = []
    for bez, code in TextPath((0, 0), chu, size=em, prop=fp).iter_bezier():
        if code == Path.MOVETO:                 # dau 1 vong moi
            vongs.append([])
            continue
        C = np.array(bez.control_points, float)
        if np.linalg.norm(np.diff(C, axis=0), axis=1).sum() > 1e-9:
            vongs[-1].append(C)
    return [v for v in vongs if v]


def dat_cho(vongs, tam=TAM_CHU):
    """Dich tam khung bao (lay tren chinh duong cong, 200 diem / manh) toi `tam`, roi xoay -90 do quanh `tam`:
    (x, y) -> (tam_x + (y - tam_y), tam_y - (x - tam_x))."""
    s = np.linspace(0.0, 1.0, 201)[:, None]
    tat = np.vstack([_bezier(C, s) for v in vongs for C in v])
    tam = np.asarray(tam, float)
    dich = tam - (tat.min(0) + tat.max(0)) / 2
    ra = []
    for v in vongs:
        vong = []
        for C in v:
            P = C + dich - tam
            vong.append(np.column_stack([tam[0] + P[:, 1], tam[1] - P[:, 0]]))
        ra.append(vong)
    return ra


def _bezier(C, s):
    """Diem tren duong Bezier bac n = len(C) - 1 tai cac tham so s (m x 1) -> (m x 2)."""
    from math import comb
    n = len(C) - 1
    return sum(comb(n, k) * (1.0 - s) ** (n - k) * s ** k * C[k] for k in range(n + 1))


def van_ban(vongs):
    """Noi dung file toa_do_tdbao.py (3 chu so thap phan)."""
    ten = [(c, i + 1, n) for c, n in SO_VONG for i in range(n)]
    if len(ten) != len(vongs):
        ten = [('?', i + 1, len(vongs)) for i in range(len(vongs))]
    so_manh = [len(C) for v in vongs for C in v]
    d = ['"""',
         'BANG KHAI BAO TOA DO chu "%s" (font Arial) cho canhtay_nhom7 - SINH 1 LAN bang tao_toa_do_tdbao.py,' % CHU,
         'KHONG sua tay. dong_hoc_nguoc.py doc thang bang nay, khong doc font.',
         '',
         'Moi MANH = list 2 hoac 3 diem (x, y) mm tren mat z = 0 (mat ban):',
         '    2 diem P0, P1        doan thang    C(s) = (1-s) P0 + s P1',
         '    3 diem P0, P1, P2    cong bac 2    C(s) = (1-s)^2 P0 + 2s(1-s) P1 + s^2 P2        s = 0..1',
         'P0 = dau manh, diem cuoi = cuoi manh = P0 cua manh sau. P1 cua cong KHONG nam tren net: no la diem "keo"',
         'duong cong ve phia no. Moi VONG = 1 duong vien kin: manh cuoi ket thuc dung o P0 cua manh dau.',
         '',
         'Dat cho: chu hoa cao %.0f mm, tam khung bao (%.0f, %.0f) mm, xoay -90 do -> chu chay theo -y (T o phia +y,'
         % (CAO_CHU_MM, TAM_CHU[0], TAM_CHU[1]),
         'O o phia -y), dau chu huong +x (ra xa de). %d vong, %d manh (%d doan thang, %d cong bac 2).'
         % (len(vongs), len(so_manh), so_manh.count(2), so_manh.count(3)),
         '"""',
         '']
    for k, (v, (c, i, n)) in enumerate(zip(vongs, ten), 1):
        d.append('')
        d.append('# Vong %d - chu %s, duong vien %d/%d (%d manh)' % (k, c, i, n, len(v)))
        d.append('VONG_%d = [' % k)
        for C in v:
            d.append('    [%s],' % ', '.join('(%.3f, %.3f)' % (x + 0.0, y + 0.0) for x, y in np.round(C, 3)))
        d.append(']')
    d.append('')
    d.append('CHU_TDBAO = [%s]' % ', '.join('VONG_%d' % k for k in range(1, len(vongs) + 1)))
    return '\n'.join(d) + '\n'


def main(argv=None):
    ap = argparse.ArgumentParser(description='Sinh toa_do_tdbao.py tu font Arial (chay 1 lan)')
    ap.add_argument('--in', dest='chi_in', action='store_true', help='chi in ra man hinh, khong ghi file')
    a = ap.parse_args(argv)
    noi_dung = van_ban(dat_cho(manh_font()))
    if a.chi_in:
        sys.stdout.write(noi_dung)
        return 0
    with open(RA, 'w', encoding='utf-8') as f:
        f.write(noi_dung)
    print('da ghi %s' % RA)
    return 0


if __name__ == '__main__':
    sys.exit(main())
