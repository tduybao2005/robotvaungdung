"""
Sinh PHIEU DOI CHIEU Gazebo <-> robot that tu bo tu the trong tu_the.TU_THE_KIEM.

Vi sao phai sinh chu khong go tay: phieu cam ra ban va nut "Tu the kiem" tren bang
Gazebo phai la CUNG mot bo goc. Go tay hai noi thi som muon cung lech, ma lech o day
nghia la ca buoi do cong toi.

Chay:  python3 -m canhtay_kit.doi_chieu > canhtay_moi/robot_that/doi_chieu.md
"""
import numpy as np

from canhtay_kit import dong_hoc as dh
from canhtay_kit import xung as xg
from canhtay_kit.tu_the import BASE, TU_THE_KIEM

KHOP_DUNG = (1, 2, 3, 4)          # khop 5, 6 co dinh


def _q(goc_do):
    return np.deg2rad([goc_do.get('joint_%d' % i, 0.0) for i in range(1, dh.SO_KHOP + 1)])


def bang(base=None, khop=None):
    """[(ten, goc_do, xung, tcp_mm)] cho tung tu the kiem."""
    base = base if base is not None else xg.doc_base()
    khop = khop if khop is not None else dh.doc_khop()
    ra = []
    for ten, goc in TU_THE_KIEM:
        q = _q(goc)
        us = [xg.goc_sang_xung(q[i - 1], base.get(i), BASE['joint_%d' % i])
              for i in KHOP_DUNG]
        ra.append((ten, [goc.get('joint_%d' % i, 0.0) for i in KHOP_DUNG],
                   us, dh.tcp(q) * 1000.0))
    return ra


def phieu(base=None, khop=None):
    d = ['# Phieu doi chieu Gazebo <-> robot that',
         '',
         'SINH TU DONG boi `canhtay_kit.doi_chieu` - dung sua tay, chay lai:',
         '',
         '    python3 -m canhtay_kit.doi_chieu > canhtay_moi/robot_that/doi_chieu.md',
         '',
         'Toa do tinh tu TAM MAT DE robot, don vi mm, truc nhu URDF.',
         'Diem can do ngoai doi: **diem hai dau ham kim cham nhau** (kim da khep tu 22/09/2026).',
         'Khop 5, 6 co dinh - khong dung toi. Tren bang Gazebo bam nut "Tu the kiem >"',
         'de chay dung bo tu the nay, khoi go tay.',
         '',
         '| # | tu the | k1 | k2 | k3 | k4 | xung 1 | xung 2 | xung 3 | xung 4 |'
         ' x du kien | y du kien | z du kien | x do | y do | z do |',
         '|--:|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|']
    for i, (ten, goc, us, p) in enumerate(bang(base, khop), 1):
        d.append('| %d | %s | %+.0f | %+.0f | %+.0f | %+.0f | %s | %+.1f | %+.1f | %+.1f | | | |'
                 % (i, ten, *goc,
                    ' | '.join('%.0f' % u if u is not None else '?' for u in us), *p))
    d += ['',
          '## Cach doc ket qua',
          '',
          '| trieu chung | ket luan |',
          '|---|---|',
          '| lech deu nhau o MOI tu the, ke ca tu the 1 | goc toa do khi do bi dat sai,'
          ' khong phai robot |',
          '| chi tu the 2 va 3 lech | base khop 1 sai. 1 mm o dau kim = 2.20 us |',
          '| lech LON DAN khi goc ra xa base | sai DO DOC us/do, khong phai base |',
          '| lech ngay o tu the 1 (base) | sai BASE |',
          '| tu the 6 lech nhieu hon tong bon tu the truoc | co loi tich luy, xem lai'
          ' chieu dai khau trong CAD |',
          '']
    return '\n'.join(d)


if __name__ == '__main__':
    print(phieu())
