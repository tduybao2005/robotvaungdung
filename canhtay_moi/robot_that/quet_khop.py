"""
Quet mot khop qua tung buoc xung, DOC LAI thanh ghi sau moi lan ghi.

Dung khi mot khop "khong chiu chay": bang nay tach bach duoc hai kha nang
  - chip KHONG nhan lenh  -> cot "doc lai" se khac cot "ra lenh"  -> loi phan mem/I2C
  - chip nhan du ma servo dung yen -> hai cot TRUNG nhau            -> loi co/dien o servo

Chay (vi du quet khop 2 tu 1200 len 2300, moi buoc 50us, nghi 0.6s):
    canhtay/venv/bin/python canhtay_moi/robot_that/quet_khop.py 2 1200 2300 --buoc 50

AN TOAN: luon xuat phat tu xung chip DANG giu roi bo dan toi diem dau, khong nhay cai.
Vua chay vua NHIN khop do, thay no ngung nhuc nhich o xung nao thi ghi lai xung do.
"""
import argparse
import sys
import time

import pca9685 as p

KHOP_KENH = {1: 0, 2: 1, 3: 2, 4: 3, 5: 4, 6: 5}
XUNG_MIN, XUNG_MAX = 500, 2500


def doc_xung(bus, kenh, tan_so):
    """Xung (us) chip dang phat tren kenh, hoac None neu kenh dang tat han."""
    r = p.LED0_ON_L + 4 * kenh
    b = [bus.doc_byte(r + i) for i in range(4)]
    if b[3] & 0x10:
        return None
    return p.dem_sang_xung(b[2] | ((b[3] & 0x0F) << 8), tan_so)


def bo_dan(pca, bus, kenh, tu_us, toi_us, buoc=20, nghi=0.02):
    """Di tu tu tu `tu_us` toi `toi_us` de khong giat khop."""
    if tu_us is None:
        pca.dat_xung(kenh, toi_us)
        return
    huong = 1 if toi_us >= tu_us else -1
    us = tu_us
    while (toi_us - us) * huong > 0:
        us = us + huong * min(buoc, abs(toi_us - us))
        pca.dat_xung(kenh, us)
        time.sleep(nghi)


def quet(khop, dau, cuoi, buoc, nghi):
    kenh = KHOP_KENH[khop]
    bus = p.BusI2C()
    try:
        m1 = bus.doc_byte(p.MODE1)
        tan_so = p.tan_so_thuc(bus.doc_byte(p.PRESCALE))
        if m1 & p.MODE1_SLEEP:
            print('Chip dang NGU - khoi tao lai.')
            p.PCA9685(bus, tan_so_hz=50.0).khoi_tao()
            tan_so = p.tan_so_thuc(bus.doc_byte(p.PRESCALE))
        pca = p.PCA9685(bus, tan_so_hz=50.0)
        pca.tan_so_hz = tan_so

        dang = doc_xung(bus, kenh, tan_so)
        print('Khop %d (kenh %d) | chip dang giu: %s' %
              (khop, kenh, 'TAT HAN' if dang is None else '%.1f us' % dang))
        print('Bo dan toi diem dau %d us...' % dau)
        bo_dan(pca, bus, kenh, dang, dau)
        time.sleep(0.4)

        print('\n  ra lenh |  doc lai | lech   <- NHIN KHOP, ghi lai xung ma no NGUNG nhuc nhich')
        huong = 1 if cuoi >= dau else -1
        us = dau
        while (us - cuoi) * huong <= 0:
            pca.dat_xung(kenh, us)
            time.sleep(nghi)
            lai = doc_xung(bus, kenh, tan_so)
            lech = '  --  ' if lai is None else '%+6.1f' % (lai - us)
            print('  %6d  | %8s | %s' % (us, 'TAT' if lai is None else '%.1f' % lai, lech))
            us += huong * buoc
        print('\nXong. Chip van giu xung cuoi (%d us) - bam NHA HET trong bang_xung.py de tha.' % (us - huong * buoc))
    finally:
        bus.dong()


def main(argv=None):
    ap = argparse.ArgumentParser(description='Quet 1 khop, doc lai thanh ghi sau moi buoc.')
    ap.add_argument('khop', type=int, choices=sorted(KHOP_KENH))
    ap.add_argument('dau', type=int, help='xung bat dau (us)')
    ap.add_argument('cuoi', type=int, help='xung ket thuc (us)')
    ap.add_argument('--buoc', type=int, default=50, help='buoc nhay (us), mac dinh 50')
    ap.add_argument('--nghi', type=float, default=0.6, help='giay nghi moi buoc, mac dinh 0.6')
    a = ap.parse_args(argv)
    for ten, gt in (('dau', a.dau), ('cuoi', a.cuoi)):
        if not XUNG_MIN <= gt <= XUNG_MAX:
            ap.error('%s = %d ngoai khoang %d..%d us' % (ten, gt, XUNG_MIN, XUNG_MAX))
    if a.buoc <= 0:
        ap.error('--buoc phai duong')
    print('SAP LAM ROBOT THAT CU DONG: khop %d se chay tu %d den %d us.' % (a.khop, a.dau, a.cuoi))
    print('Do thoang xung quanh khop do chua? Go "yes" de chay, Enter de huy: ', end='')
    if input().strip().lower() != 'yes':
        print('Da huy, khong dong vao servo nao.')
        return 1
    quet(a.khop, a.dau, a.cuoi, a.buoc, a.nghi)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
