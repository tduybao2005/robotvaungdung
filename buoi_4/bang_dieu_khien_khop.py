"""
Bang dieu khien khop RTRobot (that) - tkinter + pyserial.

Doc them: canhtay/thongso.md (so lieu hieu chinh xung/goc tung khop),
buoi_4/robot.py (giao thuc lenh RTRobot da chay duoc tren phan cung that).

CHI dieu khien 3 khop dung duoc that: khop 1 (kenh #26), khop 3 (kenh #28), khop 4 (kenh #30).
Khop 2 (kenh #27) co dinh tai pulse 500 - luon gui kem moi lenh SET de khong bi troi.
Khop 5, khop 6 khong co kenh servo xac dinh trong thongso.md -> khong dung toi.

Chay:  python3 buoi_4/bang_dieu_khien_khop.py
"""
import math
import re
import time

import serial

D2R = math.pi / 180.0
R2D = 180.0 / math.pi

PULSE_MIN = 500
PULSE_MAX = 2500

# So lieu hieu chinh nguyen van tu canhtay/thongso.md: danh sach (goc_do, pulse) da do duoc.
KHOP_INFO = {
    1: {
        'ten': 'Khop 1',
        'kenh': 26,
        'diem_hieu_chinh': [(0, 1545), (90, 525)],
        'gioi_han_do': (-80.0, 90.0),
    },
    3: {
        'ten': 'Khop 3',
        'kenh': 28,
        'diem_hieu_chinh': [(0, 2085), (90, 1095)],
        'gioi_han_do': (-38.0, 136.0),
    },
    4: {
        'ten': 'Khop 4',
        'kenh': 30,
        'diem_hieu_chinh': [(0, 1445), (-87, 2500), (82, 500)],
        'gioi_han_do': (-87.0, 82.0),
    },
}

# Khop 2 co dinh (khong gap xuong duoc nua) - khong co nut chinh tren bang, nhung
# van gui kem moi lenh SET de servo khong bi troi khoi vi tri an toan.
KHOP_KHOA = {'kenh': 27, 'pulse': 500}


def hoi_quy_tuyen_tinh(diem):
    """Duong thang pulse = a*do + b khop nhat (binh phuong toi thieu) qua cac diem (do, pulse)."""
    n = len(diem)
    if n == 1:
        _, pulse0 = diem[0]
        return 0.0, float(pulse0)
    sx = sum(d for d, _ in diem)
    sy = sum(p for _, p in diem)
    sxx = sum(d * d for d, _ in diem)
    sxy = sum(d * p for d, p in diem)
    a = (n * sxy - sx * sy) / (n * sxx - sx * sx)
    b = (sy - a * sx) / n
    return a, b


_HE_SO = {khop: hoi_quy_tuyen_tinh(info['diem_hieu_chinh']) for khop, info in KHOP_INFO.items()}


def kep_do(khop, goc_do):
    """Kep goc (do) vao gioi han cua khop."""
    lo, hi = KHOP_INFO[khop]['gioi_han_do']
    return float(min(max(goc_do, lo), hi))


def do_sang_pulse(khop, goc_do):
    """Doi goc (do) cua 1 khop sang xung pulse RTRobot, da kep gioi han goc va pulse."""
    goc_do = kep_do(khop, goc_do)
    a, b = _HE_SO[khop]
    pulse = a * goc_do + b
    pulse = min(max(pulse, PULSE_MIN), PULSE_MAX)
    return round(pulse)


MAX_PACKET_LEN = 60
COMMAND_RE = re.compile(r'^((?:#\d+P\d+)+)(T\d+D\d+)?$')


def split_command(cmd, max_len=MAX_PACKET_LEN):
    """Tach 1 lenh nhieu kenh thanh danh sach lenh ngan hon max_len byte, giu hau to T/D.

    Sao chep tu buoi_4/robot.py (da chay duoc tren phan cung that) - board RTRobot
    co buffer UART gioi han nen lenh dai co the bi cat mat.
    """
    m = COMMAND_RE.match(cmd)
    if not m:
        return [cmd]
    channels = re.findall(r'#\d+P\d+', m.group(1))
    suffix = m.group(2) or ''

    packets, current = [], ''
    for ch in channels:
        if current and len(current) + len(ch) + len(suffix) > max_len:
            packets.append(current + suffix)
            current = ch
        else:
            current += ch
    if current:
        packets.append(current + suffix)
    return packets


def wait_time(cmd):
    """Thoi gian cho = T + D lay tu chinh lenh, cong 50ms du phong. Sao chep tu buoi_4/robot.py."""
    m = re.search(r'T(\d+)D(\d+)$', cmd)
    if not m:
        return 1.05
    return (int(m.group(1)) + int(m.group(2))) / 1000.0 + 0.05


def xay_dung_lenh(goc_do_theo_khop, thoi_gian_ms=1000, tre_ms=500):
    """Ghep goc (do) cua tung khop (dict {khop: goc_do}) thanh 1 lenh RTRobot day du,
    tu dong kem theo khop khoa (khop 2, kenh 27, pulse co dinh)."""
    phan = []
    for khop in sorted(goc_do_theo_khop):
        kenh = KHOP_INFO[khop]['kenh']
        pulse = do_sang_pulse(khop, goc_do_theo_khop[khop])
        phan.append(f'#{kenh}P{pulse}')
    phan.append(f"#{KHOP_KHOA['kenh']}P{KHOP_KHOA['pulse']}")
    return ''.join(phan) + f'T{thoi_gian_ms}D{tre_ms}'


PORT_NAME = '/dev/ttyACM0'  # Doi thanh '/dev/ttyTHS1' neu chay truc tiep tren Jetson Xavier
BAUD_RATE = 115200


def mo_cong_serial(port=PORT_NAME, baud=BAUD_RATE):
    """Mo cong UART toi board RTRobot. Nem loi neu khong mo duoc (vd chua cam day)."""
    ser = serial.Serial(port=port, baudrate=baud, timeout=1)
    time.sleep(2)  # RTRobot can vai giay sau khi mo cong truoc khi nhan lenh dau tien
    return ser


def gui_lenh(ser, cmd):
    """Gui 1 lenh RTRobot (co the dai hon buffer UART) - tach goi va cho du thoi gian moi goi."""
    for goi in split_command(cmd):
        ser.write((goi + '\r\n').encode('ascii'))
        ser.flush()
        time.sleep(wait_time(goi))
