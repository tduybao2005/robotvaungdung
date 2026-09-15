"""
Bang dieu khien khop RTRobot (that) - tkinter + pyserial.

Doc them: canhtay/thongso.md (so lieu hieu chinh xung/goc tung khop),
buoi_4/robot.py (giao thuc lenh RTRobot da chay duoc tren phan cung that).

Dieu khien 4 khop dung duoc that: khop 1 (#26), khop 2 (#27), khop 3 (#28), khop 4 (#30).
Khop 2 TRUOC DAY bi ket (0 do nam ngay day thang xung 500) nen phai khoa; sau khi lap lai
(9/2026) no quay duoc -25..+90 do: goc 0 = pulse 1450, +90 do = pulse 500.
Quy uoc dau cho ca 3 khop 2, 3, 4: goc DUONG = nang tay LEN, goc AM = ha XUONG.
CANH BAO: pulse 500 BAY GIO la +90 do cua khop 2, khong con la goc 0 nhu truoc.
Khop 5, khop 6 khong co kenh servo xac dinh trong thongso.md -> khong dung toi.

Chay:  python3 buoi_4/bang_dieu_khien_khop.py
"""
import math
import re
import time

import serial
import tkinter as tk
from tkinter import messagebox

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
    2: {
        'ten': 'Khop 2',
        'kenh': 27,
        # Lap lai 9/2026: truoc do khop nay ket o day thang do (0 do = pulse 500) nen bi khoa.
        # DAU: goc DUONG = nang tay LEN, goc AM = ha XUONG (giong khop 3, 4).
        # Tran duoi -25 do la CHAN VA CHAM, khong phai gioi han servo: o -25 do diem thap nhat
        # cua tay con cach mat ban 2.8 cm, toi -29 do la cham ban. Servo con du xung toi -99 do.
        'diem_hieu_chinh': [(0, 1450), (90, 500)],
        'gioi_han_do': (-25.0, 90.0),
    },
    3: {
        'ten': 'Khop 3',
        'kenh': 28,
        # Da hieu chinh lai (9/2026): goc 0 doi tu 2085 -> 1060. Khop KHONG con quay toi 90 do:
        # tu 1060 ve 500 chi duoc ~45 do, nen tran giam 136 -> 45.
        'diem_hieu_chinh': [(0, 1060), (45, 500)],
        'gioi_han_do': (-38.0, 45.0),
    },
    4: {
        'ten': 'Khop 4',
        'kenh': 30,
        'diem_hieu_chinh': [(0, 1445), (-87, 2500), (82, 500)],
        'gioi_han_do': (-87.0, 82.0),
    },
}

# (Khop 2 da chuyen han vao KHOP_INFO o tren - khong con khop khoa nao.)
# Khop 5, 6 khong co kenh servo trong thongso.md nen khong dieu khien duoc tu bang nay.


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
    """Ghep goc (do) cua tung khop (dict {khop: goc_do}) thanh 1 lenh RTRobot day du.
    Khop 2 gio la khop thuong (nam trong KHOP_INFO) nen di qua chinh vong lap nay -
    khong con dong append rieng cho "khop khoa" nua."""
    phan = []
    for khop in sorted(goc_do_theo_khop):
        kenh = KHOP_INFO[khop]['kenh']
        pulse = do_sang_pulse(khop, goc_do_theo_khop[khop])
        phan.append(f'#{kenh}P{pulse}')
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


BUOC_NHO_DO = 1.0
BUOC_LON_DO = 5.0


class GiaoDien:
    """Cua so tkinter: 1 hang moi khop dung duoc (1, 3, 4) + nut +/- + toggle do/radian + nut SET."""

    def __init__(self, root):
        self.root = root
        self.goc_do = {khop: 0.0 for khop in KHOP_INFO}   # goc dang chon tren bang (do) - CHUA gui
        self.don_vi = tk.StringVar(value='do')
        self.nhan_gia_tri = {}
        self.ser = None

        root.title('Bang dieu khien khop - RTRobot (that)')
        khung = tk.Frame(root, padx=12, pady=10)
        khung.pack(fill='both', expand=True)

        tk.Label(khung,
                 text='Khi ket noi duoc RTRobot se TU DONG ve goc 0 do. Bam +/- de chinh goc\n'
                      'tung khop, roi bam SET de gui xuong robot',
                 fg='#444', justify='left').grid(row=0, column=0, columnspan=7, sticky='w', pady=(0, 8))

        hang = 1
        for khop in sorted(KHOP_INFO):
            info = KHOP_INFO[khop]
            lo, hi = info['gioi_han_do']
            tk.Label(khung, text=f"{info['ten']} (kenh #{info['kenh']})", width=18, anchor='w'
                     ).grid(row=hang, column=0, sticky='w')

            tk.Button(khung, text='-5', width=3,
                      command=lambda k=khop: self.chinh_goc(k, -BUOC_LON_DO)
                      ).grid(row=hang, column=1)
            tk.Button(khung, text='-1', width=3,
                      command=lambda k=khop: self.chinh_goc(k, -BUOC_NHO_DO)
                      ).grid(row=hang, column=2)

            nhan = tk.Label(khung, text='', width=14, anchor='center', relief='sunken',
                             font=('TkFixedFont', 11))
            nhan.grid(row=hang, column=3, padx=4)
            self.nhan_gia_tri[khop] = nhan

            tk.Button(khung, text='+1', width=3,
                      command=lambda k=khop: self.chinh_goc(k, BUOC_NHO_DO)
                      ).grid(row=hang, column=4)
            tk.Button(khung, text='+5', width=3,
                      command=lambda k=khop: self.chinh_goc(k, BUOC_LON_DO)
                      ).grid(row=hang, column=5)

            tk.Label(khung, text=f'(do: {lo:.0f} .. {hi:.0f})', fg='#666'
                     ).grid(row=hang, column=6, sticky='w', padx=(6, 0))
            hang += 1

        tk.Radiobutton(khung, text='Do', variable=self.don_vi, value='do',
                        command=self.cap_nhat_hien_thi).grid(row=hang, column=0, sticky='w', pady=(8, 0))
        tk.Radiobutton(khung, text='Radian', variable=self.don_vi, value='rad',
                        command=self.cap_nhat_hien_thi).grid(row=hang, column=1, columnspan=2,
                                                              sticky='w', pady=(8, 0))
        hang += 1

        self.nhan_trang_thai = tk.Label(khung, text='Chua ket noi RTRobot', fg='#b00', anchor='w')
        self.nhan_trang_thai.grid(row=hang, column=0, columnspan=7, sticky='w', pady=(10, 4))
        hang += 1

        self.nut_set = tk.Button(khung, text='SET - Gui xuong robot', bg='#d33', fg='white',
                                  font=('TkDefaultFont', 11, 'bold'), command=self.gui_xuong_robot)
        self.nut_set.grid(row=hang, column=0, columnspan=7, sticky='ew', pady=(4, 0))

        self.cap_nhat_hien_thi()
        self.ket_noi()

    def ket_noi(self, gui_ve_goc=True):
        """Thu mo cong serial toi RTRobot; neu that bai van cho chay bang o che do xem truoc.

        Neu ket noi thanh cong va gui_ve_goc=True (mac dinh, dung luc khoi dong app),
        TU DONG gui lenh dua ca 3 khop ve dung vi tri goc 0 do (xung goc trong
        canhtay/thongso.md) - theo yeu cau nguoi dung, chap nhan rui ro canh tay
        co the giat neu dang o xa vi tri goc.
        """
        try:
            self.ser = mo_cong_serial()
        except Exception as loi:
            self.ser = None
            self.nhan_trang_thai.config(
                text=f'Khong mo duoc cong {PORT_NAME}: {loi} (chi xem truoc, chua gui duoc lenh)',
                fg='#b00')
            return
        self.nhan_trang_thai.config(text=f'Da ket noi {PORT_NAME}', fg='#060')
        if gui_ve_goc:
            self._gui_hien_tai()

    def chinh_goc(self, khop, buoc):
        self.goc_do[khop] = kep_do(khop, self.goc_do[khop] + buoc)
        self.cap_nhat_hien_thi()

    def cap_nhat_hien_thi(self):
        for khop, nhan in self.nhan_gia_tri.items():
            goc = self.goc_do[khop]
            if self.don_vi.get() == 'rad':
                nhan.config(text=f'{goc * D2R:+.4f} rad')
            else:
                nhan.config(text=f'{goc:+.1f} do')

    def _gui_hien_tai(self):
        """Gui goc dang chon tren bang (self.goc_do) xuong robot qua self.ser (da mo san)."""
        lenh = xay_dung_lenh(dict(self.goc_do))
        try:
            gui_lenh(self.ser, lenh)
            self.nhan_trang_thai.config(text=f'Da gui: {lenh}', fg='#060')
        except Exception as loi:
            messagebox.showerror('Loi gui lenh', str(loi))
            self.nhan_trang_thai.config(text=f'Loi gui lenh: {loi}', fg='#b00')

    def gui_xuong_robot(self):
        """Nguoi dung bam SET: gui goc dang chon tren bang."""
        if self.ser is None:
            self.ket_noi(gui_ve_goc=False)   # tranh ket_noi() tu gui roi gui trung lan nua ben duoi
        if self.ser is None:
            messagebox.showerror('Loi ket noi',
                                  f'Khong mo duoc cong {PORT_NAME}. Kiem tra day cam roi thu lai.')
            return
        self._gui_hien_tai()


def main():
    root = tk.Tk()
    GiaoDien(root)
    root.mainloop()


if __name__ == '__main__':
    main()
