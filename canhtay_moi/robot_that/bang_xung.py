"""Bang chinh xung servo truc tiep - PCA9685 qua cau USB-I2C CP2112.

Keo thanh truot hoac bam +/- la servo chay NGAY, khong co nut SET.
Dung de do tim xung dung voi diem base (goc 0 do) cua tung khop, roi bam
"LUU MOC HIEN TAI LAM BASE" - lan sau mo app robot tu ve base.

Chay:  canhtay/venv/bin/python canhtay_moi/robot_that/bang_xung.py
"""
import json
import math
import os
import tkinter as tk
from tkinter import messagebox

import pca9685

D2R = math.pi / 180.0

XUNG_MIN = 500
XUNG_MAX = 2500
XUNG_GIUA = 1500

# Servo tieu chuan: 500..2500us trai deu tren 180 do -> 11.11us moi do.
# Day chi la so TAM TINH; do duoc moc that thi sua lai trong canhtay_moi/robot_that/xung_base.json.
US_MOI_DO_MAC_DINH = 2000.0 / 180.0

# Khop 1..6 cam vao kenh 0..5 cua PCA9685.
KHOP_KENH = {1: 0, 2: 1, 3: 2, 4: 3, 5: 4, 6: 5}

DUONG_DAN_BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'xung_base.json')

TRE_GUI_MS = 30          # chong doi: keo thanh truot lien tuc khong lam nghet bus I2C


# ---------------------------------------------------------------- logic thuan

def kep_xung(micro_giay):
    """Kep do rong xung vao khoang servo hieu duoc (500..2500us)."""
    return float(min(max(micro_giay, XUNG_MIN), XUNG_MAX))


def xung_sang_do(micro_giay, base_us, us_moi_do):
    """Doi do rong xung sang goc (do), lay `base_us` lam moc 0 do."""
    return (micro_giay - base_us) / us_moi_do


def do_sang_xung(goc_do, base_us, us_moi_do):
    """Doi goc (do) sang do rong xung, lay `base_us` lam moc 0 do."""
    return base_us + goc_do * us_moi_do


def doc_base(duong_dan):
    """Doc file base. Thieu file hoac file hong deu tra ve rong - app van phai chay duoc."""
    try:
        with open(duong_dan) as f:
            noi_dung = json.load(f)
    except (OSError, ValueError):
        return {}
    if not isinstance(noi_dung, dict):
        return {}
    ket_qua = {}
    for khoa, gia_tri in (noi_dung.get('khop') or {}).items():
        try:
            khop = int(khoa)
            ket_qua[khop] = {
                'base_us': kep_xung(float(gia_tri['base_us'])),
                'us_moi_do': float(gia_tri.get('us_moi_do', US_MOI_DO_MAC_DINH)),
            }
        except (TypeError, ValueError, KeyError):
            continue
    return ket_qua


def ghi_base(duong_dan, base):
    """Ghi file base ra JSON co xuong dong de nguoi dung mo ra sua tay duoc.

    GIU LAI cac truong file dang co ma bang nay khong quan ly (da_do, nguon_so, ...):
    phia ROS2 dung chung file nay va ghi them thong tin vao do, ghi de mat la hong.
    """
    try:
        with open(duong_dan) as f:
            cu = json.load(f)
        cu_khop = cu.get('khop') or {}
    except (OSError, ValueError):
        cu, cu_khop = {}, {}
    noi_dung = {
        'ghi_chu': 'base_us = xung ung voi goc 0 do cua tung khop. '
                   'us_moi_do = so micro giay cho moi do; de SO AM neu khop lap nguoc chieu.',
        'khop': {
            str(khop): dict(cu_khop.get(str(khop), {}), **{
                'base_us': kep_xung(float(so['base_us'])),
                'us_moi_do': float(so.get('us_moi_do', US_MOI_DO_MAC_DINH)),
            })
            for khop, so in sorted(base.items())
        },
    }
    for khoa, gt in cu.items():
        if khoa not in noi_dung:
            noi_dung[khoa] = gt
    with open(duong_dan, 'w') as f:
        json.dump(noi_dung, f, indent=2, ensure_ascii=True)
        f.write('\n')


# ---------------------------------------------------------------- giao dien

# Buoc nhay cua nut +/- theo tung don vi: (buoc nho, buoc lon)
BUOC = {'xung': (1.0, 10.0), 'do': (1.0, 10.0), 'rad': (0.01, 0.1)}
NHAN_BUOC = {'xung': ('-10', '-1', '+1', '+10'),
             'do': ('-10', '-1', '+1', '+10'),
             'rad': ('-0.1', '-0.01', '+0.01', '+0.1')}


class BangXung:
    """Cua so tkinter: moi khop 1 hang - nut +/-, thanh truot, va 3 so doc duoc."""

    def __init__(self, root):
        self.root = root
        self.base = doc_base(DUONG_DAN_BASE)
        self.co_base_luc_mo = bool(self.base)
        self.xung = {khop: self.base.get(khop, {}).get('base_us', XUNG_GIUA)
                     for khop in KHOP_KENH}
        self.don_vi = tk.StringVar(value='xung')
        self.thanh = {}
        self.nhan_so = {}
        self.nut_buoc = {}
        self._hen = {khop: None for khop in KHOP_KENH}
        self._dang_dat = False          # chan vong lap khi tu dat gia tri thanh truot
        self.bus = None
        self.pca = None

        root.title('Bang chinh xung servo - PCA9685 qua CP2112')
        khung = tk.Frame(root, padx=12, pady=10)
        khung.pack(fill='both', expand=True)

        tk.Label(khung, justify='left', fg='#444',
                 text='Keo thanh truot hoac bam +/- la servo chay NGAY (khong co nut SET).\n'
                      'Do tim xung dung voi goc 0 do cua tung khop, roi bam LUU MOC.'
                 ).grid(row=0, column=0, columnspan=7, sticky='w', pady=(0, 8))

        hang = 1
        for khop, kenh in sorted(KHOP_KENH.items()):
            tk.Label(khung, text=f'Khop {khop}  (kenh {kenh})', width=15, anchor='w'
                     ).grid(row=hang, column=0, sticky='w')

            nut = []
            for cot, chi_so in ((1, 0), (2, 1)):
                b = tk.Button(khung, width=5,
                              command=lambda k=khop, i=chi_so: self.buoc(k, i))
                b.grid(row=hang, column=cot, padx=1)
                nut.append(b)

            thanh = tk.Scale(khung, from_=XUNG_MIN, to=XUNG_MAX, orient='horizontal',
                             length=300, showvalue=False, resolution=1,
                             command=lambda v, k=khop: self.keo(k, v))
            thanh.set(self.xung[khop])
            thanh.grid(row=hang, column=3, padx=6)
            self.thanh[khop] = thanh

            for cot, chi_so in ((4, 2), (5, 3)):
                b = tk.Button(khung, width=5,
                              command=lambda k=khop, i=chi_so: self.buoc(k, i))
                b.grid(row=hang, column=cot, padx=1)
                nut.append(b)
            self.nut_buoc[khop] = nut

            nhan = tk.Label(khung, width=34, anchor='w', font=('TkFixedFont', 10),
                            relief='sunken')
            nhan.grid(row=hang, column=6, padx=(8, 0))
            self.nhan_so[khop] = nhan
            hang += 1

        khung_dv = tk.Frame(khung)
        khung_dv.grid(row=hang, column=0, columnspan=7, sticky='w', pady=(10, 4))
        tk.Label(khung_dv, text='Nut +/- chinh theo:').pack(side='left', padx=(0, 6))
        for gia_tri, ten in (('xung', 'Xung (us)'), ('do', 'Do'), ('rad', 'Radian')):
            tk.Radiobutton(khung_dv, text=ten, variable=self.don_vi, value=gia_tri,
                           command=self.doi_don_vi).pack(side='left')
        hang += 1

        self.nhan_trang_thai = tk.Label(khung, anchor='w', fg='#b00')
        self.nhan_trang_thai.grid(row=hang, column=0, columnspan=7, sticky='w', pady=(4, 6))
        hang += 1

        khung_nut = tk.Frame(khung)
        khung_nut.grid(row=hang, column=0, columnspan=7, sticky='ew')
        tk.Button(khung_nut, text='LUU MOC HIEN TAI LAM BASE', bg='#060', fg='white',
                  font=('TkDefaultFont', 10, 'bold'), command=self.luu_base
                  ).pack(side='left', expand=True, fill='x', padx=(0, 4))
        tk.Button(khung_nut, text='NHA HET (tay mem)', bg='#b60', fg='white',
                  font=('TkDefaultFont', 10, 'bold'), command=self.nha_het
                  ).pack(side='left', expand=True, fill='x', padx=(4, 0))

        self.doi_don_vi()
        self.ket_noi()

    # ---------------- ket noi phan cung ----------------

    def ket_noi(self):
        """Mo bus, dat 50 Hz, nha het cho chac roi moi ve base (neu da co file base)."""
        try:
            self.bus = pca9685.BusI2C()
            self.pca = pca9685.PCA9685(self.bus, tan_so_hz=50.0)
            self.pca.khoi_tao()
            self.pca.nha_het()          # khong phat xung nao cho toi khi nguoi dung dong tay
        except Exception as loi:
            self.pca = None
            self.nhan_trang_thai.config(fg='#b00', text=f'CHUA NOI DUOC PCA9685: {loi}')
            return

        if self.co_base_luc_mo:
            self.nhan_trang_thai.config(fg='#060', text='Da noi PCA9685 - dang ve base...')
            for khop in sorted(KHOP_KENH):
                self._gui(khop)
            self.nhan_trang_thai.config(
                fg='#060', text=f'Da noi PCA9685 @ 50 Hz - da ve base trong {DUONG_DAN_BASE}')
        else:
            self.nhan_trang_thai.config(
                fg='#a60',
                text='Da noi PCA9685 @ 50 Hz - CHUA CO FILE BASE nen chua phat xung. '
                     'Cham vao thanh truot de bat dau.')

    # ---------------- thao tac tren bang ----------------

    def _base_cua(self, khop):
        so = self.base.get(khop, {})
        return so.get('base_us', XUNG_GIUA), so.get('us_moi_do', US_MOI_DO_MAC_DINH)

    def keo(self, khop, gia_tri):
        if self._dang_dat:
            return
        self.xung[khop] = kep_xung(float(gia_tri))
        self.cap_nhat_so(khop)
        self.hen_gui(khop)

    def buoc(self, khop, chi_so):
        """chi_so 0..3 ung voi 4 nut: -lon, -nho, +nho, +lon (theo don vi dang chon)."""
        nho, lon = BUOC[self.don_vi.get()]
        thay_doi = (-lon, -nho, nho, lon)[chi_so]

        if self.don_vi.get() == 'xung':
            us_moi = self.xung[khop] + thay_doi
        else:
            _, us_moi_do = self._base_cua(khop)
            if self.don_vi.get() == 'rad':
                thay_doi = thay_doi / D2R
            us_moi = self.xung[khop] + thay_doi * us_moi_do

        self.xung[khop] = kep_xung(us_moi)
        self._dat_thanh(khop)
        self.cap_nhat_so(khop)
        self.hen_gui(khop)

    def _dat_thanh(self, khop):
        self._dang_dat = True
        self.thanh[khop].set(round(self.xung[khop]))
        self._dang_dat = False

    def doi_don_vi(self):
        for khop in KHOP_KENH:
            for nut, nhan in zip(self.nut_buoc[khop], NHAN_BUOC[self.don_vi.get()]):
                nut.config(text=nhan)
            self.cap_nhat_so(khop)

    def cap_nhat_so(self, khop):
        us = self.xung[khop]
        base_us, us_moi_do = self._base_cua(khop)
        goc = xung_sang_do(us, base_us, us_moi_do)
        dau = ' ' if khop in self.base else '~'      # ~ = base moi tam tinh, chua luu
        self.nhan_so[khop].config(
            text=f' {us:6.0f} us {dau}{goc:+7.1f} do {dau}{goc * D2R:+7.3f} rad')

    # ---------------- gui xuong servo ----------------

    def hen_gui(self, khop):
        """Hen gui sau TRE_GUI_MS; keo lien tuc thi lan hen truoc bi huy -> khong nghet bus."""
        if self._hen[khop] is not None:
            self.root.after_cancel(self._hen[khop])
        self._hen[khop] = self.root.after(TRE_GUI_MS, lambda: self._gui(khop))

    def _gui(self, khop):
        self._hen[khop] = None
        if self.pca is None:
            return
        try:
            self.pca.dat_xung(KHOP_KENH[khop], self.xung[khop])
        except OSError as loi:
            self.nhan_trang_thai.config(fg='#b00', text=f'Loi gui xuong khop {khop}: {loi}')

    # ---------------- nut duoi cung ----------------

    def luu_base(self):
        if not messagebox.askyesno(
                'Luu moc base',
                'Ghi xung hien tai cua ca 6 khop lam moc 0 do?\n\n'
                + '\n'.join(f'  Khop {k}: {self.xung[k]:.0f} us' for k in sorted(KHOP_KENH))
                + f'\n\nGhi de len {DUONG_DAN_BASE}'):
            return
        base_moi = {}
        for khop in KHOP_KENH:
            _, us_moi_do = self._base_cua(khop)
            base_moi[khop] = {'base_us': self.xung[khop], 'us_moi_do': us_moi_do}
        try:
            ghi_base(DUONG_DAN_BASE, base_moi)
        except OSError as loi:
            messagebox.showerror('Loi ghi file', str(loi))
            return
        self.base = doc_base(DUONG_DAN_BASE)
        for khop in KHOP_KENH:
            self.cap_nhat_so(khop)
        self.nhan_trang_thai.config(fg='#060', text=f'Da luu base vao {DUONG_DAN_BASE}')

    def nha_het(self):
        """Ngung phat xung tat ca kenh - tay mem ra, dung khi can go lap hoac thay doi."""
        if self.pca is None:
            return
        try:
            self.pca.nha_het()
            self.nhan_trang_thai.config(
                fg='#a60', text='Da nha het - servo mem ra. Cham thanh truot de phat lai.')
        except OSError as loi:
            self.nhan_trang_thai.config(fg='#b00', text=f'Loi nha: {loi}')

    def dong(self):
        if self.bus is not None:
            self.bus.dong()


def main():
    root = tk.Tk()
    bang = BangXung(root)
    root.protocol('WM_DELETE_WINDOW', lambda: (bang.dong(), root.destroy()))
    root.mainloop()


if __name__ == '__main__':
    main()
