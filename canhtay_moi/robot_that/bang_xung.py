"""Bang chinh servo truc tiep - PCA9685 qua cau USB-I2C CP2112.

Moi khop mot hang, chinh duoc bang BA cach - deu tac dong NGAY, khong co nut SET:
  - go thang vao o XUNG (us), o DO, hoac o RAD roi bam Enter
  - bam 4 nut +/- (buoc theo don vi dang chon)
  - keo thanh truot

Ba o la BA CACH NHIN cung mot con so: sua o nao thi hai o kia tu doi theo.

Nut VE BASE dua ca 6 khop ve diem base ma khong phai tat mo lai app (truoc day sau khi
bam NHA HET la phai khoi dong lai moi ve base duoc).

Chay:  canhtay/venv/bin/python canhtay_moi/robot_that/bang_xung.py
"""
import json
import math
import os
import tkinter as tk
from tkinter import messagebox

import pca9685

D2R = math.pi / 180.0
R2D = 180.0 / math.pi

XUNG_MIN = 500
XUNG_MAX = 2500
XUNG_GIUA = 1500

# Servo tieu chuan: 500..2500us trai deu tren 180 do -> 11.11us moi do.
# Day chi la so TAM TINH cho khop CHUA DO; khop da do thi lay so that trong xung_base.json.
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


# Hai ham duoi day co BAN SAO Y HET trong canhtay_moi/ros2/canhtay_kit/canhtay_kit/
# bang_khop.py (bang Gazebo). Sua ben nay thi sua luon ben kia, khong thi hai bang cho
# ra hai con so khac nhau va het doi chieu duoc sim voi that.

def chot_luoi(gia_tri, luoi):
    """Keo `gia_tri` ve boi gan nhat cua `luoi`. Dung cho 4 nut +/-.

    Nguon su that cua bang la XUNG, ma 1 do khop 2 = 12.0807 us nen goc gan nhu khong
    bao gio tron. Bam '-10' tu base ma ra -10.02 do thi so ghi vao so tay xau va kho doi
    chieu; chot ve luoi TRUOC roi moi cong buoc thi nut nao cung ra so tron.
    """
    return round(gia_tri / luoi) * luoi


def so_gon(mau, gia_tri):
    """In so roi cat duoi '.00' thua: -10.00 -> '-10', con -10.016 van ra '-10.02'.

    Cat chu khong lam tron: so le THAT (vua go thang mot gia tri xung) phai con thay
    duoc, khong duoc giau di thanh so nguyen.

    In ra ma TOAN SO 0 thi in lai tu 0.0 duong, de khong lot ra '-0'. Do la dau am cua
    mot so BANG KHONG sau khi lam tron, va no gap that o hai cho:
      - khop 1 tai base: (1690 - 1690) / -11.7331 = -0.0 vi us_moi_do am
      - bang Gazebo: khop 1 dao quanh 0 o muc 1e-18 rad (nhieu so cua bo giai, nho hon
        1 dem PCA9685 khoang 10^15 lan) nhung du de LAT DAU ~98 lan moi giay, lam o
        "Gazebo do ve" nhay '-0' <-> '+0' nhin nhu bang bi giat.
    """
    def cat(x):
        chu = mau % x
        return chu.rstrip('0').rstrip('.') if '.' in chu else chu

    chu = cat(gia_tri)
    return cat(0.0) if chu.lstrip('+-').strip('0.') == '' else chu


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
                'da_do': bool(gia_tri.get('da_do', False)),
                'co_dinh': bool(gia_tri.get('co_dinh', False)),
            }
        except (TypeError, ValueError, KeyError):
            continue
    return ket_qua


def ghi_base(duong_dan, base):
    """Ghi file base ra JSON co xuong dong de nguoi dung mo ra sua tay duoc.

    GIU LAI cac truong file dang co ma bang nay khong quan ly (da_do, nguon_so,
    cach_tinh, ...): phia ROS2 dung chung file nay va ghi them thong tin vao do, ghi de
    mat la hong.
    """
    try:
        with open(duong_dan) as f:
            cu = json.load(f)
        cu_khop = cu.get('khop') or {}
    except (OSError, ValueError):
        cu, cu_khop = {}, {}
    noi_dung = {
        'ghi_chu': cu.get(
            'ghi_chu',
            'base_us = xung ung voi goc 0 do cua tung khop. '
            'us_moi_do = so micro giay cho moi do; de SO AM neu khop lap nguoc chieu.'),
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
    """Cua so tkinter: moi khop 1 hang - nut +/-, thanh truot, va 3 o nhap xung/do/rad."""

    def __init__(self, root):
        self.root = root
        self.base = doc_base(DUONG_DAN_BASE)
        self.co_base_luc_mo = bool(self.base)
        self.xung = {khop: self.base.get(khop, {}).get('base_us', XUNG_GIUA)
                     for khop in KHOP_KENH}
        self.don_vi = tk.StringVar(value='xung')
        self.thanh = {}
        self.o_nhap = {}         # {khop: {'xung'|'do'|'rad': (Entry, StringVar)}}
        self.nut_buoc = {}
        self._hen = {khop: None for khop in KHOP_KENH}
        self._dang_dat = False          # chan vong lap khi tu dat gia tri o / thanh truot
        # Khop 5 (roll quanh truc dung cu) va khop 6 (dong/mo kim): user chot KHONG dung.
        # Khoa hang cua chung lai - van phat xung base xuong servo de chung giu nguyen.
        self.co_dinh = {k for k in KHOP_KENH if self.base.get(k, {}).get('co_dinh')}
        self.bus = None
        self.pca = None

        root.title('Bang chinh servo - PCA9685 qua CP2112')
        khung = tk.Frame(root, padx=12, pady=10)
        khung.pack(fill='both', expand=True)

        tk.Label(khung, justify='left', fg='#444',
                 text='Go so vao o bat ky roi bam Enter, hoac bam +/-, hoac keo thanh truot '
                      '- servo chay NGAY.\n'
                      'Ba o xung/do/rad la ba cach nhin cung mot con so; goc tinh tu DIEM BASE.'
                 ).grid(row=0, column=0, columnspan=9, sticky='w', pady=(0, 8))

        hang = 1
        for cot, chu in ((6, 'xung (us)'), (7, 'goc (do)'), (8, 'goc (rad)')):
            tk.Label(khung, text=chu, fg='#444').grid(row=hang, column=cot, padx=2)
        hang += 1

        for khop, kenh in sorted(KHOP_KENH.items()):
            khoa = khop in self.co_dinh
            tk.Label(khung, text=f'Khop {khop}  (kenh {kenh})', width=15, anchor='w',
                     fg='#888' if khoa else 'black').grid(row=hang, column=0, sticky='w')

            nut = []
            thanh = tk.Scale(khung, from_=XUNG_MIN, to=XUNG_MAX, orient='horizontal',
                             length=260, showvalue=False, resolution=1,
                             state='disabled' if khoa else 'normal',
                             command=lambda v, k=khop: self.keo(k, v))
            thanh.set(self.xung[khop])
            self.thanh[khop] = thanh
            if khoa:
                tk.Label(khung, text='CO DINH - khong dung, luon giu o base', fg='#888'
                         ).grid(row=hang, column=1, columnspan=5)
            else:
                for cot, chi_so in ((1, 0), (2, 1)):
                    b = tk.Button(khung, width=5,
                                  command=lambda k=khop, i=chi_so: self.buoc(k, i))
                    b.grid(row=hang, column=cot, padx=1)
                    nut.append(b)
                thanh.grid(row=hang, column=3, padx=6)
                for cot, chi_so in ((4, 2), (5, 3)):
                    b = tk.Button(khung, width=5,
                                  command=lambda k=khop, i=chi_so: self.buoc(k, i))
                    b.grid(row=hang, column=cot, padx=1)
                    nut.append(b)
            self.nut_buoc[khop] = nut

            self.o_nhap[khop] = {}
            for cot, dv, rong in ((6, 'xung', 8), (7, 'do', 9), (8, 'rad', 9)):
                v = tk.StringVar()
                o = tk.Entry(khung, textvariable=v, width=rong, justify='right',
                             font=('TkFixedFont', 10),
                             state='disabled' if khoa else 'normal',
                             disabledbackground='#e8e8e8', disabledforeground='#888')
                o.grid(row=hang, column=cot, padx=2)
                o.bind('<Return>', lambda e, k=khop, d=dv: self.nhap_xong(k, d))
                o.bind('<KP_Enter>', lambda e, k=khop, d=dv: self.nhap_xong(k, d))
                o.bind('<FocusOut>', lambda e, k=khop, d=dv: self.nhap_xong(k, d))
                self.o_nhap[khop][dv] = (o, v)
            hang += 1

        khung_dv = tk.Frame(khung)
        khung_dv.grid(row=hang, column=0, columnspan=9, sticky='w', pady=(10, 4))
        tk.Label(khung_dv, text='Nut +/- chinh theo:').pack(side='left', padx=(0, 6))
        for gia_tri, ten in (('xung', 'Xung (us)'), ('do', 'Do'), ('rad', 'Radian')):
            tk.Radiobutton(khung_dv, text=ten, variable=self.don_vi, value=gia_tri,
                           command=self.doi_don_vi).pack(side='left')
        tk.Label(khung_dv, fg='#a60',
                 text='   (o co dau ~ la khop CHUA do he so us/do - goc chi la uoc luong)'
                 ).pack(side='left')
        hang += 1

        self.nhan_trang_thai = tk.Label(khung, anchor='w', fg='#b00', justify='left',
                                        wraplength=760)
        self.nhan_trang_thai.grid(row=hang, column=0, columnspan=9, sticky='w', pady=(4, 6))
        hang += 1

        khung_nut = tk.Frame(khung)
        khung_nut.grid(row=hang, column=0, columnspan=9, sticky='ew')
        tk.Button(khung_nut, text='VE BASE', bg='#048', fg='white',
                  font=('TkDefaultFont', 10, 'bold'), command=self.ve_base
                  ).pack(side='left', expand=True, fill='x', padx=(0, 4))
        tk.Button(khung_nut, text='LUU MOC HIEN TAI LAM BASE', bg='#060', fg='white',
                  font=('TkDefaultFont', 10, 'bold'), command=self.luu_base
                  ).pack(side='left', expand=True, fill='x', padx=4)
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

    def _gia_tri(self, khop, don_vi):
        """Gia tri cua khop theo don vi yeu cau, quy tu self.xung (nguon su that)."""
        us = self.xung[khop]
        if don_vi == 'xung':
            return us
        base_us, us_moi_do = self._base_cua(khop)
        goc = xung_sang_do(us, base_us, us_moi_do)
        return goc if don_vi == 'do' else goc * D2R

    def _dat_tu(self, khop, don_vi, gia_tri):
        """Dat khop tu mot gia tri theo don vi bat ky -> quy ve xung.

        Khop co dinh thi bo qua: no phai o base, khong thi lech voi Gazebo am tham.
        """
        if khop in self.co_dinh:
            return
        if don_vi == 'xung':
            us = gia_tri
        else:
            base_us, us_moi_do = self._base_cua(khop)
            us = do_sang_xung(gia_tri if don_vi == 'do' else gia_tri * R2D,
                              base_us, us_moi_do)
        self.xung[khop] = kep_xung(us)
        self._ve_lai(khop)
        self.hen_gui(khop)

    def keo(self, khop, gia_tri):
        """Tk goi ham nay moi khi thanh truot doi so - KE CA lan chinh _ve_lai() set no.

        Co `_dang_dat` KHONG chan duoc lan set do: Tk hoan lenh cua Scale sang vong idle,
        luc keo() chay thi khoi `finally` trong _ve_lai() da tra co ve False tu lau. Hau
        qua cu: xung 2124.193 us bi thanh truot (do phan giai 1 us) vang ve 2124.0, goc
        tu -10.00 do nhay thanh -10.02.

        Nhan ra TIENG VANG cua chinh minh bang cach so voi so da set - nguoi keo that thi
        thanh truot phai nhay sang mot so nguyen KHAC. Van giu `_dang_dat` cho truong hop
        Tk goi thang khong qua vong idle.
        """
        if self._dang_dat or khop in self.co_dinh:
            return
        if round(float(gia_tri)) == round(self.xung[khop]):
            return
        self.xung[khop] = kep_xung(float(gia_tri))
        self._ve_lai(khop, tru_thanh=True)
        self.hen_gui(khop)

    def buoc(self, khop, chi_so):
        """chi_so 0..3 ung voi 4 nut: -lon, -nho, +nho, +lon (theo don vi dang chon).

        CA BON nut deu chot ve luoi cua buoc nho truoc khi cong, nen bam nut bao gio cung
        ra so tron: Do -> so nguyen do, Xung -> so nguyen us, Radian -> boi cua 0.01.
        Dang o goc le (vua go thang mot gia tri xung) thi nut keo ve luoi luon, vi du
        -10.016 bam '+10' ra dung 0 chu khong phai -0.016.
        """
        dv = self.don_vi.get()
        nho, lon = BUOC[dv]
        tren_luoi = chot_luoi(self._gia_tri(khop, dv), nho)
        self._dat_tu(khop, dv, tren_luoi + (-lon, -nho, nho, lon)[chi_so])

    def nhap_xong(self, khop, don_vi):
        """Doc o nhap. Go bay thi tra lai so cu chu khong nem loi ra man hinh.

        Khop co dinh: o da bi disable nen tay nguoi khong go vao duoc, nhung van ve lai
        cho chac - neu khong thi o co the hien mot so ma servo khong he nhan.
        """
        if khop in self.co_dinh:
            self._ve_lai(khop)
            return
        _, v = self.o_nhap[khop][don_vi]
        try:
            gt = float(v.get().strip().replace(',', '.').lstrip('~').strip())
        except ValueError:
            self._ve_lai(khop)
            return
        self._dat_tu(khop, don_vi, gt)

    def ve_base(self):
        """Dua ca 6 khop ve diem base - khong phai tat mo lai app sau khi NHA HET."""
        thieu = [k for k in sorted(KHOP_KENH) if k not in self.base]
        if thieu:
            messagebox.showwarning(
                'Chua du base',
                'Khop %s chua co xung base trong file.\nCac khop con lai van se ve base.'
                % ', '.join(str(k) for k in thieu))
        for khop in sorted(KHOP_KENH):
            if khop in self.base:
                self.xung[khop] = self.base[khop]['base_us']
                self._ve_lai(khop)
            self._gui(khop)
        self.nhan_trang_thai.config(fg='#060', text='Da ve base cua ca 6 khop.')

    # ---------------- ve lai man hinh ----------------

    def _ve_lai(self, khop, tru_thanh=False):
        """Do lai thanh truot + ca 3 o nhap tu self.xung. `tru_thanh` khi dang keo truot."""
        self._dang_dat = True
        try:
            if not tru_thanh:
                self.thanh[khop].set(round(self.xung[khop]))
            # '~' = khop chua do he so nen goc chi la uoc luong. Khop CO DINH thi khong
            # can danh dau: no luon o base, goc luon dung bang 0.
            so_khop = self.base.get(khop, {})
            dau = '' if (so_khop.get('da_do') or so_khop.get('co_dinh')) else '~'
            for dv, mau in (('xung', '%.0f'), ('do', '%+.2f'), ('rad', '%+.4f')):
                _, v = self.o_nhap[khop][dv]
                so = so_gon(mau, 0.0 if (khop in self.co_dinh and dv != 'xung')
                            else self._gia_tri(khop, dv))
                v.set(so if dv == 'xung' else dau + so)
        finally:
            self._dang_dat = False

    def doi_don_vi(self):
        for khop in KHOP_KENH:
            for nut, nhan in zip(self.nut_buoc[khop], NHAN_BUOC[self.don_vi.get()]):
                nut.config(text=nhan)
            self._ve_lai(khop)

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
            self._ve_lai(khop)
        self.nhan_trang_thai.config(fg='#060', text=f'Da luu base vao {DUONG_DAN_BASE}')

    def nha_het(self):
        """Ngung phat xung tat ca kenh - tay mem ra, dung khi can go lap hoac thay doi."""
        if self.pca is None:
            return
        try:
            self.pca.nha_het()
            self.nhan_trang_thai.config(
                fg='#a60', text='Da nha het - servo mem ra. Bam VE BASE de dung day lai, '
                                'hoac cham thanh truot de phat lai.')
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
