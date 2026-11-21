"""Logic phim lai xe cua app_xe: phim dang giu -> xung 4 banh, KHONG dinh ROS, Qt.

Moi nhip 0.1 s moi banh doi toi da BUOC_DOC (xe that: tang / giam tu tu). Nha het phim: doc ve 0, gui du SO_LAN_DUNG
lan [0]*4 (lo mat 1 goi qua Wi-Fi) roi IM: khong bam phim thi khong phat gi, khoi de lenh cua Nav2 / ban be.
Giu nhieu phim: phim giu sau cung thang, khong chay vong cung.
"""

BUOC_DOC = 0.1                  # xung moi nhip
SO_LAN_DUNG = 3


def huong_phim(D):
    """{'tien', 'lui', 'trai', 'phai'} -> [u1..u4] co |max| = 1, lay tu dong hoc nguoc D (DongHoc), khong go tay dau.
    trai / phai = xoay tai cho."""
    def chuan(v):
        lon = max(abs(x) for x in v)
        return [x / lon for x in v]

    tien = chuan(D.phi_tu_vr([1.0, 0.0, 0.0]))
    trai = chuan(D.phi_tu_vr([0.0, 0.0, 1.0]))
    return {'tien': tien, 'lui': [-x for x in tien], 'trai': trai, 'phai': [-x for x in trai]}


def _toi(hien_tai, dich):
    """Di tu hien_tai toi dich, toi da BUOC_DOC; gan thi nhay dung dich (khong de lai sai so cong float)."""
    if abs(dich - hien_tai) <= BUOC_DOC:
        return dich
    return hien_tai + BUOC_DOC if dich > hien_tai else hien_tai - BUOC_DOC


class PhimXe:
    def __init__(self, huong, mac_dinh, buoc, thap, cao):
        self.huong, self.buoc, self.thap, self.cao = huong, buoc, thap, cao
        self.muc = mac_dinh
        self.giu = []                   # phim dang giu, phim sau cung o cuoi
        self.u = [0.0] * 4
        self.con_dung = 0               # so lan [0]*4 con phai gui

    def nhan(self, ten):
        self.nha(ten)
        self.giu.append(ten)

    def nha(self, ten):
        if ten in self.giu:
            self.giu.remove(ten)

    def nha_het(self):
        self.giu = []

    def dung_ngay(self):
        """Bo doc xuong, im ngay; nguoi goi tu gui lenh dung (dong cua so)."""
        self.nha_het()
        self.u, self.con_dung = [0.0] * 4, 0

    def tang(self):
        self.dat_muc(self.muc + self.buoc)

    def giam(self):
        self.dat_muc(self.muc - self.buoc)

    def dat_muc(self, x):
        self.muc = max(self.thap, min(self.cao, round(float(x), 4)))

    @property
    def dang_chay(self):
        """True khi con phai gui gi do: dang giu phim, xe chua ve 0, hoac chua gui du lenh dung."""
        return bool(self.giu) or any(self.u) or self.con_dung > 0

    def nhip(self):
        """Goi 10 Hz. Tra [u1..u4] can gui, None = khong gui gi."""
        if not self.giu and not any(self.u):
            if self.con_dung == 0:
                return None
            self.con_dung -= 1
            return [0.0] * 4
        dich = [self.muc * x for x in self.huong[self.giu[-1]]] if self.giu else [0.0] * 4
        self.u = [_toi(a, b) for a, b in zip(self.u, dich)]
        # nhip nay da gui [0]*4 thi tinh la lan dung thu nhat
        self.con_dung = SO_LAN_DUNG - 1 if not self.giu and not any(self.u) else SO_LAN_DUNG
        return list(self.u)
