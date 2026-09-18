"""Driver PCA9685 (16 kenh PWM 12 bit) noi qua cau USB-I2C CP2112.

Khong can thu vien ngoai: kernel Linux da co san driver `hid-cp2112`, no tu tao ra
/dev/i2c-N nen chi can goi ioctl I2C_SMBUS cua i2c-dev.

Chay truc tiep de quet bus va xem chip co tra loi khong:
    python3 canhtay/pca9685.py
"""
import ctypes
import fcntl
import os
import time

XUNG_NHIP_HZ = 25_000_000          # bo dao dong trong cua PCA9685
DIA_CHI_MAC_DINH = 0x40
DIA_CHI_ALL_CALL = 0x70
SO_KENH = 16

# Thanh ghi (datasheet PCA9685)
MODE1 = 0x00
MODE2 = 0x01
LED0_ON_L = 0x06
PRESCALE = 0xFE

MODE1_RESTART = 0x80
MODE1_AI = 0x20                    # tu tang dia chi thanh ghi -> ghi 4 byte 1 lan duoc
MODE1_SLEEP = 0x10
MODE1_ALLCALL = 0x01

BIT_TAT_HAN = 0x10                 # bit 4 cua LED_OFF_H: ngung phat xung han


# ---------------------------------------------------------------- quy doi so

def tinh_prescale(tan_so_hz, xung_nhip_hz=XUNG_NHIP_HZ):
    """Gia tri PRESCALE de chip chay o tan_so_hz. Datasheet cho phep 3..255."""
    prescale = round(xung_nhip_hz / (4096 * tan_so_hz)) - 1
    return int(min(max(prescale, 3), 255))


def tan_so_thuc(prescale, xung_nhip_hz=XUNG_NHIP_HZ):
    """Tan so that su chip chay, ung voi mot gia tri PRESCALE (thuong lech chut so voi mong muon)."""
    return xung_nhip_hz / (4096 * (prescale + 1))


def xung_sang_dem(micro_giay, tan_so_hz):
    """Doi do rong xung (us) sang so dem 12 bit cua PCA9685, da kep trong 0..4095."""
    dem = round(micro_giay * tan_so_hz * 4096 / 1_000_000)
    return int(min(max(dem, 0), 4095))


def dem_sang_xung(dem, tan_so_hz):
    """Phep nguoc cua xung_sang_dem - doi so dem 12 bit ve do rong xung (us)."""
    return dem * 1_000_000 / (tan_so_hz * 4096)


# ---------------------------------------------------------------- bus I2C that

I2C_SLAVE = 0x0703
I2C_SMBUS = 0x0720
I2C_SMBUS_READ = 1
I2C_SMBUS_WRITE = 0
I2C_SMBUS_BYTE_DATA = 2
I2C_SMBUS_I2C_BLOCK_DATA = 8


class _DuLieuSmbus(ctypes.Union):
    _fields_ = [('byte', ctypes.c_ubyte),
                ('word', ctypes.c_ushort),
                ('block', ctypes.c_ubyte * 34)]


class _ThamSoSmbus(ctypes.Structure):
    _fields_ = [('read_write', ctypes.c_ubyte),
                ('command', ctypes.c_ubyte),
                ('size', ctypes.c_uint),
                ('data', ctypes.POINTER(_DuLieuSmbus))]


def tim_bus_cp2112():
    """Tim /dev/i2c-N cua cau CP2112 theo ten adapter (so bus doi moi lan cam lai USB)."""
    goc = '/sys/class/i2c-dev'
    if not os.path.isdir(goc):
        return None
    for ten in sorted(os.listdir(goc)):
        try:
            with open(os.path.join(goc, ten, 'name')) as f:
                if 'CP2112' in f.read():
                    return '/dev/' + ten
        except OSError:
            continue
    return None


class BusI2C:
    """Mot thiet bi I2C tren bus - da gan san dia chi, chi con doc/ghi thanh ghi."""

    def __init__(self, duong_dan=None, dia_chi=DIA_CHI_MAC_DINH):
        if duong_dan is None:
            duong_dan = tim_bus_cp2112()
            if duong_dan is None:
                raise FileNotFoundError(
                    'Khong thay bus I2C nao ten CP2112. Da cam cau USB-I2C chua?')
        self.duong_dan = duong_dan
        self.dia_chi = dia_chi
        self.fd = os.open(duong_dan, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, dia_chi)

    def doc_byte(self, thanh_ghi):
        du_lieu = _DuLieuSmbus()
        fcntl.ioctl(self.fd, I2C_SMBUS,
                    _ThamSoSmbus(I2C_SMBUS_READ, thanh_ghi, I2C_SMBUS_BYTE_DATA,
                                 ctypes.pointer(du_lieu)))
        return du_lieu.byte

    def ghi(self, thanh_ghi, *byte_du_lieu):
        du_lieu = _DuLieuSmbus()
        if len(byte_du_lieu) == 1:
            du_lieu.byte = byte_du_lieu[0]
            co = I2C_SMBUS_BYTE_DATA
        else:
            du_lieu.block[0] = len(byte_du_lieu)
            for i, b in enumerate(byte_du_lieu):
                du_lieu.block[i + 1] = b
            co = I2C_SMBUS_I2C_BLOCK_DATA
        fcntl.ioctl(self.fd, I2C_SMBUS,
                    _ThamSoSmbus(I2C_SMBUS_WRITE, thanh_ghi, co, ctypes.pointer(du_lieu)))

    def dong(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


# ---------------------------------------------------------------- chip

class PCA9685:
    """Dieu khien chip PCA9685. `bus` chi can co doc_byte(thanh_ghi) va ghi(thanh_ghi, *byte)."""

    def __init__(self, bus, tan_so_hz=50.0):
        self.bus = bus
        self.prescale = tinh_prescale(tan_so_hz)
        self.tan_so_hz = tan_so_thuc(self.prescale)

    def khoi_tao(self):
        """Dat tan so roi danh thuc chip. PCA9685 chi cho doi PRESCALE khi dang ngu."""
        self.bus.ghi(MODE1, MODE1_SLEEP)
        self.bus.ghi(PRESCALE, self.prescale)
        self.bus.ghi(MODE1, MODE1_AI)
        time.sleep(0.001)                       # datasheet: cho >=500us cho bo dao dong on dinh
        self.bus.ghi(MODE1, MODE1_AI | MODE1_RESTART)

    def _thanh_ghi_kenh(self, kenh):
        if not 0 <= kenh < SO_KENH:
            raise ValueError(f'Kenh phai trong 0..{SO_KENH - 1}, nhan duoc {kenh}')
        return LED0_ON_L + 4 * kenh

    def dat_xung(self, kenh, micro_giay):
        """Phat xung rong `micro_giay` us tren `kenh`. Suon len luon o dau chu ky (ON = 0)."""
        thanh_ghi = self._thanh_ghi_kenh(kenh)
        dem = xung_sang_dem(micro_giay, self.tan_so_hz)
        self.bus.ghi(thanh_ghi, 0, 0, dem & 0xFF, dem >> 8)

    def nha(self, kenh):
        """Ngung phat xung tren `kenh` - servo mem ra, khong con giu luc."""
        self.bus.ghi(self._thanh_ghi_kenh(kenh), 0, 0, 0, BIT_TAT_HAN)

    def nha_het(self):
        for kenh in range(SO_KENH):
            self.nha(kenh)


def main():
    duong_dan = tim_bus_cp2112()
    if duong_dan is None:
        print('KHONG thay bus I2C nao ten CP2112. Da cam cau USB-I2C chua?')
        return 1
    print(f'Bus: {duong_dan}')
    try:
        bus = BusI2C(duong_dan)
    except PermissionError:
        print(f'Khong co quyen mo {duong_dan}. Xem udev rule 60-cp2112-i2c.rules.')
        return 1
    try:
        mode1 = bus.doc_byte(MODE1)
        prescale = bus.doc_byte(PRESCALE)
    except OSError as loi:
        print(f'PCA9685 @ 0x{DIA_CHI_MAC_DINH:02x} KHONG tra loi: {loi}')
        print('  -> Kiem tra SDA/SCL: board CP2112 co 2 hang chan, tin hieu chi chay o 1 hang.')
        return 2
    finally:
        bus.dong()
    print(f'PCA9685 @ 0x{DIA_CHI_MAC_DINH:02x}: MODE1 = 0x{mode1:02x}, '
          f'PRESCALE = {prescale} (~{tan_so_thuc(prescale):.1f} Hz)'
          f'{"  [dang NGU]" if mode1 & MODE1_SLEEP else "  [dang CHAY]"}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
