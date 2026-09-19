"""
Doi qua lai giua GOC KHOP (rad) va DO RONG XUNG servo (us).

Doc CHUNG mot file voi canhtay_moi/robot_that/bang_xung.py - cong cu ban dung de do xung base
tren robot that - nen chi co MOT nguon so. Dinh dang file (canhtay_moi/robot_that/xung_base.json):

    {"khop": {"1": {"base_us": 1500.0, "us_moi_do": 11.11}, ...}}

base_us   = do rong xung ung voi goc 0 (diem base) cua khop do
us_moi_do = so us moi 1 do quay
co_dinh   = khop nay KHONG dung, luon giu nguyen o base (khop 5 va 6)

CHUA DO XONG thi file khong co (hoac thieu khop): moi ham o day deu phai chay duoc,
tra ve None cho khop chua co so - KHONG duoc doan bua, vi doan sai la servo dam co khi.
"""
import json
import math
import os

XUNG_MIN = 500.0
XUNG_MAX = 2500.0
# Servo tieu chuan trai 500..2500us tren 180 do. Chi la so TAM TINH khi file chua ghi do rieng.
US_MOI_DO_MAC_DINH = 2000.0 / 180.0
R2D = 180.0 / math.pi

DUONG_MAC_DINH = os.path.join(os.path.expanduser('~'), 'learnspaces', 'robot',
                              'canhtay_moi', 'robot_that', 'xung_base.json')


def kep_xung(us):
    return float(min(max(us, XUNG_MIN), XUNG_MAX))


def doc_base(duong_dan=None):
    """{so_khop: {'base_us', 'us_moi_do'}}. Thieu file / file hong -> {} (khong nem loi)."""
    duong_dan = duong_dan or DUONG_MAC_DINH
    try:
        with open(duong_dan) as f:
            noi_dung = json.load(f)
    except (OSError, ValueError):
        return {}
    if not isinstance(noi_dung, dict):
        return {}
    ra = {}
    for khoa, gt in (noi_dung.get('khop') or {}).items():
        try:
            ra[int(khoa)] = {'base_us': kep_xung(float(gt['base_us'])),
                             'us_moi_do': float(gt.get('us_moi_do', US_MOI_DO_MAC_DINH)),
                             'da_do': bool(gt.get('da_do', False)),
                             'co_dinh': bool(gt.get('co_dinh', False))}
        except (TypeError, ValueError, KeyError):
            continue
    return ra


def goc_sang_xung(goc_rad, base_khop, goc_base_do=0.0):
    """rad -> us.  None neu chua co so, hoac he so chua duoc DO that.

    `goc_base_do` la goc URDF (DO) tai DIEM BASE - xem canhtay_kit.tu_the.BASE.

    BAY DA MAC: ban dau ham nay tinh base_us + goc*us_moi_do, tuc ngam dinh base ung voi
    goc URDF = 0. Sai: q = 0 cua URDF la tu the GAP luu trong file CAD, con base that
    nam o goc khac han (vi du khop 2 o -43.20 do). Phai tru goc base di.

    us_moi_do o day tinh theo GOC URDF va CO DAU: am neu servo lap nguoc chieu truc URDF.

    Khop CO DINH (khop 5, 6) luon nam o base nen xung cua no luon la base_us - khong can
    he so. Giao dien khoa hai khop nay lai nen goc dua vao day luon la goc base.
    """
    if not base_khop:
        return None
    if base_khop.get('co_dinh'):
        return kep_xung(base_khop['base_us'])
    if not base_khop.get('da_do'):
        return None
    return kep_xung(base_khop['base_us']
                    + (goc_rad * R2D - goc_base_do) * base_khop['us_moi_do'])


def xung_sang_goc(us, base_khop, goc_base_do=0.0):
    """us -> rad. None neu chua co so hoac he so chua do that.

    Khop CO DINH khong co he so nen cung tra None - nhung no cung khong bao gio roi base.
    """
    if not base_khop or not base_khop.get('da_do'):
        return None
    return (goc_base_do + (us - base_khop['base_us']) / base_khop['us_moi_do']) / R2D


def thieu_he_so(base, so_khop=6):
    """Khop da co base_us nhung he so us_moi_do VAN LA SO DOAN, chua do bang thuoc.

    KHONG ke khop CO DINH: no khong quay nen khong can he so, bao "chua do" chi lam
    nhieu - user da chot khop 5, 6 giu nguyen o base.
    """
    return [k for k in range(1, so_khop + 1)
            if k in base and not base[k].get('da_do') and not base[k].get('co_dinh')]


def khop_co_dinh(base, so_khop=6):
    """Danh sach khop KHONG dung - luon giu o base. Giao dien khoa cac khop nay lai."""
    return [k for k in range(1, so_khop + 1) if base.get(k, {}).get('co_dinh')]


def thieu_khop(base, so_khop=6):
    """Danh sach khop CHUA co so xung base - de bao nguoi dung biet con phai do gi."""
    return [k for k in range(1, so_khop + 1) if k not in base]
