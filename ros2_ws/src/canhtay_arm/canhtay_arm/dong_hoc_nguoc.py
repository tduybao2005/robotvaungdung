"""
Dong hoc NGUOC GIAI TICH (nghiem dong) cho canh tay 6 khop v2 - khop 2 khoa cung = 0.

MOI hang so o day SUY RA TU DH_ROWS cua dong_hoc_v2.py. Bang DH van la nguon su that duy
nhat; file nay khong chep tay bat ky kich thuoc nao (so trong comment chi de doi chieu).

VI SAO CO NGHIEM DONG
  1. Hang 1 (q1) quay quanh Z the gioi -> chi XOAY MAT PHANG chua ca canh tay. Mat phang nay
     KHONG di qua truc khop 1 ma LECH NGANG OFF = 21 mm (hang 3 co a = 0.021, do duoc tren
     robot that), tuc no TIEP TUYEN hinh tru ban kinh OFF. Diem co hypot(px,py) < OFF nam
     trong HINH TRU CHET: khong mat phang nao chua duoc -> vo nghiem.
  2. Hang 4 (q2) KHOA = 0; cac hang 5..8 deu co alpha = 0 nen q3, q4 quay quanh CUNG mot
     truc (phap tuyen mat phang) -> chuoi con lai la chuoi PHANG.
     Luu y Modified DH: Tx(a) di TRUOC Rz(theta), nen q3 quay doan J3->J4 (KHONG phai
     J2->J3); doan J2->J3 do q2 chi phoi, ma q2 khoa -> J3 dung yen trong mat phang.
  3. Truc z cua hang 9 (q5) nam TRONG mat phang do (z9 = -y8) nen Tz(d10) khong phu thuoc
     q5 -> vi tri tool0 doc lap voi q5. IK vi vay chi rang buoc VI TRI, q5 tu do.

  => Trong mat phang: J3 co dinh tai (S_J3, 0); doan J3->J4 dai L1 o goc -q3; doan cung
     J4->tool0 dai L2 lech goc PHI0 o goc -(q3+q4)+PHI0  ==> BAI TOAN 2R KINH DIEN.

QUY UOC MAT PHANG
  u = (sin q1, -cos q1, 0)  : huong "tien" cua tay (tai q1 = 0 la -Y)
  s = p . u                 : toa do doc theo tay
  h = pz - S_Z              : do cao so voi vai
  Goc trong mat phang NGUOC dau voi goc khop (kiem chung bang FK).

CONG THUC
  R    = hypot(px, py) ;  phi = atan2(py, px)
  q1   = phi +- acos(OFF / R)     [2 nhanh mat phang; OFF = 0 rut ve atan2(px,-py) cu]
  ws   = s - S_J3 ;  wh = h
  cosd = (ws^2 + wh^2 - L1^2 - L2^2) / (2 L1 L2)      |cosd| > 1 -> ngoai tam voi
  d    = +-acos(cosd)                                  2 nhanh khuyu
  a    = atan2(wh, ws) - atan2(L2 sin d, L1 + L2 cos d)
  q3   = -a ;  q4 = PHI0 - d                           (chuan hoa ve (-pi, pi])

Toi da 4 nghiem = 2 mat phang x 2 khuyu. Da do: tren mat ban, khuyu "duoi" voi toi
r = 0.313..0.468 m, khuyu "tren" chi 0.368..0.468 -> PHAI liet ke het roi loc GIOI_HAN,
khong duoc cung nhac mot nhanh.
"""
import numpy as np

from canhtay_arm.dong_hoc_v2 import DH_ROWS, GIOI_HAN, DAU_KHOP

# --- hang so rut gon, SUY TU BANG DH (so trong comment chi de doi chieu) ---
S_Z = DH_ROWS[0][2] + DH_ROWS[1][2]          # 0.061   - cao vai J2 (d1 + d2), tinh tu MAT TREN THOT GO
OFF = DH_ROWS[2][1]                          # 0.021   - mat phang tay LECH NGANG khoi truc khop 1
S_J3 = -DH_ROWS[4][1]                        # 0.2     - J3 cach truc quay (q2 khoa nen co dinh)
L1 = -DH_ROWS[5][1]                          # 0.2     - J3 -> J4
_A8, _D10 = DH_ROWS[7][1], DH_ROWS[9][2]     # 0.025, 0.14175
L2 = float(np.hypot(_D10, _A8))              # 0.143938 - J4 -> tool0 (doan cung)
PHI0 = float(np.arctan2(-_A8, _D10))         # -10.0022 do - goc lech cua doan cung
R_MIN, R_MAX = abs(L1 - L2), L1 + L2         # 0.056062 .. 0.343938 quanh J3


def chuan(goc):
    """Dua goc ve khoang (-pi, pi]."""
    return (np.asarray(goc, dtype=float) + np.pi) % (2 * np.pi) - np.pi


def goc_trong_han(q5):
    """q5 = 5 goc J1..J5 (rad) - co nam trong GIOI_HAN khong (khop 2 phai = 0)."""
    return all(GIOI_HAN[j][0] - 1e-9 <= q5[j] <= GIOI_HAN[j][1] + 1e-9 for j in range(5))


def _mat_phang(p, nhanh):
    """
    Tra (q1, ws, wh) cho MOT nhanh mat phang, hoac None neu diem nam trong hinh tru chet.

    Mat phang tay TIEP TUYEN hinh tru ban kinh OFF quanh truc khop 1 (khong di qua truc),
    phap tuyen n(q1) = (cos q1, sin q1, 0). Rang buoc p . n = OFF:
        R cos(q1 - phi) = OFF   voi R = hypot(px, py), phi = atan2(py, px)
        => q1 = phi +- acos(OFF / R)      (2 nhanh: nhanh = +1 / -1)
    OFF = 0 thi acos(0) = pi/2 -> rut ve dung atan2(px, -py) cua ban cu.
    """
    R = float(np.hypot(p[0], p[1]))
    if R < abs(OFF):
        return None                              # trong hinh tru ban kinh OFF: khong mat phang nao chua p
    phi = float(np.arctan2(p[1], p[0]))
    da = float(np.arccos(np.clip(OFF / R, -1.0, 1.0)))
    q1 = float(chuan(phi + nhanh * da))
    u = np.array([np.sin(q1), -np.cos(q1), 0.0])
    return q1, float(p @ u) - S_J3, float(p[2]) - S_Z


def ik_tat_ca(p, q5=0.0):
    """
    TAT CA nghiem giai tich (toi da 4) dua tool0 toi p = (x, y, z), da loc GIOI_HAN.
    q5 khong anh huong vi tri nen duoc giu nguyen theo tham so.
    """
    p = np.asarray(p, dtype=float)
    nghiem = []
    for nhanh in (1.0, -1.0):
        mp = _mat_phang(p, nhanh)
        if mp is None:
            break                                      # trong hinh tru chet -> ca 2 nhanh deu vo nghiem
        q1, ws, wh = mp
        cos_d = (ws * ws + wh * wh - L1 * L1 - L2 * L2) / (2 * L1 * L2)
        if abs(cos_d) > 1.0:
            continue                                   # ngoai vanh voi toi cua 2R
        for chieu in (1.0, -1.0):
            d = chieu * float(np.arccos(np.clip(cos_d, -1.0, 1.0)))
            a = np.arctan2(wh, ws) - np.arctan2(L2 * np.sin(d), L1 + L2 * np.cos(d))
            # Bai toan 2R giai trong QUY UOC DH; nhan DAU_KHOP de doi sang quy uoc nguoi dung
            # (khop 3, 4 co dau -1: goc duong = nang len, theo robot that).
            q = np.array([q1, 0.0,
                          float(chuan(-a)) * DAU_KHOP[2],
                          float(chuan(PHI0 - d)) * DAU_KHOP[3],
                          float(q5)])
            if goc_trong_han(q):
                nghiem.append(q)
    return nghiem


def voi_toi(p):
    """Co nghiem hop le nao khong."""
    return bool(ik_tat_ca(p))


def ly_do_khong_voi(p):
    """Mo ta vi sao p khong giai duoc - de node in log co ich cho nguoi dung."""
    p = np.asarray(p, dtype=float)
    mp = _mat_phang(p, 1.0)
    if mp is None:
        return f'nam trong hinh tru chet ban kinh {abs(OFF):.3f} m quanh truc khop 1'
    _, ws, wh = mp
    r = float(np.hypot(ws, wh))
    if r > R_MAX:
        return f'xa qua tam voi (can {r:.3f} m <= {R_MAX:.3f} m tinh tu J3)'
    if r < R_MIN:
        return f'gan qua tam voi (can {r:.3f} m >= {R_MIN:.3f} m tinh tu J3)'
    return 'moi nghiem hinh hoc deu vuot GIOI_HAN khop'


def ik(p, q_hien_tai=None, q5=None):
    """
    MOT nghiem: gan tu the hien tai nhat (tong |delta goc| nho nhat) -> quy dao lien tuc,
    khong nhay nhanh khuyu giua chung. Nem RuntimeError neu vo nghiem.
    """
    q0 = np.zeros(5) if q_hien_tai is None else np.asarray(q_hien_tai, dtype=float)
    ds = ik_tat_ca(p, q0[4] if q5 is None else q5)
    if not ds:
        raise RuntimeError(f'diem {np.round(np.asarray(p, dtype=float), 4)} vo nghiem: {ly_do_khong_voi(p)}')
    return min(ds, key=lambda q: float(np.abs(chuan(q - q0)).sum()))


def giai_quy_dao(duong, q_bat_dau=None):
    """Giai IK cho ca duong (N,3) -> (N,5); moi buoc chon nghiem gan buoc truoc."""
    q = np.zeros(5) if q_bat_dau is None else np.asarray(q_bat_dau, dtype=float).copy()
    ds = []
    for i, p in enumerate(duong):
        try:
            q = ik(p, q)
        except RuntimeError as loi:
            raise RuntimeError(f'Khong giai duoc dong hoc nguoc tai diem {i}: {loi}') from None
        ds.append(q.copy())
    return np.array(ds)
