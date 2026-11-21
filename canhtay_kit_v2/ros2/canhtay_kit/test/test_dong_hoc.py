"""
Ghim dong hoc thuan + DIEM TCP + phep quy goc<->xung vao so do THAT.

Phan cuoi file la phan quan trong nhat: no ghim DAU cua us_moi_do. Dau sai thi servo
that chay NGUOC HUONG so voi Gazebo, ma khong co gi bao loi - hai ben van deu "chay".
"""
import json
import math
import os

import numpy as np
import pytest

from canhtay_kit import dong_hoc as dh
from canhtay_kit import xung as xg
from canhtay_kit.tu_the import BASE, DUOI_THANG

# realpath chu khong abspath: trong ros2_ws thi src/canhtay_kit la SYMLINK toi
# canhtay_moi/ros2/canhtay_kit, abspath khong go symlink nen se tro ra ngoai repo.
FILE_XUNG = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.realpath(__file__))))), 'robot_that', 'xung_base.json')


def _q(bang):
    return np.deg2rad([bang['joint_%d' % i] for i in range(1, 7)])


# ------------------------------------------------------------------ doc URDF

def test_doc_du_6_khop_va_KHONG_bo_qua_rpy():
    """Chinh cai bay da lam canhtay_moi/script/duoi_thang.py tra ve goc CU ma khong bao loi.

    Tu khi nuong goc base vao <origin rpy>, doc URDF ma bo qua rpy thi FK van chay, van
    ra so, chi la ra SAI. Phai doc duoc rpy khac 0.
    """
    kh = dh.doc_khop()
    assert len(kh) == dh.SO_KHOP
    assert any(np.linalg.norm(rpy) > 1e-6 for _, _, rpy, _, _, _ in kh), 'khong doc duoc rpy'


def test_rpy_khong_lam_lech_truc_khop():
    """<origin rpy> phai la phep quay quanh CHINH truc khop, nen truc bat bien.

    Neu khong, <axis> khai bao khong con la truc that sau khi ap origin -> moi goc lech.
    """
    for ten, _, rpy, a, _, _ in dh.doc_khop():
        k = a / np.linalg.norm(a)
        # 1e-5 chu khong 1e-9: URDF lam tron axis con 6 chu so thap phan
        # v2: khung link THANG theo truc khop -> <axis> luon la z cua chinh khung do
        assert np.allclose(k, [0, 0, 1], atol=1e-9), ten


def test_doc_duoc_gioi_han_that_cua_ca_6_khop():
    gh = dh.gioi_han()
    assert len(gh) == dh.SO_KHOP, gh
    for i, (lo, hi) in gh.items():
        assert lo <= 0.0 <= hi, 'khop %d khong ve duoc base' % i


# ------------------------------------------------------------------ hinh hoc

def test_q0_la_DIEM_BASE_hinh_chu_L():
    """Base: canh tren dung len, cang duoi chia ngang ra - hinh chu L."""
    P, _, _ = dh.khung(np.zeros(6))
    tren = P[2] - P[1]                       # J2 -> J3, canh tren
    duoi = P[3] - P[2]                       # J3 -> J4, cang duoi
    assert tren[2] / np.linalg.norm(tren) > 0.85, 'canh tren khong dung len: %s' % tren
    assert abs(duoi[2]) / np.linalg.norm(duoi) < 0.10, 'cang duoi khong ngang: %s' % duoi


def test_TCP_tai_base_dung_cho_da_do_tu_mesh():
    """Ghim toa do dau kim tai base. Doi CAD ma quen sinh lai URDF thi test nay do.

    So doi 22/09/2026 (kim khep lai, xem DIEM_TCP): cu la [297.1, -18.6, 216.3].
    """
    p = dh.tcp(np.zeros(6)) * 1000.0
    assert np.allclose(p, [298.7, -19.7, 217.8], atol=1.0), p


def test_TCP_o_dau_ham_kim_chu_khong_phai_tren_truc_khop_6():
    """TCP phai chia ra khoi goc link_6 khoang 86.6 mm - do la chieu dai ham kim.

    Tu 22/09/2026 day la diem HAI NGON CHAM NHAU (kim da khep), truoc do la trung diem
    khe ho nen ngan hon mot chut (85.1 mm).
    """
    assert np.linalg.norm(dh.DIEM_TCP) * 1000 == pytest.approx(86.6, abs=1.0)
    P, _, _ = dh.khung(np.zeros(6))
    assert np.linalg.norm(dh.tcp(np.zeros(6)) - P[5]) * 1000 == pytest.approx(86.6, abs=1.0)


def test_tu_the_duoi_thang_cho_3_doan_nam_ngang():
    """DUOI_THANG van dung ve HINH HOC du robot that khong voi toi duoc (khop 2 het tam)."""
    P, _, _ = dh.khung(_q(DUOI_THANG))
    for a, b in ((1, 2), (2, 3), (3, 4)):
        assert abs((P[b] - P[a])[2]) < 1e-4, 'doan J%d->J%d con nghieng' % (a + 1, b + 1)


def test_khung_dung_thu_tu_tinh_tien_roi_rpy_roi_q():
    """Ghim BAY DA MAC 3 LAN: R_link[i] phai la he SAU khi xoay q[i], khong phai truoc.

    Ghi truoc thi R_link[i] la he cua link CHA - FK van chay, chi sai am tham.
    """
    q = np.zeros(6)
    q[5] = math.radians(37.0)
    P, RL, TR = dh.khung(q)
    P0, RL0, _ = dh.khung(np.zeros(6))
    assert np.allclose(P, P0, atol=1e-12), 'q6 khong duoc lam doi vi tri khop nao'
    assert not np.allclose(RL[5], RL0[5]), 'R_link[5] khong doi -> ghi truoc khi xoay q6'
    assert np.allclose(RL[4], RL0[4], atol=1e-12), 'q6 khong duoc anh huong link 5'


# ------------------------------- DAU cua tung khop (quyet dinh dau us_moi_do)

def test_chieu_quay_tung_khop_dung_nhu_luc_suy_dau_us_moi_do():
    """Ghim ba phep thu da dung de suy DAU cua us_moi_do trong xung_base.json.

    Quy uoc cua user (canhtay/thongso.md): "khop 2, 3, 4 - goc DUONG = nang tay LEN".
    Doi chieu voi chieu cua goc URDF thi phai do bang chinh FK nhu duoi day. Neu CAD doi
    lam mot trong ba dau nay lat, thi DAU trong xung_base.json phai lat theo - khong thi
    servo that chay nguoc huong so voi Gazebo.
    """
    t0 = dh.tcp(np.zeros(6))
    dz = {}
    for j in (1, 2, 3):
        q = np.zeros(6)
        q[j] = math.radians(10.0)
        dz[j + 1] = (dh.tcp(q) - t0)[2] * 1000.0
    assert dz[2] > 40.0, 'q2 +10 phai NANG TCP len, dang %+.1f mm' % dz[2]
    assert dz[3] > 40.0, 'q3 +10 phai NANG TCP len, dang %+.1f mm' % dz[3]
    assert dz[4] > 20.0, 'q4 +10 phai NANG TCP len, dang %+.1f mm' % dz[4]


def test_truc_khop_2_3_4_gio_deu_CUNG_chieu():
    """Sau khi lat chieu 20/09/2026, ba khop nang/ha deu cung chieu duong.

    Truoc do khop 4 lap nguoc truc (tich vo huong -0.9995) nen mot minh no co s = -1, va
    thong_so_motor.md phai ghi chu "khop 4 nguoc dau voi so tay". Lat xong thi het.
    """
    _, _, TR = dh.khung(np.zeros(6))
    assert TR[1] @ TR[2] > 0.99, 'truc khop 2 va 3 phai song song cung chieu'
    assert TR[2] @ TR[3] > 0.99, 'truc khop 4 gio phai CUNG chieu truc khop 3'


# ------------------------------------------- quy goc <-> xung khop voi so do that

# (goc user do, xung) doc tu canhtay_moi/thong_so_motor.md, va DAU s de doi sang goc URDF.
# Khop 2 min ghi "130" nhung phai hieu la -130 - xem nguon_so trong xung_base.json.
# LAT CHIEU 20/09/2026: khop 1 va 4 doi chieu duong trong URDF, nen rieng DAU s cua hai
# khop do lat theo (1: +1 -> -1, 4: -1 -> +1). TRA LAI KHOP 1 ngay 22/09/2026 (mui ten Z
# khop 1 chia LEN, '+' = nguoc chieu kim dong ho) nen s cua khop 1 ve lai +1; khop 4 giu
# ban lat. So do THO cua user KHONG doi mot chu so - no la phep do vat ly, khong phu
# thuoc quy uoc dau ma phan mem chon.
BANG_DO = {
    1: (+1, [(97, 500), (-77, 2500), (90, 610)]),
    2: (+1, [(-130, 675), (20, 2500), (-90, 1160)]),
    3: (+1, [(180, 2500), (90, 1530)]),
    4: (+1, [(60, 500), (-90, 2265)]),
}
BASE_TRONG_MD = {1: 1690.0, 2: 2245.0, 3: 500.0, 4: 1135.0, 5: 1570.0, 6: 1660.0}


def _he_so():
    return xg.doc_base(FILE_XUNG)


def test_base_us_khop_nao_cung_dung_y_file_thong_so_motor():
    b = _he_so()
    for k, us in BASE_TRONG_MD.items():
        assert b[k]['base_us'] == pytest.approx(us), (k, b[k]['base_us'], us)


def test_do_doc_la_khop_LSQ_NEO_vao_base_da_do():
    """Quy tac chot: base neo vao so DO TRUC TIEP, chi co do doc la khop tu bang do.

    Ly do tach doi nhu vay - user chi ra: base_us phu thuoc lan lap HORN vao truc rang,
    tuc no la dac tinh LAP RAP, do truc tiep moi biet. Con do doc la dac tinh cua chinh
    servo, khong doi khi lap lai horn - nen khop tu cac cap (goc, xung) la dung cho.
    """
    b = _he_so()
    for k, (s, diem) in BANG_DO.items():
        th = np.array([float(x) for x, _ in diem])
        us = np.array([float(y) for _, y in diem]) - b[k]['base_us']
        doc_do = float(th @ us / (th @ th)) * s           # LSQ qua goc toa do
        assert b[k]['us_moi_do'] == pytest.approx(doc_do, rel=1e-3), (k, b[k], doc_do)


def test_khop_3_chung_minh_base_dang_tin_hon_base_fit():
    """Moc doi chieu: base khop 3 la DAY TAM XUNG (500us) nen khong the sai.

    Vay ma khop tu do van keo base ra 560us. Do la dac tinh cua phep fit it diem, khong
    phai bang chung base sai. Ghim lai de khong ai lay "base fit lech vai do" lam co doi
    base cua khop 1 va 4.
    """
    th = np.array([180.0, 90.0])
    us = np.array([2500.0, 1530.0])
    _, base_fit = np.polyfit(th, us, 1)
    assert base_fit == pytest.approx(560.0, abs=1.0)
    assert _he_so()[3]['base_us'] == xg.XUNG_MIN


def test_DAU_us_moi_do_dung_voi_quy_uoc_nang_tay_len_cua_user():
    """Test truc tiep nhat: dat goc URDF am/duong roi xem xung di dung chieu khong.

    Khop 2, 3: user bao goc duong = nang tay len, ma FK cho q duong = nang len, nen
    us_moi_do phai CUNG dau voi do doc trong bang user. Khop 4 nguoc lai.
    """
    b = _he_so()
    assert b[1]['us_moi_do'] < 0, ('khop 1: goc DUONG la nguoc chieu kim dong ho (thuan '
                                   'tay phai quanh +Z) nen xung phai GIAM khi goc tang '
                                   '- 500us la +101.4 do')
    assert b[2]['us_moi_do'] > 0, ('khop 2: xung phai TANG khi goc tang - ha tay xuong la '
                                   've phia 675us (dung thot go)')
    assert b[3]['us_moi_do'] > 0, 'khop 3: base o day tam xung (500us), chi tang duoc'
    assert b[4]['us_moi_do'] < 0, ('khop 4: sau khi lat chieu, truc URDF cung chieu khop '
                                   '2/3 nen dau us_moi_do lat theo')


def test_khop_3_khong_the_di_xuong_duoi_base():
    """base cua khop 3 CHINH LA day tam xung 500us -> goc URDF khong am duoc."""
    b = _he_so()
    assert b[3]['base_us'] == xg.XUNG_MIN
    assert xg.goc_sang_xung(math.radians(-5), b[3], 0.0) == xg.XUNG_MIN   # bi kep lai


def test_khop_5_va_6_danh_dau_CO_DINH():
    """User chot khop 5 (roll dung cu) va khop 6 (dong/mo kim) KHONG dung.

    Khac "chua do he so": o day ta biet chinh xac xung phai phat (base_us), chi la khop
    khong duoc phep roi cho do. Hai bang deu khoa hai hang nay lai.
    """
    b = _he_so()
    assert xg.khop_co_dinh(b, 6) == [5, 6]
    assert xg.thieu_he_so(b, 6) == [], 'khop co dinh khong duoc bao la thieu he so'
    assert xg.goc_sang_xung(0.0, b[5], 0.0) == 1570.0
    assert xg.goc_sang_xung(0.0, b[6], 0.0) == 1660.0


def test_khoa_khop_5_6_lam_bai_toan_con_dung_4_bien():
    """Khoa khop 5, 6 la BAT BUOC chu khong phai tuy chon.

    Ca sau khop deu lam TCP di chuyen - ke ca khop 5 va 6. Nen neu de chung tu do ma
    quen dong bo giua Gazebo va robot that thi toa do lech ma khong ai thay. Khoa lai
    thi chi con 4 bien, va bon bien do deu la khop DA DO he so.
    """
    khop = dh.doc_khop()
    t0 = dh.tcp(np.zeros(6))
    doi = []
    for j in range(6):
        q = np.zeros(6)
        q[j] = 0.30
        doi.append(float(np.linalg.norm(dh.tcp(q) - t0)))
    for j, d in enumerate(doi, 1):
        assert d > 1e-4, 'khop %d khong lam TCP nhuc nhich (%.2e m)?' % (j, d)
    b = _he_so()
    tu_do = [k for k in range(1, 7) if k not in xg.khop_co_dinh(b, 6)]
    assert tu_do == [1, 2, 3, 4], tu_do
    assert all(b[k]['da_do'] for k in tu_do), 'con khop tu do ma chua do he so'


def test_moi_khop_tu_do_deu_lam_TCP_di_chuyen_dang_ke():
    """Khong khop nao trong 4 khop con lai la thua - moi khop deu doi TCP tren 10 mm/rad."""
    khop = dh.doc_khop()
    t0 = dh.tcp(np.zeros(6))
    for j in range(4):
        q = np.zeros(6)
        q[j] = 0.10
        assert np.linalg.norm(dh.tcp(q) - t0) > 0.001, j + 1


def test_tam_goc_URDF_khop_voi_tam_xung_servo():
    """Gioi han trong URDF phai chinh la anh cua 500..2500us qua phep quy goc<->xung.

    Rieng khop 3 duoc noi them 1 do xuong duoi: can duoi that cua no la dung 0 (base nam
    ngay day tam xung) nhung de 0.0 thi Gazebo KHOA CUNG khop vi no spawn dung tren gioi
    han. Khe nay khong ra ngoai duoc robot that: goc_sang_xung() kep xung o 500 us.
    """
    b, gh = _he_so(), dh.gioi_han()
    san_duoi = {2: 675.0}        # khop 2 dung thot go truoc khi het xung
    khe = {3: 1.0}               # do noi them cho Gazebo khoi khoa khop
    for k in (1, 2, 3, 4):
        tu_xung = sorted((us - b[k]['base_us']) / b[k]['us_moi_do']
                         for us in (san_duoi.get(k, xg.XUNG_MIN), xg.XUNG_MAX))
        tu_xung[0] -= khe.get(k, 0.0)
        tu_urdf = [math.degrees(x) for x in gh[k]]
        assert np.allclose(tu_xung, tu_urdf, atol=0.1), (k, tu_xung, tu_urdf)


def test_khe_cua_khop_3_khong_lot_ra_robot_that():
    """Khe 1 do them cho Gazebo khong duoc phep bien thanh lenh xung duoi 500 us."""
    b = _he_so()
    assert xg.goc_sang_xung(math.radians(-1.0), b[3], 0.0) == xg.XUNG_MIN
    assert xg.goc_sang_xung(math.radians(-50.0), b[3], 0.0) == xg.XUNG_MIN


def test_GHIM_so_do_nao_dang_lech_va_lech_bao_nhieu():
    """Ghim du sai tung SO DO mot, de biet chinh xac phai do lai cai nao.

    Doc ra: cai lech nhat KHONG phai so doc +-90 do ma la hai dau MIN/MAX. Hop ly - o
    500/2500us servo dang o day/tran tam xung, cho do xung ra lenh va goc that de roi
    nhau; con khop 2 thi chinh user ghi la min bi THOT GO chan chu khong phai het xung.
    Test do = user da do lai -> cap nhat lai bang nay.
    """
    ky_vong = {                       # (so do, du sai tinh bang DO)
        1: [('min', -4.4), ('max', -8.0), ('90do', -2.0)],
        2: [('min', +0.0), ('max', +1.1), ('90do', +0.2)],
        3: [('max', -1.1), ('90do', +2.1)],
        4: [('min', +6.9), ('90do', +4.6)],
    }
    b = _he_so()
    for k, (s, diem) in BANG_DO.items():
        doc = b[k]['us_moi_do'] * s               # us tren mot do THEO GOC USER
        for (nhan, cho), (th, us) in zip(ky_vong[k], diem):
            lech = ((us - th * doc) - b[k]['base_us']) / abs(doc)
            assert lech == pytest.approx(cho, abs=0.15), (k, nhan, lech, cho)


def test_hai_khop_do_TOT_van_phai_giu_duoc_do_chinh_xac_duoi_2_5_do():
    """Khop 2 va 3 la hai bang do sach - neu ai do lam hong thi phai biet ngay."""
    b = _he_so()
    for k in (2, 3):
        s, diem = BANG_DO[k]
        doc = b[k]['us_moi_do'] * s
        for th, us in diem:
            assert abs(((us - th * doc) - b[k]['base_us']) / abs(doc)) < 2.5, (k, th, us)


# ------------------------------------------------- bo tu the kiem sim <-> that

def test_tu_the_kiem_nam_trong_tam_that():
    """Tu the kiem ma ngoai tam thi bang se kep lai am tham -> ca buoi do cong toi."""
    from canhtay_kit.tu_the import TU_THE_KIEM
    gh = dh.gioi_han()
    for ten, goc in TU_THE_KIEM:
        for i in range(1, 7):
            g = math.radians(goc.get('joint_%d' % i, 0.0))
            lo, hi = gh[i]
            assert lo - 1e-9 <= g <= hi + 1e-9, (ten, i, math.degrees(g), gh[i])


def test_tu_the_kiem_tach_duoc_tung_khop():
    """Phai co tu the chi doi DUNG MOT khop cho moi khop tu do, khong thi lech ra khong
    biet do khop nao."""
    from canhtay_kit.tu_the import TU_THE_KIEM
    rieng = set()
    for _, goc in TU_THE_KIEM:
        khac = [i for i in (1, 2, 3, 4) if abs(goc.get('joint_%d' % i, 0.0)) > 1e-9]
        if len(khac) == 1:
            rieng.add(khac[0])
    assert {1, 3, 4} <= rieng, 'thieu tu the doi rieng khop %s' % ({1, 3, 4} - rieng)


def test_phieu_doi_chieu_dung_bo_tu_the_va_he_so_dang_luu():
    """Phieu cam ra ban va nut tren bang Gazebo phai la CUNG mot bo so."""
    from canhtay_kit import doi_chieu as dc
    from canhtay_kit.tu_the import TU_THE_KIEM
    b = dc.bang(_he_so(), dh.doc_khop())
    assert len(b) == len(TU_THE_KIEM)
    ten, goc, us, p = b[0]                                   # tu the dau = base
    assert goc == [0.0, 0.0, 0.0, 0.0], goc
    assert us == [1690.0, 2245.0, 500.0, 1135.0], us
    assert np.allclose(p, [298.7, -19.7, 217.8], atol=0.5), p
    for ten, goc, us, p in b:
        assert all(u is not None for u in us), ten


# ------------------------------------------- BANG_DH la nguon tinh toa do dau kim

def test_tcp_di_bang_DH_trung_duong_URDF():
    """tcp() gio di qua BANG_DH. Phai gan trung duong URDF - neu lech nhieu, mot trong hai sai.

    Nguong 1e-5 m (khong con 1e-6 nhu truoc 21/09/2026): tu ngay BANG_DH doi sang DO
    THANG tren CAD (xem ghi chu dau BANG_DH trong dong_hoc.py), sai so khong con la
    phan du thuan tuy dai so nua ma cong them sai so do dac FreeCAD (~1-2e-6 m). Da do
    thuc te: toi da ~1.9e-6 m tren 300 tu the ngau nhien, chua bang 1/5 nguong nay.
    """
    r = np.random.default_rng(3)
    for _ in range(300):
        q = r.uniform(-math.pi, math.pi, dh.SO_KHOP)
        assert np.linalg.norm(dh.tcp(q) - dh.tcp_urdf(q)) < 1e-5


def test_BANG_DH_van_khop_URDF():
    """BANG_DH (do CAD) va bang sinh tu URDF phai GAN nhau - khong con doi hoi TRUNG TUYET DOI.

    Truoc 21/09/2026, BANG_DH sinh THANG tu URDF nen phai trung tuyet doi (nguong 1e-9) -
    test nay chan kieu loi "sinh lai URDF ma quen cap nhat BANG_DH". Tu khi BANG_DH doi
    sang DO THANG tren mo_hinh/canhtay_tu_the_base.FCStd (xem ghi chu dau BANG_DH), hai
    nguon la 2 PHEP DO DOC LAP (CAD truc tiep vs URDF suy ra), nen chi can GAN nhau, khong
    con TRUNG TUYET DOI duoc nua. Nguong 5e-5 (rad hoac m): lech thuc te do duoc toi da
    ~1.2e-5, con cach nguong nay ~4 lan - du roi de bat neu mot trong hai nguon sai that.

    Neu can sinh lai bang cu (tu URDF, cach truoc 21/09/2026):
        python3 -c "from canhtay_kit import bang_dh; print(bang_dh.in_bang_dhviz())"
    """
    from canhtay_kit import bang_dh as bd
    moi = bd.bang_dhviz()
    assert len(moi) == len(dh.BANG_DH), (len(moi), len(dh.BANG_DH))
    for i, (a, b) in enumerate(zip(dh.BANG_DH, moi)):
        assert a[4] == b[4], 'hang %d: bien khop khac nhau' % (i + 1)
        for j, ten in enumerate(('alpha', 'a', 'd', 'theta')):
            assert abs(a[j] - b[j]) < 5e-5, (
                'hang %d cot %s lech %+.3e - BANG_DH (do CAD) va URDF lech qua xa nhau, '
                'kiem tra lai CAD hoac URDF' % (i + 1, ten, a[j] - b[j]))


def test_BANG_DH_dung_8_hang_6_khop():
    bien = [h[4] for h in dh.BANG_DH]
    assert bien == [1, 2, 3, 4, 5, 6, None, None], bien


def test_khung_VAN_di_duong_URDF_de_dat_mesh_dung_cho():
    """khung() KHONG duoc chuyen sang DH: khung DH dat goc theo duong vuong goc chung,
    lech khung link cua URDF toi 34 mm - mesh se dat sai cho."""
    P, _, _ = dh.khung(np.zeros(6))
    assert np.allclose(np.array(P[0]) * 1000, [0.0, 0.0, 77.2], atol=0.2), P[0]


# --------------------- LAT CHIEU khop 1 & 4: vi tri phai GIU NGUYEN ---------------------
#
# Yeu cau cua user khi chot lat chieu 20/09/2026: "doi chieu xoay thoi chu nhung gia tri
# ve xung hay do van phai chinh xac". Nghia la phep anh xa XUNG -> VI TRI VAT LY khong
# duoc xe dich mot micromet nao; chi CON SO do la doi dau.
#
# Cac moc duoi day chup tu mo hinh TRUOC khi lat (URDF cu + us_moi_do cu: khop 1 = -11.7331,
# khop 4 = +11.9487), roi doi chieu voi mo hinh SAU khi lat. Trung nhau nghia la phep lat
# chi doi quy uoc dau chu khong dung vao hinh hoc.
# DIEM_TCP tai thoi diem chup cac moc duoi (truoc khi khep kim 22/09/2026). Test nay noi
# ve dot LAT CHIEU 20/09, khong phai ve dinh nghia TCP - nen no PHAI dung diem cu, khong
# duoc doi theo dh.DIEM_TCP hien tai, khong thi mat y nghia lam moc lich su.
DIEM_TCP_TRUOC_KHI_LAT = np.array([0.003098, 0.084953, 0.005000])

MOC_XUNG_TCP_TRUOC_KHI_LAT = [
    (1,  600, (  +3.50379, +297.66436, +216.26772)),
    (1, 1000, (+169.74769, +244.54461, +216.26772)),
    (1, 1400, (+277.64682, +107.37129, +216.26772)),
    (1, 1800, (+290.11464,  -66.70713, +216.26772)),
    (1, 2200, (+202.86580, -217.85733, +216.26772)),
    (4,  900, (+281.41362,  -20.51978, +275.06256)),
    (4, 1500, (+280.52233,  -15.53357, +123.88321)),
    (4, 1900, (+211.57994,  -13.12720,  +47.84334)),
    (4, 2300, (+112.11015,  -12.43608,  +22.42305)),
]


@pytest.mark.parametrize('khop, us, tcp_mm', MOC_XUNG_TCP_TRUOC_KHI_LAT)
def test_lat_chieu_khong_lam_xe_dich_vi_tri_ung_voi_moi_xung(khop, us, tcp_mm):
    b = _he_so()
    q = np.zeros(dh.SO_KHOP)
    q[khop - 1] = xg.xung_sang_goc(us, b[khop], 0.0)
    P, RL, _ = dh.khung(q)
    p = (P[5] + RL[5] @ (dh.R_TCP @ DIEM_TCP_TRUOC_KHI_LAT)) * 1000.0   # v2: diem cu o he link_6 cu
    assert p == pytest.approx(np.array(tcp_mm), abs=1e-4), (khop, us, p, tcp_mm)


def test_lat_chieu_chi_doi_DAU_cua_goc_chu_khong_doi_do_lon():
    """Cung mot xung: goc moi = -goc cu o khop 1 va 4, GIU NGUYEN o khop 2 va 3."""
    b = _he_so()
    CU = {1: -11.7331, 2: 12.0807, 3: 11.1778, 4: 11.9487}     # us_moi_do TRUOC khi lat
    for k, cu in CU.items():
        for us in (600, 1200, 1800, 2400):
            g_cu = (us - b[k]['base_us']) / cu
            g_moi = math.degrees(xg.xung_sang_goc(us, b[k], 0.0))
            # Khop 1 da duoc TRA LAI quy uoc cu (22/09/2026) nen goc cua no trung voi
            # goc cu; chi con khop 4 la con lat.
            dau = -1.0 if k == 4 else 1.0
            assert g_moi == pytest.approx(dau * g_cu, rel=1e-9, abs=1e-9), (k, us, g_cu, g_moi)
