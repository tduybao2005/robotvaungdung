"""
Test stage 2 (ve_ban_ve.py) - thuan Pillow, KHONG can FreeCAD.
Chay tu goc repo:  canhtay/venv/bin/python -m pytest canhtay_moi/script/test_ve_ban_ve.py -v
"""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__)))
import ve_ban_ve as v


def ct_mau(**kw):
    ct = {
        'ten': '5. mid link servo bracket', 'so_luong': 2, 'so_mon_trong_cum': 1,
        'kich_thuoc': [65.0, 25.0, 57.0], 'kich_thuoc_toi_uu': [65.0, 57.0, 25.0],
        'the_tich': 8500.4, 'so_mat': 40, 'lo': [[25.0, 1], [8.0, 1], [2.0, 6]],
        'kc_lo': {'2.0': [8.49, 12.0]}, 'dung_o': ['5. mid link servo bracket-2'],
        'hinh': {h: [[[0, 0], [10, 0], [10, 5], [0, 5], [0, 0]]] for h in v.THU_TU},
    }
    ct.update(kw)
    return ct


# ---------- bbox_duong ----------
def test_bbox_duong_tinh_dung_bien():
    duong = [[[0, 0], [10, 0]], [[3, -2], [3, 7]]]
    assert v.bbox_duong(duong) == (0, -2, 10, 7)


def test_bbox_duong_rong_tra_none():
    assert v.bbox_duong([]) is None
    assert v.bbox_duong([[]]) is None


# ---------- ty_le ----------
def test_ty_le_vua_khung_va_giu_dung_ty_le_hai_truc():
    bb = (0, 0, 100, 50)          # 100 x 50 mm
    s = v.ty_le(bb, 200, 200)     # khung 200 x 200 px -> bi chan boi chieu rong
    assert s == pytest.approx(2.0)
    assert 100 * s <= 200 + 1e-9 and 50 * s <= 200 + 1e-9


def test_ty_le_chan_boi_chieu_cao():
    assert v.ty_le((0, 0, 10, 100), 200, 200) == pytest.approx(2.0)


def test_ty_le_bbox_none_khong_no():
    assert v.ty_le(None, 100, 100) == 1.0


# ---------- ten_file ----------
def test_ten_file_giu_nguyen_ten_chi_tiet():
    assert v.ten_file('5. mid link servo bracket') == '5. mid link servo bracket.png'
    assert v.ten_file('1. Disk 1 (edited)') == '1. Disk 1 (edited).png'


def test_ten_file_bo_dau_gach_cheo():
    assert '/' not in v.ten_file('a/b')


# ---------- ve_chi_tiet ----------
def test_ve_chi_tiet_ra_anh_dung_kich_thuoc():
    img = v.ve_chi_tiet(ct_mau())
    assert img.size == (v.W, v.H)
    assert img.mode == 'RGB'


def test_ve_chi_tiet_khong_no_khi_thieu_hinh():
    img = v.ve_chi_tiet(ct_mau(hinh={}))
    assert img.size == (v.W, v.H)


def test_ve_chi_tiet_co_ve_net_den_len_anh():
    """Anh phai co pixel toi (net ve), khong duoc trang tron."""
    img = v.ve_chi_tiet(ct_mau())
    toi = sum(img.convert('L').histogram()[:70])      # dem pixel toi, khong dung getdata (deprecated)
    assert toi > 500, toi


# ---------- bang_do_dac ----------
def test_bang_do_dac_co_du_moi_chi_tiet_va_cot_do():
    ds = [ct_mau(), ct_mau(ten='Servo 3', so_luong=2)]
    md = v.bang_do_dac(ds)
    for ct in ds:
        assert '`%s`' % ct['ten'] in md
    assert 'Đo thực tế' in md
    assert md.count('\n| ') >= 2


def test_bang_do_dac_ghi_kich_thuoc_toi_uu_khong_phai_bbox():
    md = v.bang_do_dac([ct_mau()])
    assert '65.00 × 57.00 × 25.00' in md        # kich_thuoc_toi_uu, khong phai 65 x 25 x 57


# ---------- du lieu that ----------
@pytest.mark.skipif(not os.path.exists(os.path.join(os.getcwd(), v.JSON_VAO)),
                    reason='chua chay stage 1 (doc_kit.py)')
def test_json_that_du_chi_tiet_va_hop_le():
    with open(os.path.join(os.getcwd(), v.JSON_VAO)) as f:
        d = json.load(f)
    ds = d['chi_tiet']
    assert len(ds) == 24, len(ds)          # 23 loai chi tiet + 1 muc cum lap rap
    for ct in ds:
        assert ct['ten'] and ct['so_luong'] >= 1
        assert len(ct['kich_thuoc']) == 3 and all(x > 0 for x in ct['kich_thuoc'])
        assert sum(len(h) for h in ct['hinh'].values()) > 0, ct['ten']
    # chi tiet tam phang phai co canh mong nam tren truc Z sau khi can truc
    ten_day = {c['ten']: c['kich_thuoc'] for c in ds}
    assert ten_day['3. gear_link'][2] == pytest.approx(2.0, abs=0.01)
    assert ten_day['1. Disk'][2] == pytest.approx(3.5, abs=0.01)


@pytest.mark.skipif(not os.path.exists(os.path.join(os.getcwd(), v.JSON_VAO)),
                    reason='chua chay stage 1 (doc_kit.py)')
def test_json_co_muc_cum_lap_rap_giu_nguyen_tu_the():
    """Cum lap rap phai duoc GIU NGUYEN tu the (khong can truc) va gom ca 47 solid."""
    with open(os.path.join(os.getcwd(), v.JSON_VAO)) as f:
        ds = json.load(f)['chi_tiet']
    cum = [c for c in ds if c['ten'].startswith('0. TOAN BO')]
    assert len(cum) == 1, [c['ten'] for c in ds]
    c = cum[0]
    assert c['so_mon_trong_cum'] == 246, c['so_mon_trong_cum']
    assert c['lo'] == []                                    # khong dem lo cho ca cum
    # he ROBOT sau khi dat lai khop 1 (+90, sang tam Base-2): cao 261.95 mm theo Z
    assert c['kich_thuoc'] == pytest.approx([171.57, 314.33, 261.95], abs=0.05)


# ---------- khoang cach tam lo + noi lap ----------
def test_dong_thong_tin_co_khoang_cach_tam_lo():
    d = dict(v.dong_thong_tin(ct_mau()))
    assert 'Khoang cach tam lo (tam den tam)' in d
    assert '8.49' in d['Khoang cach tam lo (tam den tam)']


def test_dong_thong_tin_bo_qua_khi_khong_co_lo():
    d = dict(v.dong_thong_tin(ct_mau(lo=[], kc_lo={})))
    assert not any(k.startswith('Khoang cach') or k.startswith('Duong kinh') for k in d)


def test_dong_thong_tin_ghi_noi_lap():
    d = dict(v.dong_thong_tin(ct_mau(dung_o=['khop 1 (xoay than) | Servo assembly 1-1/Servo 3-1'])))
    assert d['Lap o vi tri'].startswith('khop 1'), d['Lap o vi tri']


def test_bang_do_dac_co_cot_khoang_cach_tam_lo():
    md = v.bang_do_dac([ct_mau()])
    assert 'K.cách tâm lỗ' in md and '8.5' in md


def test_bang_do_dac_liet_ke_6_servo_theo_khop():
    ct = ct_mau(ten='Servo 3', so_luong=6, dung_o=[
        'khop %d | Servo assembly 1-%d/Servo 3-1' % (i, i) for i in range(1, 7)])
    md = v.bang_do_dac([ct])
    assert '6 servo ứng với 6 khớp' in md
    for i in range(1, 7):
        assert 'khớp %d' % i in md or 'khop %d' % i in md


@pytest.mark.skipif(not os.path.exists(os.path.join(os.getcwd(), v.JSON_VAO)),
                    reason='chua chay stage 1 (doc_kit.py)')
def test_json_that_du_6_servo_va_du_oc_vit():
    """File STEP moi phai co DU 6 servo va co oc/tan/long den - ban cu thieu."""
    with open(os.path.join(os.getcwd(), v.JSON_VAO)) as f:
        ds = json.load(f)['chi_tiet']
    theo_ten = {c['ten']: c for c in ds}
    assert theo_ten['Servo 3']['so_luong'] == 6, theo_ten['Servo 3']['so_luong']
    assert theo_ten['Servo 3']['so_mon_trong_cum'] == 9   # 1 servo = 9 solid dinh lien
    for ten in ('hex nut style 1_am', 'pan cross head_am', 'flat washer regular_am'):
        assert theo_ten[ten]['so_luong'] >= 3, ten
    assert sum(c['so_luong'] for c in ds if c['ten'] != '0. TOAN BO CANH TAY (cum lap rap)') == 198


@pytest.mark.skipif(not os.path.exists(os.path.join(os.getcwd(), v.JSON_VAO)),
                    reason='chua chay stage 1 (doc_kit.py)')
def test_json_that_khoang_cach_tam_lo_hop_ly():
    """K.cach tam lo phai < duong cheo chi tiet (bat loi chieu nham truc)."""
    import math
    with open(os.path.join(os.getcwd(), v.JSON_VAO)) as f:
        ds = json.load(f)['chi_tiet']
    co_kc = 0
    for ct in ds:
        cheo = math.dist((0, 0, 0), ct['kich_thuoc'])
        for dk, v_ in (ct.get('kc_lo') or {}).items():
            co_kc += 1
            for x in v_:
                assert 0.5 <= x <= cheo + 0.01, (ct['ten'], dk, x, cheo)
    assert co_kc >= 10, co_kc


def test_dong_thong_tin_dung_ky_hieu_duong_kinh():
    d = dict(v.dong_thong_tin(ct_mau()))
    assert 'Ø' in d['Duong kinh lo tron (Ø)']
    assert 'Ø' in d['Khoang cach tam lo (tam den tam)']


def test_khoi_chan_du_cho_dong_dai_nhat():
    """Chi tiet nhieu thong tin nhat (servo: 6 lo + 3 co k.cach + la cum + lap 6 cho)
    van phai lot trong CAO_CHAN - truoc day bi cat mat dong cuoi."""
    ct = ct_mau(ten='Servo 3', so_luong=6, so_mon_trong_cum=9,
                lo=[[19, 1], [15.84, 1], [13.5, 1], [10, 1], [6, 12], [4.4, 2], [4, 2], [3.3, 2]],
                kc_lo={'4.4': [10, 48, 49.03], '4.0': [16, 36, 39.4], '3.3': [16, 36, 39.4]},
                dung_o=['khop %d | Servo assembly 1-%d/Servo 3-1' % (i, i) for i in range(1, 7)])
    n = len(v.dong_thong_tin(ct))
    cao = v.CHAN_DAU + n * v.CHAN_DONG
    assert cao <= v.CAO_CHAN - 16, (n, cao, v.CAO_CHAN)


def test_json_that_moi_chi_tiet_deu_lot_khoi_chan():
    import json as _j
    duong = os.path.join(os.getcwd(), v.JSON_VAO)
    if not os.path.exists(duong):
        pytest.skip('chua chay stage 1')
    for ct in _j.load(open(duong))['chi_tiet']:
        cao = v.CHAN_DAU + len(v.dong_thong_tin(ct)) * v.CHAN_DONG
        assert cao <= v.CAO_CHAN - 16, (ct['ten'], cao)
