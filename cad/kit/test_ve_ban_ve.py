"""
Test stage 2 (ve_ban_ve.py) - thuan Pillow, KHONG can FreeCAD.
Chay tu goc repo:  canhtay/venv/bin/python -m pytest cad/kit/test_ve_ban_ve.py -v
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
    assert len(ds) == 17, len(ds)          # 16 loai chi tiet + 1 muc cum lap rap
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
    assert c['so_mon_trong_cum'] == 47, c['so_mon_trong_cum']
    assert c['lo'] == []                                    # khong dem lo cho ca cum
    assert c['kich_thuoc'] == pytest.approx([297.79, 260.60, 147.07], abs=0.05)
