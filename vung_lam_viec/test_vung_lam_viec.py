"""Test vung_lam_viec. CHAY (ENV trong plan: source nhom7 roi ws_thu SAU CUNG):
    python3 -m pytest vung_lam_viec/test_vung_lam_viec.py -v
"""
import os

import numpy as np
import pytest

pytest.skip('ban cu con san - xem vung_lam_viec/tu_do/', allow_module_level=True)

import tinh_vung_lam_viec as tv  # noqa: E402

WS_THU = ('/tmp/claude-1000/-home-ncd-learnspaces-robot-canhtay-moi/'
          '17772b70-a529-47d9-b623-60fd38fa5f63/scratchpad/ws_thu/install')
KIT_MONG_DOI = os.environ.get('KIT_INSTALL', WS_THU)


@pytest.fixture(scope='module', params=['canhtay_kit', 'canhtay_nhom7'])
def canh_tay(request):
    cl, mh, share = tv.mo_canh_tay(request.param)
    return request.param, cl, mh, share


def test_kit_la_ban_user_dang_chay():
    """Vung lam viec phai tinh cho DUNG ban user chay o domain 78 (ws_thu), khong phai ros2_ws."""
    cl, _, share = tv.mo_canh_tay('canhtay_kit')
    assert share.startswith(KIT_MONG_DOI), 'canhtay_kit lay tu %s - source ws_thu SAU CUNG' % share
    assert cl.__file__.startswith(KIT_MONG_DOI), 'cong_lenh lay tu %s' % cl.__file__


def test_lo_khop_ham_goc(canh_tay):
    _, cl, mh, _ = canh_tay
    lh, lt, n_thap, sai_quyet, sai_can = tv.doi_chieu(cl, mh, n=100)
    assert lt <= 1e-9 and lh <= 1e-9 and sai_quyet == 0 and sai_can == 0
    assert n_thap > 0            # co tu the sat thot duoc tinh day du - khong thi phep so rong


def test_truc_khop_1_thang_dung_qua_goc(canh_tay):
    """ve_hinh chia o theo phuong vi quanh goc + chieu r-z: chi dung khi truc joint_1 = truc z qua goc."""
    _, cl, mh, _ = canh_tay
    link = next(l for l, j in mh.chuoi.items() if j['ten'] == 'joint_1')
    j = mh.chuoi[link]
    R, p = cl.khung(mh.chuoi, {})[j['cha']]
    truc = R @ cl.R_rpy(j['rpy']) @ (j['truc'] / np.linalg.norm(j['truc']))
    assert np.allclose(np.abs(truc), [0, 0, 1], atol=1e-9)
    assert np.allclose((p + R @ j['xyz'])[:2], 0, atol=1e-9)


def test_ws_thu_trung_ban_repo():
    """Ban ws_thu (he truc link xoay) phai giu nguyen dong hoc + vo loi so voi ban repo (domain 1)."""
    cl, mh, _ = tv.mo_canh_tay('canhtay_kit')
    mh_repo = tv.mo_hinh_tu_nguon(cl, tv.KIT_REPO, 'canhtay_kit')
    assert mh.gioi_han == mh_repo.gioi_han
    lt, lh = tv.so_ban_repo(cl, mh, mh_repo, n=100)
    assert lt <= 1e-6 and lh <= 1e-6, (lt, lh)


def test_van_tay_doi_khi_file_doi(tmp_path):
    """Phien Claude khac co the build lai ws_thu sau khi da tinh - van tay phai bat duoc."""
    for d in ('urdf', 'meshes', 'worlds'):
        (tmp_path / d).mkdir()
    (tmp_path / 'urdf' / 'canhtay.urdf.xacro').write_text('<robot/>')
    (tmp_path / 'meshes' / 'link_1.stl').write_bytes(b'\0' * 84)
    (tmp_path / 'worlds' / 'ban_ve.sdf').write_text('<sdf/>')
    cong = tmp_path / 'cong_lenh.py'
    cong.write_text('x = 1')
    a = tv.van_tay(str(tmp_path), str(cong))
    assert a == tv.van_tay(str(tmp_path), str(cong)) and len(a) == 12
    (tmp_path / 'meshes' / 'link_1.stl').write_bytes(b'\1' * 84)
    b = tv.van_tay(str(tmp_path), str(cong))
    cong.write_text('x = 2')
    assert len({a, b, tv.van_tay(str(tmp_path), str(cong))}) == 3


import csv  # noqa: E402
import json  # noqa: E402


def _du_lieu_gia(thu_muc):
    """du_lieu/ gia cho 2 canh tay (vanh khan quanh truc z) - test ve_hinh / viet_md khong can ROS."""
    rng = np.random.default_rng(1)
    for ten in ('canhtay_moi', 'canhtay_nhom7'):
        n = 4000
        phi = np.radians(rng.uniform(-80, 100, n))
        r = rng.uniform(60, 280, n)
        z = rng.uniform(-30, 300, n)
        tcp = np.stack([r * np.cos(phi), r * np.sin(phi), z], 1)
        q = np.stack([np.degrees(phi), rng.uniform(-20, 120, n), rng.uniform(-170, 0, n),
                      rng.uniform(-90, 90, n)], 1)
        np.savez_compressed(os.path.join(thu_muc, '%s_toan_bo.npz' % ten),
                            q_do=q.astype(np.float32), tcp_mm=tcp.astype(np.float32))
        with open(os.path.join(thu_muc, '%s_diem.csv' % ten), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['x_mm', 'y_mm', 'z_mm', 'joint_1_do', 'joint_2_do', 'joint_3_do',
                        'joint_4_do', 'cach_thot_mm', 'cach_gioi_han_khop_do'])
            for i in range(0, n, 4):
                w.writerow(['%.1f' % v for v in tcp[i]] + ['%.1f' % v for v in q[i]] + ['5.0', '3.0'])
        tt = {'canh_tay': ten, 'goi': 'canhtay_kit' if ten == 'canhtay_moi' else ten,
              'ROS_DOMAIN_ID': 1, 'share': '/gia/%s' % ten,
              'gioi_han_do': {'joint_%d' % k: [-90.0, 90.0] for k in range(1, 5)},
              'buoc_luoi_do': 5.0, 'so_tu_the_quet': 2 * n, 'so_tu_the_toi_duoc': n,
              'so_o_10mm': n // 4,
              'x_mm': [round(float(tcp[:, 0].min()), 1), round(float(tcp[:, 0].max()), 1)],
              'y_mm': [round(float(tcp[:, 1].min()), 1), round(float(tcp[:, 1].max()), 1)],
              'z_mm': [round(float(tcp[:, 2].min()), 1), round(float(tcp[:, 2].max()), 1)],
              'ban_kinh_ngang_mm': [60.0, 280.0],
              'doi_chieu_ham_goc': {'khoang_ho_lech_m': 0.0, 'tcp_lech_m': 0.0},
              'cong_lenh_py': '/gia/cong_lenh.py', 'van_tay': 'abc123def456', 'bien_san_mm': 2.0,
              'vat_can': [['mat', -0.0345], ['tru', -0.02522, 0.00075, 0.0, 0.13225]],
              'j4_tam_cad_do': [-60.0, 10.0] if ten == 'canhtay_nhom7' else None,
              'trung_ban_repo': {'tcp_lech_m': 1e-9, 'khoang_ho_lech_m': 2e-9, 'repo': '/gia/repo'}
              if ten == 'canhtay_moi' else None}
        with open(os.path.join(thu_muc, '%s_tom_tat.json' % ten), 'w') as f:
            json.dump(tt, f)


def test_o_phuong_vi_6_do_khong_thung():
    """Mot bo joint_2..4 co dinh, joint_1 buoc 5 do: o phuong vi 6 do khong duoc de lo o giua."""
    import ve_hinh as vh
    phi = np.radians(np.arange(-69.0, 101.0, 5.0) + 0.37)
    tcp = np.stack([297 * np.cos(phi), 297 * np.sin(phi), np.zeros_like(phi)], 1)
    _, _, M = vh.chiem_phuong_vi(tcp)
    cot = M[:, int(297 // vh.O_R)]
    co = np.where(cot)[0]
    assert len(co) > 20 and cot[co[0]:co[-1] + 1].all()


def test_ve_hinh_tao_png(tmp_path):
    import ve_hinh as vh
    _du_lieu_gia(str(tmp_path))
    ra = [vh.ve_canh_tay(t, str(tmp_path), str(tmp_path / 'hinh')) for t in vh.CANH_TAY]
    ra.append(vh.ve_so_sanh(str(tmp_path), str(tmp_path / 'hinh')))
    for f in ra:
        with open(f, 'rb') as fh:
            assert fh.read(8) == b'\x89PNG\r\n\x1a\n'
        assert os.path.getsize(f) > 10000
