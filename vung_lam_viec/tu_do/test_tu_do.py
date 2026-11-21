"""Vung lam viec TU DO (khong san) cua canhtay_kit_v2 + canhtay_nhom7, va viewer VTK."""
import importlib.util
import json
import math
import os
import sys

import numpy as np
import pytest

THU_MUC = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(THU_MUC))
sys.path.insert(0, THU_MUC)
import tinh  # noqa: E402

DL = os.path.join(THU_MUC, 'du_lieu')


def _xml(goi):
    try:
        return tinh.urdf_cua(goi)
    except Exception as e:                               # chua source workspace
        pytest.skip('chua source %s: %r' % (goi, e))


def _dh_goc():
    sp = importlib.util.spec_from_file_location(
        'dh_goc', os.path.join(REPO, 'canhtay_moi/ros2/canhtay_kit/canhtay_kit/dong_hoc.py'))
    m = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(m)
    return m


def _ngau_nhien(chuoi, n, hat):
    r = np.random.default_rng(hat)
    gh = {j['ten']: (j['lo'], j['hi']) for j in chuoi if j['loai'] == 'revolute' and j['hi'] > j['lo']}
    q = {t: r.uniform(*gh[t], n) for t in ('joint_1', 'joint_2', 'joint_3', 'joint_4')}
    q.update({'joint_5': np.zeros(n), 'joint_6': np.zeros(n)})
    return q


def test_fk_kit_v2_trung_bang_dh_do_cad():
    dh = _dh_goc()
    ch = tinh.doc_chuoi(_xml('canhtay_kit'))
    q = _ngau_nhien(ch, 500, 1)
    P = tinh.fk_tcp(ch, q)
    for i in range(500):
        qu = dh.tu_urdf(np.array([q['joint_%d' % k][i] for k in range(1, 7)]))
        assert np.linalg.norm(P[i] - dh.tcp(qu)) < 1e-5


def test_fk_nhom7_trung_khop_json():
    kj = json.load(open(os.path.join(REPO, 'canhtay_nhom7/ros2/canhtay_nhom7/config/khop.json')))
    ch = tinh.doc_chuoi(_xml('canhtay_nhom7'))
    q = _ngau_nhien(ch, 300, 2)
    P = tinh.fk_tcp(ch, q)
    for i in range(300):
        x = np.array(kj['tcp_mm']) / 1000.0
        for t in reversed(sorted(kj['truc_mm'])):
            v = np.array(kj['truc_mm'][t], float)
            p, a = v[:3] / 1000.0, v[3:] / np.linalg.norm(v[3:])
            g = q[t][i]
            K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            x = p + (np.eye(3) + math.sin(g) * K + (1 - math.cos(g)) * K @ K) @ (x - p)
        assert np.linalg.norm(P[i] - x) < 1e-4


@pytest.mark.parametrize('ten,goi,z_max_duoi', [('canhtay_kit_v2', 'canhtay_kit', -0.15),
                                                ('canhtay_nhom7', 'canhtay_nhom7', -0.10)])
def test_moi_tu_the_ngau_nhien_roi_vao_vung_va_co_z_am(ten, goi, z_max_duoi):
    f = os.path.join(DL, ten + '.npz')
    if not os.path.exists(f):
        pytest.skip('chua chay tinh.py')
    v = tinh.doc(f)
    ch = tinh.doc_chuoi(_xml(goi))
    P = tinh.fk_tcp(ch, _ngau_nhien(ch, 5000, 3))
    i = np.floor((P - v['goc']) / v['buoc']).astype(int)
    o = np.pad(v['o'], 1)                                   # cho phep lech 1 o (luong tu hoa)
    trung = np.zeros(len(P), bool)
    for d in np.ndindex(3, 3, 3):
        j = i + np.array(d)
        trung |= o[j[:, 0], j[:, 1], j[:, 2]]
    assert trung.mean() == 1.0, '%d tu the roi ngoai vung' % (~trung).sum()
    z = v['goc'][2] + (np.argwhere(v['o'])[:, 2] + 0.5) * v['buoc']
    assert z.min() < z_max_duoi                            # khong con san -> xuong duoi mat de


def test_vung_moi_chua_vung_cu_co_san():
    cu = os.path.join(REPO, 'vung_lam_viec/hinh/domain1_canhtay_moi_3d.npz')
    moi = os.path.join(DL, 'canhtay_kit_v2.npz')
    if not (os.path.exists(cu) and os.path.exists(moi)):
        pytest.skip('thieu du lieu')
    d = np.load(cu)
    hinh = tuple(int(x) for x in d['hinh'])
    o = np.unpackbits(d['o'])[:np.prod(hinh)].reshape(hinh).astype(bool)
    P = (d['goc'] + (np.argwhere(o) + 0.5) * float(d['buoc'])) / 1000.0     # npz cu tinh bang mm
    v = tinh.doc(moi)
    i = np.floor((P - v['goc']) / v['buoc']).astype(int) + 1
    om = np.pad(v['o'], 2)
    trung = np.zeros(len(P), bool)
    for dd in np.ndindex(3, 3, 3):
        j = i + np.array(dd)
        trung |= om[j[:, 0], j[:, 1], j[:, 2]]
    assert trung.mean() > 0.99


def test_xem_3d_thieu_du_lieu_bao_ro(tmp_path):
    import xem_3d
    with pytest.raises(SystemExit) as e:
        xem_3d.main(['--du-lieu', str(tmp_path)])
    assert 'tinh.py' in str(e.value)


def test_viewer_offscreen_muot():
    import xem_3d
    f = os.path.join(DL, 'canhtay_kit_v2.npz')
    if not os.path.exists(f):
        pytest.skip('chua chay tinh.py')
    ms, tam_giac = xem_3d.do_toc_do(tinh.doc(f), so_khung=30)
    assert tam_giac > 1000
    assert ms < 50.0, '%.1f ms/khung' % ms


def test_khong_man_hinh_bao_ro_khong_sap(tmp_path):
    """VTK ban apt can X ca khi ve offscreen: thieu DISPLAY thi phai bao cach sua, khong core dump."""
    import subprocess
    env = {k: v for k, v in os.environ.items() if k not in ('DISPLAY', 'WAYLAND_DISPLAY')}
    r = subprocess.run([sys.executable, os.path.join(THU_MUC, 'xem_3d.py'), '--luu', str(tmp_path)],
                       env=env, capture_output=True, text=True, timeout=120)
    assert r.returncode == 1, (r.returncode, r.stderr[-500:])
    assert 'DISPLAY' in r.stderr
