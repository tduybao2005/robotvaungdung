"""kiem_gazebo_tdbao.py: cham mau /tcp_pose so voi PHUONG TRINH vien chu, ke ca (e) cat goc nhon - khong can Gazebo."""
import numpy as np
import pytest

import dong_hoc_nguoc as dh
import kiem_gazebo_tdbao as kg


def _mau_dung_vien():
    """Mau 'hoan hao': diem tren vien chu cach 0.05 mm (ca dinh goc), z = 0, them 1 mau nhac but z = 15."""
    vien = np.vstack(dh.net_chu(buoc=0.05))
    return np.vstack([np.column_stack([vien, np.zeros(len(vien))]), [[*vien[0], 15.0]]])


def test_so_sanh_mau_dung_vien_chu():
    kq = kg.so_sanh(_mau_dung_vien())
    assert kq['a'] < 0.11 and kq['b'] < 0.03 and kq['c'] == 1.0 and kq['d'] == 15.0   # a: vien lay mau 0.2 mm
    assert kq['e'] < 1e-9 and kq['e_tb'] < 1e-9


def test_so_sanh_bat_duoc_cat_goc():
    mau = _mau_dung_vien()
    dinh = dh.dinh_goc_nhon(dh.manh_chu())
    xa_goc = np.min(np.linalg.norm(mau[:, None, :2] - dinh[None], axis=2), axis=1) > 0.3
    kq = kg.so_sanh(mau[xa_goc | (mau[:, 2] > 1.0)])            # bo mau trong 0.3 mm quanh moi dinh goc
    assert 0.3 < kq['e'] < 0.36 and 0.3 < kq['e_tb'] < 0.36


def test_main_tu_file_khong_can_ros_va_khong_ghi_de(tmp_path, monkeypatch, capsys):
    f = tmp_path / 'mau.npy'
    np.save(f, _mau_dung_vien())
    monkeypatch.setattr(kg, 'ghi', lambda het_gio: pytest.fail('--tu-file khong duoc nghe ROS'))
    monkeypatch.setattr(kg, 've_anh', lambda mau, duong: pytest.fail('--tu-file khong duoc ve de anh'))
    monkeypatch.setattr(kg.np, 'save', lambda *a, **k: pytest.fail('--tu-file khong duoc ghi de npy'))
    assert kg.main(['--tu-file', str(f)]) == 0
    ra = capsys.readouterr().out
    assert '(e) dinh goc nhon xa mau nhat     0.000 mm' in ra and 'KET QUA: DAT' in ra
