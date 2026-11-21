"""Test cho xoay_he_truc.py: va() phai DUNG khi nguon canhtay_moi doi (khong am tham bo qua)."""
import os

import pytest

THU_MUC = os.path.dirname(os.path.abspath(__file__))


def _va():
    # chi lay ham va(), KHONG chay main() (main xoa + sinh lai ca goi)
    src = open(os.path.join(THU_MUC, 'xoay_he_truc.py')).read()
    i = src.index('def va(')
    j = src.index('\ndef main():')
    ns = {}
    exec(src[i:j], ns)
    return ns['va']


def test_sinh_lai_dung_khi_nguon_doi(tmp_path):
    f = tmp_path / 'a.py'
    f.write_text('x = 1\n')
    with pytest.raises(AssertionError):
        _va()(str(f), 'y = 2\n', 'y = 3\n')
    assert f.read_text() == 'x = 1\n'


def test_va_thay_dung_1_cho(tmp_path):
    f = tmp_path / 'a.py'
    f.write_text('x = 1\ny = 2\n')
    _va()(str(f), 'y = 2\n', 'y = 3\n')
    assert f.read_text() == 'x = 1\ny = 3\n'


def test_va_tu_choi_doan_lap_lai(tmp_path):
    f = tmp_path / 'a.py'
    f.write_text('y = 2\ny = 2\n')
    with pytest.raises(AssertionError):
        _va()(str(f), 'y = 2\n', 'y = 3\n')
