"""tao_ban_truong.py: khoi chan GPIO cua ban truong dung cho xe1 (rospi) va xe7 (rospi2); gap nguon la thi dung, khong
sinh ra ban sai. Exec khoi chan voi PWMLED gia."""
import importlib.util
import os
import socket

import pytest

GOC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..')


def _nap():
    spec = importlib.util.spec_from_file_location('tao_ban_truong', os.path.join(GOC, 'tao_ban_truong.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _chan(monkeypatch, hostname):
    """[(chan in1_a, in1_b), ..., (in4_a, in4_b)] khi chay tren may `hostname`."""
    t = _nap()
    monkeypatch.setattr(socket, 'gethostname', lambda: hostname)
    g = {'PWMLED': lambda pin: pin}
    exec(t.doi_chan('import time\n\n' + t.KHOI_CU), g)
    return [(g['in%d_a' % i], g['in%d_b' % i]) for i in range(1, 5)]


def test_chan_xe1(monkeypatch):
    assert _chan(monkeypatch, 'rospi') == [(27, 17), (6, 5), (23, 24), (16, 26)]


def test_chan_xe7(monkeypatch):
    assert _chan(monkeypatch, 'rospi2') == [(17, 27), (6, 5), (24, 23), (16, 26)]


def test_doi_chan_sai_nguon_thi_loi():
    t = _nap()
    tot = 'import time\n\n' + t.KHOI_CU
    t.doi_chan(tot)
    for sai in (tot.replace('PWMLED(13)', 'PWMLED(14)'),            # khoi cu bi sua tay
                t.doi_chan(tot),                                    # da doi roi: khong doi chong len
                tot.replace('import time\n', ''),                   # thieu cho them import socket
                ''):
        with pytest.raises(ValueError):
            t.doi_chan(sai)


def test_khong_chep_mat_khau():
    # a.md = dang nhap Pi; .claude/logs = lich su lenh, co dong SSHPASS
    assert {'/a.md', '/.claude'} <= set(_nap().BO_QUA)
