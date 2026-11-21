"""hotspot_laptop.sh: chi kiem noi dung + cu phap, khong bat hotspot that (bat la laptop roi Wi-Fi dang dung)."""
import os
import re
import subprocess

FILE = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'hotspot_laptop.sh')


def _nhanh(s, ten):
    """Noi dung nhanh `ten)` cua case trong script."""
    return re.search(r'^%s\)\n(.*?)^\s*;;' % ten, s, re.M | re.S).group(1)


def test_hotspot_chan_internet():
    with open(FILE) as f:
        s = f.read()
    subprocess.run(['bash', '-n', FILE], check=True)
    for co in ('ipv4.method shared', 'wifi.band a', 'wifi.channel 36', 'wifi.band bg', 'wlp2s0', 'xe_lab'):
        assert co in s
    assert 'FORWARD -i $CARD -j REJECT' in s
    bat, tat = _nhanh(s, 'bat'), _nhanh(s, 'tat')
    assert bat.index('con up') < bat.index('\n    chan ')       # NM dung NAT xong moi chen rule len dau
    assert 'con down' in tat and 'bo_chan' in tat
    assert re.search(r'bo_chan\(\) \{.*?iptables -D FORWARD.*?\n\}', s, re.S)    # tat that su go rule
    assert 'cat' in _nhanh(s, 'ip') and 'dnsmasq' in s
