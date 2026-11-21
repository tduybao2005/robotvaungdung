"""dong_bo_pi.py: tu choi chep nham Pi (nha va xe1 cung ten rospi nhung khac chan GPIO), noi dung ~/chay_xe.sh, khai
hotspot phia Pi (netplan, ~/vao_hotspot.sh)."""
import importlib.util
import os
import subprocess
import types

import pytest
import yaml

GOC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..')


def _nap():
    spec = importlib.util.spec_from_file_location('dong_bo_pi', os.path.join(GOC, 'dong_bo_pi.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _bashrc(domain):
    return 'source /opt/ros/jazzy/setup.bash\n# export ROS_DOMAIN_ID=1\nexport ROS_DOMAIN_ID=%s\n' % domain


def test_tu_choi_sai_may(monkeypatch):
    d = _nap()
    monkeypatch.setattr(d, 'CHO_PHEP', tuple(d.XE))         # kiem hostname / domain, moi project deu chay duoc test nay
    assert d.kiem_dich('xe1', 'rospi', _bashrc(6))          # cung ten rospi: chi domain phan biet Pi nha va xe1
    assert d.kiem_dich('nha', 'rospi', _bashrc(58))
    assert d.kiem_dich('xe7', 'rospi', _bashrc(60))
    assert d.kiem_dich('nha', 'rospi2', _bashrc(6))
    assert d.kiem_dich('nha', 'rospi', 'source /opt/ros/jazzy/setup.bash\n')            # khong khai domain
    assert d.kiem_dich('nha', 'rospi', '# export ROS_DOMAIN_ID=6\n')                    # chi co dong comment
    assert d.kiem_dich('khong_co', 'rospi', _bashrc(6))
    monkeypatch.setattr(d, 'CHO_PHEP', ('nha',))
    assert 'xe1' in d.kiem_dich('xe1', 'rospi', _bashrc(58))    # dung may ma xe ngoai CHO_PHEP: project nay sai chan
    monkeypatch.setattr(d, 'CHO_PHEP', ('xe1', 'xe7'))
    assert d.kiem_dich('nha', 'rospi', _bashrc(6))


def test_dung_may_thi_qua(monkeypatch):
    d = _nap()
    monkeypatch.setattr(d, 'CHO_PHEP', tuple(d.XE))
    assert d.kiem_dich('nha', 'rospi\n', _bashrc(6)) is None
    assert d.kiem_dich('xe1', 'rospi', _bashrc(58)) is None
    assert d.kiem_dich('xe7', 'rospi2', _bashrc(60)) is None
    assert d.kiem_dich('nha', 'rospi', 'export ROS_DOMAIN_ID=58\nexport ROS_DOMAIN_ID=6\n') is None    # dong cuoi thang
    for xe in d.CHO_PHEP:
        assert xe in d.XE


def test_script_chay_dung_launch_moi():
    # 07/11/2026: MOT launch chay_xe.launch.py (lidar goc_bo_sau_do:=0 + motor het_han:=0.5), log ~/chay_xe.log
    s = _nap().script_chay(58)
    assert 'export ROS_DOMAIN_ID=58' in s
    assert 'setsid nohup ros2 launch xe_that chay_xe.launch.py > ~/chay_xe.log' in s
    assert '[c]hay_xe.launch.py' in s and '[n]ut_xe_that' in s
    assert '[l]idar.launch.py' in s and '[x]e_that.launch.py' in s       # tat ca kieu cu con chay
    bat = [d for d in s.splitlines() if 'ros2 launch' in d and not d.lstrip().startswith('#')]
    assert len(bat) == 1
    # moi lenh pkill tu tranh giet chinh no va gui SIGINT de nut_xe_that kip ha chan
    for dong in s.splitlines():
        if 'pkill' in dong and not dong.lstrip().startswith('#'):
            assert 'pkill -INT -f "[' in dong
    assert 'tat' in s


def test_unit_tat_tiet_kiem():
    import configparser
    u = _nap().unit_tat_tiet_kiem()
    c = configparser.ConfigParser()
    c.optionxform = str
    c.read_string(u)
    assert c['Unit']['BindsTo'] == 'sys-subsystem-net-devices-wlan0.device'
    # Pi bat Wi-Fi bang netplan + wpa_supplicant: tat sau khi wpa len, khong thi wpa bat lai (rospi2 07/11/2026)
    assert c['Unit']['After'].split() == ['sys-subsystem-net-devices-wlan0.device', 'netplan-wpa-wlan0.service']
    assert c['Service']['Type'] == 'oneshot' and c['Service']['RemainAfterExit'] == 'yes'
    assert c['Service']['ExecStart'] == '/usr/sbin/iw dev wlan0 set power_save off'
    assert c['Install']['WantedBy'] == 'multi-user.target'
    assert _nap().UNIT_WIFI == 'wifi-khong-tiet-kiem.service'


def test_co_tat_tiet_kiem_wifi_thieu_iw_thi_dung(monkeypatch):
    m = _nap()
    lenh = []
    pi = types.SimpleNamespace(chay=lambda l, doc=False, **k: lenh.append(l) or ('' if doc else None),
                               chay_tty=lambda l: lenh.append(l))
    with pytest.raises(SystemExit) as e:
        m.kiem_co_iw(pi)
    assert 'sudo apt install iw' in str(e.value)
    pi.chay = lambda l, doc=False, **k: lenh.append(l) or ('/usr/sbin/iw\n' if doc else None)
    m.kiem_co_iw(pi)
    lenh.clear()
    m.tat_tiet_kiem_wifi(pi)
    assert any('systemctl enable --now wifi-khong-tiet-kiem.service' in l and 'get power_save' in l for l in lenh)


def test_netplan_chi_them_hotspot():
    mk = 'ma "kho": #1'
    d = yaml.safe_load(_nap().netplan_hotspot('xe_lab', mk))
    assert d['network']['version'] == 2 and list(d['network']['wifis']) == ['wlan0']
    wlan0 = d['network']['wifis']['wlan0']
    assert wlan0['dhcp4'] is True
    assert wlan0['access-points'] == {'xe_lab': {'password': mk}}       # khong dung toi Wi-Fi cu


def _gia(tmp_path, ten, noi_dung):
    f = tmp_path / ten
    f.write_text('#!/bin/bash\n' + noi_dung)
    f.chmod(0o755)


def _chay_vao_hotspot(tmp_path, co_trong_quet):
    """Chay script voi wpa_cli gia (tmp_path dung truoc PATH), khong cham Wi-Fi that -> (ma thoat, cac lenh wpa_cli)."""
    nhat_ky = tmp_path / 'lenh.txt'
    _gia(tmp_path, 'sleep', 'exit 0\n')
    quet = ('aa:bb\t5180\t-45\t[WPA2-PSK-CCMP][ESS]\txe_lab\n' if co_trong_quet else
            'cc:dd\t2412\t-70\t[ESS]\tmang_khac\n')
    _gia(tmp_path, 'wpa_cli', '''echo "$*" >> %s
case "$3" in
list_networks) printf 'network id / ssid / bssid / flags\\n0\\tmang_cu\\tany\\t[CURRENT]\\n1\\txe_lab\\tany\\t\\n' ;;
scan_results) printf 'bssid / frequency / signal level / flags / ssid\\n%s' ;;
esac
''' % (nhat_ky, quet.replace('\t', '\\t').replace('\n', '\\n')))
    f = tmp_path / 'vao_hotspot.sh'
    f.write_text(_nap().script_vao_hotspot('xe_lab'))
    ra = subprocess.run(['bash', str(f)], env=dict(os.environ, PATH='%s:%s' % (tmp_path, os.environ['PATH'])),
                        stdout=subprocess.PIPE, check=False)
    return ra.returncode, nhat_ky.read_text().splitlines()


def test_script_vao_hotspot(tmp_path):
    s = _nap().script_vao_hotspot('xe_lab')
    assert 'select_network' in s and 'save_config' not in s             # chi doi trong RAM: khoi dong lai la ve nhu cu
    assert 'setsid' in s
    ma, lenh = _chay_vao_hotspot(tmp_path, True)
    assert ma == 0 and lenh[-1] == '-i wlan0 select_network 1'          # dung id cua xe_lab, khong phai mang cu


def test_khong_thay_hotspot_thi_giu_mang_cu(tmp_path):
    ma, lenh = _chay_vao_hotspot(tmp_path, False)
    assert ma != 0 and not any('select_network' in x for x in lenh)
    assert sum('scan_results' in x for x in lenh) == 60                 # moi 5 s, toi da 5 phut


def test_ssh_khong_thu_het_khoa_trong_agent():
    # Pi cho 6 lan xac thuc: 5 khoa agent thu truoc thi go sai mat khau 1 lan la bi ngat
    assert 'PreferredAuthentications=password,publickey' in _nap().Pi('rospi.local', 'rospi.local').tuy_chon


def test_ssh_that_bai_thi_bao_ro(monkeypatch):
    m = _nap()
    monkeypatch.setattr(m.subprocess, 'run', lambda *a, **k: types.SimpleNamespace(returncode=255))
    with pytest.raises(SystemExit) as e:
        m.Pi('rospi.local', 'rospi.local').mo()
    assert 'pi@rospi.local' in str(e.value)


def test_chep_len_pi_du_goi_cho_vrobot_launch():
    # 08/11/2026: phan cac ban chi chay launch tren Pi -> Pi tu dinh vi: can xe_mecanum (doi_xung, toa_do_xe,
    # tu_dinh_vi, cau_hinh, ban do) + rf2o
    m = _nap()
    assert m.GOI_PI == ('xe_that', 'xe_mecanum', 'rf2o_laser_odometry')
    ds = m.lenh_tar()
    assert [l[-1] for l in ds] == list(m.GOI_PI)
    for l in ds:
        goc = l[l.index('-C') + 1]
        assert os.path.isdir(os.path.join(goc, l[-1])), l
        assert '--exclude=xe_mecanum/test' in l and '--exclude=__pycache__' in l
    assert ds[2][ds[2].index('-C') + 1].endswith(os.path.join('ros2', 'ben_ngoai'))
