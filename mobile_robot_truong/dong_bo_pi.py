#!/usr/bin/env python3
"""Chep goi xe_that len Pi, build, ghi ~/chay_xe.sh. Sai may thi dung, chua ghi gi (Pi nha va xe1 cung ten rospi nhung
khac chan GPIO, chep nham la co the 2 chan IN cung len).

    ./dong_bo_pi.py <xe> [ip]               # xe: nha / xe1 / xe7; mDNS khong tim thay Pi thi dua them ip
    ./dong_bo_pi.py <xe> [ip] --hotspot     # them: khai Wi-Fi xe_lab tren Pi, ghi ~/vao_hotspot.sh
    ./dong_bo_pi.py <xe> [ip] --tat-tiet-kiem-wifi   # them: tat tiet kiem pin Wi-Fi cua Pi vinh vien (systemd)
"""
import argparse
import datetime
import getpass
import json
import os
import re
import subprocess
import sys

XE = {'nha': ('rospi.local', 'rospi', 6), 'xe1': ('rospi.local', 'rospi', 58), 'xe7': ('rospi2.local', 'rospi2', 60)}
CHO_PHEP = ('xe1', 'xe7')
GOC = os.path.dirname(os.path.realpath(__file__))
ROS2 = os.path.join(GOC, 'ros2')
SLLIDAR_TGZ = os.path.join(ROS2, 'ben_ngoai', 'sllidar_ros2.tgz')
SSID_HOTSPOT = 'xe_lab'
NETPLAN_HOTSPOT = '/etc/netplan/61-xe-lab.yaml'
UNIT_WIFI = 'wifi-khong-tiet-kiem.service'


def kiem_dich(xe, hostname, bashrc):
    """Thong bao loi neu may nay khong phai xe `xe` (hoac project nay khong danh cho xe do); dung thi None."""
    if xe not in CHO_PHEP:
        return 'project nay khong danh cho %s (chi %s): chan GPIO khac' % (xe, ', '.join(CHO_PHEP))
    _, ten, domain = XE[xe]
    if hostname.strip() != ten:
        return '%s phai la may %s, day la %s' % (xe, ten, hostname.strip())
    co = re.findall(r'^\s*export\s+ROS_DOMAIN_ID=(\d+)', bashrc, re.M)
    if not co:
        return '~/.bashrc chua khai ROS_DOMAIN_ID'
    if int(co[-1]) != domain:
        return '%s phai la domain %d, ~/.bashrc dang %s' % (xe, domain, co[-1])
    return None


def script_chay(domain):
    """Noi dung ~/chay_xe.sh: tat ban cu roi bat nen bang setsid, Wi-Fi rot ssh khong tat lidar. MOT launch
    chay_xe.launch.py (07/11/2026) = lidar goc_bo_sau_do:=0 + motor het_han:=0.5."""
    return '''#!/bin/bash
# ~/chay_xe.sh = bat lidar + motor nen (chay_xe.launch.py); ~/chay_xe.sh tat = tat ca hai. Log: ~/chay_xe.log
source /opt/ros/jazzy/setup.bash
source ~/xe_ws/install/setup.bash
export ROS_DOMAIN_ID=%d

# chi gui SIGINT cho launch: node nhan 2 lan SIGINT co the chua kip ha chan GPIO
pkill -INT -f "[c]hay_xe.launch.py"
pkill -INT -f "[v]robot.launch.py"
pkill -INT -f "[l]idar.launch.py"
pkill -INT -f "[x]e_that.launch.py"
for i in 1 2 3 4 5 6 7 8 9 10; do
    pgrep -f "[n]ut_xe_that|[s]llidar_node|[l]oc_lidar" > /dev/null || break
    sleep 0.5
done
# node chay tay, khong qua launch
pkill -INT -f "[n]ut_xe_that"
pkill -INT -f "[s]llidar_node"
pkill -INT -f "[l]oc_lidar"
sleep 1
[ "$1" = tat ] && exit 0

setsid nohup ros2 launch xe_that chay_xe.launch.py > ~/chay_xe.log 2>&1 < /dev/null &
echo "da bat lidar + motor, domain %d"
''' % (domain, domain)


def unit_tat_tiet_kiem():
    """systemd unit: moi lan wlan0 len (boot) thi tat tiet kiem pin Wi-Fi - tiet kiem pin lam goi ROS tre / don cuc.
    Pi dung netplan + wpa_supplicant (khong co NetworkManager) nen dung iw; chay SAU netplan-wpa-wlan0 (wpa bat wlan0
    len) - chay truoc thi co the bi bat lai (rospi2 07/11/2026)."""
    return '''[Unit]
Description=Tat tiet kiem pin Wi-Fi wlan0 (ROS qua Wi-Fi)
BindsTo=sys-subsystem-net-devices-wlan0.device
After=sys-subsystem-net-devices-wlan0.device netplan-wpa-wlan0.service

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/sbin/iw dev wlan0 set power_save off

[Install]
WantedBy=multi-user.target
'''


def netplan_hotspot(ssid, mat_khau):
    """File netplan chi them 1 Wi-Fi: netplan gop access-points voi cac file cu, Wi-Fi cu van con nguyen."""
    return ('network:\n  version: 2\n  wifis:\n    wlan0:\n      dhcp4: true\n      access-points:\n'
            '        %s:\n          password: %s\n' % (json.dumps(ssid), json.dumps(mat_khau)))


def script_vao_hotspot(ssid):
    """Noi dung ~/vao_hotspot.sh: cho hotspot xuat hien roi chuyen Wi-Fi sang do, chi trong RAM (khong save_config)."""
    return '''#!/bin/bash
# Chay nen truoc khi bat hotspot tren laptop:
#   sudo setsid ~/vao_hotspot.sh > /tmp/vao_hotspot.log 2>&1 < /dev/null &
# Quet moi 5 s, toi da 5 phut. Khoi dong lai Pi la ve Wi-Fi nhu cu.
SSID=%s
MANG=$(wpa_cli -i wlan0 list_networks | awk -F'\\t' -v s="$SSID" '$2 == s {print $1}')
if [ -z "$MANG" ]; then
    echo "netplan chua khai $SSID"
    exit 1
fi
for i in $(seq 60); do
    wpa_cli -i wlan0 scan > /dev/null
    sleep 5
    if wpa_cli -i wlan0 scan_results | awk -F'\\t' -v s="$SSID" '$5 == s {co = 1} END {exit !co}'; then
        wpa_cli -i wlan0 select_network "$MANG"
        echo "da chuyen sang $SSID"
        exit 0
    fi
done
echo "5 phut khong thay $SSID, giu mang cu"
exit 1
''' % ssid


class Pi:
    """ssh dung chung mot ket noi (ControlMaster): go mat khau 1 lan."""

    def __init__(self, dia_chi, ten_host):
        self.dich = 'pi@' + dia_chi
        # HostKeyAlias: vao bang ip van dung khoa da luu theo ten
        # mat khau truoc khoa: Pi chi cho 6 lan xac thuc, thu het khoa truoc thi go sai 1 lan la bi ngat
        self.tuy_chon = ['-o', 'ControlPath=/run/user/%d/pi-%%C' % os.getuid(), '-o', 'HostKeyAlias=' + ten_host,
                         '-o', 'PreferredAuthentications=password,publickey']

    def mo(self):
        # mo rieng truoc: ssh nen giu stderr, mo trong lenh co doc output thi subprocess cho toi khi ssh nen thoat
        ra = subprocess.run(['ssh', *self.tuy_chon, '-o', 'ControlPersist=900', '-fNM', self.dich], check=False)
        if ra.returncode:
            sys.exit('Khong SSH duoc vao %s: sai mat khau hoac sai mang, chua ghi gi. Chay lai.' % self.dich)

    def dong(self):
        subprocess.run(['ssh', *self.tuy_chon, '-O', 'exit', self.dich], stderr=subprocess.DEVNULL, check=False)

    def chay(self, lenh, doc=False, **k):
        ra = subprocess.run(['ssh', *self.tuy_chon, self.dich, lenh], check=True, text=True,
                            stdout=subprocess.PIPE if doc else None, **k)
        return ra.stdout if doc else None

    def chay_tty(self, lenh):
        """-t: sudo tren Pi hoi mat khau ngay tren terminal nay."""
        subprocess.run(['ssh', '-t', *self.tuy_chon, self.dich, lenh], check=True)

    def co(self, duong_dan):
        return self.chay('[ -e %s ] && echo co || echo thieu' % duong_dan, doc=True).strip() == 'co'


# goi chep len Pi (08/11/2026: them xe_mecanum + rf2o cho vrobot.launch.py - Pi tu dinh vi, laptop khong chay gi)
GOI_PI = ('xe_that', 'xe_mecanum', 'rf2o_laser_odometry')
BO_CHEP = ('--exclude=__pycache__', '--exclude=.pytest_cache', '--exclude=.git', '--exclude=xe_that/test',
           '--exclude=xe_mecanum/test', '--exclude=xe_mecanum/meshes')   # meshes chi de ve Gazebo / RViz


def lenh_tar():
    """Lenh tar (ra stdout) cho tung goi trong GOI_PI; rf2o (CO SAN) nam trong ros2/ben_ngoai."""
    return [['tar', 'czf', '-', '-C', os.path.join(ROS2, 'ben_ngoai') if g == 'rf2o_laser_odometry' else ROS2]
            + list(BO_CHEP) + [g] for g in GOI_PI]


def chep(pi, domain):
    thieu_lidar = not pi.co('~/xe_ws/src/sllidar_ros2')
    if thieu_lidar and not os.path.isfile(SLLIDAR_TGZ):
        sys.exit('Pi chua co sllidar_ros2 va laptop thieu %s' % SLLIDAR_TGZ)

    bak = '~/xe_that_bak_%s.tgz' % datetime.date.today().strftime('%Y%m%d')
    print('sao luu', bak)
    # mot ngay chep nhieu lan thi giu ban truoc lan dau
    pi.chay('mkdir -p ~/xe_ws/src && cd ~/xe_ws/src && { [ ! -d xe_that ] || [ -e %s ] || tar czf %s xe_that; }'
            % (bak, bak))

    for lenh in lenh_tar():
        print('day', lenh[-1])
        tar = subprocess.Popen(lenh, stdout=subprocess.PIPE)
        pi.chay('tar xzf - -C ~/xe_ws/src', stdin=tar.stdout)
        tar.stdout.close()
        if tar.wait():
            sys.exit('tar loi')

    goi = ' '.join(GOI_PI)
    if thieu_lidar:
        print('day sllidar_ros2')
        with open(SLLIDAR_TGZ, 'rb') as f:
            pi.chay('mkdir -p ~/lidar_src && tar xzf - -C ~/lidar_src && '
                    'ln -sfn ~/lidar_src/sllidar_ros2 ~/xe_ws/src/sllidar_ros2', stdin=f)
        goi += ' sllidar_ros2'

    print('build', goi)
    # Pi 2 GB khong swap: -j2 rf2o (Eigen) bi OOM kill cc1plus (xe7 08/11/2026) -> 1 tien trinh bien dich
    pi.chay('source /opt/ros/jazzy/setup.bash && cd ~/xe_ws && '
            'MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential --packages-select ' + goi)

    pi.chay('cat > ~/chay_xe.sh && chmod +x ~/chay_xe.sh', input=script_chay(domain))
    print('da ghi ~/chay_xe.sh')

    print(pi.chay(r"grep -E '^in[1-4]_[ab] = ' ~/xe_ws/src/xe_that/xe_that/nut_xe_that.py", doc=True))
    if 'dialout' not in pi.chay('id -nG', doc=True).split():
        print('CANH BAO: pi chua trong nhom dialout, node motor se chet (docs/xe_that.md muc 1)')
    if not pi.co('/dev/ttyUSB0'):
        print('CANH BAO: chua thay /dev/ttyUSB0, kiem cap lidar')


def khai_hotspot(pi, mat_khau):
    pi.chay('cat > ~/vao_hotspot.sh && chmod +x ~/vao_hotspot.sh', input=script_vao_hotspot(SSID_HOTSPOT))
    print('da ghi ~/vao_hotspot.sh')
    # mat khau di qua stdin vao file 600, khong hien tren dong lenh
    pi.chay('(umask 077; cat > ~/.xe_lab.yaml)', input=netplan_hotspot(SSID_HOTSPOT, mat_khau))
    f = NETPLAN_HOTSPOT
    pi.chay_tty('sudo install -m 600 -o root -g root ~/.xe_lab.yaml %s; kq=$?; rm -f ~/.xe_lab.yaml; '
                '[ $kq = 0 ] || exit 1; if ! sudo netplan generate; then sudo rm -f %s; exit 1; fi; '
                'sudo netplan apply' % (f, f))
    print('da khai %s trong %s' % (SSID_HOTSPOT, f))


def kiem_co_iw(pi):
    """Pi thieu lenh iw thi dung truoc khi ghi gi."""
    if not pi.chay('command -v iw || true', doc=True).strip():
        sys.exit('DUNG, chua ghi gi: Pi chua co iw. Tren Pi chay: sudo apt install iw')


def tat_tiet_kiem_wifi(pi):
    pi.chay('cat > ~/%s' % UNIT_WIFI, input=unit_tat_tiet_kiem())
    pi.chay_tty('sudo install -m 644 ~/{u} /etc/systemd/system/{u} && rm -f ~/{u} && sudo systemctl daemon-reload && '
                'sudo systemctl enable --now {u} && iw dev wlan0 get power_save'.format(u=UNIT_WIFI))
    print('da bat %s: khoi dong lai Pi van tat tiet kiem pin Wi-Fi' % UNIT_WIFI)


def main():
    p = argparse.ArgumentParser(description='Chep xe_that len Pi, build, ghi ~/chay_xe.sh')
    p.add_argument('xe', choices=sorted(XE))
    p.add_argument('ip', nargs='?', help='IP cua Pi khi khong dung duoc ten .local')
    p.add_argument('--hotspot', action='store_true', help='khai them Wi-Fi %s tren Pi' % SSID_HOTSPOT)
    p.add_argument('--tat-tiet-kiem-wifi', action='store_true',
                   help='tat tiet kiem pin Wi-Fi cua Pi vinh vien (systemd %s)' % UNIT_WIFI)
    a = p.parse_args()

    host, _, domain = XE[a.xe]
    pi = Pi(a.ip or host, host)
    pi.mo()
    try:
        hostname, _, bashrc = pi.chay('hostname && cat ~/.bashrc', doc=True).partition('\n')
        loi = kiem_dich(a.xe, hostname, bashrc)
        if loi:
            sys.exit('DUNG, chua ghi gi: ' + loi)
        mat_khau = None
        if a.hotspot:
            mat_khau = getpass.getpass('Mat khau hotspot %s (giong luc bat tren laptop): ' % SSID_HOTSPOT)
            if len(mat_khau) < 8:
                sys.exit('WPA2 can it nhat 8 ky tu')
        if a.tat_tiet_kiem_wifi:
            kiem_co_iw(pi)
        chep(pi, domain)
        if a.hotspot:
            khai_hotspot(pi, mat_khau)
        if a.tat_tiet_kiem_wifi:
            tat_tiet_kiem_wifi(pi)
    finally:
        pi.dong()


if __name__ == '__main__':
    main()
