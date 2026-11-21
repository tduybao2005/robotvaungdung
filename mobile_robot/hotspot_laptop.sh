#!/usr/bin/env bash
# Hotspot xe_lab do laptop phat, may vao hotspot khong ra duoc internet 4G cua laptop.
#   ./hotspot_laptop.sh bat [2g]    mac dinh 5 GHz kenh 36; 2g neu Pi hoac may ban khong vao duoc
#   ./hotspot_laptop.sh ip          IP cac may dang vao (tim Pi o day)
#   ./hotspot_laptop.sh tat         tat hotspot, Wi-Fi laptop tu ve mang cu
# Bat xong laptop roi Wi-Fi dang dung: khai hotspot cho Pi TRUOC (dong_bo_pi.py --hotspot, ~/vao_hotspot.sh).
set -eu

TEN=xe_hotspot
SSID=xe_lab
CARD=wlp2s0
LEASE=/var/lib/NetworkManager/dnsmasq-$CARD.leases

chan() {
    sudo iptables -C FORWARD -i $CARD -j REJECT 2>/dev/null || sudo iptables -I FORWARD -i $CARD -j REJECT
}

bo_chan() {
    while sudo iptables -C FORWARD -i $CARD -j REJECT 2>/dev/null; do sudo iptables -D FORWARD -i $CARD -j REJECT; done
}

case "${1:-}" in
bat)
    if ! nmcli -t -f NAME con show | grep -qx "$TEN"; then
        read -rsp "Dat mat khau hotspot $SSID (it nhat 8 ky tu): " MAT_KHAU
        echo
        nmcli con add type wifi ifname $CARD con-name $TEN autoconnect no ssid $SSID wifi.mode ap \
            ipv4.method shared ipv6.method disabled wifi.band a wifi.channel 36 \
            wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
            wifi-sec.psk "$MAT_KHAU"
    fi
    if [ "${2:-}" = 2g ]; then
        nmcli con modify $TEN wifi.band bg wifi.channel 0       # 0 = NetworkManager tu chon kenh
    else
        nmcli con modify $TEN wifi.band a wifi.channel 36
    fi
    nmcli con up $TEN
    chan                                                        # may khach khong ra internet, van noi duoc Pi, laptop
    echo "da bat $SSID; xem IP: ./hotspot_laptop.sh ip"
    ;;
ip)
    sudo cat "$LEASE"                                           # het han, MAC, IP, ten may
    ;;
tat)
    bo_chan
    nmcli con down $TEN || true
    echo "da tat $SSID"
    ;;
*)
    sed -n 2,6p "$0"
    exit 1
    ;;
esac
