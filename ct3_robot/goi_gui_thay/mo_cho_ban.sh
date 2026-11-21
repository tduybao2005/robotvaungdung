# Chay tren MAY ROBOT (may nay). SOURCE ngay truoc 'ros2 launch' trong terminal chay Gazebo:
#
#   export ROS_DOMAIN_ID=2 GZ_PARTITION=canhtay_nhom7
#   source /opt/ros/jazzy/setup.bash && source <workspace>/install/setup.bash
#   source /home/ncd/learnspaces/robot/ket_noi_tu_xa/mo_cho_ban.sh
#   ros2 launch ...
#
# Vi sao: Tailscale khong chuyen multicast, nen may ban o xa khong tu thay may nay (cung LAN thi
# thay nho multicast). Script doc IP moi may trong tailnet (tailscale status) va bao Fast DDS cua
# cac node sap chay GUI THANG ban tin discovery toi cac IP do (moi 3 giay). Ban be chi can vao
# tailnet + 'export ROS_DOMAIN_ID=...' la 'ros2 topic list' thay, KHONG cai/sua gi tren may ban.
#
# LAN khong doi: danh sach van giu multicast 239.255.0.1 nhu mac dinh Fast DDS. Khong co Tailscale
# hoac tailnet khong co may nao -> script khong dat gi, node chay y nhu cu.
# Danh sach doc LUC KHOI DONG: co ban MOI vao tailnet -> Ctrl+C terminal Gazebo roi chay lai.
# Them IP ngoai tailnet (vd may khac subnet ma van toi duoc): export CANHTAY_THEM_PEER="ip1 ip2".
# Chi dat bien trong terminal nay, khong sua .bashrc.

_mcb_domain=${ROS_DOMAIN_ID:-0}
_mcb_py='import json, sys
try:
    d = json.load(sys.stdin)
except Exception:
    sys.exit(0)
for p in (d.get("Peer") or {}).values():
    for ip in p.get("TailscaleIPs") or []:
        if ":" not in ip:
            print(ip)'
_mcb_ip=$(
    if command -v tailscale >/dev/null; then tailscale status --json 2>/dev/null | python3 -c "$_mcb_py"; fi
    for _mcb_x in ${CANHTAY_THEM_PEER:-}; do echo "$_mcb_x"; done
)
_mcb_ip=$(echo "$_mcb_ip" | sort -u | tr '\n' ' ')

if [ -z "${_mcb_ip// /}" ]; then
    echo "[mo_cho_ban] khong thay may nao trong tailnet -> giu nguyen mac dinh (chi LAN)"
else
    # Cong RTPS mac dinh: multicast discovery 7400 + 250*domain; unicast discovery cua participant
    # thu p tren may kia 7410 + 250*domain + 2*p. Mac dinh Fast DDS chi go p = 0..3; o day go
    # p = 0..9 de ban chay nhieu node / rviz cung domain van duoc thay.
    _mcb_mc=$((7400 + 250 * _mcb_domain))
    _mcb_uc=$((7410 + 250 * _mcb_domain))
    _mcb_file="${TMPDIR:-/tmp}/mo_cho_ban_$(id -u)_d${_mcb_domain}.xml"
    {
        echo '<?xml version="1.0" encoding="UTF-8"?>'
        echo '<!-- sinh boi ket_noi_tu_xa/mo_cho_ban.sh - dung sua tay -->'
        echo '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">'
        echo '  <participant profile_name="mo_cho_ban" is_default_profile="true">'
        echo '    <rtps><builtin><initialPeersList>'
        echo "      <locator><udpv4><address>239.255.0.1</address><port>$_mcb_mc</port></udpv4></locator>"
        for _mcb_x in $_mcb_ip; do
            for _mcb_p in 0 1 2 3 4 5 6 7 8 9; do
                echo "      <locator><udpv4><address>$_mcb_x</address><port>$((_mcb_uc + 2 * _mcb_p))</port></udpv4></locator>"
            done
        done
        echo '    </initialPeersList></builtin></rtps>'
        echo '  </participant>'
        echo '</profiles>'
    } > "$_mcb_file"
    # may robot dung Fast DDS mac dinh; bo cau hinh khac (neu co) de file tren co tac dung
    unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
    export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
    export FASTRTPS_DEFAULT_PROFILES_FILE="$_mcb_file"
    echo "[mo_cho_ban] ROS_DOMAIN_ID=$_mcb_domain: gui discovery toi ${_mcb_ip}(+ LAN multicast nhu cu)"
fi
unset _mcb_domain _mcb_py _mcb_ip _mcb_mc _mcb_uc _mcb_file _mcb_x _mcb_p
