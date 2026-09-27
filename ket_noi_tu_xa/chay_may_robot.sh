#!/usr/bin/env bash
# Bat/tat 2 canh tay tren Gazebo de ban be noi vao tu xa (qua Tailscale) hoac cung LAN.
#
#   ./chay_may_robot.sh bat              # chay nen, khong cua so 3D (mac dinh)
#   ./chay_may_robot.sh bat co_cua_so    # co cua so Gazebo de minh xem
#   ./chay_may_robot.sh mo_terminal      # mo 2 cua so terminal that + Gazebo co cua so (Ctrl+C de tat)
#   ./chay_may_robot.sh trang_thai       # con song khong + dem topic moi canh tay
#   ./chay_may_robot.sh tat
#
# ID mac dinh: canhtay_moi = 1, canhtay_nhom7 = 2 (doi bang ID_MOI=.. ID_NHOM7=.. truoc lenh).
# Moi canh tay 1 ROS_DOMAIN_ID + 1 GZ_PARTITION rieng: thieu GZ_PARTITION thi 2 Gazebo cung may
# tha nham robot sang the gioi cua nhau (da gap 27/09/2026).
# May nay giu RMW mac dinh (Fast DDS) + SUBNET: ban cung LAN thay qua multicast; ban o xa thay nho
# mo_cho_ban.sh (node tu gui discovery toi moi IP trong tailnet) - ban chi can export ROS_DOMAIN_ID.
# Co ban MOI vao tailnet -> 'tat' roi 'bat' lai (danh sach IP doc luc khoi dong).
set -u

GOC=/home/ncd/learnspaces/robot
THU_MUC=${THU_MUC:-/tmp/canhtay_may_robot}
ID_MOI=${ID_MOI:-1}
ID_NHOM7=${ID_NHOM7:-2}
MO_CHO_BAN="$GOC/ket_noi_tu_xa/mo_cho_ban.sh"   # gui discovery thang toi moi may trong tailnet
mkdir -p "$THU_MUC"

# ten | ROS_DOMAIN_ID | workspace da colcon build | lenh launch (khong co headless)
danh_sach() {
    echo "canhtay_moi|$ID_MOI|$GOC/ros2_ws|ros2 launch canhtay_kit gazebo.launch.py bang:=false"
    echo "canhtay_nhom7|$ID_NHOM7|$GOC/canhtay_nhom7/ros2|ros2 launch canhtay_nhom7 gazebo.launch.py"
}

con_song() {   # $1 = file pid (= pgid vi setsid)
    [ -f "$1" ] && kill -0 "$(cat "$1")" 2>/dev/null
}

bat() {
    local headless=true
    [ "${1:-}" = "co_cua_so" ] && headless=false
    while IFS='|' read -r ten id ws lenh; do
        local pidf="$THU_MUC/$ten.pid"
        if con_song "$pidf"; then
            echo "$ten: DANG CHAY roi (pgid $(cat "$pidf")) - bo qua"
            continue
        fi
        local goi_file
        goi_file=$(awk '{print $3, $4}' <<< "$lenh")          # vd "canhtay_kit gazebo.launch.py"
        if pgrep -f "^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch $goi_file" >/dev/null; then
            echo "$ten: CANH BAO - co terminal khac dang chay '${lenh}'; neu cung ID $id thi 2 ban se tranh nhau, tat terminal kia truoc"
        fi
        # setsid: moi canh tay 1 nhom tien trinh rieng -> 'tat' giet dung nhom do, khong dung Gazebo khac
        env -u ROS_LOCALHOST_ONLY -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u ROS_STATIC_PEERS \
            ROS_DOMAIN_ID="$id" GZ_PARTITION="${ten}_${id}" ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
            setsid bash -c "source /opt/ros/jazzy/setup.bash && source '$ws/install/setup.bash' && source '$MO_CHO_BAN' && exec $lenh headless:=$headless" \
            > "$THU_MUC/$ten.log" 2>&1 < /dev/null &
        echo $! > "$pidf"
        echo "$ten: da bat - ROS_DOMAIN_ID=$id, GZ_PARTITION=${ten}_${id}, log $THU_MUC/$ten.log"
    done < <(danh_sach)
    echo "Doi ~15 giay cho controller len, roi: $0 trang_thai"
}

mo_terminal() {
    # 2 cua so gnome-terminal that, Gazebo CO cua so 3D; Ctrl+C trong cua so nao tat canh tay do.
    while IFS='|' read -r ten id ws lenh; do
        if con_song "$THU_MUC/$ten.pid"; then
            echo "$ten: dang chay NEN bang '$0 bat' - tat truoc ('$0 tat') roi mo terminal"
            continue
        fi
        local goi_file
        goi_file=$(awk '{print $3, $4}' <<< "$lenh")
        if pgrep -f "^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch $goi_file" >/dev/null; then
            echo "$ten: CANH BAO - dang co terminal khac chay '$goi_file'; neu cung ID $id thi 2 ban se tranh nhau"
        fi
        local trong="printf '\\033]0;%s\\007' '$ten - ROS_DOMAIN_ID=$id'
unset ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_STATIC_PEERS
export ROS_DOMAIN_ID=$id GZ_PARTITION=${ten}_${id} ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
source /opt/ros/jazzy/setup.bash && source '$ws/install/setup.bash' && source '$MO_CHO_BAN'
echo '== $ten | ROS_DOMAIN_ID=$id | GZ_PARTITION=${ten}_${id} | Ctrl+C de tat =='
$lenh headless:=false
echo; echo 'Gazebo da dung. Terminal nay van giu ROS_DOMAIN_ID=$id, dong cua so khi xong.'
exec bash"
        gnome-terminal --window -- bash -c "$trong"
        echo "$ten: da mo cua so terminal (ROS_DOMAIN_ID=$id, GZ_PARTITION=${ten}_${id})"
    done < <(danh_sach)
}

tat() {
    while IFS='|' read -r ten id ws lenh; do
        local pidf="$THU_MUC/$ten.pid"
        if ! con_song "$pidf"; then
            echo "$ten: khong chay"
            rm -f "$pidf"
            continue
        fi
        local g
        g=$(cat "$pidf")
        kill -INT -- "-$g" 2>/dev/null
        for _ in $(seq 1 20); do
            pgrep -g "$g" >/dev/null || break
            sleep 0.5
        done
        pgrep -g "$g" >/dev/null && kill -KILL -- "-$g" 2>/dev/null
        rm -f "$pidf"
        echo "$ten: da tat (pgid $g)"
    done < <(danh_sach)
}

trang_thai() {
    while IFS='|' read -r ten id ws lenh; do
        local pidf="$THU_MUC/$ten.pid"
        if ! con_song "$pidf"; then
            echo "$ten (ID $id): KHONG chay"
            continue
        fi
        local topic
        topic=$(env -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI ROS_DOMAIN_ID="$id" ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
            bash -c "source /opt/ros/jazzy/setup.bash && timeout 15 ros2 topic list --no-daemon --spin-time 3 2>/dev/null")
        local du=0
        for t in /arm_controller/joint_trajectory /joint_states /tcp_pose; do
            grep -qx "$t" <<< "$topic" && du=$((du + 1))
        done
        echo "$ten (ID $id): dang chay (pgid $(cat "$pidf")), thay $du/3 topic chinh"
    done < <(danh_sach)
    echo "May trong tailnet (luc bat da gui discovery toi cac may nay):"
    tailscale status 2>/dev/null | awk '{print "  " $1, $2, $5, $6}' 
}

case "${1:-}" in
    bat) bat "${2:-}" ;;
    mo_terminal) mo_terminal ;;
    tat) tat ;;
    trang_thai) trang_thai ;;
    *) sed -n '2,9p' "$0"; exit 1 ;;
esac
