#!/usr/bin/env bash
# Chay the gioi xe mecanum (robot1..3) tren MAY HOST de ban be noi vao tu xa (Tailscale) hoac cung LAN.
#
#   ./mobile_robot/chay_host.sh                         # co cua so Gazebo
#   ./mobile_robot/chay_host.sh headless:=true          # chi server
#   ID=75 ./mobile_robot/chay_host.sh headless:=true    # domain khac (vd de kiem thu)
#
# ROS_DOMAIN_ID mac dinh 5 (da dung: 1 canhtay_kit_v2, 2 canhtay_nhom7, 3/4 CT3, 12 nhom7_b).
# GZ_PARTITION rieng: 2 Gazebo tren cung may khong tha nham xe sang the gioi cua nhau.
# ket_noi_tu_xa/mo_cho_ban.sh bao Fast DDS gui discovery thang toi moi IP trong tailnet -> ban be chi
# can vao tailnet + export ROS_DOMAIN_ID=5. Danh sach IP doc LUC KHOI DONG: co ban moi vao tailnet
# thi Ctrl+C roi chay lai. Xem mobile_robot/huong_dan_ket_noi.md.
GOC=$(cd "$(dirname "$0")/.." && pwd)
ID=${ID:-5}
unset ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_STATIC_PEERS
export ROS_DOMAIN_ID=$ID GZ_PARTITION=xe_mecanum_$ID ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
source /opt/ros/jazzy/setup.bash || exit 9
source "$GOC/mobile_robot/ros2/install/setup.bash" || exit 9
source "$GOC/ket_noi_tu_xa/mo_cho_ban.sh"
echo "== xe_mecanum | ROS_DOMAIN_ID=$ROS_DOMAIN_ID | GZ_PARTITION=$GZ_PARTITION | Ctrl+C de tat =="
exec ros2 launch xe_mecanum gazebo.launch.py "$@"
