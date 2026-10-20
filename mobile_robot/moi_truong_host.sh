# MOI TRUONG chung cua MAY HOST - source (khong chay) tu chay_host.sh; terminal sinh xe dat CUNG ID de CHAC CHAN
# cung ROS_DOMAIN_ID va GZ_PARTITION (lech la quan_ly_xe sinh xe vao mot Gazebo khac / khong thay world).
# Dung duoc trong repo (mobile_robot/) va trong goi mobile_ws (dong_goi.sh: install/ nam canh script).
#   ID=75 ./chay_host.sh  ->  terminal sinh xe: export ROS_DOMAIN_ID=75 GZ_PARTITION=xe_mecanum_75
AQ=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [ -f "$AQ/install/setup.bash" ]; then
    INSTALL=$AQ/install; MOCHO=$AQ/mo_cho_ban.sh
else
    GOC=$(cd "$AQ/.." && pwd); INSTALL=$GOC/mobile_robot/ros2/install; MOCHO=$GOC/ket_noi_tu_xa/mo_cho_ban.sh
fi
ID=${ID:-5}
unset ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_STATIC_PEERS
export ROS_DOMAIN_ID=$ID GZ_PARTITION=xe_mecanum_$ID ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# Gazebo (gz-transport) CHI nghe localhost: may khac khong goi duoc dich vu tao/xoa model -> chi host sinh xe
# (user 17/10/2026). ROS van qua LAN binh thuong: ban be doc/gui topic qua cau ros_gz chay tren host.
export GZ_IP=127.0.0.1
source /opt/ros/jazzy/setup.bash || return 9
source "$INSTALL/setup.bash" || return 9
[ -f "$MOCHO" ] && source "$MOCHO"       # goi mobile_ws khong co: may khong dung Tailscale thi bo qua
