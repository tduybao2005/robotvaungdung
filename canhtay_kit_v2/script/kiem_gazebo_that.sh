#!/bin/bash
# Kiem cong lenh + gioi han tren 1 phien Gazebo HEADLESS rieng, roi tat DUNG PGID minh mo.
#   kiem_gazebo_that.sh <goi> <domain> <partition> <setup.bash> <thu_muc_log> [lenh ros2 run + tham so]
# Co [lenh ...] thi CHI chay lenh do (vd: kiem_ve_2d --duoi 70 70), khong thi kiem_cong_lenh + kiem_gioi_han.
# Khong dung phien cua user (domain 1, 2, 78): chi chay domain/partition truyen vao, chan neu da co
# tien trinh nao dung domain/partition do.
# (khong 'set -u': setup.bash cua ROS dung bien chua dat -> chet ngay khi source)
[ $# -ge 5 ] || { echo "dung: $0 <goi> <domain> <partition> <setup.bash> <thu_muc_log> [lenh ...]"; exit 1; }
G=$1; D=$2; P=$3; S=$4; OUT=$5; shift 5
mkdir -p "$OUT"
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID GZ_PARTITION
source /opt/ros/jazzy/setup.bash
for p in $(pgrep -f "ros2 launch|gz sim"); do
  if tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qE "^(ROS_DOMAIN_ID=$D|GZ_PARTITION=$P)$"; then
    echo "DUNG: tien trinh $p dang dung domain $D / partition $P"; exit 1
  fi
done
export ROS_DOMAIN_ID=$D GZ_PARTITION=$P
source "$S"
THEM=""; [ "$G" = canhtay_kit ] && THEM="bang:=false"
setsid bash -c "echo \$\$ > '$OUT/pgid'; exec ros2 launch $G gazebo.launch.py headless:=true $THEM" > "$OUT/gazebo.log" 2>&1 &
sleep 5
PG=$(cat "$OUT/pgid")
trap 'kill -INT -- -$PG 2>/dev/null; sleep 6; kill -KILL -- -$PG 2>/dev/null; sleep 1; echo "con sot (phai 0): $(ps -eo pgid= | grep -cE "^ *$PG$")"' EXIT
timeout 90 bash -c 'until gz topic -l 2>/dev/null | grep -q /world/ban_ve/stats; do sleep 1; done'
RTF=$(timeout 30 gz topic -e -t /world/ban_ve/stats -n 20 | awk '/real_time_factor/ {s+=$2; n++} END {printf "%.2f", (n ? s/n : 0)}')
echo "RTF trung binh $RTF" | tee "$OUT/rtf.txt"
awk -v r="$RTF" 'BEGIN {exit !(r < 0.5)}' && { echo "DUNG: RTF < 0.5 - may qua tai, khong ket luan"; uptime | tee -a "$OUT/rtf.txt"; exit 2; }
if [ $# -gt 0 ]; then
  timeout 1800 ros2 run $G "$@" 2>&1 | tee "$OUT/$1.log"; R=${PIPESTATUS[0]}
  SAP=$(grep -cE "Dantzig|exit code 134|process has died" "$OUT/gazebo.log")
  echo "KET QUA: $1=$R gazebo_chet=$SAP" | tee "$OUT/ket_qua.txt"
  exit 0
fi
timeout 1200 ros2 run $G kiem_cong_lenh 2>&1 | tee "$OUT/kiem_cong_lenh.log"; R1=${PIPESTATUS[0]}
timeout 1800 ros2 run $G kiem_gioi_han  2>&1 | tee "$OUT/kiem_gioi_han.log";  R2=${PIPESTATUS[0]}
SAP=$(grep -cE "Dantzig|exit code 134|process has died" "$OUT/gazebo.log")
echo "KET QUA: kiem_cong_lenh=$R1 kiem_gioi_han=$R2 gazebo_chet=$SAP" | tee "$OUT/ket_qua.txt"
