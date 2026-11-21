#!/bin/bash
# So diem cuoi Gazebo: A = goi GOC (ros2_ws/install, CHI DOC), B = canhtay_kit_v2 (canhtay_kit_v2/ws).
# Chay LAN LUOT tung phien (do tai CPU cho 2 canh tay cua user). Domain 77/87 + partition rieng:
# khong dung phien domain 1 (canhtay_moi), 2 (canhtay_nhom7), 78 (user). Chi tat dung PGID tu ghi.
# KHOI PHUC tu phien 17772b70 (29/09/2026), doi 04/10/2026: thu muc ket qua, domain B, duong dan.
SP=/home/ncd/learnspaces/robot/canhtay_kit_v2/kiem_chung
mkdir -p $SP
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID GZ_PARTITION
source /opt/ros/jazzy/setup.bash
rm -f $SP/kq_A.json $SP/kq_B.json $SP/link_A.txt $SP/link_B.txt

# chan: khong duoc co tien trinh nao dang dung domain 77/87 hay partition thu_goc/kiem_v2
for p in $(pgrep -f "ros2 launch|gz sim"); do
  if tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qE '^(ROS_DOMAIN_ID=(77|87)|GZ_PARTITION=(thu_goc|kiem_v2))$'; then
    echo "DUNG: tien trinh $p dang dung domain/partition thu nghiem"; exit 1
  fi
done

chay() {  # $1 ten, $2 domain, $3 partition, $4 setup.bash
  ( export ROS_DOMAIN_ID=$2 GZ_PARTITION=$3; source $4
    setsid bash -c "echo \$\$ > $SP/pgid_$1; exec ros2 launch canhtay_kit gazebo.launch.py headless:=true bang:=false" \
      > $SP/gz_$1.log 2>&1 & )
  sleep 5
  local g=$(cat $SP/pgid_$1)
  echo "== phien $1 (domain $2, partition $3), PGID $g"
  ( export ROS_DOMAIN_ID=$2; source $4
    timeout 600 python3 /home/ncd/learnspaces/robot/canhtay_kit_v2/script/so_2_phien.py $SP/kq_$1.json | sed "s/^/$1: /" )
  GZ_PARTITION=$3 timeout 20 gz topic -e -t /model/canhtay_kit/pose -n 1 > $SP/link_$1.txt 2>&1
  kill -INT -- -$g 2>/dev/null
  sleep 6
  [ "$(ps -eo pgid= | grep -cE "^ *$g$")" = 0 ] || { kill -KILL -- -$g 2>/dev/null; sleep 2; }
  echo "   tien trinh con sot cua phien $1 (phai = 0): $(ps -eo pgid= | grep -cE "^ *$g$")"
}
[ -f /home/ncd/learnspaces/robot/ros2_ws/install/canhtay_kit/share/canhtay_kit/urdf/canhtay.urdf.xacro ] || { echo "ros2_ws chua build"; exit 1; }
chay A 77 thu_goc /home/ncd/learnspaces/robot/ros2_ws/install/setup.bash
chay B 87 kiem_v2 /home/ncd/learnspaces/robot/canhtay_kit_v2/ws/install/setup.bash
echo
python3 /home/ncd/learnspaces/robot/canhtay_kit_v2/script/tom_tat.py $SP
