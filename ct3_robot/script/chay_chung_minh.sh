#!/usr/bin/env bash
# Chay Gazebo THAT (headless, domain rieng 77/78, chi localhost) cho 1 robot CT3, go lenh kiem topic
# va LUU output that vao ct3_robot/do_dac/chung_minh/<goi>/ -> 'tao_goi.py sinh_vien' chep vao
# CHUNG_MINH_TOPIC.md. CHAY TU GOC REPO:  bash ct3_robot/script/chay_chung_minh.sh 1   (~8 phut)
set -o pipefail
GOC=/home/ncd/learnspaces/robot
case "${1:-}" in 1|2) SO=$1 ;; *) echo "dung: $0 1|2"; exit 1 ;; esac
GOI=ct3_robot_$SO
RA="$GOC/ct3_robot/do_dac/chung_minh/$GOI"
WS=${CT3_WS:-$HOME/.cache/ct3_robot/ros2_ws}
bash "$GOC/ct3_robot/goi_gui_thay/host.sh" build || exit 1
rm -rf "$RA" && mkdir -p "$RA"
unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=$((76 + SO)) GZ_PARTITION=ct3_chung_minh_$SO ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
ros2 daemon stop > /dev/null 2>&1
# bat lai daemon NGAY (env domain rieng) de no discovery suot luc Gazebo khoi dong: daemon de lenh
# 'ros2 topic type/echo' dau tien tu bat thi chua thay het node -> bo sot topic ngau nhien / echo
# bao 'Could not determine the type' (gap 02/10/2026: thieu /tcp_pose o ca 2 robot)
ros2 daemon start > /dev/null 2>&1
setsid ros2 launch "$GOI" gazebo.launch.py headless:=true > "$RA/gazebo.log" 2>&1 < /dev/null &
tat() {   # bay canhtay_nhom7 #7: $! cua setsid khong phai PGID that -> lay tu ps
    local g
    g=$(ps -eo pgid,args | awk -v m="ros2 launch $GOI gazebo.launch.py" 'index($0, m) && $2 ~ /python3/ {print $1; exit}')
    if [ -n "$g" ]; then kill -INT -- "-$g" 2>/dev/null; sleep 5; kill -KILL -- "-$g" 2>/dev/null; fi
}
trap tat EXIT
for _ in $(seq 1 120); do grep -q "activated arm_controller" "$RA/gazebo.log" && break; sleep 1; done
grep -q "activated arm_controller" "$RA/gazebo.log" || { echo "Gazebo khong len - xem $RA/gazebo.log"; exit 1; }
sleep 5
date +%d/%m/%Y > "$RA/ngay.txt"
for t in /arm_controller/joint_trajectory /joint_states /tf /tcp_pose /model/$GOI/pose; do
    ros2 topic type "$t"
done > "$RA/00_topic_type.txt"
# --no-lost-messages: topic ~1 kHz, may ban thi echo chen 'A message was lost!!!' truoc ban tin
# (gap 02/10/2026) -> hong YAML ma 'tao_goi.py sinh_vien' doc tu cac file nay
ros2 topic echo --once --no-lost-messages /joint_states > "$RA/01_joint_states.txt"
ros2 topic echo --once --no-lost-messages /tcp_pose > "$RA/02_tcp_pose.txt"
ros2 topic echo --once --no-lost-messages /model/$GOI/pose > "$RA/03_model_pose.txt"
ros2 topic echo --once --no-lost-messages /tf > "$RA/04_tf.txt"
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
    "$(python3 "$GOC/ct3_robot/script/tao_goi.py" lenh_vi_du "$GOI")" > "$RA/05_lenh_pub.txt"
sleep 6
ros2 topic echo --once --no-lost-messages /joint_states > "$RA/05_lenh_joint_states.txt"
ros2 topic echo --once --no-lost-messages /tcp_pose > "$RA/05_lenh_tcp.txt"
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
    "$(python3 "$GOC/ct3_robot/script/tao_goi.py" lenh_vi_du "$GOI" ve_0)" > /dev/null
sleep 6
loi=0
ros2 run "$GOI" kiem_gazebo > "$RA/06_kiem_gazebo.txt" 2> "$RA/06.err" || loi=1
ros2 run "$GOI" kiem_gioi_han > "$RA/07_kiem_gioi_han.txt" 2> "$RA/07.err" || loi=1
ros2 run "$GOI" kiem_cong_lenh > "$RA/08_kiem_cong_lenh.txt" 2> "$RA/08.err" || loi=1
grep -hE "FAIL|SO LIEU|TAT CA|HONG" "$RA"/0[678]_*.txt
grep -q "process has died\|exit code -6\|exit code 134" "$RA/gazebo.log" && { echo "GAZEBO CO TIEN TRINH CHET"; loi=1; }
[ $loi = 0 ] && echo "CHUNG MINH $GOI: DAT" || echo "CHUNG MINH $GOI: HONG"
exit $loi
