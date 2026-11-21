#!/usr/bin/env bash
# Build + colcon test 2 goi CT3 (chep src vao $CT3_WS, giong cho host.sh build).
# CHAY TU GOC REPO:  bash ct3_robot/script/build_test.sh
set -o pipefail
GOC=/home/ncd/learnspaces/robot
WS=${CT3_WS:-$HOME/.cache/ct3_robot/ros2_ws}
case "$WS" in */ros2_ws) ;; *) echo "CT3_WS phai ket thuc bang /ros2_ws"; exit 1 ;; esac
source /opt/ros/jazzy/setup.bash
rm -rf "$WS/src" "$WS/build" "$WS/install" "$WS/log" && mkdir -p "$WS/src"
cp -a "$GOC/ct3_robot/goi_gui_thay/ros2_ws/src/." "$WS/src/"
cd "$WS" && colcon build --packages-select ct3_robot_1 ct3_robot_2 || exit 1
source install/setup.bash
# TUAN TU: test_node_chi_nhan_lenh... cua CA 2 goi cung dung DDS domain 97 - chay song song (mac
# dinh colcon) thi controller gia cua goi kia lam cong_lenh goi nay thay subscriber som -> FAIL.
colcon test --packages-select ct3_robot_1 ct3_robot_2 --executor sequential > /dev/null
colcon test-result --verbose
