#!/usr/bin/env bash
# Chay THE GIOI xe mecanum (san + trong luc, CHUA co xe) tren MAY HOST. CHI host sinh xe: terminal khac chay
# lenh co san: ros2 launch ros_gz_sim gz_spawn_model.launch.py ... (user 17/10/2026). Ban be chi doc/gui topic.
#   ./mobile_robot/chay_host.sh the_gioi:=<file.sdf>     # world khac (them vat can...), lenh sinh xe giu nguyen
#
#   ./mobile_robot/chay_host.sh                         # co cua so Gazebo
#   ./mobile_robot/chay_host.sh headless:=true          # chi server
#   ID=75 ./mobile_robot/chay_host.sh headless:=true    # domain khac (vd de kiem thu)
#
# ROS_DOMAIN_ID mac dinh 5 (da dung: 1 canhtay_kit_v2, 2 canhtay_nhom7, 3/4 CT3, 12 nhom7_b).
# GZ_PARTITION rieng: 2 Gazebo tren cung may khong tha nham xe sang the gioi cua nhau.
# ket_noi_tu_xa/mo_cho_ban.sh bao Fast DDS gui discovery thang toi moi IP trong tailnet -> ban be chi
# can vao tailnet + export ROS_DOMAIN_ID=5. Danh sach IP doc LUC KHOI DONG: co ban moi vao tailnet
# thi Ctrl+C roi chay lai. Xem mobile_robot/docs/noi_tu_xa.md.
source "$(dirname "$0")/moi_truong_host.sh" || exit 9
echo "== xe_mecanum | ROS_DOMAIN_ID=$ROS_DOMAIN_ID | GZ_PARTITION=$GZ_PARTITION | Ctrl+C de tat =="
exec ros2 launch xe_mecanum the_gioi.launch.py "$@"
