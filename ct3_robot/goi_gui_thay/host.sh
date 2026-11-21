#!/usr/bin/env bash
# Host 1 canh tay CT3 tren Gazebo cho sinh vien CUNG MANG noi vao. Moi terminal 1 lenh (may Ubuntu
# 24.04 moi tinh cung duoc: lan dau tu cai ROS 2 Jazzy + build):
#
#   bash host.sh 1                    # terminal 1: CT3_Robot_1 (ROS_DOMAIN_ID=3), mac dinh CO cua so
#   bash host.sh 2                    # terminal 2: CT3_Robot_2 (ROS_DOMAIN_ID=4), mac dinh CO cua so
#   bash host.sh 1 headless:=false    # co cua so Gazebo (GUI) - giong mac dinh
#   bash host.sh 1 headless:=true     # khong mo cua so 3D (headless, nhe may)
#   bash host.sh build                # chi build (cai_dat.sh tu goi)
#   bash host.sh cai                  # chi kiem / cai ROS 2 Jazzy + goi can, khong build
#
# Doi ID: ID_ROBOT_1=13 bash host.sh 1 (nho bao sinh vien ID moi). Tat: Ctrl+C.
# Thieu ROS 2 Jazzy / goi can -> TU chay cai_dat.sh --chi-cai (hoi mat khau sudo ngay o terminal nay);
# may khong phai Ubuntu 24.04 (vd 22.04 + ROS 2 Humble) -> bao ro roi thoat, khong cai gi.
# 2 terminal mo cung luc: chi 1 ben cai (flock ~/.cache/ct3_robot/.khoa_cai), chi 1 ben build (flock),
# ben kia doi roi kiem lai. Build o $CT3_WS (mac dinh ~/.cache/ct3_robot/ros2_ws), KHONG build trong
# thu muc nay: giai nen vao dau cung chay (ke ca duong dan co dau cach / tieng Viet, doi cho sau build).
# Moi script khac goi bang 'bash <duong dan>': file tai tu Drive/Zalo mat bit x van chay.
set -o pipefail
GOC=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
WS=${CT3_WS:-$HOME/.cache/ct3_robot/ros2_ws}
case "$WS" in */ros2_ws) ;; *) echo "[host] CT3_WS phai ket thuc bang /ros2_ws"; exit 1 ;; esac
# 4 bien CHI de test (test_ct3.py): thu muc ROS gia, trinh cai gia, khoa cai rieng, os-release gia
ROS=${CT3_ROS_DIR:-/opt/ros/jazzy}
CAI=${CT3_CAI_DAT:-$GOC/cai_dat.sh}
KHOA_CAI=${CT3_KHOA_CAI:-$HOME/.cache/ct3_robot/.khoa_cai}
OS_RELEASE=${CT3_OS_RELEASE:-/etc/os-release}
GOI_CAN="ros_gz_sim ros_gz_bridge gz_ros2_control joint_trajectory_controller joint_state_broadcaster xacro"

thieu_ros() {          # in nhung thu con thieu (rong = du)
    [ -f "$ROS/setup.bash" ] || echo "ROS_2_Jazzy"
    for g in $GOI_CAN; do [ -d "$ROS/share/$g" ] || echo "$g"; done
    command -v colcon >/dev/null || echo "colcon"
}

dung_may() {           # khong phai Ubuntu 24.04 -> bao ro, khong cai gi
    local ma ten ros_co
    ma=$(. "$OS_RELEASE" && echo "$VERSION_CODENAME")
    [ "$ma" = "noble" ] && return 0
    ten=$(. "$OS_RELEASE" && echo "$PRETTY_NAME")
    ros_co=$(ls -d "$(dirname "$ROS")"/*/ 2>/dev/null | xargs -r -n1 basename | tr '\n' ' ')
    echo "[host] May dang la ${ten:-?}, ROS co san: ${ros_co:-khong co}."
    echo "[host] Goi nay chay tren ROS 2 Jazzy + Gazebo Harmonic (Ubuntu 24.04). ROS 2 Humble (Ubuntu 22.04)"
    echo "[host] dung Gazebo Fortress khac doi nen KHONG chay truc tiep duoc - bao lai nguoi gui goi."
    echo "[host] Khong cai gi. Xem CAI_DAT.md."
    exit 2
}

can_ros() {
    local thieu
    thieu=$(thieu_ros)
    if [ -n "$thieu" ]; then
        mkdir -p "$(dirname "$KHOA_CAI")" || exit 1
        exec 8>"$KHOA_CAI"
        flock 8                                 # terminal kia dang cai thi doi o day
        thieu=$(thieu_ros)                      # doi xong kiem lai: ben kia co the da cai du
        if [ -n "$thieu" ]; then
            dung_may
            echo "[host] Thieu: $(echo $thieu) -> tu cai bang cai_dat.sh (se hoi mat khau sudo) ..."
            bash "$CAI" --chi-cai || { echo "[host] CAI DAT LOI - xem log o tren va CAI_DAT.md"; exit 1; }
            thieu=$(thieu_ros)
            [ -z "$thieu" ] || { echo "[host] Cai xong ma van thieu: $(echo $thieu) - xem CAI_DAT.md"; exit 1; }
        fi
        exec 8>&-
    fi
    source "$ROS/setup.bash"
}

build() {
    mkdir -p "$WS" || exit 1
    exec 9>"$WS/.khoa"
    flock 9                                     # terminal kia dang build thi doi o day
    local dau
    dau=$(cd "$GOC/ros2_ws/src" && find . -type f ! -path '*/__pycache__/*' -print0 | sort -z \
          | xargs -0 md5sum | md5sum | cut -d' ' -f1)
    if [ "$(cat "$WS/install/.ct3_dau" 2>/dev/null)" != "$dau" ]; then
        echo "[host] build 2 goi ct3_robot_1, ct3_robot_2 vao $WS (lan dau / co thay doi, ~1-2 phut) ..."
        rm -rf "$WS/src" "$WS/build" "$WS/install" "$WS/log"
        mkdir -p "$WS/src" && cp -a "$GOC/ros2_ws/src/." "$WS/src/"
        if ! (cd "$WS" && colcon build --packages-select ct3_robot_1 ct3_robot_2); then
            echo "[host] BUILD LOI - xem log o tren"; exit 1
        fi
        echo "$dau" > "$WS/install/.ct3_dau"
    fi
    exec 9>&-
}

case "${1:-}" in
    1) GOI=ct3_robot_1; TEN=CT3_Robot_1; ID=${ID_ROBOT_1:-3} ;;
    2) GOI=ct3_robot_2; TEN=CT3_Robot_2; ID=${ID_ROBOT_2:-4} ;;
    build) can_ros; build; echo "[host] build xong: $WS"; exit 0 ;;
    cai) can_ros; echo "[host] ROS 2 Jazzy + goi can: DU ($ROS)"; exit 0 ;;
    *) sed -n '2,18p' "$0"; exit 1 ;;
esac
shift
# che do cua so: gazebo.launch.py mac dinh headless:=false (CO cua so Gazebo)
CHE_DO="GUI - co cua so Gazebo (headless:=false, mac dinh)"
for a in "$@"; do
    case "$a" in
        headless:=true) CHE_DO="headless - KHONG cua so Gazebo (headless:=true)" ;;
        headless:=false) CHE_DO="GUI - co cua so Gazebo (headless:=false)" ;;
        headless:=*) echo "[host] headless chi nhan true hoac false (vd: bash host.sh 1 headless:=true)"; exit 1 ;;
    esac
done
if [ -n "${CT3_IN_LENH:-}" ]; then              # CHI de test: in che do + lenh launch, khong chay gi
    echo "Che do: $CHE_DO"
    echo "ros2 launch $GOI gazebo.launch.py $*"
    exit 0
fi
can_ros
build
# chi khop dung tien trinh python3 '.../ros2 launch <goi> gazebo.launch.py' (khong khop shell khac
# tinh co chua chuoi nay trong dong lenh)
if pgrep -f "^[^ ]*python3[^ ]* [^ ]*/ros2 launch $GOI gazebo\.launch\.py" >/dev/null; then
    echo "[host] $TEN DANG CHAY o terminal khac - tat no (Ctrl+C) roi chay lai"; exit 1
fi
source "$WS/install/setup.bash"
# Sinh vien chi can export ROS_DOMAIN_ID -> may nay giu DDS mac dinh (Fast DDS), bo moi cau hinh la
# trong .bashrc (gap that 28/09/2026: RMW=cyclonedds -> ban chi thay /rosout).
unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID="$ID" GZ_PARTITION="${GOI}_${ID}" ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
source "$GOC/mo_cho_ban.sh"      # Tailscale (tuy chon): khong co tailnet thi khong lam gi
IP=$(hostname -I 2>/dev/null | awk '{print $1}')
# banner KHONG duoc chua nguyen cum 'activated' + ' arm_controller' lien nhau: script kiem doi dung
# cum do trong log (co trong banner thi vong doi thoat ngay, Gazebo chua len da kiem)
cat <<EOF
==================================================================================
 $TEN | ROS_DOMAIN_ID=$ID | GZ_PARTITION=${GOI}_${ID} | IP may nay: ${IP:-?}
 Che do: $CHE_DO
 Sinh vien (cung mang):  source /opt/ros/<humble|jazzy>/setup.bash
                         export ROS_DOMAIN_ID=$ID && ros2 topic list
 File gui sinh vien:     $GOC/gui_sinh_vien/$GOI.zip
 Doi ~15 s toi dong 'Configured and activated' cua arm_controller. Tat: Ctrl+C
==================================================================================
EOF
exec ros2 launch "$GOI" gazebo.launch.py "$@"
