#!/usr/bin/env bash
# LAM 1 LAN tren may thay (Ubuntu 24.04): cai ROS 2 Jazzy + Gazebo Harmonic + goi dieu khien, roi
# build 2 goi. Hoi mat khau sudo. Chay lai nhieu lan khong sao.
#
#   bash cai_dat.sh             # cai + build
#   bash cai_dat.sh --chi-cai   # chi cai, khong build (host.sh tu goi khi thieu ROS - khong de quy)
GOC=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
OS_RELEASE=${CT3_OS_RELEASE:-/etc/os-release}      # CHI de test: file os-release gia
ROS_GOC=${CT3_ROS_GOC:-/opt/ros}                   # CHI de test: noi liet ke ROS co san
. "$OS_RELEASE"
if [ "$VERSION_CODENAME" != "noble" ]; then
    ros_co=$(ls -d "$ROS_GOC"/*/ 2>/dev/null | xargs -r -n1 basename | tr '\n' ' ')
    echo "[cai_dat] May dang la ${PRETTY_NAME:-?}, ROS co san: ${ros_co:-khong co}."
    echo "[cai_dat] Goi nay chay tren ROS 2 Jazzy + Gazebo Harmonic (Ubuntu 24.04). ROS 2 Humble (Ubuntu 22.04)"
    echo "[cai_dat] dung Gazebo Fortress khac doi nen KHONG chay truc tiep duoc - bao lai nguoi gui goi."
    echo "[cai_dat] Khong cai gi. Xem CAI_DAT.md."
    exit 2
fi
set -e
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    sudo apt update
    sudo apt install -y software-properties-common curl
    sudo add-apt-repository -y universe
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt update
    sudo apt install -y ros-jazzy-desktop
fi
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-controller-manager \
    ros-jazzy-joint-state-broadcaster ros-jazzy-joint-trajectory-controller ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher python3-colcon-common-extensions python3-numpy
if [ "${1:-}" = "--chi-cai" ]; then
    echo "[cai_dat] cai xong (khong build - host.sh se tu build)."
    exit 0
fi
bash "$GOC/host.sh" build
echo "XONG. Moi buoi: terminal 1 'bash host.sh 1', terminal 2 'bash host.sh 2' (xem HOST_2_TERMINAL.md)."
