# Cài đặt máy thầy (cài tay — `bash cai_dat.sh` làm y hệt các bước này)

Cần **Ubuntu 24.04 + ROS 2 Jazzy**. Kiểm bằng `echo $ROS_DISTRO; lsb_release -ds`: máy đã cài thì in `jazzy` và `Ubuntu 24.04…`. ROS 2 Jazzy và Gazebo Harmonic chỉ có gói chính thức cho Ubuntu 24.04 (noble). Máy Ubuntu 22.04 / ROS 2 Humble dùng Gazebo Fortress khác đời, nên **không chạy trực tiếp được**: `host.sh` / `cai_dat.sh` báo rõ rồi dừng, không cài gì. Khi đó báo lại người gửi gói.

## 1. ROS 2 Jazzy

```bash
sudo apt update
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-jazzy-desktop
```

## 2. Gazebo Harmonic + gói điều khiển khớp

```bash
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-controller-manager \
  ros-jazzy-joint-state-broadcaster ros-jazzy-joint-trajectory-controller ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher python3-colcon-common-extensions python3-numpy
```

## 3. Build 2 gói

```bash
cd <thư mục này>
bash host.sh build
```

Lệnh này build vào `~/.cache/ct3_robot/ros2_ws`, không ghi gì vào thư mục này. Khi file trong `ros2_ws/src/` thay đổi, hoặc giải nén bản mới, thì `host.sh` tự build lại.

## 4. Kiểm tra

```bash
source /opt/ros/jazzy/setup.bash
gz sim --version
ls ~/.cache/ct3_robot/ros2_ws/install/      # co ct3_robot_1, ct3_robot_2
```

Muốn mở file STEP xem thiết kế: `sudo apt install -y freecad` rồi `freecad gui_sinh_vien/ct3_robot_1/cad/CT3_Robot_1.STEP`.
