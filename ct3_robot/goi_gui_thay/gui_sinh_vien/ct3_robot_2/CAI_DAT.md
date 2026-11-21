# Cài đặt môi trường

Áp dụng cho **Ubuntu 24.04** (ROS 2 Jazzy). Ubuntu 22.04 thì dùng ROS 2 Humble: đổi `jazzy` → `humble` trong các lệnh dưới. **Không cần cài Gazebo**, vì Gazebo chạy trên máy thầy, máy bạn chỉ nói chuyện qua topic.

## 1. FreeCAD — mở file thiết kế

```bash
sudo apt update
sudo apt install -y freecad          # hoac: sudo snap install freecad
freecad cad/CT3_Robot_2.STEP
```

Hoặc mở FreeCAD → File → Open → chọn `cad/CT3_Robot_2.STEP`. File STEP mở được bằng mọi phần mềm CAD (SolidWorks, Fusion 360…).

## 2. ROS 2 (Jazzy)

```bash
sudo apt update
sudo apt install -y software-properties-common curl
sudo add-apt-repository universe

sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-jazzy-desktop

echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

`ros-jazzy-desktop` đã có sẵn mọi kiểu gói tin trong `gazebo_ros2/topic/package.xml`.

Kiểm tra:

```bash
ros2 topic list          # chay duoc, khong bao "command not found"
ros2 interface show trajectory_msgs/msg/JointTrajectory
```
