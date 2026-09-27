# Cài đặt môi trường

Áp dụng cho **Ubuntu 24.04 (noble)**. Nếu dùng bản Ubuntu/Linux khác, đổi tên gói
ROS 2 cho đúng bản ROS 2 tương ứng.

## 1. FreeCAD — mở file thiết kế

```bash
sudo apt update
sudo apt install -y freecad
```

Bản mới hơn (nếu apt cho bản cũ) thì dùng snap thay thế:

```bash
sudo snap install freecad
```

Mở file thiết kế trong thư mục `freecad/`:

```bash
freecad freecad/canhtay_tu_the_base.FCStd
```

(hoặc mở FreeCAD lên rồi File → Open → chọn file `.FCStd`)

Ngoài `.FCStd` còn có `canhtay_tu_the_base.step` (định dạng STEP/AP214) — dùng khi
bên nhận không có FreeCAD, mở bằng SolidWorks/Fusion 360/bất kỳ CAD nào khác cũng
đọc được.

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

## 3. Gazebo (Harmonic) + gói điều khiển khớp

```bash
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-controller-manager \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-joint-trajectory-controller
```

Kiểm tra cài đặt xong:

```bash
ros2 topic list        # phai chay duoc, khong bao loi "command not found"
gz sim --version
```
