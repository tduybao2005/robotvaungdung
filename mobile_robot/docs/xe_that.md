# Xe thật (gói `xe_that`, Raspberry Pi 4 + 2 mạch L298N)

Pi: `rospi` (`ssh pi@rospi.local`, user `pi`), Ubuntu Server 24.04 + ROS 2 Jazzy, **`ROS_DOMAIN_ID=6`** (mô phỏng = 5).
Máy điều khiển phải cùng Wi-Fi/LAN với Pi.

Code: `ros2/xe_that/xe_that/nut_xe_that.py`, viết gần giống `ros2/xe_that/test.py` (code mẫu của thầy): chân GPIO,
`control()` y như mẫu, `phi_d` lấy từ lệnh publish vào `/<ten>/cmd_vel`. Topic giống Gazebo. Xe thật không có cảm
biến nên `vel_robot` tính từ xung bằng động học thuận, cùng đơn vị và hệ số 100% xung với mô phỏng (test so với
`xe_mecanum/dong_hoc.py`).

## 1. Cài trên Pi (một lần)

Kho `noble-updates` (image Pi thiếu, không có thì cài ROS lỗi lệch phiên bản gói):

```bash
sudo sed -i 's/^Suites: noble$/Suites: noble noble-updates noble-backports/' /etc/apt/sources.list.d/ubuntu.sources
sudo apt update && sudo apt install -y software-properties-common curl && sudo add-apt-repository -y universe
```

ROS 2 Jazzy (bản không GUI) + thư viện GPIO:

```bash
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-dev-tools ros-jazzy-demo-nodes-cpp python3-gpiozero python3-lgpio
```

`~/.bashrc`:

```bash
cat >> ~/.bashrc <<'EOF'
source /opt/ros/jazzy/setup.bash
[ -f ~/xe_ws/install/setup.bash ] && source ~/xe_ws/install/setup.bash
export ROS_DOMAIN_ID=6
EOF
```

Từ máy bạn, chép gói `xe_that` sang Pi rồi build trên Pi (Pi không cần gói Gazebo `xe_mecanum`):

```bash
tar czf - -C ~/learnspaces/robot/mobile_robot/ros2 --exclude=__pycache__ xe_that | ssh pi@rospi.local 'mkdir -p ~/xe_ws/src && tar xzf - -C ~/xe_ws/src'
ssh pi@rospi.local 'source /opt/ros/jazzy/setup.bash && cd ~/xe_ws && colcon build --symlink-install'
```

## 2. Dây 2 mạch L298N

Cầu H **sau** chạy 2 bánh **trước**, cầu H **trước** chạy 2 bánh **sau** (user thử motor 17/10/2026):

| Cầu H | Chân | GPIO | Bánh | Lên thì |
|---|---|---|---|---|
| sau | in1 | 12 (đổi từ 5, 15/10/2026) | 1 trước-trái | lùi |
| sau | in2 | 13 (đổi từ 6, 15/10/2026) | 1 trước-trái | tiến |
| sau | in3 | 16 | 2 trước-phải | lùi |
| sau | in4 | 26 | 2 trước-phải | tiến |
| trước | in1 | 24 | 3 sau-phải | tiến |
| trước | in2 | 23 | 3 sau-phải | lùi |
| trước | in3 | 27 | 4 sau-trái | tiến |
| trước | in4 | 17 | 4 sau-trái | lùi |

Thứ tự bánh như Gazebo. φ > 0 = bánh quay ngược kim đồng hồ khi nhìn từ ngoài vào bánh (bánh trái tiến, bánh phải
lùi), nên φ > 0 chạy GPIO 13, 16, 23, 27; φ < 0 chạy 12, 26, 24, 17. Lệnh tiến [+, −, −, +] chạy GPIO 13, 26, 24, 27:
cả 4 bánh tiến. Sai bánh nào thì đổi chỗ 2 số GPIO của bánh đó trong phần khai báo `inX_a` / `inX_b` của
`nut_xe_that.py` (và `test.py`), build lại. L298N cấm 2 chân IN của một bánh cùng lên: `control()` hạ chân kia rồi chờ
2 chu kỳ PWM mới nâng chân này (lgpio chỉ tắt PWM ở cuối chu kỳ, đo 16/10/2026).

## 3. Chạy node (trên Pi)

```bash
ssh pi@rospi.local
pkill -INT -f "[r]os2 launch xe_that"                    # tắt node đang chạy nền (nếu có)
ros2 launch xe_that xe_that.launch.py                    # namespace /xe_that; Ctrl+C để tắt, motor dừng
ros2 launch xe_that xe_that.launch.py gia_lap:=true      # không chạm GPIO, motor không quay
```

Chạy nền (đóng SSH vẫn chạy):

```bash
setsid -f bash -c "source /opt/ros/jazzy/setup.bash; source ~/xe_ws/install/setup.bash; export ROS_DOMAIN_ID=6; exec ros2 launch xe_that xe_that.launch.py > /tmp/xe_that.log 2>&1 < /dev/null"
tail -f /tmp/xe_that.log
```

## 4. Điều khiển từ máy khác

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=6 XE=xe_that
ros2 topic list                                          # phải thấy /xe_that/cmd_vel, phi, vel_robot
```

Xung 4 bánh `[u1..u4]` (trước-trái, trước-phải, sau-phải, sau-trái), mỗi số trong -1..1 (1 = 100% PWM). Ngoài khoảng
thì cả lệnh bị bỏ, báo lỗi lên `/rosout`, xe giữ lệnh cũ. Xe giữ lệnh tới khi có lệnh mới. Qua Wi-Fi **bắt buộc**
`--keep-alive 2`: thiếu thì `--once` thoát trước khi Pi kịp nhận (gặp 15/10/2026).

```bash
ros2 topic pub --once --keep-alive 2 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.1, -0.1, -0.1, 0.1]}"     # tiến
ros2 topic pub --once --keep-alive 2 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [-0.1, 0.1, 0.1, -0.1]}"     # lùi
ros2 topic pub --once --keep-alive 2 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [-0.1, -0.1, 0.1, 0.1]}"     # sang trái
ros2 topic pub --once --keep-alive 2 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.1, 0.1, -0.1, -0.1]}"     # sang phải
ros2 topic pub --once --keep-alive 2 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [-0.1, -0.1, -0.1, -0.1]}"   # xoay ngược kim đồng hồ
ros2 topic pub --once --keep-alive 2 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.1, 0.1, 0.1, 0.1]}"       # xoay cùng kim đồng hồ
ros2 topic pub --once --keep-alive 2 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"       # dừng
```

Kiểm từng bánh (`u > 0` = ngược kim đồng hồ khi nhìn từ ngoài vào bánh, như Gazebo): `[0.1, 0, 0, 0]` trước-trái,
`[0, 0.1, 0, 0]` trước-phải, `[0, 0, 0.1, 0]` sau-phải, `[0, 0, 0, 0.1]` sau-trái.

```bash
ros2 topic echo /$XE/vel_robot --field data     # [ẋ_R, ẏ_R, θ̇] m/s, m/s, rad/s như Gazebo (tính từ xung)
ros2 topic echo /$XE/phi --field data           # [u1..u4] xung đang cấp cho 4 bánh
ros2 topic echo /rosout --field msg             # lỗi lệnh vượt ngưỡng
```

## 5. Một lệnh cho cả mô phỏng và xe thật (cầu `phi_d`)

Mô phỏng ở domain 5, xe thật ở domain 6 nên một lệnh publish không tự tới cả hai. Node `cau_phi_d` (gói
`xe_mecanum`, chạy trên máy host) nghe `/<xe>/cmd_vel` ở domain 5 và chép **nguyên giá trị** sang `/xe_that/cmd_vel`
ở domain 6 (lệnh ngoài -1..1 bị bỏ ở cả hai). Khi thử chỉ dùng xung **0.2** (user chốt 17/10/2026).
Bật theo thứ tự **Pi → máy host → máy gửi lệnh**:

1. Pi: `ros2 launch xe_that xe_that.launch.py`
2. Máy host: thế giới + sinh `xe1` như `mo_phong.md`, rồi thêm terminal (giữ mở):
   `ros2 run xe_mecanum cau_phi_d --xe-mo-phong xe1`
3. Máy gửi lệnh (domain 5):
   ```bash
   ros2 topic pub -r 10 -t 20 /xe1/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.2, -0.2, -0.2, 0.2]}"   # tiến
   ros2 topic pub -r 10 -t 20 /xe1/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"     # dừng
   ```

Tên xe phải trùng ở 3 chỗ: `entity_name:=<tên>`, `--xe-mo-phong <tên>`, `/<tên>/cmd_vel`. Xe của bạn bè chỉ chạy
trong mô phỏng. Dừng: gửi lệnh dừng → host Ctrl+C cầu rồi thế giới → Pi Ctrl+C.
Đã thử chéo máy 17/10/2026 (cầu chép sang domain 6, nhận bằng bộ nghe giả); **chưa thử với xe thật**.
