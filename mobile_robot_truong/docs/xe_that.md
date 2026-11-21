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

Quyền mở GPIO: `/dev/gpiochip0` thuộc nhóm `dialout`. Thiếu bước này thì node chết ngay với `BadPinFactory: Unable to
load any default pin factory!` (thẻ cài mới 26/10/2026). Thoát SSH rồi vào lại mới có hiệu lực:

```bash
sudo usermod -aG dialout pi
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

Nguồn: cọc VCC (12V) của cả 2 mạch lấy **thẳng từ pin 3×18650** (11.1–12.6 V), giữ 3 nắp jumper (5V, ENA, ENB), cọc
5V để trống; chỉ Pi đi qua mạch hạ áp 5V. GND mỗi mạch nối thêm 1 dây sang GND Pi. Cấp 5V vào VCC thì motor không
quay kể cả xung 1 (L298N sụt ~2–3 V, thử trên thẻ mới 26/10/2026); 12V thì xung 0.2 đã quay ~1 vòng/s.

Cầu H **trước** chạy 2 bánh **trước**, cầu H **sau** chạy 2 bánh **sau** (`note.md`, đo từng bánh 27/10/2026, xe7
03/11/2026). xe1 (`rospi`) và xe7 (`rospi2`) cùng dây nhưng bánh 1, 3 ngược chiều, sửa trong code theo hostname:

| Cầu H | Chân | GPIO | Bánh | xe1: lên thì | xe7: lên thì |
|---|---|---|---|---|---|
| trước | in1 | 17 | 1 trước-trái | lùi | tiến |
| trước | in2 | 27 | 1 trước-trái | tiến | lùi |
| trước | in3 | 5 | 2 trước-phải | lùi | lùi |
| trước | in4 | 6 | 2 trước-phải | tiến | tiến |
| sau | in1 | 23 | 3 sau-phải | tiến | lùi |
| sau | in2 | 24 | 3 sau-phải | lùi | tiến |
| sau | in3 | 16 | 4 sau-trái | tiến | tiến |
| sau | in4 | 26 | 4 sau-trái | lùi | lùi |

Thứ tự bánh như Gazebo. φ > 0 = bánh quay ngược kim đồng hồ khi nhìn từ ngoài vào bánh (bánh trái tiến, bánh phải
lùi). xe1: φ > 0 chạy GPIO 27, 5, 24, 16; φ < 0 chạy 17, 6, 23, 26; lệnh tiến [+, −, −, +] chạy 27, 6, 23, 16.
xe7: φ > 0 chạy GPIO 17, 5, 23, 16; φ < 0 chạy 27, 6, 24, 26; lệnh tiến chạy 17, 6, 24, 16. Cả 4 bánh tiến.
GPIO 5, 6 tự kéo lên lúc boot, nên cắm 12V sau khi node đã chạy. Sai bánh nào thì đổi chỗ 2 số GPIO của bánh đó trong phần khai báo `inX_a` / `inX_b` của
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
Đã thử chéo máy 17/10/2026 (cầu chép sang domain 6, nhận bằng bộ nghe giả). 25/10/2026 thử với Pi thật qua Wi-Fi
(node `gia_lap:=true`, chưa nối motor): tiến, sang trái, xoay, dừng đều tới Pi; `/xe_that/phi` = lệnh,
`/xe_that/vel_robot` khớp `/xe1/vel_robot` của Gazebo tới 5 chữ số; lệnh ngoài -1..1 bị cầu bỏ, Pi giữ lệnh cũ.
**Motor thật chưa thử.**

## 6. Lidar RPLIDAR C1: vẽ bản đồ phòng thật

Driver: `sllidar_ros2` của Slamtec (build từ nguồn trên Pi). Gói `rplidar_ros` trên apt Jazzy (2.1.0, 27/10/2026) chưa
có C1; docs Nav2 không có trang riêng cho C1, chỉ yêu cầu TF `base_link → lidar` (URDF) và `LaserScan`. Cài một lần:

```bash
mkdir -p ~/lidar_src && cd ~/lidar_src && git clone https://github.com/Slamtec/sllidar_ros2.git && cd sllidar_ros2 && git checkout 34300099fadfc772965962dec837bf436706188f
ln -sfn ~/lidar_src/sllidar_ros2 ~/xe_ws/src/sllidar_ros2
cd ~/xe_ws && colcon build --symlink-install --packages-select sllidar_ros2 xe_that
```

Hướng: datasheet C1 (hình 2-4) lấy trục x = phía **đối diện** dây cáp, còn `sllidar_ros2` phát góc `π − góc lidar` nên
+x của lan quét ROS chỉ về **phía dây cáp**. Dây cáp C1 trên xe chạy ra **sau** → `lidar_quay_do:=180` (mặc định).
Node `loc_lidar` (Pi) xoay lan quét về hệ xe, bỏ góc phía sau (`goc_bo_sau_do`, mặc định 90°: người đẩy xe đứng sau)
và tia gần hơn `bo_gan_m` (0.10 m: dây, bo mạch trên chính xe, đo được 2.5–8 cm), tia bỏ = NaN. Nửa sau xe dùng ngưỡng
riêng `bo_gan_sau_m` (0.20 m): chỉ bỏ tia gần (dây), tia xa hơn vẫn lấy, nên muốn quét 360° thì đặt `goc_bo_sau_do:=0`.
Đo trên xe7 06/11/2026: dây chắn ~20° quanh chính sau xe (~40 tia, gần nhất 8.7 cm), không có tia nào từ 0.20 đến 0.40 m;
sau lọc nửa sau còn 291/360 tia có số, gần nhất 0.41 m. Tia bị dây chặn hẳn không có giá trị xa, SLAM bù khi xe xoay.

Pi (`/xe_that/scan_tho` frame `xe_that/lidar_c1` → `/xe_that/scan_pi` frame `xe_that/lidar_quet`, 720 tia, 10 Hz).
Laptop chạy `lidar_xe` chép **một** bản `/xe_that/scan_pi` sang `/xe_that/scan` cho rf2o, SLAM, Nav2, RViz. Mỗi node
đọc thẳng lan quét của Pi thì Pi phải gửi thêm một bản qua Wi-Fi: Nav2 có 6 node đọc → Wi-Fi trường nghẽn, ping Pi
~1.5 s, rf2o chỉ nhận 0.5 lan quét/s (29/10/2026). Pi:

```bash
ros2 launch xe_that lidar.launch.py                       # vẽ bản đồ: bỏ 90° phía sau
ros2 launch xe_that lidar.launch.py goc_bo_sau_do:=0      # giữ cả vòng, nửa sau chỉ bỏ tia < 0.20 m (xe tự chạy, hoặc quét 360°)
ros2 param set /xe_that/loc_lidar bo_gan_sau_m 0.6        # đang đẩy xe mà người đứng sau: nâng ngưỡng cho khỏi dính người
ros2 param set /xe_that/loc_lidar goc_bo_sau_do 0.0       # đổi khi đang chạy
```

Laptop (cùng Wi-Fi, domain 6): rf2o (odometry chỉ từ lidar) + slam_toolbox + RViz + `robot_state_publisher` của xe thật.
Lái bằng phím trong `app_xe` (hoặc đẩy tay), chậm, quay chậm, đi hết phòng rồi về chỗ cũ (đóng vòng), rồi lưu bản đồ:

```bash
source ~/learnspaces/robot/mobile_robot/ros2/install/setup.bash && export ROS_DOMAIN_ID=6     # mỗi terminal laptop
ros2 launch xe_mecanum ban_do.launch.py ten:=xe_that sim:=false
ros2 run xe_mecanum app_xe --ros-args -p ten:=xe_that                                         # terminal khác
ros2 run nav2_map_server map_saver_cli -f ~/learnspaces/robot/mobile_robot/ros2/xe_mecanum/ban_do/phong_moi     # terminal khác
```

**App `app_xe`** (PyQt5, process riêng): bản đồ, điểm lidar, xe, tọa độ, tốc độ động cơ. Giữ ↑↓ hoặc W S để tiến lùi, ←→
hoặc A D để xoay; `+ -` đổi tốc độ 15–50 % (mặc định 20 %, `thong_so.yaml` `gioi_han.xung_phim`). Mỗi nhịp 0.1 s bánh
đổi tối đa 0.1 xung. Không bấm phím thì app không phát gì lên `cmd_vel`; nhả phím thì về 0, gửi 3 lần 0 rồi im; rời
cửa sổ (Alt+Tab) hoặc đóng app thì xe dừng. Lái phím cần motor chạy `het_han:=0.5`, tốt nhất bật bằng `~/chay_xe.sh`.

Lệnh đầy đủ cho cả 3 xe: `command_lidar.md`. `./dong_bo_pi.py <xe>` chép `xe_that` lên Pi, build, ghi `~/chay_xe.sh`;
sai hostname hoặc domain thì dừng, chưa ghi gì. `~/chay_xe.sh` bật nền bằng `setsid` một launch `chay_xe.launch.py`
= lidar (`goc_bo_sau_do:=0`) + motor (`het_han:=0.5`), log `~/chay_xe.log`; `~/chay_xe.sh tat` tắt cả hai. Chạy tay
`ros2 launch xe_that chay_xe.launch.py` cũng vậy; node Pi đang chạy thì launch từ chối (hai node giành GPIO, cổng lidar).

**Tọa độ `/xe_that/pose_ban_do`** (`Float64MultiArray [x, y, theta]` m, m, rad, 10 Hz, cùng định dạng `/xe1/pose`): node
`toa_do_xe` đọc TF `xe_that/map → xe_that/base_link`. `map → odom` do slam_toolbox phát lúc quét, AMCL phát lúc dẫn đường;
`odom → base_link` do rf2o phát. Không dùng `/amcl_pose` vì AMCL chỉ cập nhật khi xe đi ≥ 5 cm hoặc quay ≥ 0.1 rad, và
lúc quét không có AMCL. Lidar đứt thì TF dừng, stamp đứng yên quá 1 s (đo bằng giờ laptop, stamp theo đồng hồ Pi) thì
ngừng phát, không lặp số cũ.

Đã chạy 27/10/2026: laptop nhận `/xe_that/scan` 9.5 Hz, trễ Pi → laptop ~0.1 s; 180/720 tia sau bị bỏ, không còn điểm
nào của chính xe; TF `xe_that/map → odom → base_link → lidar_quet` đủ.

## 7. Chỉ điểm cho xe thật tự đi (Nav2)

Xe thật chỉ chạy **một mức xung 0.2** (user 27/10/2026): `doi_xung` chặn bánh nhanh nhất ở 0.2 và nâng lệnh nhỏ lên
đúng 0.2 (xung 0.1 motor đứng yên), lệnh gần 0 thì dừng. Đo trên sàn: xung 0.2 ≈ 0.19 m/s, đi thẳng.
Node motor chạy với `het_han:=0.5`: mất lệnh 0.5 s (Wi-Fi rớt) thì tự dừng; gửi lệnh tay thì để mặc định (giữ mãi).
Lệnh chạy nhanh hơn 3 lệnh Pi dưới đây: `~/chay_xe.sh` (mục 6), rồi `dan_duong` trên laptop.

```bash
# Pi, terminal 1: lidar giữ cả vòng (không còn người đứng sau)
ros2 launch xe_that lidar.launch.py goc_bo_sau_do:=0
# Pi, terminal 2: motor (cắm 12V)
ros2 launch xe_that xe_that.launch.py het_han:=0.5
# Laptop: bản đồ đã lưu; xe đặt ở ĐÂU cũng được, tự tìm vị trí + hướng
source ~/learnspaces/robot/mobile_robot/ros2/install/setup.bash && export ROS_DOMAIN_ID=6
ros2 launch xe_mecanum dan_duong.launch.py ten:=xe_that sim:=false ban_do:=$HOME/learnspaces/robot/mobile_robot/ros2/xe_mecanum/ban_do/phong_moi.yaml
```

**Tự định vị** (user + thầy 27/10/2026, node `tu_dinh_vi`): xe đứng yên, laptop so lan quét với **toàn bản đồ** (mọi ô
10 cm × mọi hướng 3°, rồi tìm mịn), chỗ khớp ≥ 70 % và giữ nguyên qua 3 lan quét thì gửi cho AMCL (như bấm "2D Pose
Estimate"); log in `TIM THAY XE: x … y … huong …`. Xe bị dời sau khi mở: lan quét trùng < 50 % ở vị trí AMCL 3 s liền
→ tự tìm lại. `MO HO` trên log = phòng có 2 chỗ khớp như nhau → kiểm trên RViz, sai thì bấm **2D Pose Estimate**. Biết
trước chỗ xe thì thêm `x:= y:= yaw:=`. Lúc tìm nên đứng cách xe > 1 m (người sát xe che bớt lan quét). Gazebo:
`kiem_chung/ket_qua_tu_dinh_vi.txt` (6/6, lệch 3–4 cm; AMCL có sẵn đứng yên chỉ 2/6). Xe thật 27/10: trùng 87–89 %.
Dây/bo mạch sau lidar che khoảng 60–90° phía sau xe (lidar không thấy xa phía đó), muốn quét đủ 360° thì đi dây thấp hơn
mặt quét (cao ~13 cm).

App: kéo chuột trái trên bản đồ (hoặc bấm điểm rồi bấm hướng) → xe tự tìm đường; đích trên ô vật, ô chưa biết hoặc khi
chưa mở `dan_duong` thì app từ chối và báo. Hủy: nút **Huy dich**, Space, hoặc bấm phím chạy. Nav2 luôn chạy xung 0.2,
thanh tốc độ chỉ tác động lên lái phím. RViz vẫn mở làm dự phòng: **Nav2 Goal**, **2D Pose Estimate**, nút **Cancel** ở
bảng Navigation 2. Không tắt `ban_do.launch.py` trước thì 2 bên cùng phát `map → odom`.

Sau khi hủy đích, `velocity_smoother` còn phát Twist 0 khoảng 1.3 s; `doi_xung` chỉ chuyển lệnh 0 đầu tiên, nếu không các
lệnh 0 sẽ đè lệnh phím làm bánh cà giật (đo trên Gazebo 06/11/2026: 10 Twist sau hủy, còn đúng 1 lệnh 0 tới `cmd_vel`).

## 8. Hotspot laptop

Wi-Fi lớp nghẽn thì dùng hotspot `xe_lab` do laptop phát (5 GHz kênh 36, 2.4 GHz có cả chục mạng chồng kênh), laptop lấy
internet qua USB 4G. `./dong_bo_pi.py <xe> --hotspot` thêm `/etc/netplan/61-xe-lab.yaml` (quyền 600, không đổi Wi-Fi cũ)
và `~/vao_hotspot.sh` trên Pi. Thứ tự cố định vì bật hotspot xong laptop rời mạng cũ, không SSH vào Pi được nữa: khai Pi,
chạy `vao_hotspot.sh`, `./hotspot_laptop.sh bat`, Pi vào `xe_lab`, rồi mới `~/chay_xe.sh` (node phải khởi động sau khi
đổi mạng). `select_network` chỉ đổi trong RAM nên khởi động lại Pi là về như cũ. Máy khách vào hotspot đọc được topic
nhưng không ra được internet (`iptables -I FORWARD -i wlp2s0 -j REJECT`). **Chưa thử trên phần cứng thật.**
