# Kết nối mạng — sinh viên nối vào 2 cánh tay

| Cánh tay | Terminal | `ROS_DOMAIN_ID` | `GZ_PARTITION` (host.sh tự đặt) |
|---|---|---|---|
| CT3_Robot_1 | `bash host.sh 1` | **3** | `ct3_robot_1_3` |
| CT3_Robot_2 | `bash host.sh 2` | **4** | `ct3_robot_2_4` |

## Cách hoạt động

- Máy thầy và máy sinh viên **cùng một mạng**. ROS 2 tự tìm nhau bằng multicast, nên sinh viên **chỉ cần** `export ROS_DOMAIN_ID=...`, không cài script, không sửa `.bashrc`.
- Mỗi cánh tay một `ROS_DOMAIN_ID` riêng, nên hai cánh tay dùng **cùng tên topic** mà không lẫn.
- Mỗi Gazebo một `GZ_PARTITION` riêng, nên 2 Gazebo trên cùng máy không thả nhầm robot vào thế giới của nhau.
- `host.sh` bỏ mọi cấu hình DDS lạ trong `.bashrc` của máy thầy (`RMW_IMPLEMENTATION`, `CYCLONEDDS_URI`, `ROS_LOCALHOST_ONLY`, …). Máy thầy luôn dùng Fast DDS mặc định và phát ra cả mạng.

## Phía sinh viên

Cần ROS 2 Humble hoặc Jazzy. Mỗi terminal:

```bash
source /opt/ros/humble/setup.bash       # hoac jazzy
export ROS_DOMAIN_ID=3                  # 3 = CT3_Robot_1, 4 = CT3_Robot_2
ros2 topic list
```

Lần gõ đầu có thể trống. Gõ lại sau vài giây là thấy `/arm_controller/joint_trajectory`, `/joint_states`, `/tcp_pose`. Nhiều sinh viên cùng một ID là cùng điều khiển một cánh tay, lệnh người sau đè lệnh người trước.

## Không thấy topic hoặc bị treo — kiểm theo thứ tự

1. Gõ lại `ros2 topic list` sau 3–5 giây.
2. Hai máy có cùng mạng không: `ping <IP máy thầy>` (IP in ở khung đầu terminal `host.sh`).
3. Wi-Fi trường/quán hay bật **cách ly máy khách** (AP/client isolation): ping không thông, hoặc thông mà vẫn không thấy topic. Khi đó dùng mạng khác: router riêng, điện thoại phát Wi-Fi, hoặc dây LAN.
4. Biến DDS phía sinh viên: `env | grep -E "RMW|CYCLONE|ROS_LOCALHOST|DISCOVERY_RANGE|STATIC_PEERS|FASTRTPS"` phải trống (riêng `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` hoặc `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` thì được). Có biến lạ thì `unset` nó rồi `pkill -9 -f ros2cli.daemon`.
5. `ros2 topic list` bị treo: `pkill -9 -f ros2cli.daemon` rồi gõ lại. Nguyên nhân là daemon nền cũ của `ros2`, sinh ra từ cấu hình khác.
6. Tường lửa máy thầy: nếu `sudo ufw status` báo `active` thì chạy `sudo ufw allow from 192.168.1.0/24` (đổi dải theo IP máy thầy).
7. Máy sinh viên Windows chạy ROS trong WSL2: WSL2 mặc định không nằm trong mạng LAN. Thêm `networkingMode=mirrored` vào mục `[wsl2]` của `%UserProfile%\.wslconfig` rồi `wsl --shutdown`, hoặc dùng máy ảo chế độ **bridged**.
8. `topic list` thấy topic mà `echo` treo: Gazebo máy thầy đã tắt (daemon `ros2` vẫn nhớ danh sách cũ). Xem terminal `host.sh` rồi chạy lại.

Humble nối với Jazzy thỉnh thoảng in `sequence size exceeds remaining buffer`. Cảnh báo này vô hại, dữ liệu vẫn về đủ.

## (Tuỳ chọn) Sinh viên ở mạng khác — Tailscale

`host.sh` tự nạp `mo_cho_ban.sh`. Máy thầy không cài Tailscale thì script này không làm gì. Nếu cần cho sinh viên ở xa vào:

1. Thầy cài Tailscale và đăng nhập.
2. Mời sinh viên vào tailnet (trang quản trị → Users → Invite). Không dùng nút "Share" máy.
3. Sinh viên cài Tailscale rồi `sudo tailscale up`.
4. Mỗi khi có máy mới vào tailnet: Ctrl+C rồi chạy lại `bash host.sh 1` và `bash host.sh 2`. Danh sách máy chỉ được đọc lúc khởi động.

Phía sinh viên vẫn chỉ cần `export ROS_DOMAIN_ID=...`.
