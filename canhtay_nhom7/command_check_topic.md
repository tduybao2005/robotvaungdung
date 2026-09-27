# Lệnh kiểm tra topic (canhtay_nhom7)

Chạy Gazebo (terminal 1, để yên):

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/ros2
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch canhtay_nhom7 gazebo.launch.py            # them headless:=true neu khong can cua so 3D
```

Terminal 2 (mọi lệnh bên dưới): `source /opt/ros/jazzy/setup.bash`

> Nếu máy đang chạy cùng lúc Gazebo của `canhtay_moi`: terminal chạy Gazebo đặt
> `export ROS_DOMAIN_ID=2 GZ_PARTITION=canhtay_nhom7` trước khi launch (hoặc dùng
> `ket_noi_tu_xa/chay_may_robot.sh bat`, script tự đặt), terminal gõ lệnh đặt `export ROS_DOMAIN_ID=2`.
>
> Gõ lệnh từ **máy khác** (qua Tailscale hoặc cùng LAN, ROS 2 Humble/Jazzy): chỉ cần
> `source /opt/ros/<humble|jazzy>/setup.bash` và `export ROS_DOMAIN_ID=2`, mọi lệnh bên dưới giữ nguyên.
> Qua Tailscale thì terminal Gazebo trên máy robot phải `source ket_noi_tu_xa/mo_cho_ban.sh` trước khi
> launch (xem `ket_noi_tu_xa/README.md`). Lần `ros2 topic list` đầu tiên có thể trống, gõ lại sau vài giây.

## 0. Kiểm tra nhanh trước khi test

```bash
ros2 topic list
ros2 topic info /joint_states
```

Phải thấy `/arm_controller/joint_trajectory`, `/joint_states`, `/tf`, `/tcp_pose`,
`/model/canhtay_nhom7/pose`.

## 1. Điều khiển góc khớp

Luôn gửi **đủ 6 tên**, `joint_5`, `joint_6` luôn `0.0` (thiếu tên thì controller từ chối cả lệnh).
Góc tính bằng radian, mỗi khớp trong **±1.5708** (±90°) quanh tư thế base (cả tay dựng đứng).

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, 0.2, -0.3, -0.5, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

Về tư thế base:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

Ghi chú (mô hình CAD, không phải cánh tay thật): khớp 4 chỉ quay được khoảng −60°…+10° (−1.05…+0.17 rad) trước khi holder motor 5
đụng càng chữ U. Gazebo không kiểm va chạm giữa các khâu nên vẫn cho quay đủ ±90°.

## 2. Đọc góc khớp hiện tại

```bash
ros2 topic echo /joint_states --once
```

## 3. Đọc toạ độ từng link

```bash
for i in 1 2 3 4 5 6; do
  echo "--- link_$i ---"
  timeout 4 ros2 run tf2_ros tf2_echo base_link link_$i
done
```

Nếu 1 link báo `frame does not exist`, chạy lại riêng lệnh đó (chưa kịp discover, không phải lỗi thật):

```bash
ros2 run tf2_ros tf2_echo base_link link_6
```

Đây là **gốc hệ trục** từng link (nằm trên trục khớp), không phải đầu kìm. Ở tư thế base,
`link_6` ra khoảng `[0.034, 0.003, 0.343]` m.

## 4. Đọc toạ độ điểm cuối qua `/tcp_pose` (lấy từ plugin Gazebo, không qua động học)

```bash
ros2 topic echo /tcp_pose
```

Node `tcp_gazebo` đọc vị trí link `tcp` do plugin `gz-sim-pose-publisher-system` phát ra rồi đăng
lại thành `geometry_msgs/msg/PointStamped` (`frame_id = base_link`, mét). Ở tư thế base:
`x ≈ 0.03324, y ≈ 0.01843, z ≈ 0.42823`.

## 5. Đọc toạ độ điểm cuối thuần Gazebo (dữ liệu gốc của plugin)

```bash
ros2 topic echo /model/canhtay_nhom7/pose --once | grep -A5 'child_frame_id: canhtay_nhom7/tcp' | grep -E '^ *[xyz]:'
```

Chỉ in `x`, `y`, `z` (mét) của điểm cuối. Ở tư thế base: `x ≈ 0.03324, y ≈ 0.01843, z ≈ 0.42823`.

Plugin `gz-sim-pose-publisher-system` phát vị trí mọi link lên `/model/canhtay_nhom7/pose`, và
`gazebo.launch.py` tự bắc cầu topic này sang ROS 2 (kiểu `tf2_msgs/msg/TFMessage`, **giữ tên link**
trong `child_frame_id`). Lệnh trên lọc đúng phần tử có tên `canhtay_nhom7/tcp`. Bên gz-transport tên là
`canhtay_nhom7::tcp`, qua cầu `::` đổi thành `/`. Khác `canhtay_moi` (`PoseArray` không có tên, phải
nhớ `poses[0]`).

## 6. Toàn bộ topic ở mục 5 (mọi link, cả hướng)

```bash
ros2 topic echo /model/canhtay_nhom7/pose --once
```
