# Lệnh kiểm tra topic

Chạy Gazebo:

```bash
ros2 launch canhtay_kit gazebo.launch.py
```

## 0. Kiểm tra nhanh trước khi test

```bash
ros2 topic list
ros2 topic info /joint_states
```

## 1. Điều khiển góc khớp

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, -0.2, 0.1, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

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
ros2 run tf2_ros tf2_echo base_link link_1
```

## 4. Đọc toạ độ điểm cuối qua `/tcp_pose` (node của project, tính qua `dong_hoc.tcp()`)

```bash
ros2 topic echo /tcp_pose
```

## 5. Đọc toạ độ điểm cuối thuần Gazebo (không qua tính toán, dữ liệu gốc của plugin)

```bash
ros2 topic echo /model/canhtay_kit/pose --once | grep -m1 -A3 'position:' | grep -E '^ *[xyz]:'
```

Chỉ in `x`, `y`, `z` (mét, so với `base_link`) của điểm cuối. Ở tư thế base: `x ≈ 0.29872, y ≈ -0.01969, z ≈ 0.21780`.

Plugin `gz-sim-pose-publisher-system` phát vị trí các link lên `/model/canhtay_kit/pose`, và
`gazebo.launch.py` tự bắc cầu topic này sang ROS 2 (kiểu `geometry_msgs/msg/PoseArray`). Điểm cuối là
`poses[0]`, nên lệnh trên lấy khối `position` **đầu tiên**. `PoseArray` không có trường tên, phải
nhớ đúng thứ tự chứ không lọc theo tên được.

## 6. Toàn bộ topic ở mục 5 (mọi link, cả hướng)

```bash
ros2 topic echo /model/canhtay_kit/pose --once
```
