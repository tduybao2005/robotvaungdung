# Lệnh kiểm tra topic ({{TEN}})

Mỗi terminal (máy cùng mạng với máy thầy):

```bash
source /opt/ros/jazzy/setup.bash      # hoac humble
export ROS_DOMAIN_ID={{DOMAIN}}
```

## 0. Kiểm tra nhanh

```bash
ros2 topic list
```
Phải thấy `/arm_controller/joint_trajectory`, `/joint_states`, `/tf`, `/tcp_pose`, `/model/{{GOI}}/pose`. Lần đầu trống thì gõ lại sau vài giây.

## 1. Điều khiển góc khớp

Luôn gửi **đủ {{SO_KHOP}} tên**. Góc tính bằng radian, mỗi khớp trong **±1.5708** (±90°).

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: {{DS_KHOP_YAML}},
  points: [{positions: {{VI_DU_VI_TRI}}, time_from_start: {sec: 2}}]}"
```

Về dáng base:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: {{DS_KHOP_YAML}},
  points: [{positions: {{VE_0}}, time_from_start: {sec: 2}}]}"
```

## 2. Đọc góc khớp hiện tại

```bash
ros2 topic echo /joint_states --once
```

## 3. Đọc toạ độ điểm cuối (`/tcp_pose`, lấy từ plugin Gazebo)

```bash
ros2 topic echo /tcp_pose
```
Ở dáng base: `{{TCP_M}}` (mét).

## 4. Đọc điểm cuối thuần plugin Gazebo

```bash
ros2 topic echo /model/{{GOI}}/pose --once | grep -A5 'child_frame_id: {{GOI}}/tcp' | grep -E '^ *[xyz]:'
```

## 5. Thử chặn giới hạn

Mọi khớp vượt giới hạn: mọi khớp dừng đúng ở ±90° (không có sàn chặn giữa đường):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: {{DS_KHOP_YAML}},
  points: [{positions: {{VUOT_GIOI_HAN}}, time_from_start: {sec: 2}}]}"
```

Lệnh trong tầm đưa đầu tay xuống dưới mặt đế: tay đi hết tới đích, `/tcp_pose` có z âm (không có sàn):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: {{DS_KHOP_YAML}},
  points: [{positions: {{VI_DU_DUOI_DE}}, time_from_start: {sec: 2}}]}"
```

Sau đó lệnh về base ở mục 1 vẫn chạy bình thường.
