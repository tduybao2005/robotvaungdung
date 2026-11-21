# Lệnh kiểm tra topic (CT3_Robot_2)

Mỗi terminal (máy cùng mạng với máy thầy):

```bash
source /opt/ros/jazzy/setup.bash      # hoac humble
export ROS_DOMAIN_ID=4
```

## 0. Kiểm tra nhanh

```bash
ros2 topic list
```
Phải thấy `/arm_controller/joint_trajectory`, `/joint_states`, `/tf`, `/tcp_pose`, `/model/ct3_robot_2/pose`. Lần đầu trống thì gõ lại sau vài giây.

## 1. Điều khiển góc khớp

Luôn gửi **đủ 4 tên**. Góc tính bằng radian, mỗi khớp trong **±1.5708** (±90°).

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4],
  points: [{positions: [0.3, 0.2, 0.3, -0.3], time_from_start: {sec: 2}}]}"
```

Về dáng base:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4],
  points: [{positions: [0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

## 2. Đọc góc khớp hiện tại

```bash
ros2 topic echo /joint_states --once
```

## 3. Đọc toạ độ điểm cuối (`/tcp_pose`, lấy từ plugin Gazebo)

```bash
ros2 topic echo /tcp_pose
```
Ở dáng base: `x ≈ 0.25831, y ≈ -0.01600, z ≈ 0.25112` (mét).

## 4. Đọc điểm cuối thuần plugin Gazebo

```bash
ros2 topic echo /model/ct3_robot_2/pose --once | grep -A5 'child_frame_id: ct3_robot_2/tcp' | grep -E '^ *[xyz]:'
```

## 5. Thử chặn giới hạn

Mọi khớp vượt giới hạn: mọi khớp dừng đúng ở ±90° (không có sàn chặn giữa đường):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4],
  points: [{positions: [3.0, 3.0, 3.0, 3.0], time_from_start: {sec: 2}}]}"
```

Lệnh trong tầm đưa đầu tay xuống dưới mặt đế: tay đi hết tới đích, `/tcp_pose` có z âm (không có sàn):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4],
  points: [{positions: [0.0, 0.0, -1.5, 0.0], time_from_start: {sec: 2}}]}"
```

Sau đó lệnh về base ở mục 1 vẫn chạy bình thường.
