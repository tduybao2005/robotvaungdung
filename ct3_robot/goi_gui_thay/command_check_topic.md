# Lệnh kiểm tra topic trên máy thầy (2 robot)

Mở terminal mới (Gazebo đang chạy ở `bash host.sh 1` / `bash host.sh 2`):

```bash
source /opt/ros/jazzy/setup.bash && source ~/.cache/ct3_robot/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=3          # 3 = CT3_Robot_1, 4 = CT3_Robot_2
```

## Kiểm tự động (cánh tay sẽ tự di chuyển — đừng chạy khi sinh viên đang điều khiển)

```bash
ros2 run ct3_robot_1 kiem_gazebo          # topic + diem cuoi tai base + lenh thieu ten bi tu choi
ros2 run ct3_robot_1 kiem_gioi_han        # vuot +-90 do, gui lai, dau tay duoi mat de, so /tcp_pose voi dap an (~3 phut)
ros2 run ct3_robot_1 kiem_cong_lenh       # tung khop vuot ca hai phia + lenh NaN bi bo (~3 phut)
```

Robot 2: `export ROS_DOMAIN_ID=4` rồi thay `ct3_robot_1` bằng `ct3_robot_2`. Mỗi lệnh in `OK`/`FAIL` từng bước, cuối cùng `TAT CA DAT.`.

## Gõ tay

```bash
ros2 topic list
ros2 topic echo /joint_states --once
ros2 topic echo /tcp_pose --once
```

CT3_Robot_1 (6 khớp, `joint_5` / `joint_6` luôn gửi 0.0):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, 0.2, -0.3, -0.5, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

CT3_Robot_2 (4 khớp):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4],
  points: [{positions: [0.3, 0.2, 0.3, -0.3], time_from_start: {sec: 2}}]}"
```

Về base: gửi lại lệnh trên với mọi `positions` = `0.0`.

Lệnh tương tự cho sinh viên (kèm thử giới hạn / đầu tay dưới mặt đế) nằm ở `gui_sinh_vien/ct3_robot_1/command_check_topic.md` và `gui_sinh_vien/ct3_robot_2/command_check_topic.md`.
