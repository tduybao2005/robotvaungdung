# Topic ROS 2 / Gazebo của CT3_Robot_1

File này chỉ liệt kê topic điều khiển/đọc dữ liệu khi chạy trong Gazebo, kèm định dạng gói tin. Không kèm URDF, mesh, bảng DH, code động học hay code publish/subscribe: bạn tự viết node theo framework của mình. Bản sao `.msg` nằm ở `gazebo_ros2/topic/msg/`.

Khớp đánh số `joint_1`, `joint_2`, `joint_3`, `joint_4`, `joint_5`, `joint_6`, đơn vị **radian**. Hướng trục và giới hạn: `gazebo_ros2/topic/GOC_KHOP.md`.

| Topic | Kiểu gói tin | Chiều |
|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | ghi — **đủ 6 tên** |
| `/joint_states` | `sensor_msgs/msg/JointState` | đọc — góc 6 khớp (~100 Hz) |
| `/tf` | `tf2_msgs/msg/TFMessage` | đọc — gốc từng link (không phải điểm cuối) |
| `/tcp_pose` | `geometry_msgs/msg/PointStamped` | đọc — điểm cuối, **lấy thẳng từ plugin Gazebo** |
| `/model/ct3_robot_1/pose` | `tf2_msgs/msg/TFMessage` | đọc — dữ liệu thô của plugin: mọi link, có tên (`ct3_robot_1/tcp` là điểm cuối) |

## 1. Điều khiển khớp — `/arm_controller/joint_trajectory`

- Mỗi lệnh phải có **đủ 6 tên**: `[joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]`. Thứ tự tên tuỳ ý, giá trị viết theo đúng thứ tự tên.
- Lệnh thiếu tên bị controller **từ chối cả lệnh**, không khớp nào chạy.

```
trajectory_msgs/JointTrajectory
  string[] joint_names          # du 6 ten
  JointTrajectoryPoint[] points
    float64[] positions         # goc muc tieu (radian), cung thu tu joint_names
    duration  time_from_start   # vd 2 s
```

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, 0.2, -0.3, -0.5, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

### Lệnh vượt giới hạn

- Góc **vượt ±90°** → khớp đó chỉ quay tới **đúng giới hạn** rồi dừng. Các khớp chưa tới giới hạn vẫn quay tiếp tới đích của mình. Không báo lỗi.
- **Không có sàn hay vật cản**: tay đi tới đúng góc đã kẹp, kể cả khi đầu tay xuống **dưới mặt đế** (`/tcp_pose` có z âm). Gazebo không kiểm va chạm, kể cả giữa các khâu với nhau.
- Lệnh có `NaN`/`inf` bị bỏ, tay đứng yên.
- Lệnh mới luôn được nhận **bình thường**: không kẹt, Gazebo không tắt.
- Gốc toạ độ vẫn là mặt dưới đế (z = 0). Toạ độ điểm cuối luôn tính so với gốc này, kể cả khi z âm.

## 2. Đọc góc khớp — `/joint_states`

```
sensor_msgs/JointState
  std_msgs/Header header   (frame_id = "base_link")
  string[]  name           # joint_1, joint_2, joint_3, joint_4, joint_5, joint_6
  float64[] position       # radian
  float64[] velocity
  float64[] effort
```

Chạy trên LAN chung thì lọc `header.frame_id == "base_link"` để bỏ bản tin lạ.

## 3. Toạ độ điểm cuối

**`/tcp_pose`** (dùng cái này): `geometry_msgs/PointStamped`, `frame_id = "base_link"`, `point.x/y/z` (mét) là điểm giữa đoạn hai ngón kìm chạm nhau. Node `tcp_gazebo` lấy giá trị **trực tiếp từ plugin Gazebo** `gz-sim-pose-publisher-system` (vị trí link `tcp` trong bộ giải vật lý), không qua động học/DH.

**`/model/ct3_robot_1/pose`**: dữ liệu thô của plugin, kiểu `tf2_msgs/TFMessage`. Mỗi phần tử `transforms[i]` có `child_frame_id` là tên link. Chọn phần tử có tên `ct3_robot_1/tcp`, không dựa vào thứ tự mảng (`header.frame_id = "ct3_robot_1"`).

`/tf` chỉ phát từng cặp cha–con liền kề (`base_link→link_1→…`), không có điểm cuối.
