# Định nghĩa dữ liệu 5 topic thật của CT3_Robot_1 (không kèm code publish/subscribe)

## Đọc file nào để làm gì

| Mục đích | Đọc file |
|---|---|
| Viết node điều khiển / đọc topic (rqt, `rclpy`, `rclcpp`…) | `TOPIC_DIEU_KHIEN.md` + `msg/` (cùng thư mục này) |
| Gốc toạ độ, dáng base, hướng trục, giới hạn min/max | `GOC_KHOP.md` (cùng thư mục) |
| Lệnh test từng topic + kết quả chạy thật | `CHUNG_MINH_TOPIC.md` (cùng thư mục) |
| Cài môi trường | `CAI_DAT.md` (thư mục gốc gói) |
| Đo chiều dài khâu / xem hình dạng | `cad/CT3_Robot_1.STEP` (thư mục gốc gói) |

Thư mục này **không có Node, không có Publisher/Subscriber**, chỉ có tên topic thật và kiểu dữ liệu (`.msg`) của nó. Cả 5 topic dùng được thuần qua ROS 2, không cần biết gì về Gazebo bên dưới.

## 5 topic thật (lấy đúng từ hệ thống đang chạy, không đổi tên/kiểu)

| Topic | Kiểu gói tin | Chiều |
|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | ghi — **đủ 6 tên** |
| `/joint_states` | `sensor_msgs/msg/JointState` | đọc — góc 6 khớp |
| `/tf` | `tf2_msgs/msg/TFMessage` | đọc — gốc từng link (không phải điểm cuối) |
| `/tcp_pose` | `geometry_msgs/msg/PointStamped` | đọc — điểm cuối, lấy thẳng từ plugin Gazebo |
| `/model/ct3_robot_1/pose` | `tf2_msgs/msg/TFMessage` | đọc — dữ liệu thô của plugin (`ct3_robot_1/tcp` là điểm cuối) |

⚠️ Lệnh thiếu tên khớp bị controller **từ chối toàn bộ** (không phải bỏ qua âm thầm).

## Cây message (file `.msg` trong `msg/`, bản sao từ ROS 2 Jazzy, đã bỏ giá trị mặc định)

```
trajectory_msgs/JointTrajectory
├── std_msgs/Header header
├── string[] joint_names
└── trajectory_msgs/JointTrajectoryPoint[] points
    ├── float64[] positions   (radian)
    ├── float64[] velocities
    ├── float64[] accelerations
    ├── float64[] effort
    └── builtin_interfaces/Duration time_from_start

sensor_msgs/JointState
├── std_msgs/Header header
├── string[] name
├── float64[] position   (radian)
├── float64[] velocity
└── float64[] effort

tf2_msgs/TFMessage
└── geometry_msgs/TransformStamped[] transforms
    ├── std_msgs/Header header        (header.frame_id = frame goc)
    ├── string child_frame_id         (frame con / ten link)
    └── geometry_msgs/Transform transform
        ├── geometry_msgs/Vector3 translation (x, y, z — met)
        └── geometry_msgs/Quaternion rotation (x, y, z, w)

geometry_msgs/PointStamped
├── std_msgs/Header header
└── geometry_msgs/Point point
    ├── float64 x   (met)
    ├── float64 y   (met)
    └── float64 z   (met)
```

Ghi chú: `msg/geometry_msgs/Quaternion.msg` đã bỏ giá trị mặc định. Trên kiểu thật, `x, y, z` mặc định `0` và **`w` mặc định `1`**.

## Cách dùng

**Không build thư mục này bằng colcon.** `msg/` chỉ là bản sao tham khảo. Build lại dưới tên gói khác thì kiểu sinh ra **không khớp** kiểu thật trên topic (ROS 2 so khớp theo tên gói đầy đủ, ví dụ `trajectory_msgs/msg/JointTrajectory`). Chỉ cần cài các gói ROS 2 chuẩn trong `package.xml`, có sẵn khi cài `ros-jazzy-desktop` / `ros-humble-desktop`.
