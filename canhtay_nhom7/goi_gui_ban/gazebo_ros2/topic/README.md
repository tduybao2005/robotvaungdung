# Định nghĩa dữ liệu 5 topic thật của cánh tay nhom7 (không kèm code publish/subscribe)

## Đọc file nào để làm gì

| Mục đích | Đọc file | Mở ở đâu |
|---|---|---|
| Viết node điều khiển / đọc topic (rqt, `rclpy`, `rclcpp`...) | `TOPIC_DIEU_KHIEN.md` + `msg/` | cùng thư mục file này (bản gốc ở `gazebo_ros2/`) |
| Góc base, hướng trục Z, giới hạn min/max từng khớp | `GOC_KHOP.md` | cùng thư mục file này |
| Xem lệnh test/chứng minh topic hoạt động đúng (kết quả chạy thật) | `CHUNG_MINH_TOPIC.md` | cùng thư mục file này |
| Cài môi trường (FreeCAD, ROS 2, Gazebo) | `CAI_DAT.md` | thư mục gốc gói gửi |
| Đo chiều dài khâu / xem hình dạng cánh tay | `freecad/canhtay_nhom7_h.step` (hoặc `.FCStd`) | thư mục gốc gói gửi |

Thư mục này **không có Node, không có Publisher/Subscriber nào cả** — chỉ có tên topic thật +
kiểu dữ liệu (`.msg`) của nó. Bên nhận tự viết publisher/subscriber theo ngôn ngữ/framework của
mình và tự truyền giá trị vào. Cả 5 topic đều dùng được thuần qua ROS 2 — không cần biết gì về
gz-transport/Gazebo bên dưới.

## 5 topic thật (lấy đúng từ project, không đổi tên/kiểu)

| Topic | Kiểu gói tin | Chiều |
|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | ghi — **đủ 6 tên**, `joint_5`, `joint_6` luôn `0.0` |
| `/joint_states` | `sensor_msgs/msg/JointState` | đọc — góc 6 khớp (~100 Hz) |
| `/tf` | `tf2_msgs/msg/TFMessage` | đọc — gốc từng link (không phải điểm cuối) |
| `/tcp_pose` | `geometry_msgs/msg/PointStamped` | đọc — điểm cuối, **lấy thẳng từ plugin Gazebo** |
| `/model/canhtay_nhom7/pose` | `tf2_msgs/msg/TFMessage` | đọc — dữ liệu thô của plugin: mọi link, có tên (`…tcp` là điểm cuối) |
| `/ve_2d/xoa` | `std_srvs/srv/Trigger` | gọi — xoá trang vẽ 2D (lượt mới) |

⚠️ Lệnh lên `/arm_controller/joint_trajectory` thiếu tên (ví dụ chỉ `joint_1..joint_4`) bị
controller **từ chối toàn bộ lệnh** (không phải bị bỏ qua âm thầm) — luôn gửi đủ 6 tên, hai vị trí
`joint_5`, `joint_6` để `0.0`.

## Toạ độ điểm cuối

**`/tcp_pose`** — dùng cái này: 1 điểm `(x, y, z)` (mét, `frame_id = base_link`) là điểm hai ngón kìm
chạm nhau. Nguồn là plugin **gốc của Gazebo** `gz-sim-pose-publisher-system`: URDF khai báo tĩnh 1
link `tcp` gắn cứng vào `link_6`, plugin tự đọc vị trí link đó trong bộ giải vật lý rồi phát ra;
node `tcp_gazebo` chỉ lọc đúng link `tcp` và chuyển tiếp — **không qua động học, không DH**.

**`/model/canhtay_nhom7/pose`** — dữ liệu thô của plugin (bắc cầu sẵn sang ROS 2 thành
`tf2_msgs/TFMessage`): mảng vị trí mọi link, mỗi phần tử có tên trong `child_frame_id`
(tên thật: `canhtay_nhom7/tcp`, `canhtay_nhom7/link_6`, …). Lọc phần tử có tên kết thúc bằng `tcp`,
không dựa vào thứ tự mảng.

`/tf` (do `robot_state_publisher` phát) chỉ có 6 cặp cha–con liền kề
`base_link→link_1→…→link_6` — gốc `link_6` nằm trên trục khớp 6, **không phải** đầu ngón kìm.

## Cây message (file .msg trong `msg/`, bản sao từ ROS 2 Jazzy, đã bỏ giá trị mặc định)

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

std_msgs/Header
├── builtin_interfaces/Time stamp
└── string frame_id
```

Ghi chú: `msg/geometry_msgs/Quaternion.msg` đã bỏ giá trị mặc định — trên kiểu thật của ROS 2,
`x, y, z` mặc định `0` và **`w` mặc định `1`**. Các file còn lại giống hệt bản gốc.

## Cách dùng

**Không build thư mục này bằng colcon** — `msg/` chỉ là bản sao tham khảo, không phải định nghĩa
dữ liệu riêng của project. Nếu tự build lại các file này dưới tên gói khác, kiểu dữ liệu sinh ra sẽ
**không khớp** với kiểu thật đang chạy trên topic (ROS 2 so khớp theo tên gói đầy đủ, ví dụ
`trajectory_msgs/msg/JointTrajectory`, không phải theo cấu trúc trường).

Muốn dùng cả **5 topic** chỉ cần cài đúng các gói ROS 2 chuẩn liệt kê trong `package.xml` — có
sẵn khi cài `ros-jazzy-desktop` (xem `CAI_DAT.md` ở thư mục gốc gói gửi).
