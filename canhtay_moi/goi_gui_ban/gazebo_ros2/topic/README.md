# Định nghĩa dữ liệu 5 topic thật (không kèm code publish/subscribe)

## Đọc file nào để làm gì

| Mục đích | Đọc file | Mở ở đâu |
|---|---|---|
| Prompt AI viết node điều khiển/đọc topic (rqt, `rclpy`...) | `TOPIC_DIEU_KHIEN.md` + `msg/` | `gazebo_ros2/` |
| Prompt AI mà không dùng ROS 2 (giao tiếp qua mảng số thô) | `MANG_FLOAT32.md` | `gazebo_ros2/` |
| Tự dựng bảng DH (đo chiều dài khâu) | `freecad/canhtay_tu_the_base.step` | thư mục gốc gói gửi |
| Tự dựng bảng DH (góc base, hướng trục Z, giới hạn min/max) | `GOC_KHOP.md` | `gazebo_ros2/topic/` (cùng thư mục file này) |
| Xem lệnh test/chứng minh topic hoạt động đúng | `CHUNG_MINH_TOPIC.md` | `gazebo_ros2/topic/` (cùng thư mục file này) |
| Cài môi trường (FreeCAD, ROS 2, Gazebo) | `CAI_DAT.md` | thư mục gốc gói gửi |

Thư mục này **không có Node, không có Publisher/Subscriber nào cả** — chỉ có tên
topic thật + kiểu dữ liệu (`.msg`) của nó. Bên nhận tự viết publisher/subscriber
theo ngôn ngữ/framework của họ (rqt, `rclpy`, `rclcpp`...) và tự truyền giá trị
vào. Cả 5 topic đều dùng được thuần qua ROS 2 — không cần biết gì về
gz-transport/Gazebo bên dưới.

⚠️ **Cập nhật 28/09/2026**: `/arm_controller/joint_trajectory` quản lý **đủ 6 khớp**, mọi
lệnh phải nêu **đủ 6 tên** `joint_1`..`joint_6`. Thiếu tên nào là **controller từ chối
toàn bộ lệnh** (không phải bị bỏ qua âm thầm), kể cả khi gửi 4 tên như tài liệu cũ.
`joint_5`, `joint_6` luôn gửi `0.0` (user chốt không dùng 2 khớp này). Không có
`/gripper_controller/joint_trajectory`.

## 5 topic thật (lấy đúng từ project, không đổi tên/kiểu)

| Topic | Kiểu gói tin | Chiều | Ghi chú |
|---|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | ghi (control) | `joint_names: [joint_1..joint_6]` — **đủ 6 tên**, `joint_5`/`joint_6` luôn `0.0` |
| `/joint_states` | `sensor_msgs/msg/JointState` | đọc | góc 6 khớp, ~100 Hz — `joint_5`, `joint_6` ở gần 0 khi mọi người giữ quy ước gửi 0 |
| `/tf` | `tf2_msgs/msg/TFMessage` | đọc | toạ độ **gốc từng link** — không phải điểm cuối, xem mục dưới |
| `/tcp_pose` | `geometry_msgs/msg/PointStamped` | đọc | toạ độ điểm cuối, **tính qua `dong_hoc.py`** (có DH bên trong) — xem mục dưới |
| `/model/canhtay_kit/pose` | `geometry_msgs/msg/PoseArray` | đọc | toạ độ điểm cuối, **thuần Gazebo, không qua tính toán nào** — xem mục dưới |

## Toạ độ điểm cuối — 2 CÁCH, không dùng `/tf` trực tiếp

⚠️ **Sai lầm hay gặp**: `tf2_echo base_link link_6` (hoặc tự ghép `/tf`) chỉ ra
**gốc hệ trục `link_6`** — một điểm quy chiếu đặt tại trục khớp 6, **không phải**
đầu ngón kìm thật. Đầu ngón kìm nằm cách gốc đó thêm **~86mm** theo hệ trục cục bộ
của `link_6` (điểm cố định, chốt từ vị trí hai ngón kìm chạm nhau trên CAD) — hai
điểm này lệch nhau thật sự, không phải sai số đo.

### Cách 1 — `/tcp_pose` (topic ROS 2, có tính toán bên trong)

Do node `tcp_pose` (tự chạy kèm `gazebo.launch.py`) subscribe `/joint_states` rồi
gọi `dong_hoc.tcp()` (bảng DH của project) tính ra, publish thẳng:

```
geometry_msgs/PointStamped
  std_msgs/Header header      (frame_id = "base_link")
  geometry_msgs/Point point   (x, y, z — met, toạ độ đầu ngón kìm)
```

Dùng bình thường qua `rclpy`/`rclcpp` như mọi topic ROS 2 khác.

### Cách 2 — `/model/canhtay_kit/pose` (thuần Gazebo, KHÔNG tính toán)

Khai báo tĩnh 1 link `tcp` trong URDF (gắn cứng vào `link_6`, offset ghi sẵn
trong XML, không phải công thức chạy lúc runtime), rồi để plugin **gốc của
Gazebo** (`gz-sim-pose-publisher-system`) tự đọc vị trí link đó từ bộ giải vật lý
và phát ra — không đi qua `dong_hoc.py`, không DH, không code project nào cả.

Nguồn gốc thật của topic này là **gz-transport** (khác hệ với ROS 2), nhưng
`gazebo.launch.py` đã **tự bắc cầu sẵn** sang ROS 2 mỗi lần chạy — bên nhận chỉ
cần biết đây là 1 topic ROS 2 bình thường, dùng `rqt`/`ros2 topic` như mọi topic
khác, không cần cài hay biết gì thêm về gz-transport:

```bash
ros2 topic echo /model/canhtay_kit/pose --once
```

```
geometry_msgs/PoseArray
  std_msgs/Header header
  geometry_msgs/Pose[] poses   (1 phần tử / link — poses[0] là "tcp")
```

⚠️ Khác `/tcp_pose`: `PoseArray` **không có trường tên** cho từng phần tử — phải
nhớ đúng **index 0 = tcp** (đã kiểm chứng thật, không có tài liệu chính thức nào
đảm bảo thứ tự này không đổi nếu URDF thay đổi sau này), không lọc theo tên được
như 4 topic ROS 2 kia.

### Cả 2 cách đều khớp nhau (đã kiểm chứng thật)

Tại tư thế base (q ≈ 0), 2 đường tính độc lập ra gần như đúng 1 điểm:

```
/tcp_pose                  (qua DH):     x=0.2987167  y=-0.0196942  z=0.2178022
/model/canhtay_kit/pose    (thuần Gazebo): x=0.2987163  y=-0.0196945  z=0.2178012
```

Lệch dưới `1e-6` m — chỉ là sai số số học, không phải 2 điểm khác nhau.

## Về `/tf` — toạ độ gốc từng link (không phải điểm cuối)

**Đã có sẵn, do Gazebo tự tính**, không phải động học tự viết tay: khi chạy
`gazebo.launch.py`, node `robot_state_publisher` (chuẩn ROS 2, không phải code
riêng của project) tự publish `/tf` từ `/joint_states` + hình học URDF.

`/tf` mang kiểu `tf2_msgs/msg/TFMessage` — 1 mảng `TransformStamped[]`. **Đã bắt
trực tiếp topic `/tf` lúc chạy Gazebo thật (22/09/2026) để xác nhận**: nó chỉ phát
6 cặp cha-con liền kề theo URDF, không có cặp `base_link → link_6` trực tiếp:

```
base_link → link_1
link_1     → link_2
link_2     → link_3
link_3     → link_4
link_4     → link_5
link_5     → link_6
```

Muốn lấy gốc hệ trục `link_6` (`base_link → link_6`, **không phải** đầu ngón kìm —
xem mục trên), **không tự lọc theo `child_frame_id`** — phải dùng thư viện
`tf2_ros` (`Buffer` + `TransformListener`, hoặc CLI
`ros2 run tf2_ros tf2_echo base_link link_6`), nó tự ghép 6 bước trên lại thành 1
transform. Đã test thật, ví dụ kết quả: `Translation: [0.214, -0.035, 0.210]` (mét)
— khác với `/tcp_pose` đúng bằng đoạn offset ~86mm nói trên.
`tf2_ros` là thư viện chuẩn ROS 2 lo việc ghép chuỗi, không phải công thức động
học tự viết tay.

## Cây message (file .msg trong `msg/`, bản sao y hệt từ ROS 2 Jazzy)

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
    ├── string child_frame_id         (frame con)
    └── geometry_msgs/Transform transform
        ├── geometry_msgs/Vector3 translation (x, y, z — met)
        └── geometry_msgs/Quaternion rotation (x, y, z, w)

geometry_msgs/PointStamped
├── std_msgs/Header header
└── geometry_msgs/Point point
    ├── float64 x   (met)
    ├── float64 y   (met)
    └── float64 z   (met)

geometry_msgs/PoseArray
├── std_msgs/Header header
└── geometry_msgs/Pose[] poses    (poses[0] = tcp)
    ├── geometry_msgs/Point position
    │   ├── float64 x   (met)
    │   ├── float64 y   (met)
    │   └── float64 z   (met)
    └── geometry_msgs/Quaternion orientation (x, y, z, w)

std_msgs/Header
├── builtin_interfaces/Time stamp
└── string frame_id
```

## Cách dùng

**Không build thư mục này bằng colcon** — `msg/` chỉ là bản sao tham khảo,
không phải định nghĩa dữ liệu riêng của project. Nếu tự build lại các file này
dưới tên gói khác, kiểu dữ liệu sinh ra sẽ **không khớp** với kiểu thật đang chạy
trên topic (ROS 2 so khớp theo tên gói đầy đủ, ví dụ
`trajectory_msgs/msg/JointTrajectory`, không phải theo cấu trúc trường).

Muốn dùng cả **5 topic** chỉ cần cài đúng các gói ROS 2 chuẩn liệt kê trong
`package.xml` — có sẵn khi cài `ros-jazzy-desktop` (xem `CAI_DAT.md` ở thư mục
gốc gói gửi). Không cần cài gì thêm cho `/model/canhtay_kit/pose` — bản chất là
gz-transport nhưng `gazebo.launch.py` đã tự bắc cầu sẵn, bên nhận chỉ thấy 1
topic ROS 2 bình thường.
