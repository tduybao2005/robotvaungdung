# Tổng quan — cánh tay hiện tại, cách gửi cho bạn khác dùng

## 1. ROS 2 / Gazebo hiện đang làm gì

- **URDF** (`canhtay_kit/urdf/canhtay.urdf.xacro`, sinh tự động từ CAD thật) mô
  phỏng trong **Gazebo Sim**, 6 khớp (`joint_1`..`joint_6`).
- Chỉ **khớp 1–4** điều khiển được (`arm_controller`, `joint_trajectory_controller`).
  **Khớp 5, 6 khoá cứng tại base** — không còn `command_interface`, không có topic
  điều khiển riêng.
- `joint_state_broadcaster` đọc góc cả 6 khớp, phát lên `/joint_states`.
- `robot_state_publisher` tự phát `/tf` (từng cặp cha-con link liền kề).
- Node riêng của project `tcp_pose` (`canhtay_kit/tcp_pose.py`) tính toạ độ điểm
  cuối qua `dong_hoc.py` (có DH bên trong), publish `/tcp_pose`.
- Link ảo `tcp` (khai báo tĩnh trong `urdf/tcp_native.xacro`, gắn cứng vào
  `link_6`) + plugin gốc của Gazebo `gz-sim-pose-publisher-system` tự đọc vị trí
  link đó, phát ra `/model/canhtay_kit/pose` (gz-transport, `gazebo.launch.py` đã
  tự bắc cầu sẵn sang ROS 2).
- Chạy tất cả chỉ bằng: `ros2 launch canhtay_kit gazebo.launch.py`

## 2. Cách bạn khác sẽ điều khiển

Không đưa code điều khiển — bạn ấy **tự viết publisher/subscriber riêng** (rqt,
`rclpy`, `rclcpp`, ngôn ngữ nào cũng được miễn đúng ROS 2), dựa vào tên topic +
định dạng gói tin đã cung cấp:

1. Publish góc mục tiêu lên `/arm_controller/joint_trajectory` → tay di chuyển
2. Subscribe `/joint_states` → biết góc khớp hiện tại
3. Subscribe `/tcp_pose` hoặc `/model/canhtay_kit/pose` → biết toạ độ điểm cuối
4. Tự dựng bảng DH riêng nếu cần (đo từ file STEP + `GOC_KHOP.md`)

## 3. Yêu cầu / danh sách topic

| Topic | Kiểu gói tin | Chiều |
|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | ghi — chỉ `joint_1..joint_4` |
| `/joint_states` | `sensor_msgs/msg/JointState` | đọc — góc 6 khớp |
| `/tf` | `tf2_msgs/msg/TFMessage` | đọc — toạ độ gốc từng link (không phải điểm cuối) |
| `/tcp_pose` | `geometry_msgs/msg/PointStamped` | đọc — điểm cuối, qua `dong_hoc.py` |
| `/model/canhtay_kit/pose` | `geometry_msgs/msg/PoseArray` | đọc — điểm cuối, thuần Gazebo |

Chi tiết field từng kiểu, ví dụ lệnh CLI: xem `goi_gui_ban/gazebo_ros2/TOPIC_DIEU_KHIEN.md`.

## 4. Đóng gói gửi bạn khác (`canhtay_moi/goi_gui_ban/`)

| | |
|---|---|
| `freecad/canhtay_tu_the_base.FCStd`, `.step` | Thiết kế 3D — mở FreeCAD, hoặc STEP cho CAD khác |
| `gazebo_ros2/TOPIC_DIEU_KHIEN.md` | Tên topic + định dạng gói tin + ví dụ lệnh |
| `gazebo_ros2/MANG_FLOAT32.md` | Rút gọn dạng mảng số, cho bên không dùng ROS 2 |
| `gazebo_ros2/topic/` (+ `topic.zip`) | `msg/` (bản sao `.msg` thật), `README.md`, `GOC_KHOP.md`, `CHUNG_MINH_TOPIC.md` |
| `CAI_DAT.md` | Lệnh cài FreeCAD, ROS 2, Gazebo |

**Không gửi**: bảng DH, code tính động học (`dong_hoc.py`), code publish/subscribe,
file URDF/mesh/world của cánh tay trong ROS 2/Gazebo. Bên nhận chỉ có tên topic +
định dạng gói tin + file CAD — tự làm phần còn lại.

## 5. Cách đọc toạ độ điểm cuối

2 topic độc lập, đã kiểm chứng khớp nhau (lệch dưới `1e-6` m):

- **`/tcp_pose`** — đơn giản nhất, 1 điểm `(x, y, z)` sẵn, tính qua DH của project
- **`/model/canhtay_kit/pose`** — thuần Gazebo, không qua tính toán, nhưng là
  **mảng** toạ độ tất cả link, phải lấy đúng `poses[0]` (không có trường tên)

Không dùng `/tf` trực tiếp cho việc này — nó chỉ ra gốc `link_6`, lệch ~86mm so
với đầu ngón kìm thật.

Gốc toạ độ chung cho cả 2 topic trên: tâm mặt đế xoay, trục Z thẳng đứng lên trên
(chi tiết + góc base + hướng trục từng khớp + giới hạn min/max: `GOC_KHOP.md`).
