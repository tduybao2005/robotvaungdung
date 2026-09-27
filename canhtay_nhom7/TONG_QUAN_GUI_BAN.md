# Tổng quan — cánh tay nhom7 (chữ H khớp 3–4), cách gửi cho bạn khác dùng

## 1. ROS 2 / Gazebo đang làm gì

- **URDF** (`ros2/canhtay_nhom7/urdf/canhtay.urdf.xacro`) sinh tự động bởi
  `script/xuat_ros2_nhom7.py` từ CAD **bản H** (`mo_hinh/canhtay_nhom7_h.FCStd`), mô phỏng trong
  **Gazebo Sim**, 6 khớp (`joint_1`..`joint_6`). q = 0 đúng dáng lưu trong FreeCAD: tay trên + cẳng
  tay thẳng đứng, kìm chĩa lên. Giới hạn mọi khớp ±90°.
- **`arm_controller`** (`joint_trajectory_controller`) quản lý **đủ 6 khớp**, mỗi khớp có
  `command_interface` position. **Khớp 5, 6 khoá bằng quy ước gửi `0.0`** (không bỏ
  `command_interface` — bỏ đi thì khớp trôi theo trọng lực). Lệnh thiếu tên khớp bị từ chối cả lệnh
  (`allow_partial_joints_goal: false`).
- `joint_state_broadcaster` đọc góc cả 6 khớp, phát lên `/joint_states`.
- `robot_state_publisher` tự phát `/tf` (từng cặp cha–con link liền kề).
- Link ảo **`tcp`** (khai báo tĩnh trong URDF, gắn vào `link_6` tại điểm hai ngón kìm chạm nhau)
  + plugin gốc của Gazebo **`gz-sim-pose-publisher-system`** tự đọc vị trí mọi link, phát
  `/model/canhtay_nhom7/pose`; `gazebo.launch.py` bắc cầu sang ROS 2 thành `tf2_msgs/msg/TFMessage`
  (giữ tên link) và node **`tcp_gazebo`** lọc đúng link `tcp` → **`/tcp_pose`**. Không có động học
  hay bảng DH nào trong đường này.
- Chạy tất cả chỉ bằng: `ros2 launch canhtay_nhom7 gazebo.launch.py` (thêm `headless:=true` nếu
  không cần cửa sổ 3D).

## 2. Cách bạn khác sẽ điều khiển

Không đưa code điều khiển — bạn ấy **tự viết publisher/subscriber riêng** (rqt, `rclpy`, `rclcpp`,
ngôn ngữ nào cũng được miễn đúng ROS 2), dựa vào tên topic + định dạng gói tin đã cung cấp:

1. Publish góc mục tiêu lên `/arm_controller/joint_trajectory` — **đủ 6 tên**, `joint_5`, `joint_6`
   luôn `0.0` → tay di chuyển
2. Subscribe `/joint_states` → biết góc khớp hiện tại
3. Subscribe `/tcp_pose` → biết toạ độ điểm cuối (hoặc đọc thô `/model/canhtay_nhom7/pose`)
4. Tự đo chiều dài khâu từ file STEP + góc/hướng trục/giới hạn trong `GOC_KHOP.md` nếu cần

## 3. Danh sách topic

| Topic | Kiểu gói tin | Chiều |
|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | ghi — đủ 6 tên, khớp 5/6 = `0.0` |
| `/joint_states` | `sensor_msgs/msg/JointState` | đọc — góc 6 khớp |
| `/tf` | `tf2_msgs/msg/TFMessage` | đọc — toạ độ gốc từng link (không phải điểm cuối) |
| `/tcp_pose` | `geometry_msgs/msg/PointStamped` | đọc — điểm cuối, lấy thẳng từ plugin Gazebo |
| `/model/canhtay_nhom7/pose` | `tf2_msgs/msg/TFMessage` | đọc — thô từ plugin: mọi link, có tên |

Chi tiết field từng kiểu, ví dụ lệnh CLI: `goi_gui_ban/gazebo_ros2/TOPIC_DIEU_KHIEN.md`.

## 4. Đóng gói gửi bạn khác (`canhtay_nhom7/goi_gui_ban/`)

| | |
|---|---|
| `freecad/canhtay_nhom7_h.FCStd`, `.step` | Thiết kế 3D bản H — mở FreeCAD, hoặc STEP cho CAD khác |
| `gazebo_ros2/TOPIC_DIEU_KHIEN.md` | Tên topic + định dạng gói tin + ví dụ lệnh |
| `gazebo_ros2/topic/` (+ `topic.zip`) | `msg/` (bản sao `.msg`, đã bỏ giá trị mặc định), `package.xml`, `README.md`, `GOC_KHOP.md`, `CHUNG_MINH_TOPIC.md` |
| `CAI_DAT.md` | Lệnh cài FreeCAD, ROS 2, Gazebo |

**Không gửi**: bảng DH, code tính động học, code publish/subscribe, file URDF/mesh/world của cánh
tay trong ROS 2/Gazebo. Bên nhận chỉ có tên topic + định dạng gói tin + file CAD — tự làm phần còn lại.

## 5. Cách đọc toạ độ điểm cuối

- **`/tcp_pose`** — đơn giản nhất: 1 điểm `(x, y, z)` mét, `frame_id = base_link`, là điểm hai ngón
  kìm chạm nhau, **lấy thẳng từ plugin Gazebo**. Đã kiểm trên Gazebo thật (26/09/2026): tại base
  lệch CAD 0.00 mm.
- **`/model/canhtay_nhom7/pose`** — dữ liệu thô của plugin, mảng mọi link; chọn phần tử có
  `child_frame_id` kết thúc bằng `tcp` (tên thật `canhtay_nhom7/tcp`), không dựa vào thứ tự.

Không dùng `/tf` trực tiếp cho việc này — nó chỉ ra gốc `link_6` (trên trục khớp 6), không phải đầu
ngón kìm.

Gốc toạ độ chung: tâm đế (lỗ tròn ở giữa) ở **mặt dưới** tấm đế (z = 0), ngay trên trục khớp 1, trục Z thẳng đứng lên trên (chi tiết + dáng base +
hướng trục từng khớp + giới hạn min/max: `GOC_KHOP.md`).
