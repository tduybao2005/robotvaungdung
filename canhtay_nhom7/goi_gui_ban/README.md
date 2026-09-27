# Gói gửi bạn — cánh tay nhom7 (chữ H khớp 3–4) + topic điều khiển

Nội dung:

| | |
|---|---|
| `freecad/canhtay_nhom7_h.FCStd` | Thiết kế 3D cánh tay ở dáng base (tay trên + cẳng tay thẳng đứng, kìm chĩa lên, kìm đóng) — mở bằng FreeCAD |
| `freecad/canhtay_nhom7_h.step` | Cùng thiết kế, xuất STEP (AP214) — mở bằng SolidWorks, Fusion 360 hoặc CAD khác không đọc được `.FCStd` |
| `gazebo_ros2/TOPIC_DIEU_KHIEN.md` | Tên topic + định dạng gói tin: điều khiển khớp, đọc góc, đọc toạ độ điểm cuối |
| `gazebo_ros2/topic/` | `package.xml` + `msg/` (bản sao `.msg` đã bỏ giá trị mặc định) + `README.md` chi tiết — **không có code**, không Publisher/Subscriber |
| `gazebo_ros2/topic.zip` | Nén nguyên thư mục `topic/` ở trên để gửi một file |
| `gazebo_ros2/topic/GOC_KHOP.md` | Gốc toạ độ, dáng base, hướng trục Z, giới hạn min/max từng khớp |
| `gazebo_ros2/topic/CHUNG_MINH_TOPIC.md` | Lệnh test từng topic trên Gazebo thật + kết quả thật (chạy 26/09/2026) |
| `CAI_DAT.md` | Lệnh cài FreeCAD (+ mở file), ROS 2, Gazebo |

**Không có trong gói này** (cố ý loại bỏ): bảng DH, code tính động học, code publish/subscribe,
file URDF/mesh/world của cánh tay trong ROS 2/Gazebo. Bên nhận tự viết node điều khiển và tự
truyền giá trị vào — gói này chỉ cung cấp tên topic thật + kiểu gói tin thật của chúng
(`gazebo_ros2/topic/`) và file CAD.

**Toạ độ điểm cuối**: `/tcp_pose` (`geometry_msgs/msg/PointStamped`, `frame_id = base_link`) là
điểm hai ngón kìm chạm nhau, **lấy thẳng từ plugin Gazebo** `gz-sim-pose-publisher-system` (vị trí
link `tcp` trong bộ giải vật lý) — không qua động học hay bảng DH nào. Dữ liệu thô của plugin cũng
có ở `/model/canhtay_nhom7/pose` (`tf2_msgs/msg/TFMessage`, mỗi phần tử có tên link trong
`child_frame_id`, điểm cuối là `canhtay_nhom7/tcp`).

Điều khiển: mọi lệnh lên `/arm_controller/joint_trajectory` phải có **đủ 6 tên khớp**, `joint_5`,
`joint_6` luôn `0.0`; lệnh thiếu tên bị từ chối cả lệnh. Chi tiết: `gazebo_ros2/TOPIC_DIEU_KHIEN.md`.

## Nối vào máy chạy Gazebo

Cần ROS 2 Humble hoặc Jazzy. Cùng LAN với máy robot thì không cần gì thêm. Ở mạng khác thì máy phải
vào tailnet của chủ máy (`tailscale ping 100.114.191.108` ra `pong`), rồi nhắn chủ máy chạy lại Gazebo
để máy robot biết IP của mình.

Mỗi terminal:
```bash
source /opt/ros/humble/setup.bash      # hoac jazzy; bo qua neu .bashrc da co
export ROS_DOMAIN_ID=2                 # so chu may bao (canhtay_nhom7 = 2)
ros2 topic list
```
Lần gõ đầu có thể trống, gõ lại sau vài giây là thấy `/arm_controller/joint_trajectory`,
`/joint_states`, `/tcp_pose`. Không cần cài script hay sửa `.bashrc`.

Không thấy hoặc bị treo:
- `echo $RMW_IMPLEMENTATION` phải trống hoặc `rmw_fastrtps_cpp`. Nếu `.bashrc` đặt CycloneDDS thì
  `unset RMW_IMPLEMENTATION CYCLONEDDS_URI`.
- `ros2 topic list` treo: `pkill -9 -f ros2cli.daemon` rồi gõ lại. Nguyên nhân là daemon nền cũ của
  `ros2`, sinh ra từ cấu hình khác.
