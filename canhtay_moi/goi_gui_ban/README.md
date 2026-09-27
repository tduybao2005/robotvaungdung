# Gói gửi bạn — thiết kế cánh tay + topic điều khiển

Nội dung:

| | |
|---|---|
| `freecad/canhtay_tu_the_base.FCStd` | Thiết kế 3D cánh tay (dáng base, kìm đóng) — mở bằng FreeCAD |
| `freecad/canhtay_tu_the_base.step` | Cùng thiết kế, xuất STEP (AP214) — mở bằng FreeCAD, SolidWorks, hoặc bất kỳ phần mềm CAD nào khác không đọc được `.FCStd` |
| `gazebo_ros2/topic/TOPIC_DIEU_KHIEN.md` | Tên topic + định dạng gói tin: điều khiển khớp (đủ 6 tên, `joint_5`/`joint_6` = 0), đọc góc, đọc toạ độ điểm cuối |
| `gazebo_ros2/MANG_FLOAT32.md` | Rút gọn topic điều khiển/đọc góc thành mảng `float32[]` theo index, cho bên không dùng ROS 2 |
| `gazebo_ros2/topic/` | `package.xml` + `msg/` (5 topic, đều thuần ROS 2) + `README.md` chi tiết — **không có code**, không Publisher/Subscriber |
| `gazebo_ros2/topic/GOC_KHOP.md` | Gốc toạ độ, góc tư thế base, hướng trục Z, giới hạn min/max từng khớp — cần cho ai tự dựng bảng DH |
| `gazebo_ros2/topic/CHUNG_MINH_TOPIC.md` | Lệnh test từng topic trên Gazebo thật + kết quả mẫu (đã chạy thật, không phải giả định) |
| `CAI_DAT.md` | Lệnh cài FreeCAD (+ mở file), ROS 2, Gazebo |

**Không có trong gói này** (cố ý loại bỏ): bảng DH, code tính động học tự viết,
code publish/subscribe, file URDF/mesh/world của cánh tay trong ROS 2/Gazebo. Bên
nhận tự viết node điều khiển và tự truyền giá trị vào — gói này chỉ cung cấp tên
topic thật + kiểu gói tin thật của chúng (`gazebo_ros2/topic/`).

**Toạ độ điểm cuối có 2 nguồn**, cả hai đã kiểm chứng khớp nhau (lệch dưới `1e-6` m),
**cả hai đều dùng được thuần qua ROS 2** (không cần biết gì về gz-transport):

- `/tcp_pose` (`geometry_msgs/msg/PointStamped`) — node của project tính qua `dong_hoc.py` (có DH bên trong)
- `/model/canhtay_kit/pose` (`geometry_msgs/msg/PoseArray`, `poses[0]` là điểm cuối) — gốc là plugin thuần Gazebo (`gz-sim-pose-publisher-system`, **không qua tính toán nào**), `gazebo.launch.py` đã tự bắc cầu sẵn sang ROS 2

Chi tiết cả 2 cách, cách đọc, và vì sao `/tf` một mình không đủ (chỉ phát từng
cặp cha-con liền kề `base_link→link_1→...→link_6`, không có điểm cuối trực tiếp)
— xem `gazebo_ros2/topic/README.md`.
