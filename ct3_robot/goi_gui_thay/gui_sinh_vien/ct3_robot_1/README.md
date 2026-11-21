# Gói gửi sinh viên — CT3_Robot_1 (cánh tay servo 6 khớp (joint_5, joint_6 khoá cố định tại 0°: luôn gửi 0.0), kìm ở khâu cuối) + topic điều khiển

| | |
|---|---|
| `cad/CT3_Robot_1.STEP` | Thiết kế 3D gốc (STEP AP214, xuất từ SolidWorks). Mở bằng FreeCAD, SolidWorks, Fusion 360… Dáng lưu trong file = **dáng base** (mọi khớp = 0) |
| `gazebo_ros2/TOPIC_DIEU_KHIEN.md` | Tên topic + định dạng gói tin: điều khiển khớp, đọc góc, đọc toạ độ điểm cuối |
| `gazebo_ros2/topic/` | `package.xml` + `msg/` (bản sao `.msg`) + `README.md`. **Không có code**, không Publisher/Subscriber |
| `gazebo_ros2/topic/GOC_KHOP.md` | Gốc toạ độ, dáng base, hướng trục từng khớp, giới hạn min/max |
| `gazebo_ros2/topic/CHUNG_MINH_TOPIC.md` | Lệnh test từng topic trên Gazebo thật + kết quả thật (03/10/2026) |
| `command_check_topic.md` | Lệnh gõ tay kiểm từng topic |
| `CAI_DAT.md` | Cài FreeCAD (mở STEP) và ROS 2 |

**Không có trong gói này** (cố ý loại bỏ): bảng DH, code tính động học, code publish/subscribe, file URDF/mesh/world của cánh tay trong Gazebo. Bạn tự viết node điều khiển và tự truyền giá trị. Gói này chỉ cung cấp tên topic thật, kiểu gói tin thật và file thiết kế.

**Toạ độ điểm cuối**: `/tcp_pose` (`geometry_msgs/msg/PointStamped`, `frame_id = base_link`, mét) là điểm giữa đoạn hai ngón kìm chạm nhau. Giá trị **lấy thẳng từ plugin Gazebo** `gz-sim-pose-publisher-system` (vị trí link `tcp` trong bộ giải vật lý), không qua động học hay bảng DH nào. Dữ liệu thô của plugin có ở `/model/ct3_robot_1/pose` (`tf2_msgs/msg/TFMessage`; phần tử điểm cuối có `child_frame_id = ct3_robot_1/tcp`).

**Điều khiển**: mọi lệnh lên `/arm_controller/joint_trajectory` phải có **đủ 6 tên khớp** (`joint_1`, `joint_2`, `joint_3`, `joint_4`, `joint_5`, `joint_6`). Lệnh thiếu tên bị từ chối cả lệnh. Mỗi khớp ±90°. Chi tiết: `gazebo_ros2/TOPIC_DIEU_KHIEN.md`.

## Nối vào máy thầy (cùng mạng LAN / Wi-Fi)

Cần ROS 2 Humble hoặc Jazzy (`CAI_DAT.md`), máy cùng mạng với máy thầy. Mỗi terminal:

```bash
source /opt/ros/humble/setup.bash      # hoac jazzy; bo qua neu .bashrc da co
export ROS_DOMAIN_ID=3                 # CT3_Robot_1 = 3
ros2 topic list
```

Lần gõ đầu có thể trống, gõ lại sau vài giây là thấy `/arm_controller/joint_trajectory`, `/joint_states`, `/tcp_pose`. Không cần cài script hay sửa `.bashrc`. Nhiều bạn cùng ID là **cùng điều khiển một cánh tay**, lệnh sau đè lệnh trước.

Không thấy topic hoặc bị treo:
- `echo $RMW_IMPLEMENTATION` phải trống hoặc `rmw_fastrtps_cpp`. Nếu `.bashrc` đặt CycloneDDS thì `unset RMW_IMPLEMENTATION CYCLONEDDS_URI`. `ROS_LOCALHOST_ONLY` phải trống.
- `ros2 topic list` treo: `pkill -9 -f ros2cli.daemon` rồi gõ lại.
- Wi-Fi chặn các máy thấy nhau (cách ly máy khách): báo thầy đổi sang mạng khác.
- Windows + WSL2: WSL2 mặc định không cùng mạng LAN. Bật `networkingMode=mirrored` trong `.wslconfig`, hoặc dùng máy ảo chế độ bridged.
