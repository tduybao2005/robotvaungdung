# Tổng quan — 2 cánh tay CT3 trên ROS 2 / Gazebo

## 1. Dựng từ đâu

- Mỗi cánh tay dựng **thẳng từ file STEP** (`CT3_Robot_1.STEP`, `CT3_Robot_2.STEP`), file STEP giữ nguyên, không sửa.
- Mỗi khâu trong Gazebo là **đúng một khối** đã gom sẵn trong STEP (`Base_Link`/`Base`, `Link_1`, …). Hình 3D lấy từ chính khối đó. Ngoại lệ: khối `Link_5` của CT3_Robot_1 tách thành `link_5` + `link_6` (cụm kìm quay quanh trục servo kìm), giống cánh tay của nhóm.
- Trục quay từng khớp đo trên hình học STEP: trục servo ở robot 1, cặp chốt–lỗ đồng trục ở robot 2.
- **Mọi khớp = 0 đúng dáng trong STEP.** Không dùng bảng DH.
- Khối lượng và quán tính tính từ thể tích thật. CT3_Robot_1: servo 1.15 g/cm³, chi tiết nhôm 2.70 g/cm³. CT3_Robot_2: coi là nhựa in PLA 1.24 g/cm³.

| | CT3_Robot_1 | CT3_Robot_2 |
|---|---|---|
| Khâu | `base_link`, `link_1` … `link_6` (`link_5` + `link_6` tách từ khối STEP `Link_5`, giống canhtay_moi/nhom7) | `base_link`, `link_1` … `link_4` |
| Khớp | `joint_1` … `joint_6` (khớp 5/6 khoá cố định tại 0°: luôn gửi 0.0) | `joint_1` … `joint_4` |
| Điểm cuối | giữa đoạn hai ngón kìm chạm nhau | đỉnh mũi nhọn khâu cuối |
| Giới hạn | ±90° mọi khớp | ±90° mọi khớp |
| `ROS_DOMAIN_ID` | 3 | 4 |
| Lệnh host | `bash host.sh 1` | `bash host.sh 2` |

## 2. ROS 2 / Gazebo đang làm gì (mỗi cánh tay)

- **Gazebo Sim (Harmonic)** + `gz_ros2_control`. `arm_controller` (`joint_trajectory_controller`) quản lý **mọi khớp**, mỗi khớp điều khiển vị trí. Lệnh thiếu tên khớp bị từ chối cả lệnh (`allow_partial_joints_goal: false`).
- `joint_state_broadcaster` đọc góc mọi khớp và phát lên `/joint_states`. `robot_state_publisher` phát `/tf`.
- **Cổng lệnh** `cong_lenh`: mọi lệnh gửi vào `/arm_controller/joint_trajectory` đều qua node này trước khi tới `arm_controller`.
  - Góc vượt ±90° → kẹp về đúng giới hạn, khớp khác vẫn tới đích.
  - Lệnh có NaN → bỏ.
  - **Không có sàn hay vật cản**: tay đi tới đúng góc đã kẹp, kể cả khi đầu tay xuống dưới mặt đế (z âm). Gazebo không kiểm va chạm, kể cả giữa các khâu.
  - Phát triển từ cổng lệnh của `canhtay_nhom7`; bản CT3 bỏ toàn bộ phần chặn sàn (02/10/2026).
- **Vì sao Gazebo không văng:**
  - Bộ vật lý DART của Gazebo trên ROS 2 Jazzy bỏ lệnh servo khi khớp nằm đúng trên chặn giới hạn, nên khớp bị kẹt. Vì vậy Gazebo nhận giới hạn **nới thêm 5°**, còn lệnh luôn bị kẹp ở ±90°, nên khớp không bao giờ chạm chặn.
  - World không có vật gì để va chạm. Vẫn dùng bộ giải **PGS** như `canhtay_nhom7`.
- **Điểm cuối:** URDF có link `tcp` gắn cứng ở điểm cuối. Plugin gốc của Gazebo `gz-sim-pose-publisher-system` phát vị trí mọi link lên `/model/<gói>/pose`. `gazebo.launch.py` bắc cầu sang ROS 2 (`tf2_msgs/msg/TFMessage`, giữ tên link). Node `tcp_gazebo` lọc link `tcp` rồi phát **`/tcp_pose`**. Không có động học hay bảng DH nào trong đường này.
- Mỗi robot một `ROS_DOMAIN_ID` riêng (cùng tên topic mà không lẫn) và một `GZ_PARTITION` riêng (2 Gazebo trên cùng máy không lẫn thế giới).

## 3. Sinh viên điều khiển thế nào

Không đưa code điều khiển. Sinh viên tự viết publisher/subscriber (rqt, `rclpy`, `rclcpp`…) dựa trên tên topic và định dạng gói tin:

1. Publish góc đích lên `/arm_controller/joint_trajectory`, **đủ tên mọi khớp**.
2. Subscribe `/joint_states` để biết góc hiện tại.
3. Subscribe `/tcp_pose` để biết toạ độ điểm cuối.
4. Tự đo chiều dài khâu từ file STEP. Gốc toạ độ, hướng trục và giới hạn có trong `GOC_KHOP.md` của gói sinh viên.

## 4. Danh sách topic (cả 2 robot)

| Topic | Kiểu gói tin | Chiều |
|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | ghi — đủ tên mọi khớp |
| `/joint_states` | `sensor_msgs/msg/JointState` | đọc — góc mọi khớp |
| `/tf` | `tf2_msgs/msg/TFMessage` | đọc — gốc từng link (không phải điểm cuối) |
| `/tcp_pose` | `geometry_msgs/msg/PointStamped` | đọc — điểm cuối, lấy thẳng từ plugin Gazebo |
| `/model/ct3_robot_1/pose` hoặc `/model/ct3_robot_2/pose` | `tf2_msgs/msg/TFMessage` | đọc — dữ liệu thô của plugin, mọi link có tên |

## 5. Gói gửi sinh viên (`gui_sinh_vien/<gói>/`, nén sẵn thành `<gói>.zip`)

| | |
|---|---|
| `cad/` | bản sao y hệt file STEP gốc của robot đó |
| `README.md`, `CAI_DAT.md`, `command_check_topic.md` | đọc trước, cài đặt, lệnh kiểm |
| `gazebo_ros2/TOPIC_DIEU_KHIEN.md` | tên topic + định dạng gói tin + cách cổng lệnh phản ứng |
| `gazebo_ros2/topic/` | `README.md`, `GOC_KHOP.md` (gốc toạ độ, dáng base, hướng trục, giới hạn), `CHUNG_MINH_TOPIC.md` (output chạy thật), `package.xml`, `msg/` |

**Không gửi:** bảng DH, code động học, code publish/subscribe, URDF/mesh/world.

## 6. Bên trong `ros2_ws/src/ct3_robot_N/` (cho ai muốn xem)

| | |
|---|---|
| `launch/gazebo.launch.py` | Gazebo + spawn + bridge + controller + `cong_lenh` + `tcp_gazebo` |
| `urdf/`, `meshes/` | URDF (sinh tự động từ STEP) và mesh từng khâu |
| `config/` | `controllers.yaml` + số đo từ STEP |
| `worlds/ban_ve.sdf` | thế giới: không có sàn hay vật cản, bộ giải PGS |
| `ct3_robot_N/` | node `cong_lenh`, `tcp_gazebo`, `kiem_gazebo`, `kiem_cong_lenh`, `kiem_gioi_han` |
| `test/` | test tự động (`colcon test`) |
