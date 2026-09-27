# Topic ROS 2 / Gazebo của cánh tay nhom7

Chỉ liệt kê topic điều khiển/đọc dữ liệu khi chạy trong Gazebo + định dạng gói tin. Không kèm
URDF, mesh, bảng DH, code động học hay code publish/subscribe — bạn tự viết node theo framework
của mình và tự truyền giá trị. Bản sao `.msg` (đã bỏ giá trị mặc định) ở `topic/msg/`.

Đánh số `joint_1` … `joint_6`, đơn vị **radian**. Hướng trục + giới hạn: `topic/GOC_KHOP.md`.

| Topic | Kiểu gói tin | Chiều |
|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | ghi — **đủ 6 tên**, `joint_5`, `joint_6` luôn `0.0` |
| `/joint_states` | `sensor_msgs/msg/JointState` | đọc — góc 6 khớp (~100 Hz) |
| `/tf` | `tf2_msgs/msg/TFMessage` | đọc — gốc từng link (không phải điểm cuối) |
| `/tcp_pose` | `geometry_msgs/msg/PointStamped` | đọc — điểm cuối, **lấy thẳng từ plugin Gazebo** |
| `/model/canhtay_nhom7/pose` | `tf2_msgs/msg/TFMessage` | đọc — dữ liệu thô của plugin: mọi link, có tên (`…tcp` là điểm cuối) |

## 1. Điều khiển khớp — `/arm_controller/joint_trajectory`

- Mỗi lệnh phải có **đủ 6 tên**: `["joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"]`.
- **Khớp 5, 6 cố định**: luôn gửi `0.0` ở hai vị trí đó.
- Lệnh thiếu tên (ví dụ chỉ 4 khớp) bị controller **từ chối cả lệnh**, không khớp nào chạy.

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

### Lệnh vượt giới hạn / đâm thớt–sàn (từ 27/09/2026)

- Góc **vượt giới hạn** của khớp → khớp chỉ tới **đúng giới hạn**, không báo lỗi.
- Lệnh làm tay **đâm xuống thớt/sàn** → tay đi theo đường thẳng trong không gian khớp và **dừng
  cách mặt ~2 mm**, không đi hết giá trị. `/joint_states` và toạ độ điểm cuối cho biết chỗ dừng thật.
- Sau hai trường hợp trên, lệnh mới vẫn nhận **bình thường** — không kẹt.
- Tay đang tì thớt/sàn mà lệnh **chỉ ép xuống thêm** → lệnh bị bỏ, tay đứng yên (cách mặt ≥ 1.5 mm).
  Gửi lệnh nâng lên / đi chỗ khác thì chạy ngay.
- Lệnh có `NaN`/`inf` bị bỏ, tay đứng yên.

## 2. Đọc góc khớp — `/joint_states`

```
sensor_msgs/JointState
  std_msgs/Header header   (frame_id = "base_link")
  string[]  name           # joint_1 .. joint_6
  float64[] position       # radian
  float64[] velocity
  float64[] effort
```

Nếu chạy trên LAN chung, lọc `header.frame_id == "base_link"` để bỏ bản tin lạ.

## 3. Toạ độ điểm cuối

**`/tcp_pose`** (dùng cái này): `geometry_msgs/PointStamped`, `frame_id = "base_link"`, `point.x/y/z`
(mét) là điểm hai ngón kìm chạm nhau. Node `tcp_gazebo` lấy nó **trực tiếp từ plugin Gazebo**
`gz-sim-pose-publisher-system` (vị trí link `tcp` trong bộ giải vật lý) — không qua động học/DH.

**`/model/canhtay_nhom7/pose`**: dữ liệu thô của plugin, `tf2_msgs/TFMessage`; mỗi phần tử
`transforms[i]` có `child_frame_id` là tên link — chọn phần tử có tên kết thúc bằng `tcp`.
Tên thật đo trên Gazebo (26/09/2026): `header.frame_id = "canhtay_nhom7"`,
`child_frame_id = "canhtay_nhom7/tcp"` (các link khác: `canhtay_nhom7/link_6`, `canhtay_nhom7/link_5`, …).
Khác `canhtay_moi` (mảng `PoseArray` không tên, phải nhớ `poses[0]`).

`/tf` chỉ phát từng cặp cha–con liền kề (`base_link→link_1→…→link_6`), không có điểm cuối.
