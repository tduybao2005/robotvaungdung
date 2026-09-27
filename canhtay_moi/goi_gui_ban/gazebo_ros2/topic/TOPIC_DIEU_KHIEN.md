# Topic ROS 2 / Gazebo của cánh tay

Tài liệu này **chỉ** liệt kê các topic dùng để điều khiển và đọc dữ liệu cánh tay khi
chạy trong Gazebo, cùng định dạng gói tin (message) của từng topic. Không kèm URDF,
mesh, bảng DH, code tính động học, hay code publish/subscribe nào — bên nhận tự viết
node điều khiển theo framework của họ và tự truyền giá trị, chỉ cần đúng tên topic +
định dạng gói tin dưới đây. File `.msg` gốc (bản sao từ ROS 2 Jazzy) nằm ở `msg/`,
kèm `package.xml` liệt kê các gói ROS 2 cần cài — xem `README.md` cùng thư mục.

**Định nghĩa góc khớp** (gốc toạ độ, góc tư thế base, hướng trục Z từng khớp, giới
hạn min/max) nằm riêng ở `GOC_KHOP.md`, cần cho ai muốn tự dựng bảng DH.

Đánh số `joint_1` .. `joint_6`, đơn vị góc **radian**. Controller quản lý **đủ 6 khớp**
và mọi lệnh phải nêu **đủ 6 tên**. Chỉ khớp 1–4 (thân tay) dùng để điều khiển thật:
**`joint_5`, `joint_6` luôn gửi `0.0`**, vì cánh tay thật không dùng 2 motor này (xem
`robot_that/thong_so_motor.md` của project gốc). Trong Gazebo, khớp 5/6 vẫn xoay nếu
gửi khác 0, nhưng robot thật không làm theo được, nên đừng gửi. Khớp 6 vốn là trục kìm,
nhưng cơ cấu 4 khâu mở/đóng ngón chưa được mô hình hoá riêng trong URDF.

## 1. Topic điều khiển khớp (gửi lệnh)

### `/arm_controller/joint_trajectory` — đủ 6 khớp

- Kiểu gói tin: `trajectory_msgs/msg/JointTrajectory`
- `joint_names` phải có **đủ 6 tên**: `["joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"]`
  (nên giữ đúng thứ tự này; `positions` phải cùng thứ tự với `joint_names`).
- **Thiếu tên nào là controller từ chối toàn bộ lệnh**, không thực hiện điểm quỹ đạo nào. Gửi 4
  tên như tài liệu cũ là bị từ chối: terminal chạy Gazebo in
  `Joints on incoming trajectory don't match the controller joints.`
- `joint_5`, `joint_6` luôn đặt `0.0`.

```
trajectory_msgs/JointTrajectory
  string[] joint_names          # ["joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"]
  JointTrajectoryPoint[] points
    float64[] positions         # 6 goc muc tieu (radian), cung thu tu joint_names; 2 so cuoi = 0.0
    float64[] velocities        # co the de trong []
    float64[] accelerations     # co the de trong []
    duration  time_from_start   # thoi gian toi vi tri nay, vd 2s
```

Ví dụ gửi lệnh bằng CLI:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, -0.2, 0.1, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

**Không có topic `/gripper_controller/joint_trajectory`** — khớp 6 nằm chung trong
`arm_controller`, không có topic điều khiển riêng.

### Lệnh vượt giới hạn / đâm thớt–sàn (từ 27/09/2026)

- Góc **vượt giới hạn** của khớp → khớp chỉ tới **đúng giới hạn**, không báo lỗi.
- Lệnh làm tay **đâm xuống thớt/sàn** → tay đi theo đường thẳng trong không gian khớp và **dừng
  cách mặt ~2 mm**, không đi hết giá trị. `/joint_states` và toạ độ điểm cuối cho biết chỗ dừng thật.
- Sau hai trường hợp trên, lệnh mới vẫn nhận **bình thường** — không kẹt.
- Tay đang tì thớt/sàn mà lệnh **chỉ ép xuống thêm** → lệnh bị bỏ, tay đứng yên (cách mặt ≥ 1.5 mm).
  Gửi lệnh nâng lên / đi chỗ khác thì chạy ngay.
- Lệnh có `NaN`/`inf` bị bỏ, tay đứng yên.

## 2. Topic đọc góc khớp hiện tại

### `/joint_states`

- Kiểu gói tin: `sensor_msgs/msg/JointState`
- Tần số ~100 Hz.

```
sensor_msgs/JointState
  string[]  name       # ten 6 khop: joint_1 .. joint_6
  float64[] position   # goc hien tai (radian), cung thu tu "name"
  float64[] velocity
  float64[] effort
```

Bản tin liệt kê đủ 6 khớp (`robot_state_publisher` cần góc cả 6 khớp mới tính đúng
`/tf` tới đầu kìm, xem mục 3). Khi mọi người giữ quy ước gửi `joint_5`, `joint_6` = 0,
hai giá trị này luôn ở gần 0 rad và chỉ `joint_1`..`joint_4` thay đổi.

Lưu ý: nếu chạy trên mạng LAN dùng chung, có thể có publisher `/joint_states` lạ từ
máy khác trong subnet (ROS 2 discovery mặc định quét cả subnet) — nên lọc bản tin
theo `header.frame_id == "base_link"` trước khi tin dùng.

## 3. Toạ độ điểm cuối (đầu kìm) — 2 topic, cả hai đều là ROS 2 bình thường

### Cách 1 — `/tcp_pose` (đơn giản nhất)

- Kiểu gói tin: `geometry_msgs/msg/PointStamped`
- Do node `tcp_pose` (tự chạy kèm `gazebo.launch.py`) tính sẵn, publish thẳng ra —
  không cần tự ghép gì cả.

```
geometry_msgs/PointStamped
  std_msgs/Header header      (frame_id = "base_link")
  geometry_msgs/Point point   (x, y, z — met, toạ độ đầu ngón kìm)
```

```bash
ros2 topic echo /tcp_pose
```

### Cách 2 — `/model/canhtay_kit/pose` (thuần Gazebo, không qua tính toán nào)

- Kiểu gói tin: `geometry_msgs/msg/PoseArray` (đã bắc cầu sẵn từ gz-transport sang
  ROS 2 trong `gazebo.launch.py`, dùng bình thường như mọi topic ROS 2 khác)
- `poses[0]` là điểm cuối — mảng này **không có trường tên**, phải nhớ đúng index 0

```bash
ros2 topic echo /model/canhtay_kit/pose --once
```

Cả 2 cách đã kiểm chứng khớp nhau (lệch dưới `1e-6` m). Chi tiết đầy đủ (cây
message, vì sao 2 topic, vì sao không dùng `/tf` trực tiếp) — xem `README.md`
cùng thư mục.

### Nền tảng: `/tf`

`/tf` (`tf2_msgs/msg/TFMessage`) do `robot_state_publisher` tự publish, nhưng chỉ
phát từng cặp cha-con liền kề (`base_link→link_1→...→link_6`), **không có** cặp
`base_link → link_6` trực tiếp — đây là lý do nên dùng Cách 1 hoặc Cách 2 ở trên
thay vì tự ghép `/tf`. Chi tiết ở `README.md`.
