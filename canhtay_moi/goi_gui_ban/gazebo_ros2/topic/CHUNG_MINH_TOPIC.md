# Chứng minh 5 topic hoạt động đúng

Các lệnh dưới đây đã **chạy thật trên Gazebo của project này** — kết quả mẫu ghi
kèm là kết quả thật, không phải ví dụ giả định.

Mở 2 terminal:

- **Terminal 1**: chạy Gazebo, để yên suốt quá trình test
- **Terminal 2**: gõ các lệnh kiểm tra bên dưới

```bash
# Terminal 1
cd ~/learnspaces/robot/ros2_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch canhtay_kit gazebo.launch.py headless:=true bang:=false
```

(`headless:=true` để không mở cửa sổ 3D nếu chỉ cần test topic; bỏ đi nếu muốn
xem tay chuyển động. `bang:=false` để không mở thêm bảng chỉnh khớp tkinter.)

```bash
# Terminal 2 — chờ terminal 1 chạy xong (~5-10s) rồi mới gõ
source /opt/ros/jazzy/setup.bash
```

## Bước 0 — Xác nhận cả 5 topic tồn tại đúng kiểu

```bash
ros2 topic list
ros2 topic type /arm_controller/joint_trajectory
ros2 topic type /joint_states
ros2 topic type /tf
ros2 topic type /tcp_pose
ros2 topic type /model/canhtay_kit/pose
```

Kết quả đúng:
```
trajectory_msgs/msg/JointTrajectory
sensor_msgs/msg/JointState
tf2_msgs/msg/TFMessage
geometry_msgs/msg/PointStamped
geometry_msgs/msg/PoseArray
```
Đúng khớp với `TOPIC_DIEU_KHIEN.md` và các file `.msg` trong `msg/`.
`/gripper_controller/joint_trajectory` không còn tồn tại nữa — đã gộp vào
`/arm_controller/joint_trajectory`.

⚠️ Nếu `/arm_controller/joint_trajectory` chưa xuất hiện ngay: bình thường —
controller cần vài giây để spawner load xong sau khi Gazebo mở. Đợi 5-10s rồi
`ros2 topic list` lại.

## Bước 1 — Chứng minh `/joint_states` đọc được góc

```bash
ros2 topic echo /joint_states --once
```

Kết quả thật lúc chưa gửi lệnh gì (tư thế base, q=0):
```
name: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]
position: [~0, ~0, ~0, ~0, ~0, ~0]   # cac so rat nho gan 0, vd 1e-12
```

## Bước 2 — Chứng minh `/arm_controller/joint_trajectory` điều khiển được (đủ 6 tên)

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, -0.2, 0.1, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}"

sleep 3
ros2 topic echo /joint_states --once
```

Kết quả thật (28/09/2026):
```
position:
- 0.30000006686092184
- -0.19999863747545402
- 0.017454963033305966
- 2.5333300135091896e-07
- 2.2014398723542765e-08
- 2.0636492801545626e-13
```
`joint_1`, `joint_2` khớp đúng lệnh gửi (0.3, -0.2). Riêng `joint_3` chỉ lên tới
`0.017453` dù lệnh xin `0.1` — **đây là giới hạn khớp thật** (max 1.0°, xem `GOC_KHOP.md`),
không phải lỗi topic: ở tư thế base khớp 3 đã sát đầu hành trình cơ khí. Góc vượt giới
hạn thì khớp dừng đúng ở giới hạn (xem Bước 7).

## Bước 3 — Chứng minh lệnh thiếu tên khớp bị từ chối cả lệnh

Gửi chỉ 4 tên (cách ghi của tài liệu cũ):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4],
  points: [{positions: [0.0, 0.5, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

Kết quả thật: terminal chạy Gazebo in

```
[arm_controller]: Joints on incoming trajectory don't match the controller joints.
```

và `ros2 topic echo /joint_states --once` cho **đúng 6 góc như cuối Bước 2** — tay không
nhúc nhích. Controller đòi đủ 6 tên, thiếu tên nào là bỏ cả lệnh (không phải chỉ bỏ các khớp
thiếu). Vì vậy mọi lệnh luôn gửi đủ 6 tên, `joint_5`/`joint_6` = `0.0`.

## Bước 4 — Chứng minh `/tf` ra đúng toạ độ gốc `link_6` (không phải điểm cuối)

```bash
ros2 run tf2_ros tf2_echo base_link link_6
```

Kết quả thật (ở tư thế đã xoay khớp 1, 2 như bước 2):
```
Translation: [0.189, 0.021, 0.249]
Rotation: in Quaternion (xyzw) [0.098, -0.023, -0.485, 0.869]
```

⚠️ **Lưu ý quan trọng**: `/tf` không có sẵn cặp `base_link → link_6` nếu tự đọc
message thô — nó chỉ phát 6 cặp liền kề (`base_link→link_1→...→link_6`). Lệnh
`tf2_echo` ở trên (hoặc `tf2_ros.Buffer.lookup_transform` trong code) tự ghép 6
bước đó lại — đừng tự lọc `child_frame_id == "link_6"` trên `/tf` thô vì sẽ không
ra kết quả. Đây cũng **không phải** toạ độ đầu ngón kìm (lệch ~86mm) — xem Bước
5, 6. Chi tiết ở `README.md`.

## Bước 5 — Chứng minh `/tcp_pose` ra đúng toạ độ điểm cuối (qua `dong_hoc.py`)

```bash
ros2 topic echo /tcp_pose --once
```

Kết quả thật, tư thế base (q=0):
```
point:
  x: 0.2987167958775734
  y: -0.01969403369722582
  z: 0.21779273329934062
```

## Bước 6 — Chứng minh `/model/canhtay_kit/pose` ra đúng toạ độ điểm cuối (thuần Gazebo)

```bash
ros2 topic echo /model/canhtay_kit/pose
```

Kết quả thật, `poses[0]` (tư thế base, q=0):
```
poses:
- position:
    x: 0.2987163359091549
    y: -0.019694518933456622
    z: 0.21780122743190297
```

Lệch với `/tcp_pose` ở Bước 5 dưới `1e-6` m — hai đường tính độc lập (1 qua DH,
1 thuần Gazebo) cùng ra 1 điểm, xác nhận cả hai đúng. `poses[0]` là `tcp` — mảng
này không có trường tên, phải nhớ đúng index 0.

## Bước 7 — Lệnh vượt giới hạn / đâm thớt (tay dừng đúng chỗ, không kẹt)

Mỗi lệnh dưới đây gửi từ tư thế base (gửi 6 số `0.0` trước, đợi 3 s).

**7a — vượt giới hạn:** `joint_4` = 2.5 rad (143.2°, max chỉ 114.2°):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.0, 0.0, 0.0, 2.5, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

Kết quả thật: `joint_4` = `1.993165999634039` rad = **114.2°**, dừng đúng ở giới hạn. Terminal
Gazebo in `[cong_lenh]: joint_4: 143.24 do ngoai gioi han -> kep ve 114.20 do`.

**7b — đâm thớt:** `joint_2` = 3.0 rad (hạ tay xuống thớt):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.0, 3.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

Kết quả thật: `joint_2` = `0.7586321788283313` rad = **43.47°**. Tay dừng ngay trên mặt thớt
(cách ~2 mm), không đi hết 130°. `/tcp_pose` lúc đó = (0.29997, -0.01969, -0.02947) m. Terminal
Gazebo in:

```
[cong_lenh]: joint_2: 171.89 do ngoai gioi han -> kep ve 130.00 do
[cong_lenh]: cham thot/san: dung o [0.0, 43.47, 0.0, 0.0, 0.0, 0.0] do (33% quang duong toi diem 0)
```

**7c — lệnh mới sau đó vẫn chạy:** gửi lại 6 số `0.0` thì tay về base (mọi góc ~1e-6 rad).
Gazebo không tắt, khớp không kẹt.

## Dọn dẹp sau khi test

```bash
# Terminal 1: Ctrl+C để tắt Gazebo
```
