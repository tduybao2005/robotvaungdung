# Chứng minh 5 topic hoạt động đúng

Các lệnh dưới đây đã **chạy thật trên Gazebo của cánh tay nhom7 ngày 26/09/2026** (ROS 2 Jazzy +
Gazebo Harmonic, chế độ headless). Kết quả ghi kèm là kết quả thật, chép nguyên văn (chỉ lược bớt
phần lặp lại, có ghi chú chỗ lược) — không phải ví dụ giả định.

Mở 2 terminal:

- **Terminal 1**: chạy Gazebo, để yên suốt quá trình test
- **Terminal 2**: gõ các lệnh kiểm tra bên dưới

```bash
# Terminal 1
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch canhtay_nhom7 gazebo.launch.py            # them headless:=true neu khong can cua so 3D
```

```bash
# Terminal 2 — chờ terminal 1 chạy xong (~5-10 s, tới khi log báo "activated arm_controller")
source /opt/ros/jazzy/setup.bash
```

## Bước 0 — Cả 5 topic tồn tại đúng kiểu

```bash
ros2 topic type /arm_controller/joint_trajectory
ros2 topic type /joint_states
ros2 topic type /tf
ros2 topic type /tcp_pose
ros2 topic type /model/canhtay_nhom7/pose
```

Kết quả thật:
```
trajectory_msgs/msg/JointTrajectory
sensor_msgs/msg/JointState
tf2_msgs/msg/TFMessage
geometry_msgs/msg/PointStamped
tf2_msgs/msg/TFMessage
```

## Bước 1 — `/joint_states` đọc được góc

```bash
ros2 topic echo --once /joint_states
```

Kết quả thật ở tư thế base (chưa gửi lệnh):
```
header:
  stamp:
    sec: 10
    nanosec: 70000000
  frame_id: base_link
name:
- joint_1
- joint_2
- joint_3
- joint_4
- joint_5
- joint_6
position:
- -1.334801105095422e-19
- 6.974379261239828e-13
- 2.3627320494320904e-12
- 2.0576091350638893e-12
- 6.425160967507674e-17
- 6.882916107181879e-13
(velocity ~1e-17, effort .nan - luoc)
```

## Bước 2 — `/tcp_pose` (điểm cuối lấy thẳng từ plugin Gazebo)

```bash
ros2 topic echo --once /tcp_pose
```

Kết quả thật ở tư thế base:
```
header:
  stamp:
    sec: 11
    nanosec: 261000000
  frame_id: base_link
point:
  x: 0.033242000001165964
  y: 0.0184290000000586
  z: 0.42822999999987454
```

Trùng toạ độ điểm hai ngón kìm chạm nhau đo trên CAD `(33.242, 18.4291, 428.2297)` mm.

## Bước 3 — `/model/canhtay_nhom7/pose` (dữ liệu thô của plugin, có tên link)

```bash
ros2 topic echo --once /model/canhtay_nhom7/pose
```

Kết quả thật (phần tử đầu = link `tcp`; 7 phần tử sau cùng dạng, lược):
```
transforms:
- header:
    stamp:
      sec: 13
      nanosec: 701000000
    frame_id: canhtay_nhom7
  child_frame_id: canhtay_nhom7/tcp
  transform:
    translation:
      x: 0.033242000001165964
      y: 0.0184290000000586
      z: 0.42822999999987454
    rotation:
      x: -3.4394335669609523e-13
      y: 2.570361678244759e-12
      z: 5.934708451912772e-14
      w: 1.0
- ... child_frame_id: canhtay_nhom7/link_6, canhtay_nhom7/link_5, canhtay_nhom7/link_4,
      canhtay_nhom7/link_3, canhtay_nhom7/link_2, canhtay_nhom7/link_1, canhtay_nhom7/base_link
```

Lọc theo `child_frame_id` kết thúc bằng `tcp` (tên thật: `canhtay_nhom7/tcp`), không dựa vào thứ tự.

## Bước 4 — `/tf` chỉ có từng cặp cha–con liền kề

```bash
ros2 topic echo --once /tf
```

Kết quả thật: 6 phần tử, `frame_id → child_frame_id` lần lượt
```
base_link → link_1
link_1    → link_2
link_2    → link_3
link_3    → link_4
link_4    → link_5
link_5    → link_6
```
Không có `tcp` và không có cặp `base_link → link_6` trực tiếp — điểm cuối đọc ở `/tcp_pose`.

## Bước 5 — `/arm_controller/joint_trajectory` điều khiển được khớp

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, 0.2, -0.3, -0.5, 0.0, 0.0], time_from_start: {sec: 2}}]}"

sleep 3
ros2 topic echo --once /joint_states
ros2 topic echo --once /tcp_pose
```

Kết quả thật (sau ~6 s):
```
position:
- 0.3000000000000001
- 0.20000000000035148
- -0.30000000000119526
- -0.5000000000001619
- -1.1691963256398533e-12
- 5.349840704444171e-13
```
```
point:
  x: -0.05645990177030011
  y: 0.0018234115198589376
  z: 0.4115063141597769
```

Khớp 1–4 tới đúng lệnh, khớp 5, 6 vẫn ≈ 0, điểm cuối đổi theo.

## Bước 6 — Kiểm tự động (`kiem_gazebo`, chạy thật 26/09/2026)

Script kiểm của project chạy trên cùng Gazebo, in nguyên văn:

```
  OK   /joint_states co du 6 khop
  OK   /tcp_pose co du lieu tu plugin Gazebo
SO LIEU base: q = [-0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  tcp = [0.03324, 0.01843, 0.42823]
  OK   tcp tai base trung CAD (lech 0.00 mm)
  OK   lenh chi 4 ten bi controller tu choi (khop 4 dung yen)
  OK   khop 4 toi -0.5 rad (-0.500)
  OK   khop 5, 6 van o 0 (-0.0000, 0.0000)
SO LIEU joint_4=-0.5: q = [-0.0, 0.0, 0.0, -0.5, -0.0, 0.0]  tcp = [-0.04422, 0.01843, 0.41986]
  OK   tcp doi theo khop 4 (77.9 mm)
TAT CA DAT.
```

Lệnh chỉ có 4 tên khớp bị controller từ chối cả lệnh — log Gazebo lúc đó ghi:
```
[arm_controller]: Joints on incoming trajectory don't match the controller joints.
```
