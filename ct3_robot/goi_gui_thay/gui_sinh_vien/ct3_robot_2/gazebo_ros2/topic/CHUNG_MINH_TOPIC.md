# Chứng minh 5 topic hoạt động đúng (CT3_Robot_2)

Các lệnh dưới đây đã **chạy thật trên Gazebo của CT3_Robot_2 ngày 03/10/2026** (ROS 2 Jazzy + Gazebo Harmonic, chế độ headless). Kết quả ghi kèm là output thật. Chỉ lược phần lặp lại và số liệu hình học nội bộ, chỗ nào lược đều có ghi chú.

Gazebo chạy trên máy thầy. Máy bạn chỉ cần:

```bash
source /opt/ros/jazzy/setup.bash      # hoac humble
export ROS_DOMAIN_ID=4
```

## Bước 0 — Cả 5 topic tồn tại đúng kiểu

```bash
ros2 topic type /arm_controller/joint_trajectory
ros2 topic type /joint_states
ros2 topic type /tf
ros2 topic type /tcp_pose
ros2 topic type /model/ct3_robot_2/pose
```

Kết quả thật:
```
trajectory_msgs/msg/JointTrajectory
sensor_msgs/msg/JointState
tf2_msgs/msg/TFMessage
geometry_msgs/msg/PointStamped
tf2_msgs/msg/TFMessage
```

## Bước 1 — `/joint_states` đọc được góc (dáng base, chưa gửi lệnh)

```bash
ros2 topic echo --once /joint_states
```
```
header:
  stamp:
    sec: 13
    nanosec: 900000000
  frame_id: base_link
name:
- joint_1
- joint_2
- joint_3
- joint_4
position:
- 1.3199348082887772e-08
- 3.801540288572701e-12
- -1.0350004601788798e-10
- -2.1903581666660823e-12
(velocity, effort - luoc)
```

## Bước 2 — `/tcp_pose` (điểm cuối lấy thẳng từ plugin Gazebo)

```bash
ros2 topic echo --once /tcp_pose
```
```
header:
  stamp:
    sec: 16
    nanosec: 193000000
  frame_id: base_link
point:
  x: 0.258313000075107
  y: -0.015998998324855136
  z: 0.25112099999769766
---
```

Trùng điểm cuối đo trên file STEP `(258.313, -16.000, 251.121)` mm.

## Bước 3 — `/model/ct3_robot_2/pose` (dữ liệu thô của plugin, có tên link)

```bash
ros2 topic echo --once /model/ct3_robot_2/pose
```
Kết quả thật (chỉ chép phần tử điểm cuối; các phần tử khác chỉ ghi tên):
```
transforms:
- header:
    stamp:
      sec: 17
      nanosec: 527000000
    frame_id: ct3_robot_2
  child_frame_id: ct3_robot_2/tcp
  transform:
    translation:
      x: 0.258313000075107
      y: -0.015998998324855136
      z: 0.25112099999769766
    rotation:
      x: -1.835773940220682e-18
      y: 4.554644133618372e-12
      z: -3.983802052362742e-07
      w: 0.9999999999999206
- ... 5 phan tu khac (chi ghi ten): ct3_robot_2/link_4, ct3_robot_2/link_3, ct3_robot_2/link_2, ct3_robot_2/link_1, ct3_robot_2/base_link
```

## Bước 4 — `/tf` chỉ có từng cặp cha–con liền kề

```bash
ros2 topic echo --once /tf
```
Kết quả thật (chỉ ghi tên frame, lược số):
```
base_link → link_1
link_1 → link_2
link_2 → link_3
link_3 → link_4
```
Không có `tcp`: điểm cuối đọc ở `/tcp_pose`.

## Bước 5 — `/arm_controller/joint_trajectory` điều khiển được khớp

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4],
  points: [{positions: [0.3, 0.2, 0.3, -0.3], time_from_start: {sec: 2}}]}"
sleep 6
ros2 topic echo --once /joint_states
ros2 topic echo --once /tcp_pose
```
```
header:
  stamp:
    sec: 29
    nanosec: 149000000
  frame_id: base_link
name:
- joint_1
- joint_2
- joint_3
- joint_4
position:
- 0.30000001044763147
- 0.19999999996497045
- 0.2999999999913181
- -0.3000000000019919
(velocity, effort - luoc)
```
```
header:
  stamp:
    sec: 31
    nanosec: 189000000
  frame_id: base_link
point:
  x: 0.20969771575201504
  y: 0.13560913682436687
  z: 0.29508083702823507
---
```

## Bước 6 — Kiểm tự động trên máy thầy (`kiem_gazebo`)

```
  OK   /joint_states co du 4 khop
  OK   /tcp_pose co du lieu tu plugin Gazebo
  OK   cong_lenh dang nghe /arm_controller/joint_trajectory
SO LIEU base: q = [0.0, 0.0, -0.0, -0.0]  tcp = [0.25831, -0.016, 0.25112]
  OK   tcp tai base trung diem cuoi do tren STEP (lech 0.00 mm)
  OK   lenh thieu joint_4 bi controller tu choi (joint_2 dung yen)
  OK   joint_2 toi -0.5 rad (-0.500)
  OK   cac khop khac van o 0
SO LIEU joint_2=-0.5: q = [0.0, -0.5, -0.0, -0.0]  tcp = [0.21508, -0.15332, 0.25112]
  OK   tcp doi theo joint_2 (144.0 mm)
TAT CA DAT.
```

## Bước 7 — Vượt giới hạn ±90° + đầu tay xuống dưới mặt đế (`kiem_gioi_han`)

- A: một khớp vượt giới hạn, một khớp trong tầm.
- B: mọi khớp vượt giới hạn cùng chiều (±3 rad), mọi khớp dừng đúng ±90°.
- C: gửi lại lệnh vượt 3 lần thì tay đứng yên, Gazebo vẫn chạy. Sau đó một lệnh bình thường tới đúng đích.
- D: một lệnh trong tầm đưa đầu tay xuống dưới mặt đế. Tay đi hết, `/tcp_pose` có z âm.

Mỗi dòng `SO LIEU` so `/tcp_pose` với điểm cuối tính độc lập từ số đo STEP theo góc đo thật (lệch ≤ 0.1 mm).
```
  OK   Gazebo + cong_lenh + /tcp_pose san sang (4 khop)
SO LIEU base: q do = [0.0, 0.0, -0.0, -0.0] do  /tcp_pose = [0.25831, -0.016, 0.25112] m  dap an = [0.25831, -0.016, 0.25112] m  lech = 0.001 mm
  OK   base: /tcp_pose trung dap an tu so do STEP (lech 0.001 mm <= 0.1 mm)
  OK   A: joint_1 = 3.0 rad (171.9 do) -> dung DUNG gioi han 90.0 do (doc 90.00 do)
  OK   A: joint_2 = 0.4 rad trong tam -> toi dung dich (doc 0.4000 rad)
  OK   A: cac khop con lai giu 0
  OK   A -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   B moi khop = +3.0 rad: MOI khop dung DUNG +90 do (doc [90.0, 90.0, 90.0, 90.0] do)
SO LIEU B moi khop = +3.0 rad: q do = [90.0, 90.0, 90.0, 90.0] do  /tcp_pose = [0.07972, 0.0838, 0.36191] m  dap an = [0.07972, 0.0838, 0.36191] m  lech = 0.001 mm
  OK   B moi khop = +3.0 rad: /tcp_pose trung dap an tu so do STEP (lech 0.001 mm <= 0.1 mm)
SO LIEU B moi khop = +3.0 rad: dau tay z = 361.9 mm (tren mat de)
  OK   C: gui lai 3 lan -> tay dung yen o gioi han (xe dich 0.000 do)
  OK   C: Gazebo van chay (sim tang 18.0 s)
  OK   C: lenh binh thuong ngay sau van chay (joint_1 = 0.3000 rad)
  OK   B moi khop = +3.0 rad -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   B moi khop = -3.0 rad: MOI khop dung DUNG -90 do (doc [-90.0, -90.0, -90.0, -90.0] do)
SO LIEU B moi khop = -3.0 rad: q do = [-90.0, -90.0, -90.0, -90.0] do  /tcp_pose = [-0.00972, -0.0518, 0.05089] m  dap an = [-0.00972, -0.0518, 0.05089] m  lech = 0.001 mm
  OK   B moi khop = -3.0 rad: /tcp_pose trung dap an tu so do STEP (lech 0.001 mm <= 0.1 mm)
SO LIEU B moi khop = -3.0 rad: dau tay z = 50.9 mm (tren mat de)
  OK   C: gui lai 3 lan -> tay dung yen o gioi han (xe dich 0.000 do)
  OK   C: Gazebo van chay (sim tang 18.0 s)
  OK   C: lenh binh thuong ngay sau van chay (joint_1 = 0.3000 rad)
  OK   B moi khop = -3.0 rad -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   D: lenh trong tam dua dau tay duoi mat de -> cong KHONG sua lenh
  OK   D: tay di HET toi dich [0.0, 0.0, -1.5, 0.0] (lech 0.000 do)
SO LIEU D duoi mat de: q do = [-0.0, -0.0, -85.944, -0.0] do  /tcp_pose = [0.03296, -0.016, -0.08022] m  dap an = [0.03296, -0.016, -0.08022] m  lech = 0.001 mm
  OK   D duoi mat de: /tcp_pose trung dap an tu so do STEP (lech 0.001 mm <= 0.1 mm)
  OK   D: /tcp_pose z = -80.2 mm < -50 mm (duoi mat de, khong bi chan)
  OK   D -> ve 0 duoc, khong ket (xa nhat 0.000 do)
TAT CA DAT.
```

## Bước 8 — Từng khớp vượt cả hai phía + lệnh NaN (`kiem_cong_lenh`)

```
  OK   /joint_states du 4 khop
  OK   cong_lenh dang nghe /arm_controller/joint_trajectory
  OK   /tcp_pose co du lieu
  OK   joint_1 = +118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_1 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.00 do)
  OK   joint_1 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   joint_1 = -118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_1 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.00 do)
  OK   joint_1 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   joint_2 = +118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_2 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.00 do)
  OK   joint_2 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   joint_2 = -118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_2 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.00 do)
  OK   joint_2 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   joint_3 = +118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_3 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.00 do)
  OK   joint_3 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   joint_3 = -118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_3 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.00 do)
  OK   joint_3 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   joint_4 = +118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_4 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.00 do)
  OK   joint_4 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   joint_4 = -118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_4 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.00 do)
  OK   joint_4 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   lenh co NaN bi BO: tay dung yen (xe dich 0.000 do)
  OK   Gazebo van chay sau lenh NaN (sim tang 6.0 s)
  OK   lenh binh thuong ngay sau lenh NaN: toi dung dich cong lenh (lech 0.000 do)
SO LIEU sau NaN: q = [17.19, 0.0, -0.0, -0.0] do  tcp = [0.247, 0.0906, 0.2511] m
  OK   sau NaN -> ve 0 duoc, khong ket (xa nhat 0.000 do)
  OK   /tcp_pose ve dung cho base (lech 0.00 mm)
TAT CA DAT.
```
