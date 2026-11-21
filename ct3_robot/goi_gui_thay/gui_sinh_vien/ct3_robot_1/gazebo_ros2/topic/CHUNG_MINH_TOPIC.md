# Chứng minh 5 topic hoạt động đúng (CT3_Robot_1)

Các lệnh dưới đây đã **chạy thật trên Gazebo của CT3_Robot_1 ngày 03/10/2026** (ROS 2 Jazzy + Gazebo Harmonic, chế độ headless). Kết quả ghi kèm là output thật. Chỉ lược phần lặp lại và số liệu hình học nội bộ, chỗ nào lược đều có ghi chú.

Gazebo chạy trên máy thầy. Máy bạn chỉ cần:

```bash
source /opt/ros/jazzy/setup.bash      # hoac humble
export ROS_DOMAIN_ID=3
```

## Bước 0 — Cả 5 topic tồn tại đúng kiểu

```bash
ros2 topic type /arm_controller/joint_trajectory
ros2 topic type /joint_states
ros2 topic type /tf
ros2 topic type /tcp_pose
ros2 topic type /model/ct3_robot_1/pose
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
    sec: 10
    nanosec: 209000000
  frame_id: base_link
name:
- joint_1
- joint_2
- joint_3
- joint_4
- joint_5
- joint_6
position:
- -1.742664280038036e-06
- 2.1532382889601504e-05
- 8.836571666985735e-06
- 5.503178843461036e-07
- -3.333456793584658e-08
- 7.445519369228287e-13
(velocity, effort - luoc)
```

## Bước 2 — `/tcp_pose` (điểm cuối lấy thẳng từ plugin Gazebo)

```bash
ros2 topic echo --once /tcp_pose
```
```
header:
  stamp:
    sec: 13
    nanosec: 503000000
  frame_id: base_link
point:
  x: 0.03374164076550747
  y: 0.01801094015830257
  z: 0.42854326906421053
---
```

Trùng điểm cuối đo trên file STEP `(33.733, 18.011, 428.544)` mm.

## Bước 3 — `/model/ct3_robot_1/pose` (dữ liệu thô của plugin, có tên link)

```bash
ros2 topic echo --once /model/ct3_robot_1/pose
```
Kết quả thật (chỉ chép phần tử điểm cuối; các phần tử khác chỉ ghi tên):
```
transforms:
- header:
    stamp:
      sec: 15
      nanosec: 32000000
    frame_id: ct3_robot_1
  child_frame_id: ct3_robot_1/tcp
  transform:
    translation:
      x: 0.03374164076550766
      y: 0.01801094015830256
      z: 0.4285432690642106
    rotation:
      x: 8.424445813705214e-10
      y: 1.5459636194184023e-05
      z: 3.0489577448581595e-05
      w: 0.9999999994156926
- ... 7 phan tu khac (chi ghi ten): ct3_robot_1/link_6, ct3_robot_1/link_5, ct3_robot_1/link_4, ct3_robot_1/link_3, ct3_robot_1/link_2, ct3_robot_1/link_1, ct3_robot_1/base_link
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
link_4 → link_5
link_5 → link_6
```
Không có `tcp`: điểm cuối đọc ở `/tcp_pose`.

## Bước 5 — `/arm_controller/joint_trajectory` điều khiển được khớp

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, 0.2, -0.3, -0.5, 0.0, 0.0], time_from_start: {sec: 2}}]}"
sleep 6
ros2 topic echo --once /joint_states
ros2 topic echo --once /tcp_pose
```
```
header:
  stamp:
    sec: 28
    nanosec: 920000000
  frame_id: base_link
name:
- joint_1
- joint_2
- joint_3
- joint_4
- joint_5
- joint_6
position:
- 0.30000054711404595
- 0.19999417384732338
- -0.3000029820517533
- -0.5000001272038586
- 3.791214788635783e-09
- 6.117146263270643e-13
(velocity, effort - luoc)
```
```
header:
  stamp:
    sec: 31
    nanosec: 198000000
  frame_id: base_link
point:
  x: -0.056743828458050836
  y: 0.0015219831228968032
  z: 0.41250412268766756
---
```

## Bước 6 — Kiểm tự động trên máy thầy (`kiem_gazebo`)

```
  OK   /joint_states co du 6 khop
  OK   /tcp_pose co du lieu tu plugin Gazebo
  OK   cong_lenh dang nghe /arm_controller/joint_trajectory
SO LIEU base: q = [-0.0, 0.0, 0.0, 0.0, -0.0, 0.0]  tcp = [0.03374, 0.01801, 0.42854]
  OK   tcp tai base trung diem cuoi do tren STEP (lech 0.01 mm)
  OK   lenh thieu joint_6 bi controller tu choi (joint_2 dung yen)
  OK   joint_2 toi -0.5 rad (-0.500)
  OK   cac khop khac van o 0
SO LIEU joint_2=-0.5: q = [0.0, -0.5, -0.0, -0.0, 0.0, 0.0]  tcp = [-0.13033, 0.01802, 0.39872]
  OK   tcp doi theo joint_2 (166.8 mm)
TAT CA DAT.
```

## Bước 7 — Vượt giới hạn ±90° + đầu tay xuống dưới mặt đế (`kiem_gioi_han`)

- A: một khớp vượt giới hạn, một khớp trong tầm.
- B: mọi khớp vượt giới hạn cùng chiều (±3 rad), mọi khớp dừng đúng ±90°.
- C: gửi lại lệnh vượt 3 lần thì tay đứng yên, Gazebo vẫn chạy. Sau đó một lệnh bình thường tới đúng đích.
- D: một lệnh trong tầm đưa đầu tay xuống dưới mặt đế. Tay đi hết, `/tcp_pose` có z âm.

Mỗi dòng `SO LIEU` so `/tcp_pose` với điểm cuối tính độc lập từ số đo STEP theo góc đo thật (lệch ≤ 0.1 mm).
```
  OK   Gazebo + cong_lenh + /tcp_pose san sang (6 khop)
SO LIEU base: q do = [-0.0, 0.001, 0.001, 0.0, -0.0, 0.0] do  /tcp_pose = [0.03374, 0.01801, 0.42854] m  dap an = [0.03374, 0.01801, 0.42854] m  lech = 0.001 mm
  OK   base: /tcp_pose trung dap an tu so do STEP (lech 0.001 mm <= 0.1 mm)
  OK   A: joint_1 = 3.0 rad (171.9 do) -> dung DUNG gioi han 90.0 do (doc 90.00 do)
  OK   A: joint_2 = 0.4 rad trong tam -> toi dung dich (doc 0.4001 rad)
  OK   A: cac khop con lai giu 0
  OK   A -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   B moi khop = +3.0 rad: MOI khop dung DUNG +90 do (doc [90.0, 90.0, 90.0, 90.0, 90.0, 90.0] do)
SO LIEU B moi khop = +3.0 rad: q do = [90.0, 90.0, 90.0, 90.0, 90.0, 90.0] do  /tcp_pose = [-0.01343, 0.03175, -0.05444] m  dap an = [-0.01343, 0.03174, -0.05444] m  lech = 0.001 mm
  OK   B moi khop = +3.0 rad: /tcp_pose trung dap an tu so do STEP (lech 0.001 mm <= 0.1 mm)
SO LIEU B moi khop = +3.0 rad: dau tay z = -54.4 mm (DUOI mat de)
  OK   C: gui lai 3 lan -> tay dung yen o gioi han (xe dich 0.000 do)
  OK   C: Gazebo van chay (sim tang 18.0 s)
  OK   C: lenh binh thuong ngay sau van chay (joint_1 = 0.3000 rad)
  OK   B moi khop = +3.0 rad -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   B moi khop = -3.0 rad: MOI khop dung DUNG -90 do (doc [-90.0, -90.0, -90.0, -90.0, -90.0, -90.0] do)
SO LIEU B moi khop = -3.0 rad: q do = [-90.0, -90.0, -90.0, -90.0, -90.0, -90.0] do  /tcp_pose = [0.0197, -0.02105, 0.06137] m  dap an = [0.0197, -0.02105, 0.06137] m  lech = 0.001 mm
  OK   B moi khop = -3.0 rad: /tcp_pose trung dap an tu so do STEP (lech 0.001 mm <= 0.1 mm)
SO LIEU B moi khop = -3.0 rad: dau tay z = 61.4 mm (tren mat de)
  OK   C: gui lai 3 lan -> tay dung yen o gioi han (xe dich 0.000 do)
  OK   C: Gazebo van chay (sim tang 18.0 s)
  OK   C: lenh binh thuong ngay sau van chay (joint_1 = 0.3000 rad)
  OK   B moi khop = -3.0 rad -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   D: lenh trong tam dua dau tay duoi mat de -> cong KHONG sua lenh
  OK   D: tay di HET toi dich [0.0, 1.3, 1.3, 1.3, 0.0, 0.0] (lech 0.000 do)
SO LIEU D duoi mat de: q do = [-0.0, 74.485, 74.485, 74.485, -0.0, -0.0] do  /tcp_pose = [0.01294, 0.01802, -0.07148] m  dap an = [0.01294, 0.01802, -0.07148] m  lech = 0.001 mm
  OK   D duoi mat de: /tcp_pose trung dap an tu so do STEP (lech 0.001 mm <= 0.1 mm)
  OK   D: /tcp_pose z = -71.5 mm < -50 mm (duoi mat de, khong bi chan)
  OK   D -> ve 0 duoc, khong ket (xa nhat 0.001 do)
TAT CA DAT.
```

## Bước 8 — Từng khớp vượt cả hai phía + lệnh NaN (`kiem_cong_lenh`)

```
  OK   /joint_states du 6 khop
  OK   cong_lenh dang nghe /arm_controller/joint_trajectory
  OK   /tcp_pose co du lieu
  OK   joint_1 = +118.6 do: toi dung dich cong lenh (lech 0.001 do)
  OK   joint_1 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.00 do)
  OK   joint_1 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_1 = -118.6 do: toi dung dich cong lenh (lech 0.001 do)
  OK   joint_1 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.00 do)
  OK   joint_1 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_2 = +118.6 do: toi dung dich cong lenh (lech 0.006 do)
  OK   joint_2 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.01 do)
  OK   joint_2 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_2 = -118.6 do: toi dung dich cong lenh (lech 0.006 do)
  OK   joint_2 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.01 do)
  OK   joint_2 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_3 = +118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_3 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.00 do)
  OK   joint_3 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_3 = -118.6 do: toi dung dich cong lenh (lech 0.000 do)
  OK   joint_3 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.00 do)
  OK   joint_3 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_4 = +118.6 do: toi dung dich cong lenh (lech 0.001 do)
  OK   joint_4 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.00 do)
  OK   joint_4 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_4 = -118.6 do: toi dung dich cong lenh (lech 0.002 do)
  OK   joint_4 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.00 do)
  OK   joint_4 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_5 = +118.6 do: toi dung dich cong lenh (lech 0.001 do)
  OK   joint_5 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.00 do)
  OK   joint_5 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_5 = -118.6 do: toi dung dich cong lenh (lech 0.001 do)
  OK   joint_5 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.00 do)
  OK   joint_5 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_6 = +118.6 do: toi dung dich cong lenh (lech 0.001 do)
  OK   joint_6 = +118.6 do: cong kep dung +90.0 do, khop khac giu 0 (doc +90.00 do)
  OK   joint_6 = +118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   joint_6 = -118.6 do: toi dung dich cong lenh (lech 0.001 do)
  OK   joint_6 = -118.6 do: cong kep dung -90.0 do, khop khac giu 0 (doc -90.00 do)
  OK   joint_6 = -118.6 do -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   lenh co NaN bi BO: tay dung yen (xe dich 0.000 do)
  OK   Gazebo van chay sau lenh NaN (sim tang 6.0 s)
  OK   lenh binh thuong ngay sau lenh NaN: toi dung dich cong lenh (lech 0.001 do)
SO LIEU sau NaN: q = [17.19, 0.0, 0.0, 0.0, -0.0, 0.0] do  tcp = [0.0265, 0.0273, 0.4285] m
  OK   sau NaN -> ve 0 duoc, khong ket (xa nhat 0.001 do)
  OK   /tcp_pose ve dung cho base (lech 0.00 mm)
TAT CA DAT.
```
