# Chứng minh 5 topic hoạt động đúng ({{TEN}})

Các lệnh dưới đây đã **chạy thật trên Gazebo của {{TEN}} ngày {{NGAY_CHUNG_MINH}}** (ROS 2 Jazzy + Gazebo Harmonic, chế độ headless). Kết quả ghi kèm là output thật. Chỉ lược phần lặp lại và số liệu hình học nội bộ, chỗ nào lược đều có ghi chú.

Gazebo chạy trên máy thầy. Máy bạn chỉ cần:

```bash
source /opt/ros/jazzy/setup.bash      # hoac humble
export ROS_DOMAIN_ID={{DOMAIN}}
```

## Bước 0 — Cả 5 topic tồn tại đúng kiểu

```bash
ros2 topic type /arm_controller/joint_trajectory
ros2 topic type /joint_states
ros2 topic type /tf
ros2 topic type /tcp_pose
ros2 topic type /model/{{GOI}}/pose
```

Kết quả thật:
```
{{CM_TYPE}}
```

## Bước 1 — `/joint_states` đọc được góc (dáng base, chưa gửi lệnh)

```bash
ros2 topic echo --once /joint_states
```
```
{{CM_JOINT_STATES}}
```

## Bước 2 — `/tcp_pose` (điểm cuối lấy thẳng từ plugin Gazebo)

```bash
ros2 topic echo --once /tcp_pose
```
```
{{CM_TCP}}
```

Trùng điểm cuối đo trên file STEP `{{TCP_MM}}` mm.

## Bước 3 — `/model/{{GOI}}/pose` (dữ liệu thô của plugin, có tên link)

```bash
ros2 topic echo --once /model/{{GOI}}/pose
```
Kết quả thật (chỉ chép phần tử điểm cuối; các phần tử khác chỉ ghi tên):
```
{{CM_MODEL_POSE}}
```

## Bước 4 — `/tf` chỉ có từng cặp cha–con liền kề

```bash
ros2 topic echo --once /tf
```
Kết quả thật (chỉ ghi tên frame, lược số):
```
{{CM_TF}}
```
Không có `tcp`: điểm cuối đọc ở `/tcp_pose`.

## Bước 5 — `/arm_controller/joint_trajectory` điều khiển được khớp

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: {{DS_KHOP_YAML}},
  points: [{positions: {{VI_DU_VI_TRI}}, time_from_start: {sec: 2}}]}"
sleep 6
ros2 topic echo --once /joint_states
ros2 topic echo --once /tcp_pose
```
```
{{CM_LENH_JOINT_STATES}}
```
```
{{CM_LENH_TCP}}
```

## Bước 6 — Kiểm tự động trên máy thầy (`kiem_gazebo`)

```
{{CM_KIEM_GAZEBO}}
```

## Bước 7 — Vượt giới hạn ±90° + đầu tay xuống dưới mặt đế (`kiem_gioi_han`)

- A: một khớp vượt giới hạn, một khớp trong tầm.
- B: mọi khớp vượt giới hạn cùng chiều (±3 rad), mọi khớp dừng đúng ±90°.
- C: gửi lại lệnh vượt 3 lần thì tay đứng yên, Gazebo vẫn chạy. Sau đó một lệnh bình thường tới đúng đích.
- D: một lệnh trong tầm đưa đầu tay xuống dưới mặt đế. Tay đi hết, `/tcp_pose` có z âm.

Mỗi dòng `SO LIEU` so `/tcp_pose` với điểm cuối tính độc lập từ số đo STEP theo góc đo thật (lệch ≤ 0.1 mm).
```
{{CM_KIEM_GIOI_HAN}}
```

## Bước 8 — Từng khớp vượt cả hai phía + lệnh NaN (`kiem_cong_lenh`)

```
{{CM_KIEM_CONG_LENH}}
```
