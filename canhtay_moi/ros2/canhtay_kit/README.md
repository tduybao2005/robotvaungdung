# `canhtay_kit` — gói ROS2 của cánh tay mới

Gói ROS2 **riêng** cho cánh tay dựng từ file CAD thật của kit. Tách khỏi `canhtay_arm`
(gói của mô hình hình-khối cũ) để sửa bên này không đụng bên kia.

Thư mục thật nằm ở đây; `ros2_ws/src/canhtay_kit` chỉ là **symlink** trỏ về, để
`colcon build` trong `ros2_ws` vẫn thấy như mọi gói khác.

## Chạy

```bash
cd /home/ncd/learnspaces/robot/ros2_ws
colcon build --packages-select canhtay_kit && . install/setup.bash

ros2 launch canhtay_kit rviz.launch.py          # chi xem hinh trong RViz
ros2 launch canhtay_kit gazebo.launch.py        # Gazebo + bang chinh khop
ros2 launch canhtay_kit gazebo.launch.py rviz:=true      # them RViz
ros2 launch canhtay_kit gazebo.launch.py headless:=true  # khong mo cua so Gazebo
ros2 launch canhtay_kit gazebo.launch.py bang:=false     # khong mo bang chinh khop

ros2 run canhtay_kit bang_khop --ros-args -p use_sim_time:=true   # bang chinh khop rieng
```

## Bảng chỉnh khớp

`canhtay_kit/bang_khop.py` — mỗi khớp một thanh trượt (độ), cột **đo được** đọc từ
`/joint_states`, cột **xung** hiện độ rộng xung tương ứng.

Bảng này **đọc tên khớp và giới hạn thẳng từ URDF**, không gắn vào bảng DH, nên đổi mô
hình không phải sửa code.

## Xung servo — chưa có số

Cột "xung" lấy từ `canhtay_moi/robot_that/xung_base.json`, chính là file mà
`canhtay_moi/robot_that/bang_xung.py` ghi ra khi bạn dò xung base trên robot thật.
Khớp nào chưa dò thì hiện `chua do` — **không đoán bừa**, vì đoán sai là servo đâm cơ khí.

Dò xong thì bảng tự hiện số, không phải sửa gì. Đổi đường file bằng tham số ROS
`duong_xung`.

## File trong gói

| | |
|---|---|
| `urdf/canhtay.urdf.xacro` | **sinh tự động** bởi `canhtay_moi/script/xuat_ros2.py` — đừng sửa tay |
| `urdf/ros2_control.xacro` | khai báo 6 khớp cho `gz_ros2_control` + plugin Gazebo |
| `meshes/*.stl` | 1 file mỗi link, sinh từ CAD |
| `config/controllers.yaml` | `arm_controller` (khớp 1–5) + `gripper_controller` (khớp 6) |
| `worlds/ban_ve.sdf` | thế giới Gazebo: sàn + bàn vẽ |
| `test/test_urdf.py` | ghép lại 7 STL tại `q = 0`, so bao với bản CAD |
| `test/test_xung.py` | đổi góc ↔ xung |

## Cái bẫy đã gỡ

**Gazebo không nạp được mesh nếu thiếu `GZ_SIM_RESOURCE_PATH`.** Gazebo đổi
`package://canhtay_kit/...` thành `model://canhtay_kit/...` rồi tìm trong biến đó. Không
đặt thì robot **vẫn chạy** (điều khiển vị trí vẫn đúng) nhưng trong Gazebo **không thấy gì**,
log báo `Unable to find file with URI [model://canhtay_kit/meshes/...]`. `gazebo.launch.py`
đã tự đặt biến này.
