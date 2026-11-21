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

`canhtay_kit/bang_khop.py` — mỗi khớp một ô nhập góc + bốn nút `-10 -1 +1 +10` (luôn ra
số tròn), cột **đo được** đọc từ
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
| `urdf/ros2_control.xacro` | khai báo `gz_ros2_control` + plugin Gazebo — joint_1..4 có `command_interface` (điều khiển được), joint_5/6 chỉ có `state_interface` (chỉ đọc, khoá cố định) |
| `meshes/*.stl` | 1 file mỗi link, sinh từ CAD |
| `config/controllers.yaml` | `arm_controller` chỉ quản lý joint_1..4 (không còn `gripper_controller`) — khớp 5, 6 khoá cứng, không nhận lệnh điều khiển nữa |
| `worlds/ban_ve.sdf` | thế giới Gazebo: sàn + thớt gỗ; bộ giải **PGS** (Dantzig abort khi mesh đâm thớt) |
| `canhtay_kit/cong_lenh.py` | **cổng lệnh**: kẹp góc vào giới hạn URDF, cắt lệnh đâm thớt/sàn (dừng cách mặt 2 mm) — **bản sao y hệt** bên `canhtay_nhom7` |
| `canhtay_kit/kiem_cong_lenh.py` | kiểm cổng lệnh trên Gazebo thật: `ros2 run canhtay_kit kiem_cong_lenh` |
| `test/test_cong_lenh.py` | FK của cổng = `dong_hoc.tcp_urdf`; khoảng hở ~0 ở đúng tư thế Gazebo dừng thật |
| `test/test_urdf.py` | ghép lại 7 STL tại `q = 0`, so bao với bản CAD |
| `test/test_xung.py` | đổi góc ↔ xung |

## Cái bẫy đã gỡ

**Gazebo không nạp được mesh nếu thiếu `GZ_SIM_RESOURCE_PATH`.** Gazebo đổi
`package://canhtay_kit/...` thành `model://canhtay_kit/...` rồi tìm trong biến đó. Không
đặt thì robot **vẫn chạy** (điều khiển vị trí vẫn đúng) nhưng trong Gazebo **không thấy gì**,
log báo `Unable to find file with URI [model://canhtay_kit/meshes/...]`. `gazebo.launch.py`
đã tự đặt biến này.

**`/joint_states` là topic ai cũng ghi đè được.** Ngày 20/09/2026 cột "Gazebo đo về"
giật qua lại giữa `-10.02` và `-71.19` độ. Không phải Gazebo sai — `ros2 topic info -v
/joint_states` cho thấy **2 publisher**: `joint_state_broadcaster` (frame_id `base_link`,
sim time, ~98 Hz) và một `joint_state_publisher` lạ (frame_id rỗng, wall time, ~10 Hz).
Kẻ lạ đến từ **máy khác trong cùng subnet** — ROS mặc định `ROS_AUTOMATIC_DISCOVERY_RANGE
= SUBNET` và không đặt `ROS_DOMAIN_ID` nên cả mạng chung một đồ thị. Đã chặn hai tầng:

- `~/.bashrc` đặt `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (chỉ ăn với tiến trình bật
  **sau** đó — đang chạy dở thì phải bật lại)
- `bang_khop.py` `_nhan()` chỉ nhận bản tin có `frame_id == 'base_link'`, đếm số bản tin
  lạ rồi **hiện cảnh báo đỏ** dưới bảng chứ không lọc im lặng. Ghim bằng
  `test/test_bang_khop.py`.

Cùng lỗi này tự gây được: **đừng chạy `rviz.launch.py` song song `gazebo.launch.py`** —
file đó bật `joint_state_publisher_gui`, đánh nhau với `joint_state_broadcaster`. Muốn
RViz thì dùng `gazebo.launch.py rviz:=true` (chỉ bật `rviz2`).

**`-0` và `+0` là hai chữ khác nhau.** Khớp 1 trong Gazebo dao quanh 0 ở mức
**`1e-18` rad** — nhiễu số của bộ giải, nhỏ hơn 1 đếm PCA9685 (0.404°) khoảng `10^15` lần
— nhưng đủ để **lật dấu** ~98 lần mỗi giây. `'%+8.2f'` in ra `-0.00` rồi `+0.00` luân
phiên, nhìn đúng như ô bị giật. Các khớp khác đứng yên ở một số khác 0 (`joint_2 =
−6.6e-11`) nên dấu ổn định — chỉ một mình khớp 1 giật. `so_gon()` in ra mà toàn số 0 thì
in lại từ `0.0` dương, nên cả cụm giá trị quanh 0 ra **cùng một chữ**. Ghim bằng
`test_nhieu_so_hai_dau_deu_ra_cung_mot_chu`.

**Khớp chạm giới hạn là kẹt luôn (DART 6.13).** Ngày 27/09/2026: lệnh đúng giới hạn → khớp dừng
ở giới hạn + 1e-13 rad và **mọi lệnh sau đứng im** — DART bỏ lệnh servo khi khớp nằm trên giới hạn,
trọng lực đè khớp dính luôn. Lùi lệnh vào 1e-3 rad vẫn không chắc (tay nặng vọt qua đích 0.06°).
Sửa: `gazebo.launch.py` spawn vào Gazebo URDF **nới giới hạn 5°**; node `cong_lenh` kẹp lệnh ở
giới hạn thật → khớp không bao giờ chạm chặn vật lý.

**Đâm thớt/sàn làm Gazebo tắt.** Không phải tự tắt — bộ giải Dantzig của DART **abort**
(`dLCP::transfer_i_from_C_to_N`, exit 134) vì mesh 40k–150k tam giác cho quá nhiều điểm tiếp xúc.
Sửa hai lớp: `cong_lenh` cắt lệnh ở chỗ còn cách mặt 2 mm; world dùng bộ giải **PGS** (không abort)
phòng khi vẫn chạm, ví dụ ai gọi action `follow_joint_trajectory` (không đi qua cổng).
