# Mô phỏng Gazebo (gói `xe_mecanum`)

Gazebo Harmonic + ROS 2 Jazzy. Thế giới `worlds/world.sdf` (sàn trống, world tên `san_phang`) và xe
`urdf/xe.urdf.xacro` tách riêng (góp ý của thầy 14/10/2026). Tên xe đặt lúc sinh, **chỉ máy host** sinh/xóa xe.
Mô phỏng ở `ROS_DOMAIN_ID=5`, xe thật ở 6 (`xe_that.md`). Bạn bè ở xa: `noi_tu_xa.md`.

## Build

```bash
cd ~/learnspaces/robot/mobile_robot/ros2 && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
source install/setup.bash
```

Sửa `xe.urdf.xacro` hoặc `config/thong_so.yaml` thì sinh lại file model rồi build:
`cd ros2/xe_mecanum && python3 -m xe_mecanum.sdf_gazebo` (test bắt nếu quên). File model là SDF vì URDF không mang
được `gz:expressed_in` của ma sát con lăn.

## Máy host: mở thế giới, sinh / xóa xe

Mỗi terminal: `source /opt/ros/jazzy/setup.bash && source ~/learnspaces/robot/mobile_robot/ros2/install/setup.bash && export ROS_DOMAIN_ID=5`
(có bạn bè qua Tailscale thì terminal A dùng `chay_host.sh`, xem `noi_tu_xa.md`).

Terminal A, thế giới (giữ mở):

```bash
ros2 launch xe_mecanum the_gioi.launch.py                  # có cửa sổ Gazebo
ros2 launch xe_mecanum the_gioi.launch.py headless:=true   # chỉ server
```

Terminal B, sinh / xóa xe bằng lệnh có sẵn của `ros_gz_sim` (chạy xong là thoát; x, y, Y phải là số thực):

```bash
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=san_phang entity_name:=xe1 file:=$(ros2 pkg prefix --share xe_mecanum)/urdf/xe_mecanum.sdf
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=san_phang entity_name:=xe2 file:=$(ros2 pkg prefix --share xe_mecanum)/urdf/xe_mecanum.sdf x:=0.6 y:=0.0 Y:=1.5708
ros2 launch ros_gz_sim gz_remove_model.launch.py world:=san_phang entity_name:=xe1
```

- Node `quan_ly_xe` (chạy cùng thế giới) đọc `gz model --list` mỗi 2 s: model mới có đủ `khop_banh_1..4` thì bật
  node ROS của xe đó (`cau_xe.launch.py`: cầu ros_gz, `nut_xe`, `pose_xe`, `robot_state_publisher`), sau vài giây
  có `/xe1/cmd_vel`, `/xe1/pose`...; model mất thì tắt.
- Tên xe: chữ cái đầu rồi chữ/số/`_` (vd `an`, `binh2`). Gazebo host chỉ nghe localhost (`GZ_IP=127.0.0.1`), máy
  khác không sinh/xóa được.
- Đổi world: terminal A thêm `the_gioi:=<file .sdf>`, lệnh sinh/xóa đổi `world:=<tên world trong file đó>`. World
  mới cần plugin `gz-sim-physics-system`, `gz-sim-user-commands-system`, `gz-sim-scene-broadcaster-system`, sàn ở
  z = 0, ma sát sàn `mu ≥ 1` (chép từ `worlds/world.sdf`). Có vật cản thì đặt `x:= y:=` ở chỗ trống.
- Dừng: gửi lệnh dừng cho xe, rồi Ctrl+C terminal A (tắt thế giới = xóa mọi xe).

## Topic của mỗi xe

Tên đổi được trong `config/topic.yaml`. Ví dụ `xe1`:

| Topic | Kiểu | Chiều | Ý nghĩa |
|---|---|---|---|
| `/xe1/cmd_vel` | `std_msgs/Float64MultiArray` | gửi | `[u1..u4]` xung PWM 4 bánh, **-1..1** (không tải: bánh quay u × 41.67 rad/s) |
| `/xe1/phi` | `std_msgs/Float64MultiArray` | nhận | tốc độ 4 bánh thật, chuẩn hóa -1..1 như `cmd_vel` |
| `/xe1/vel_robot` | `std_msgs/Float64MultiArray` | nhận | `[ẋ_R, ẏ_R, θ̇]` vận tốc Gazebo **đo**, hệ xe, **m/s, m/s, rad/s** |
| `/xe1/vel_global` | `std_msgs/Float64MultiArray` | nhận | `[ẋ_I, ẏ_I, θ̇]` vận tốc Gazebo **đo**, hệ toàn cục, **m/s, m/s, rad/s** |
| `/xe1/pose` | `std_msgs/Float64MultiArray` | nhận | `[x, y, θ]` = Pose của model `xe1` so với world, đúng số Gazebo hiện khi bấm `xe1` trên Entity Tree |
| `/model/xe1/pose` | `tf2_msgs/TFMessage` | nhận | dữ liệu gốc của PosePublisher (nguồn của `pose`, có cả z, roll, pitch) |
| `/xe1/odom` | `nav_msgs/Odometry` | nhận | tư thế + vận tốc thật (nguồn của `vel_robot`, `vel_global`) |
| `/xe1/joint_states` | `sensor_msgs/JointState` | nhận | góc + vận tốc 4 khớp bánh |

- Thứ tự bánh: trước-trái, trước-phải, sau-phải, sau-trái. `cmd_vel` có số ngoài -1..1 thì **cả lệnh bị bỏ**, báo
  lỗi lên `/rosout`, xe giữ lệnh cũ. Lệnh mới nhất được giữ tới khi có lệnh khác; muốn dừng thì gửi toàn 0.
- Cây TF: `world → <tenxe>/odom → <tenxe>/base_link → <tenxe>/banh_1..4`. RViz: Fixed Frame = `world`.
- Gốc model = gốc `base_link` = điểm trên **mặt sàn ngay dưới tâm xe**. Bấm vào một link trên Entity Tree thì Gazebo
  hiện pose so với model, nên số đó đứng yên khi xe chạy.

## Lệnh gửi / đọc (máy host hoặc máy bạn bè)

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=5 XE=xe1
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.2, -0.2, -0.2, 0.2]}"   # tiến 0.2
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"     # dừng
ros2 topic echo --once /$XE/phi --field data          # [u1..u4]       vận tốc 4 bánh, -1..1
ros2 topic echo --once /$XE/vel_robot --field data    # [ẋ_R, ẏ_R, θ̇]  hệ xe, m/s m/s rad/s
ros2 topic echo --once /$XE/vel_global --field data   # [ẋ_I, ẏ_I, θ̇]  hệ toàn cục
ros2 topic echo --once /$XE/pose --field data         # [x, y, θ]      m, m, rad
ros2 topic echo /rosout --field msg                   # lỗi lệnh vượt ±1
```

`-r 10 -t 20` gửi 10 lần/giây trong 2 giây: `--once` có lúc rớt lệnh khi bên nhận chưa kịp khớp (đo 17/10/2026).
Bỏ `--once` ở lệnh echo thì đọc liên tục. Dòng `A message was lost!!!` chỉ là cảnh báo.

**Đổi m/s ra % xung.** `vel_robot` / `vel_global` là vận tốc Gazebo đo (twist của `odom`), không tính từ động học.
100% xung = mỗi bánh 41.67 rad/s, r = 0.024 m:

| Trục | 100% xung (`1`) | 1% xung (`0.01`) |
|---|---|---|
| ẋ, ẏ | **1.00008 m/s** = 0.024 × 41.67 | 0.0100008 m/s |
| θ̇ | **7.4494 rad/s** = 1.00008 ÷ (l_x + l_y), l_x + l_y = 0.049 + 0.08525 m | 0.074494 rad/s |

Ví dụ `vel_robot` = `[0.5, 0, 0]` → tiến 49.996%; θ̇ = −3.7247 rad/s → quay cùng chiều kim đồng hồ 50%.
Xe thật phát `vel_robot` cùng đơn vị, cùng hệ số.

## Vật lý trong mô phỏng

- **Ma sát mecanum:** bánh va chạm bằng quả cầu; `mu = 1` dọc trục con lăn chạm sàn (`fdir1`), `mu2 = 0` theo phương
  con lăn lăn tự do. `fdir1` gắn `gz:expressed_in="base_link"` (`xe_mecanum/sdf_gazebo.py`); thiếu nó xe không đi
  ngang được (lượt đối chứng trong `kiem_chung/ket_qua_doi_chung.txt`).
- **Bánh = motor DC** (17/10/2026): Gazebo chỉ nhận mô-men (ApplyJointForce), `nut_xe` gửi τ = u × `momen_ket_n_m`
  (1 N·m, SỐ TẠM), khớp có giảm chấn b = `momen_ket_n_m / phi_toi_da_rad_s` (back-EMF). Vậy τ = momen_ket × (u − φ̇/41.67):
  chạy đều thì bánh quay đúng u × 41.67 rad/s **bất kể xe nặng nhẹ**, có tải thì chậm như motor thật. Xung 0 = hãm
  chứ không khoá: gửi 1 bánh (vd `[0.1, 0, 0, 0]`) thì xe chạy theo J⁺, 3 bánh kia bị kéo quay theo J·J⁺·φ. Một bánh
  xung ≳ 0.4 thì trượt.
- **Tầng trên** (20/10/2026): mica trên + 4 ống đồng + RPLIDAR C1 là 2 link `mica_tren`, `lidar` gắn khớp fixed;
  sdformat gộp vào `base_link` (khối lượng, trọng tâm, quán tính tổng). Va chạm: hộp mica trên, 4 trụ ống đồng, hộp
  lidar. Cả xe 607 g (SỐ TẠM), trọng tâm lệch trước 7.4 mm (lidar), cao 54 mm. Lidar **chưa có cảm biến quét**.

## Kiểm trên Gazebo thật

```bash
ros2 launch xe_mecanum the_gioi.launch.py headless:=true
# sinh xe1 (0, 0, 0), xe2 (0, 0.6, 1.5708), xe3 (0, -0.6, 3.1416) như trên, rồi mỗi xe một lượt:
ros2 run xe_mecanum kiem_gazebo --ten xe2 --xe-dung-yen xe1 xe3      # KET QUA: DAT 8/8
```

Thử ở domain khác domain 5 để không lẫn với host đang chạy: `export ROS_DOMAIN_ID=<số khác> GZ_PARTITION=<tên riêng>`
ở mọi terminal. Kết quả lưu ở `kiem_chung/`; đo thêm (vận tốc theo xung, `phi_d`, 1 bánh, phanh, thanh ngang):
`kiem_chung/do_them.py`.

## Gói `mobile_ws` gửi thầy

`./dong_goi.sh` tạo `~/Desktop/mobile_ws` (`src/xe_mecanum` + `command.md`), không ghi đè nếu thư mục đã có. Máy
đích chỉ cần ROS 2 Jazzy + `ros-jazzy-ros-gz` + colcon.
