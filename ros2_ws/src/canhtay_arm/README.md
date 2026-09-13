# canhtay_arm

Goi ROS 2 (ament_python) mo phong canh tay 6 khop (base moi) theo bang Modified DH (DH.jpg),
chay trong Gazebo (gz Harmonic) voi ros2_control, co node dong hoc thuan (FK) va dong hoc
nguoc (IK) de ve so 6 tren mat ban.

## Bang DH (Modified DH / Craig): `i-1_T_i = Rx(alpha_{i-1}) . Tx(a_{i-1}) . Rz(theta_i) . Tz(d_i)`

| i | alpha(i-1) | a(i-1) |  d_i | theta_i | Y nghia |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 0.2 | q1 | KHOP 1 (base) |
| 2 | 0 | 0 | 0.0155 | 0 | co dinh - horn 1 + tam ngang + nua than servo 2 nam ngang |
| 3 | 0 | 0 | 0 | +90 do | co dinh - xoay Rz(90) |
| 4 | +90 do | 0 | 0 | q2 | KHOP 2 (vai) - **KHOA CUNG = 0** nhu robot that |
| 5 | 0 | -0.2 | 0 | q3 | KHOP 3 (khuyu) |
| 6 | 0 | -0.2 | 0 | q4 | KHOP 4 (co tay pitch) |
| 7 | 0 | 0 | 0 | -90 do | co dinh |
| 8 | 0 | +0.025 | 0 | 0 | co dinh - khop 5 THAP hon khop 4 25 mm (x7 = -Z; servo 5 treo ngay duoi servo 4) |
| 9 | +90 do | 0 | 0 | q5 | KHOP 5 (co tay roll, truc doc dung cu) |
| 10 | 0 | 0 | 0.14175 | 0 | KHOP 6 + gripper: tool0 = TAM MA KEP (da bo but) |

Nguon su that duy nhat cua bang tren la `canhtay_arm/dong_hoc_v2.py` (copy nguyen van tu
`canhtay/dong_hoc_v2.py` trong repo). URDF (`urdf/canhtay.urdf.xacro`) sinh 1-1 tu 10 hang nay
(moi hang DH = 1 joint URDF), nen TF trong ROS trung khit voi ket qua numpy/roboticstoolbox
(kiem chung boi `test/test_dong_hoc_v2.py::test_urdf_trung_bang_dh`).
Khop 1-2 sat nhau (servo 2 nam ngang trong cup); servo 5 treo NGAY DUOI servo 4 - xem muc Khung co khi v4.
Tai q = 0: J2 (0, 0, 0.2155), J3 (0, -0.2, 0.2155), J4 (0, -0.4, 0.2155), J5 (0, -0.4, 0.1905), tool0 (0, -0.54175, 0.1905).

## Ten frame / joint

- Frame: `base_link` (goc) -> `link_1` .. `link_9` (ung dung hang DH 1..9) -> `tool0` (hang 10) -> `finger_link`, `finger_link_2`,
  `ngon_link_1/2`, `thanh_link_1/2` (gripper).
- Joint dieu khien duoc: `joint_1` .. `joint_5` (J1..J5 trong bang DH), `joint_6` (dong/mo gripper,
  KHONG nam tren chuoi toi `tool0` nen khong doi pose dung cu).
- Joint co dinh: `world_fixed`, `fix_2`, `fix_3`, `fix_7`, `fix_8`, `fix_10`.

**Luu y quan trong:** `joint_2` (khop vai) khoa cung = 0 nhu robot that (gioi han URDF
`lower=0 upper=0.001` de tranh canh bao khoang gioi han bang 0 o mot so cong cu). IK
(`giai_dong_hoc_nguoc` trong `dong_hoc_v2.py`) vi vay chi rang buoc VI TRI dau but
(`mask=[1,1,1,0,0,0]`): J1, J3, J4 quyet dinh vi tri, J5 khong anh huong (tool0 nam tren truc J5).

## Khung cơ khí chi tiết v4 (theo ảnh robot thật + kit 6DOF nhôm đen)

- **Servo LD-25MG**: thân đen 40×20×40.5, 2 tai bắt vít, boss trục ra, ốc bạc (macro `servo` → link phụ `ct_servo_N`).
- **Khớp 1→2 (link_1)**: horn 1 → tấm ngang → **cup bracket** ôm servo 2 **nằm ngang** (thân dọc Y, trục ra dọc X): tấm lưng áp mặt sau
  servo, tấm nắp nằm trên 2 tai (đỉnh servo ló qua nắp). Khớp 2 cách khớp 1 đúng `d2 = 0.0155` (horn 3.5 + tấm 2 + nửa thân 10).
- **Khớp 2→3, 3→4 (link_4, link_5)**: **H-bracket = 2 chữ U BẰNG NHAU** (cùng bản 30, cùng dài 98, cùng đầu bo tròn): U rộng
  (2 cánh tại X = ±24.75 ôm horn/bạc đạn khớp cha) + U cúp **đối xứng** (nắp X = +21.25, lưng X = −21.25 ôm servo con);
  2 đáy áp nhau, 4 ốc; nắp cao hơn tai servo con 4.75 mm → kê **2 cối đệm** r3 dưới 2 ốc bắt tai (macro `khung_h`).
- **Bạc đạn trắng** (r8, dày 3) lộ ra NGOÀI cánh U rộng phía đối diện horn ở khớp 2/3/4 (+ đầu ốc), như ảnh robot thật.
- **Khớp 4→5 (link_6)**: U rộng ngắn ôm servo 4 + **tấm treo servo 5** (tấm 2 mm bắt vào mặt trước đáy U, thân servo lọt qua cửa sổ);
  servo 5 nằm ngang (thân dọc X, trục ra −Y) **treo NGAY DƯỚI servo 4**: đỉnh thân servo 5 (Z = 0.2005) ngang mép dưới cánh U
  → `a7 = +0.025`; mặt trục chỉ nhô tới `x_mat_servo_5 = 0.03125` (= 50 % của 0.0625 cũ). Bỏ hết thanh nối dài giữa 1–2 và 4–5.
- **link_9**: chỉ horn 5 (mặt trục servo 5 tại 0.03125 m dọc dụng cụ). Đế kìm có tai gập bắt 4 ốc thẳng vào horn 5.
- **Gripper theo kit** (frame **G**: gốc = tâm giữa 2 bánh răng = `tool0 + (kim_cao, 0, −kim_lui)` = `tool0 + (0.009, 0, −0.080)`;
  `x_G` = hướng ra má kẹp (= z_tool = −Y), `y_G` = y_tool (= +X), `z_G` = −x_tool (= +Z); điểm G (xg, yg, zg) → tool0 (0.009 − zg, yg, −0.080 + xg)).
  **Đã bỏ cây bút**: `tool0` nằm đúng **trung điểm 2 má kẹp** khi q6 = 0 (`ma_dx = kim_lui − p1x`):
  đế phẳng x −25..45, y ±32 (mm) + tai gập + chân đỡ; **servo 6 treo dưới đế**, trục lên xuyên bánh răng 1; mỗi ngón = **bánh răng liền
  tay quay** (dài 30, góc home 25°) + **thanh theo** (pivot B2 = B1 + (−6, ±15), song song tay quay) + **thanh ngón mang má kẹp** (dài 58,
  nghiêng 18° vào trong) ⇒ **hình bình hành**, má kẹp luôn song song trục bút; đóng: mặt trong má cách tâm bút 4 mm (áp bút r4);
  mở 57°: má kẹp xoè ±24.8 mm. Bút dài 120 + ngòi 6, đầu ngòi = `tool0` (DH/FK/IK không đổi).
  Joint: `joint_6` (tool0→finger_link tại B1, trục −x tool0 = +Z, 0..57°) và **5 mimic** của `joint_6`: `joint_6_guong` (×−1),
  `joint_ngon_1` (finger_link→ngon_link_1 tại P1, ×−1), `joint_thanh_1` (tool0→thanh_link_1 tại B2, ×+1), `joint_ngon_2` (×+1),
  `joint_thanh_2` (×−1). Trong `<ros2_control>` mimic joint chỉ khai state interface; gz_ros2_control tự điều khiển (servo vận tốc).
  Khối lượng finger/ngón/thanh đặt 50/50/20 g (lớn hơn thực) vì với 5–10 g LCP của DART bị điều kiện xấu, cả `joint_6` đứng im.
- **Đế**: tấm vuông đen 12×12 cm (thuộc robot) + U bracket ôm servo 1, đặt trên tấm mica; cột nhôm đỡ mica bên dưới.
- Mọi kích thước là `<xacro:property>` ở đầu `urdf/canhtay_khung.xacro` (mục "Bố trí đã tính" trong plan khung v3 ghi công thức).
  Link phụ `ct_*` nối bằng joint fixed `ct_*_fix`, Gazebo gộp vào link cha; `test/test_khung.py` (43 test) kiểm `check_urdf`, `gz sdf`,
  collision, tâm khối tại q = 0, H-bracket, bạc đạn lộ, servo 2/5 nằm ngang, kìm hình bình hành, 5 mimic.

## Cai dat

```bash
# Can sudo - CHUA CAI trong moi truong nay, xem bao cao cuoi cung:
sudo apt update && sudo apt install -y ros-jazzy-gz-ros2-control

# Khong can sudo - cai roboticstoolbox cho python he thong (co the gap xung dot
# matplotlib/mpl_toolkits voi ban apt cu; neu vay dung venv nhu ghi chu ben duoi):
pip3 install --user --break-system-packages roboticstoolbox-python==1.3.1 spatialmath-python==1.1.16
```

Kiem tra: `ros2 pkg list | grep gz_ros2_control`; `python3 -c "import roboticstoolbox, rclpy"`.

**Neu python he thong bi loi import roboticstoolbox** (vi du xung dot voi
`python3-matplotlib` cua apt qua file `matplotlib-*-nspkg.pth`, khong sua duoc neu khong co
quyen sudo de dong goi lai apt matplotlib): dung `canhtay/venv/bin/python` thay cho
`ros2 run canhtay_arm ...` cho moi node Python cua goi nay (venv da co san ca `rclpy` lan
`roboticstoolbox` sau khi `source /opt/ros/jazzy/setup.bash`):

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
canhtay/venv/bin/python -m canhtay_arm.fk_node
canhtay/venv/bin/python -m canhtay_arm.ik_node
canhtay/venv/bin/python -m canhtay_arm.draw_six
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select canhtay_arm
source install/setup.bash
python3 -m pytest src/canhtay_arm/test -v      # hoac canhtay/venv/bin/python -m pytest ...
```

## Chay

**1. Xem trong RViz (khong can Gazebo):**
```bash
ros2 launch canhtay_arm display.launch.py
```
Fixed Frame `base_link`, Add RobotModel (`/robot_description`) + TF. Keo slider trong
`joint_state_publisher_gui` de kiem tra tung khop; `joint_2` gan nhu khong nhuc nhich (khoa).
Kiem tra so: `ros2 run tf2_ros tf2_echo base_link tool0` -> `[0, -0.6, 0.2175]` khi moi slider = 0.

**2. Gazebo + ros2_control:**
```bash
ros2 launch canhtay_arm gazebo.launch.py
# terminal khac:
ros2 control list_controllers      # joint_state_broadcaster, arm_controller, gripper_controller
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5], points: [{positions: [0.5, 0.0, 0.5, 0.8, 0.0], time_from_start: {sec: 2}}]}"
```
Neu khong co GPU/GUI, doi `gz_args` trong `gazebo.launch.py` thanh f`'-r -s {world_file}'` (server-only)
va xem qua RViz voi `use_sim_time` bat.

**3. Dong hoc thuan (FK) - doi chieu voi TF:**
```bash
ros2 run canhtay_arm fk_node --ros-args -p use_sim_time:=true
```
Publish `/tool_pose` (PoseStamped), `/tool_trace` (Marker vet but khi z < 0.02 m); log moi giay
sai lech FK numpy vs TF tu `robot_state_publisher`.

**4. Dong hoc nguoc (IK) toi 1 diem:**
```bash
ros2 run canhtay_arm ik_node --ros-args -p use_sim_time:=true
ros2 topic pub --once /target_point geometry_msgs/msg/PointStamped "{point: {x: 0.0, y: -0.45, z: 0.0}}"
```

**5. Ve so 6 tu dong:**
```bash
ros2 run canhtay_arm draw_six --ros-args -p use_sim_time:=true
```
Giai IK toan bo quy dao (HOME -> ha but ve so 6 -> nhac but -> HOME), gui 1 JointTrajectory,
publish duong tham chieu `/so_6_tham_chieu` (mau cam) de so voi `/tool_trace` (mau xanh, tu fk_node).
So 6 (`quy_dao_so_6.py`): tam (0, -0.46), rong 0.12, cao 0.12 tren mat ban z = 0 - voi DH v3 (J3 cao 0.2155,
khop 2 khoa) vung voi toi tren mat ban trong gioi han khop chi con vanh r = 0.39..0.538 m nen hinh nho hon truoc.

## Cach chinh bang DH / gioi han khop

1. Sua **duy nhat** `DH_ROWS` va/hoac `GIOI_HAN` trong `canhtay/dong_hoc_v2.py` (nguon su that).
2. Chay lai `canhtay/venv/bin/python canhtay/kiem_tra_v2.py` -> phai in `TAT CA TEST DAT.`
3. Copy sang goi ROS 2:
   ```bash
   cp canhtay/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py
   cp canhtay/quy_dao_so_6.py ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao_so_6.py
   sed -i 's/^from dong_hoc_v2 import/from canhtay_arm.dong_hoc_v2 import/' \
       ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao_so_6.py
   ```
4. Neu doi do dai/goc co dinh anh huong URDF, sua tuong ung trong `urdf/canhtay.urdf.xacro`
   (macro `hang_dh` dung dung cong thuc `origin xyz=(a, -d*sin(alpha), d*cos(alpha)) rpy=(alpha,0,theta)`).
5. `colcon build --symlink-install --packages-select canhtay_arm && python3 -m pytest src/canhtay_arm/test -v`
   (test `test_urdf_trung_bang_dh` se bat loi neu URDF va bang DH lech nhau).

## Gia dinh / ghi chu

- Chieu duong cua tung khop mo phong co the nguoc voi chieu xung servo that; anh xa xung <-> goc
  (tu `thongso.md`) khong nam trong pham vi goi nay.
- Gioi han J5 (+-90 do) va J6 (0-57 do) la gia dinh, sua trong `GIOI_HAN` (dong_hoc_v2.py) va URDF.
- Gripper (banh rang, tay quay, thanh theo, thanh ngon, ma kep) chi de nhin/mo phong dong mo; `tool0` van la diem cach khop 5
  dung 0.2 m nhu bang DH.
- Kiem mimic trong Gazebo: `ros2 topic pub --once /gripper_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory
  "{joint_names: [joint_6], points: [{positions: [0.8], time_from_start: {sec: 2}}]}"` -> `/joint_states`: joint_6 0.8,
  joint_6_guong -0.8, joint_ngon_1 -0.8, joint_thanh_1 0.8, joint_ngon_2 0.8, joint_thanh_2 -0.8.
