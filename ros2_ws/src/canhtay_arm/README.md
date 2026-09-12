# canhtay_arm

Goi ROS 2 (ament_python) mo phong canh tay 6 khop (base moi) theo bang Modified DH (DH.jpg),
chay trong Gazebo (gz Harmonic) voi ros2_control, co node dong hoc thuan (FK) va dong hoc
nguoc (IK) de ve so 6 tren mat ban.

## Bang DH (Modified DH / Craig): `i-1_T_i = Rx(alpha_{i-1}) . Tx(a_{i-1}) . Rz(theta_i) . Tz(d_i)`

| i | alpha(i-1) | a(i-1) |  d_i | theta_i | Y nghia |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 0.2 | q1 | KHOP 1 (base) |
| 2 | 0 | 0 | 0.1 | 0 | co dinh - nang len 0.1 |
| 3 | 0 | 0 | 0 | +90 do | co dinh - xoay Rz(90) |
| 4 | +90 do | 0 | 0 | q2 | KHOP 2 (vai) - **KHOA CUNG = 0** nhu robot that |
| 5 | 0 | -0.2 | 0 | q3 | KHOP 3 (khuyu) |
| 6 | 0 | -0.2 | 0 | q4 | KHOP 4 (co tay pitch) |
| 7 | 0 | 0 | 0 | -90 do | co dinh |
| 8 | 0 | 0.1 | 0 | 0 | co dinh - ha xuong 0.1 |
| 9 | +90 do | 0 | 0 | q5 | KHOP 5 (co tay roll, truc doc dung cu) |
| 10 | 0 | 0 | 0.2 | 0 | KHOP 6 + gripper (dau dung cu, tool0) |

Nguon su that duy nhat cua bang tren la `canhtay_arm/dong_hoc_v2.py` (copy nguyen van tu
`canhtay/dong_hoc_v2.py` trong repo). URDF (`urdf/canhtay.urdf.xacro`) sinh 1-1 tu 10 hang nay
(moi hang DH = 1 joint URDF), nen TF trong ROS trung khit voi ket qua numpy/roboticstoolbox
(kiem chung boi `test/test_dong_hoc_v2.py::test_urdf_trung_bang_dh`).

## Ten frame / joint

- Frame: `base_link` (goc) -> `link_1` .. `link_9` (ung dung hang DH 1..9) -> `tool0` (hang 10) -> `finger_link`.
- Joint dieu khien duoc: `joint_1` .. `joint_5` (J1..J5 trong bang DH), `joint_6` (dong/mo gripper,
  KHONG nam tren chuoi toi `tool0` nen khong doi pose dung cu).
- Joint co dinh: `world_fixed`, `fix_2`, `fix_3`, `fix_7`, `fix_8`, `fix_10`.

**Luu y quan trong:** `joint_2` (khop vai) khoa cung = 0 nhu robot that (gioi han URDF
`lower=0 upper=0.001` de tranh canh bao khoang gioi han bang 0 o mot so cong cu). IK
(`giai_dong_hoc_nguoc` trong `dong_hoc_v2.py`) vi vay chi rang buoc VI TRI dau but
(`mask=[1,1,1,0,0,0]`): J1, J3, J4 quyet dinh vi tri, J5 khong anh huong (but nam tren truc J5).

## Khung cơ khí (theo ảnh robot thật)

Hình dạng lấy từ 5 ảnh chụp cánh tay: servo LD-25MG (hộp đen 40×20×40.5 mm, horn bạc, bạc đạn mặt sau),
bracket kim loại đen (đa năng ở khớp 1, U dài ở khớp 2→3→4, U đứng xuống khớp 5), cột nhôm 20×20 + tấm mica đế,
servo 6 gắn lật (thân treo dưới, trục lên) và gripper 2 ngón kẹp bút bi xanh — ngòi bút = gốc `tool0`.

- Toàn bộ kích thước nằm trong `<xacro:property>` ở `urdf/canhtay_khung.xacro` (`sv_*` servo, `tam_*` bracket,
  `nua_khe`, `cot_canh`, `mica_day`, `ngon_*`, `but_*`). Cây khớp (`<joint>`) KHÔNG phụ thuộc file này.
- Mỗi link có visual + collision + quán tính hộp; link trung gian DH (`link_2`, `link_3`, `link_7`) không có hình.
- Test: `test/test_khung.py` kiểm `check_urdf`, `gz sdf -p`, mọi link có collision, tâm các khối tại q = 0
  (bảng `TAM_MONG_DOI`), không khối nào dưới mặt bàn, gripper mở đúng chiều. Đổi kích thước servo thì cập nhật bảng đó.
- World Gazebo: `worlds/ban_ve.sdf` — mặt bàn trắng 1.2×0.8, mặt trên tại z = 0 (mặt phẳng vẽ số 6), sàn ở z = −0.75.
  `gazebo.launch.py` dùng world này; chạy server-only: đổi `gz_args` thành `-r -s <world>`.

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
Kiem tra so: `ros2 run tf2_ros tf2_echo base_link tool0` -> `[0, -0.6, 0.2]` khi moi slider = 0.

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
ros2 topic pub --once /target_point geometry_msgs/msg/PointStamped "{point: {x: 0.0, y: -0.35, z: 0.0}}"
```

**5. Ve so 6 tu dong:**
```bash
ros2 run canhtay_arm draw_six --ros-args -p use_sim_time:=true
```
Giai IK toan bo quy dao (HOME -> ha but ve so 6 -> nhac but -> HOME), gui 1 JointTrajectory,
publish duong tham chieu `/so_6_tham_chieu` (mau cam) de so voi `/tool_trace` (mau xanh, tu fk_node).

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
- Ngon gripper dai 0.06 m chi de nhin (`finger_len` trong xacro); `tool0` van la diem cach khop 5
  dung 0.2 m nhu bang DH.
