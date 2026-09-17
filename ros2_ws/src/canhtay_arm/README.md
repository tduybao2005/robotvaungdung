# canhtay_arm

Goi ROS 2 (ament_python) mo phong canh tay 6 khop (base moi) theo bang Modified DH (DH.jpg),
chay trong Gazebo (gz Harmonic) voi ros2_control. Dong hoc thuan (FK) va dong hoc nguoc (IK)
deu la THUAT TOAN TU VIET thuan numpy - IK co NGHIEM DONG GIAI TICH, khong dung thu vien
robot nao. Ba quy dao kiem chung tren mat ban: so 6, doan thang, duong tron - co do sai so.

## Bang DH (Modified DH / Craig): `i-1_T_i = Rx(alpha_{i-1}) . Tx(a_{i-1}) . Rz(theta_i) . Tz(d_i)`

| i | alpha(i-1) | a(i-1) |  d_i | theta_i | Y nghia |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 0.0455 | q1 | KHOP 1 (base) - mat tren thot go + tam vuong 3 + day U 2 + servo 40.5 |
| 2 | 0 | 0 | 0.0155 | 0 | co dinh - horn 1 + tam ngang + nua than servo 2 nam ngang |
| 3 | 0 | **+0.021** | 0 | +90 do | co dinh - Rz(90) + **LECH NGANG 21 mm** (do thuc te) |
| 4 | +90 do | 0 | 0 | q2 | KHOP 2 (vai) - **da MO KHOA -25..+90 do** (lap lai 9/2026); IK van dat q2 = 0 |
| 5 | 0 | -0.104 | 0 | q3 | KHOP 3 (khuyu) - tam dau motor 2 -> motor 3 |
| 6 | 0 | -0.098 | 0 | q4 | KHOP 4 (co tay pitch) - tam dau motor 3 -> motor 4 |
| 7 | 0 | 0 | 0 | -90 do | co dinh |
| 8 | 0 | +0.024 | 0 | 0 | co dinh - khop 5 THAP hon khop 4 24 mm (x7 = -Z; servo 5 treo ngay duoi servo 4) |
| 9 | +90 do | 0 | 0 | q5 | KHOP 5 (co tay roll, truc doc dung cu) |
| 10 | 0 | 0 | 0.168 | 0 | KHOP 6 + gripper: tool0 = TAM MA KEP (da bo but) |

Nguon su that duy nhat cua bang tren la `canhtay_arm/dong_hoc_v2.py` (copy nguyen van tu
`canhtay/dong_hoc_v2.py` trong repo). URDF (`urdf/canhtay.urdf.xacro`) sinh 1-1 tu 10 hang nay
(moi hang DH = 1 joint URDF), nen TF trong ROS trung khit voi ket qua tinh bang numpy
(kiem chung boi `test/test_dong_hoc_v2.py::test_urdf_trung_bang_dh`).
Khop 1-2 sat nhau (servo 2 nam ngang trong cup); servo 5 treo NGAY DUOI servo 4 - xem muc Khung co khi v4.
Tai q = 0: J2 (0.021, 0, 0.061), J3 (0.021, -0.104, 0.061), J4 (0.021, -0.202, 0.061), J5 (0.021, -0.202, 0.037), tool0 (0.021, -0.370, 0.037).

## Thuật toán động học

**Động học thuận (FK)** — `dong_hoc_v2.py`: nhân lần lượt 10 ma trận Modified DH
`T = Rx(α)·Tx(a)·Rz(θ)·Tz(d)`; `fk_all(q)` trả 10 ma trận tích luỹ, `fk(q)` là pose `tool0`.
Đối chiếu độc lập với URDF bằng `test_urdf_trung_bang_dh` (dựng pose từ chính XML của URDF).

**Động học ngược (IK)** — `dong_hoc_nguoc.py`: **nghiệm đóng giải tích**, thuần numpy,
mọi hằng số **suy ra từ `DH_ROWS`** (không chép tay số nào). Ba nhận xét rút bài toán:

1. `q1` quay quanh Z ⇒ chỉ **xoay mặt phẳng** chứa cả cánh tay.
2. `q2` khoá + hàng 5–8 đều `α = 0` ⇒ phần còn lại là **chuỗi phẳng**. (Modified DH đặt
   `Tx(a)` **trước** `Rz(θ)` nên `q3` quay đoạn **J3→J4**, còn J3 đứng yên vì `q2` khoá.)
3. Trục của `q5` nằm **trong** mặt phẳng ⇒ `q5` **không đổi vị trí** `tool0` ⇒ IK chỉ ràng
   buộc vị trí, `q5` tự do (xoay dụng cụ quanh trục của nó).

⇒ Bài toán **2R phẳng** gốc tại J3: `L1 = 0.098` (J3→J4), `L2 = hypot(d10, a8) = 0.169706`
(J4→tool0, lệch góc `PHI0 = −8.1301°`), gốc J3 tại `(0.104, 0)`, vai cao `S_Z = 0.061`.

**Mặt phẳng cánh tay LỆCH NGANG `OFF = 0.021` khỏi trục khớp 1** (hàng 3 có `a = 0.021`, đo
trên robot thật). Nó **không chứa** trục khớp 1 mà tiếp tuyến hình trụ bán kính 21 mm quanh
trục đó, nên `q1` phải giải từ ràng buộc `p · n(q1) = OFF` (bài toán **vai có offset**):
`q1 = atan2(py, px) ± acos(OFF / hypot(px, py))`. Điểm có `hypot(px, py) < 21 mm` nằm trong
**vùng chết hình trụ** — không mặt phẳng nào chứa được, luôn vô nghiệm. Khi `OFF = 0` công
thức rút về đúng `atan2(px, −py)` của bản cũ.

Tầm với: `R_MIN = 0.0717`, `R_MAX = 0.2677` quanh J3 ⇒ tại mặt phẳng vẽ (z = −0.130) vươn xa nhất
`s = 0.2916 m`.

```
u    = (sin q1, -cos q1, 0)               huong "tien" cua tay trong mat phang
q1   = atan2(py, px) +- acos(OFF/R)       R = hypot(px,py); 2 nhanh mat phang
ws   = p.u - 0.104 , wh = pz - 0.061      vi tri tool0 so voi J3 trong mat phang
cosd = (ws^2 + wh^2 - L1^2 - L2^2) / (2 L1 L2)     |cosd| > 1 -> ngoai tam voi
d    = +-acos(cosd)                       2 nhanh khuyu
a    = atan2(wh, ws) - atan2(L2 sin d, L1 + L2 cos d)
q3   = -a ,  q4 = PHI0 - d                (chuan hoa ve (-pi, pi])
```

Tối đa **4 nghiệm** (2 mặt phẳng × 2 khuỷu). `ik_tat_ca()` liệt kê hết rồi lọc `GIOI_HAN`;
`ik(p, q_hien_tai)` chọn nghiệm **gần tư thế hiện tại nhất** nên quỹ đạo liên tục (bắt buộc:
nhánh khuỷu "trên" với tới `r = 0.368…0.468 m` còn nhánh "dưới" `0.313…0.468 m`, hình số 6
chỉ giải được trọn vẹn bằng nhánh "dưới"). `ly_do_khong_voi(p)` cho biết vô nghiệm vì quá
xa, quá gần hay vì vượt giới hạn khớp.

Sai số `FK(IK(p)) − p` đo trên 2000 điểm ngẫu nhiên: **< 1e-9 m** (thực tế ~1e-16). Nhanh hơn
`ikine_LM` cũ khoảng **350×** và **không bao giờ thất bại do hội tụ**. Gói vì thế **chỉ còn
phụ thuộc numpy** — không cần `roboticstoolbox`/`spatialmath`, chạy thẳng bằng `ros2 run`.

**Mặt phẳng vẽ `Z_VE = −0.130 m`** (bản cũ: `0.015`). Khung v6 dời gốc `base_link` từ mặt bàn
lên **mặt trên thớt gỗ**, cả cánh tay tụt 145 mm nên mọi mốc z trừ `0.145`; **tư thế khớp giữ
nguyên y hệt bản cũ**, chỉ đổi mốc đo.
Vì sao không phải 0: `tool0` là **tâm má kẹp**, mép dưới má kẹp thấp hơn 7 mm. Đo thật trong
Gazebo ở `z_cũ = 0.008`: tay bám hoàn hảo tới đúng lúc hạ xuống vẽ rồi **đứng cứng** (q4 ghim
80.4°). Đo lại sau khi đã sửa độ lợi cho hết rung: `z_cũ = 0.008` → 434 mm còn `z_cũ = 0.015`
(= `Z_VE` mới) → 0.013 mm, tức đây đúng là va chạm chứ không phải lỗi điều khiển.
Vùng với tới trên mặt phẳng cao hơn thì hẹp lại nên hình được thu nhỏ: **tròn r = 0.05**,
**số 6 0.10 × 0.10** (cả 3 hình giải được hết, còn dư tới `z = −0.128`).

⚠️ **Cảnh báo vật lý (v6)**: mặt bàn thật giờ ở `z = −0.040` (= đáy thớt gỗ), còn mặt phẳng vẽ ở
`−0.130` — **thấp hơn mặt bàn 90 mm**. Với đế bắt thẳng lên thớt gỗ, cánh tay **không còn vẽ được
trên mặt bàn**. Đã xác nhận: đế bắt THẲNG lên thớt, không kê gì → muốn vẽ thật phải kê thêm
**130 mm** (`quy_dao.DOAN_NANG_CAN`) giữa thớt gỗ và tấm nhôm đen rồi cộng vào `d1`.
`quy_dao.Z_VE = -0.130` là **mặt phẳng ảo** chỉ để kiểm chứng động học, không phải bề mặt thật
(`quy_dao.VE_DUOC_TREN_MAT_THAT = False`); test `test_ve_duoc_tren_mat_that` để SKIP kèm lý do.

## Ten frame / joint

- Frame: `base_link` (goc) -> `link_1` .. `link_9` (ung dung hang DH 1..9) -> `tool0` (hang 10) -> `finger_link`, `finger_link_2`,
  `ngon_link_1/2`, `thanh_link_1/2` (gripper).
- Joint dieu khien duoc: `joint_1` .. `joint_5` (J1..J5 trong bang DH), `joint_6` (dong/mo gripper,
  KHONG nam tren chuoi toi `tool0` nen khong doi pose dung cu).
- Joint co dinh: `world_fixed`, `fix_2`, `fix_3`, `fix_7`, `fix_8`, `fix_10`.

**Luu y quan trong:** `joint_2` (khop vai) TRUOC DAY khoa cung = 0; tu 9/2026 da lap lai nen
quay duoc **-25..+90 do**. Tuy vay IK giai tich VAN dat q2 = 0 (chua khai thac bac tu do nay -
chuoi 3R phang du bac, can chien luoc chon nghiem). Khop 5 moi la khop dang khoa
(`lower=0 upper=0.001` de tranh canh bao khoang gioi han bang 0 o mot so cong cu). IK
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
- **Đế**: tấm vuông đen 12×12 cm (thuộc robot) + U bracket ôm servo 1, bắt thẳng lên **thớt gỗ tròn Ø350 × dày 40** (`ct_tho_go`, z ∈ [−0.040, 0]).
- Mọi kích thước là `<xacro:property>` ở đầu `urdf/canhtay_khung.xacro` (mục "Bố trí đã tính" trong plan khung v3 ghi công thức).
  Link phụ `ct_*` nối bằng joint fixed `ct_*_fix`, Gazebo gộp vào link cha; `test/test_khung.py` (43 test) kiểm `check_urdf`, `gz sdf`,
  collision, tâm khối tại q = 0, H-bracket, bạc đạn lộ, servo 2/5 nằm ngang, kìm hình bình hành, 5 mimic.

## Cai dat

Gói **chỉ cần `numpy` + `rclpy`** (thuật toán FK/IK đều tự viết), nên `ros2 run canhtay_arm ...`
chạy thẳng bằng python hệ thống — **không cần venv** như các phiên bản trước.

```bash
# Da cai san trong may nay; chi can neu dung sang may khac:
sudo apt install -y ros-jazzy-gz-ros2-control ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge
```

Kiểm tra: `ros2 pkg list | grep gz_ros2_control`; `python3 -c "import numpy, rclpy"`.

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
Kéo slider trong `joint_state_publisher_gui` để kiểm tra từng khớp; `joint_5` gần như không
nhúc nhích (khoá). Kiểm tra số: `ros2 run tf2_ros tf2_echo base_link tool0` → `[0.021, -0.370, 0.037]`
khi mọi slider = 0.

**2. Gazebo + ros2_control:**
```bash
ros2 launch canhtay_arm gazebo.launch.py                 # co cua so Gazebo
ros2 launch canhtay_arm gazebo.launch.py rviz:=true      # kem RViz (use_sim_time)
ros2 launch canhtay_arm gazebo.launch.py headless:=true  # server-only, may khong GPU
# terminal khac:
ros2 control list_controllers     # joint_state_broadcaster, arm_controller, gripper_controller = active
```

**3. Dong hoc thuan (FK) - doi chieu voi TF:**
```bash
ros2 run canhtay_arm fk_node --ros-args -p use_sim_time:=true
```
Publish `/tool_pose` (PoseStamped), `/tool_trace` (Marker vết bút khi z < 0.02 m); log mỗi giây
sai lệch giữa FK numpy và TF của `robot_state_publisher` (~1e-6 m ⇒ URDF ≡ bảng DH).

**4. Dong hoc nguoc (IK) toi 1 diem:**
```bash
ros2 run canhtay_arm ik_node --ros-args -p use_sim_time:=true
ros2 topic pub --once /target_point geometry_msgs/msg/PointStamped "{point: {x: 0.06, y: -0.42, z: -0.130}}"
```
→ log `2 nghiem hop le, chon q (do) = [8.1 0. 17.6 48.9 -3.8]`. Điểm ngoài vùng, ví dụ
`{x: 0.0, y: -0.60, z: 0.0}`, bị từ chối kèm lý do: `xa qua tam voi (can 0.454 m <= 0.344 m tinh tu J3)`
và tay **đứng yên**.

**5. Ve hinh + do sai so (3 quy dao):**
```bash
ros2 run canhtay_arm ve_hinh --ros-args -p use_sim_time:=true -p hinh:=so_6   # so_6 | thang | tron
```
Node giải IK cả quỹ đạo (HOME → vẽ → HOME), gửi **một** `JointTrajectory`, publish đường tham
chiếu `/quy_dao_tham_chieu` (màu cam) để so với `/tool_trace` (xanh, từ `fk_node`), rồi tự ghi
`/joint_states` và in bảng sai số. Tham số: `hinh`, `dt` (0.08 s/bước), `z` (−0.130), `n_chuyen`
(40 bước đi/về), `do_sai_so`.

**6. Bảng chỉnh từng khớp (tkinter) + ô toạ độ điểm cuối:**
```bash
ros2 launch canhtay_arm gazebo.launch.py                              # terminal 1
ros2 run canhtay_arm bang_khop --ros-args -p use_sim_time:=true       # terminal 2
```
Cửa sổ có 5 slider `joint_1..joint_5` (kéo, hoặc gõ số vào ô bên phải rồi Enter) và một ô
hiện **toạ độ `tool0` đo được**: node đọc `/joint_states` do `joint_state_broadcaster` phát
rồi chạy FK giải tích, nên số trong ô **chạy dần** tới giá trị mới đúng như robot đang chuyển
động, không nhảy tức thì.

Ba điểm dễ tưởng là lỗi nhưng đúng vật lý:
- `joint_5` bị **khoá cứng = 0** (`GIOI_HAN[4] = (0, 0)`) → slider để `disabled`, kéo không được.
- Khớp 2, 3, 4: góc **dương = nâng tay lên**, âm = hạ xuống (`DAU_KHOP` lật chiều so với chuỗi DH).
- Kéo `joint_5` **không đổi** X/Y/Z — nó là roll quanh chính trục dụng cụ.
- Lúc mới mở bảng, tay **đứng yên**: bảng chỉ gửi lệnh khi có slider đổi giá trị, và lần đầu
  nhận `/joint_states` thì slider tự nhảy về đúng tư thế hiện tại của robot.

Tham số `thoi_gian` (mặc định 0.5 s) là thời gian controller đi tới góc mới — giảm cho tay
bám nhanh hơn, tăng cho mượt hơn:
```bash
ros2 run canhtay_arm bang_khop --ros-args -p use_sim_time:=true -p thoi_gian:=1.0
```

Đừng mở bảng cùng lúc với `ve_hinh`: hai node cùng ra lệnh cho `arm_controller` sẽ giành nhau.
Đóng bảng trước khi chạy `ve_hinh` (bảng chỉ gửi khi slider đổi, nên nếu để yên thì không sao).

**Nếu toạ độ trên bảng lệch hẳn so với `tf2_echo base_link tool0`** — kiểm tra có máy khác trong
mạng LAN cũng chạy ROS 2 không. ROS 2 mặc định `ROS_DOMAIN_ID=0` và discovery ra cả subnet
(`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`), nên `robot_state_publisher` của máy khác sẽ bơm `/tf`
của robot họ vào chung graph → cây TF gãy làm hai (`tf2_echo` báo *"Tf has two or more unconnected
trees"*, `ros2 node list` hiện node trùng tên). Tách ra bằng domain riêng:
```bash
export ROS_DOMAIN_ID=77            # so bat ky 0..101, khac may kia
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```
Đặt trước **mọi** terminal (cả `ros2 launch` lẫn `ros2 run`). Khi graph sạch, `fk_node` báo
sai lệch FK ↔ TF cỡ **1e-16 m**; còn khi bị nhiễu thì lệch tới hàng trăm mm.

### So lieu do duoc tren Gazebo

`position_proportional_gain = 1.0`, `dt = 0.08`, `z = −0.130` (bằng `0.015` của bản cũ), Gazebo Sim 8.15 + gz_ros2_control 1.2.20:

| hình | hình học: max / RMS | bám trong cửa sổ vẽ (bù trễ): max / RMS | bám cả hành trình: max / RMS |
|---|---|---|---|
| `thang` (đoạn 0.12 m) | 0.005 mm / **0.004 mm** | 0.038 mm / 0.004 mm | 0.218 mm / 0.013 mm |
| `tron` (r = 0.04 m) | 0.021 mm / **0.011 mm** | 0.053 mm / 0.011 mm | 0.156 mm / 0.016 mm |
| `so_6` (0.07 × 0.07) | 4.371 mm / **0.550 mm** | 4.521 mm / 1.058 mm | 4.521 mm / 0.551 mm |

> Số đo lại trên **khung v5** (9/2026). Hình `so_6` sai số tăng hẳn so với v4 vì tay ngắn đi
> nhiều (`R_MAX` 0.344 → 0.268 m) nên hình vẽ nằm sát biên vùng với tới — ở đó một thay đổi nhỏ
> của góc khớp đổi vị trí đầu kìm rất nhiều. Muốn đẹp hơn thì thu hình 6 nhỏ lại hoặc kéo tâm
> vào gần (`diem_so_6(tam=..., w=..., h=...)`).

- **Sai số hình học** = khoảng cách từ vết vẽ thực tế tới đường mẫu, **không phụ thuộc thời gian**
  → đây là con số nói lên độ chính xác của hình vẽ.
- **Sai số bám** = so FK(đo) với FK(lệnh) tại cùng thời điểm, sau khi quét tìm độ trễ tốt nhất
  giữa lúc gửi quỹ đạo và lúc controller bắt đầu chạy (không bù trễ thì RMS ~2 mm, gần như
  toàn bộ là do lệch gốc thời gian 20–40 ms chứ không phải tay bám sai).
- Cả hai đều là sai số của **bộ điều khiển + vật lý Gazebo**. Sai số của **thuật toán IK là ~1e-16 m**
  (`test_fk_cua_ik_tra_ve_dung_diem`).

### Chon `position_proportional_gain` — quan trong

`gz_ros2_control` **không** đặt thẳng vị trí khớp: nó chạy P-control ra **vận tốc**
(`v = gain × (lệnh − thực)`). Tham số nằm trên node **`gz_ros_control`** (không phải
`controller_manager`) và **chỉ đọc một lần lúc khởi tạo** — `ros2 param set` lúc đang chạy
**không có tác dụng**, muốn đổi phải sửa `config/controllers.yaml` rồi khởi động lại.

Đo thật trên mô hình này (sai số hình học đường tròn / biên độ rung khi **đứng yên, không gửi lệnh**):

| gain | sai số hình học | rung J1 / J5 khi đứng yên |
|---|---|---|
| 0.1 (mặc định) | 0.383 mm | 0° |
| 0.5 | 0.020 mm | 0° |
| **1.0 (đang dùng)** | **0.013 mm** | **0°** |
| 2.0 | 0.316 mm | ~0° (J3 0.007°) |
| 3.0 | 9.538 mm | 9.4° / 11.6° |
| 20.0 | 11 mm | 11.9° / 10.5° |

Từ gain ≈ 3 trở lên vòng P **mất ổn định** → chu trình giới hạn bão hoà ở giới hạn vận tốc
`velocity="2"` của URDF (J4/J5 bão hoà > 80 % thời gian), **cánh tay lắc qua lắc lại ngay cả khi
không gửi lệnh nào**. Vì biên độ đã bão hoà nên tăng gain thêm không làm nó tệ hơn — rất dễ
tưởng nhầm là "đặc tính vật lý của mô phỏng". Kiểm nhanh: tắt `arm_controller`
(`ros2 control set_controller_state arm_controller inactive`) mà hết lắc thì đúng là lỗi vòng
điều khiển, không phải vật lý. **Giữ gain dưới 2.**

## Cach chinh bang DH / gioi han khop

1. Sửa **duy nhất** `DH_ROWS` và/hoặc `GIOI_HAN` trong `canhtay/dong_hoc_v2.py` (nguồn sự thật).
   Các hằng số của thuật toán IK (`S_Z`, `S_J3`, `L1`, `L2`, `PHI0`) **tự suy ra** từ bảng này,
   không phải sửa tay; `test_hang_so_suy_tu_bang_dh` bắt lỗi nếu chúng lệch khỏi FK thực tế.
2. Chạy `canhtay/venv/bin/python canhtay/kiem_tra_v2.py` → phải in `TAT CA TEST DAT.`
3. Đồng bộ **4 file** sang gói ROS 2 (chỉ khác đúng dòng `import`):
   ```bash
   cd ~/learnspaces/robot
   cp canhtay/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py
   for f in dong_hoc_nguoc.py quy_dao.py quy_dao_so_6.py; do
     cp "canhtay/$f" "ros2_ws/src/canhtay_arm/canhtay_arm/$f"
     sed -i -E 's/^from (dong_hoc_v2|dong_hoc_nguoc|quy_dao) import/from canhtay_arm.\1 import/' \
         "ros2_ws/src/canhtay_arm/canhtay_arm/$f"
   done
   diff canhtay/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py   # phai RONG
   ```
4. Nếu đổi độ dài/góc cố định ảnh hưởng URDF, sửa tương ứng trong `urdf/canhtay.urdf.xacro`
   (macro `hang_dh` dùng đúng công thức `origin xyz=(a, -d*sin(alpha), d*cos(alpha)) rpy=(alpha,0,theta)`).
5. `colcon build --symlink-install --packages-select canhtay_arm && python3 -m pytest src/canhtay_arm/test -v`
   (`test_urdf_trung_bang_dh` bắt lỗi nếu URDF và bảng DH lệch nhau).

## Gia dinh / ghi chu

- Chieu duong cua tung khop mo phong co the nguoc voi chieu xung servo that; anh xa xung <-> goc
  (tu `thongso.md`) khong nam trong pham vi goi nay.
- **J5 KHOA CUNG = 0**: `thongso.md` ghi khop 5 co dinh o **xung 500**, ma voi khop co dinh
  thi xung 500 chinh la goc 0 (doi chieu dong "goc base (0 do) khop 2: 500"). Khoa J5 **khong lam mat**
  diem nao trong vung lam viec vi q5 la roll quanh chinh truc dung cu -> vi tri tool0 doc lap voi q5.
  Gioi han J6 (0-57 do) van la gia dinh. Sua trong `GIOI_HAN` (dong_hoc_v2.py) va URDF.
- Gripper (banh rang, tay quay, thanh theo, thanh ngon, ma kep) chi de nhin/mo phong dong mo; `tool0` la TAM MA KEP,
  cach khop 5 dung `d10 = 0.14175` m nhu bang DH (da bo cay but).
- Kiem mimic trong Gazebo: `ros2 topic pub --once /gripper_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory
  "{joint_names: [joint_6], points: [{positions: [0.8], time_from_start: {sec: 2}}]}"` -> `/joint_states`: joint_6 0.8,
  joint_6_guong -0.8, joint_ngon_1 -0.8, joint_thanh_1 0.8, joint_ngon_2 0.8, joint_thanh_2 -0.8.
