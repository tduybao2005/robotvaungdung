# Cánh tay nhôm 7 (`canhtay_nhom7`)

Thư mục có **hai bản**:

| Bản | File | Tóm tắt |
|---|---|---|
| **Bản H** (mới, 26/09/2026) | `mo_hinh/canhtay_nhom7_h.FCStd` | bỏ ống nối motor 3–4, nối bằng **chữ H thật** → khớp 4 quay được; lật motor 2, 3; tay dựng thẳng; **có URDF + Gazebo** (`ros2/canhtay_nhom7/`) và gói gửi bạn (`goi_gui_ban/`) |
| v1 (25/09/2026) | `mo_hinh/canhtay_nhom7.FCStd` | motor 5 treo dưới motor 4, khớp 4 chết — giữ nguyên làm nguồn cho bản H, mô tả ở phần [Bản v1](#bản-v1-mo_hinhcanhtay_nhom7fcstd) |

**04/10/2026:** bỏ thớt/sàn theo yêu cầu user. World Gazebo không còn model nào, cổng lệnh chỉ kẹp
giới hạn khớp. Chi tiết ở mục [ROS 2 / Gazebo](#ros-2--gazebo-ros2canhtay_nhom7-gói-ament_python).

---

## Bản H (`mo_hinh/canhtay_nhom7_h.FCStd`)

Dựng từ v1 bằng `script/dung_nhom7_h.py` (v1 **không bị ghi**: md5 lưu trong
`mo_hinh/bao_cao_nhom7_h.json`, test `test_file_vao_khong_bi_sua` ghim). Mọi số dưới đây lấy từ
`mo_hinh/bao_cao_nhom7_h.json` và `ros2/canhtay_nhom7/config/khop.json`, không gõ tay.

### Mở xem

```bash
cd /home/ncd/learnspaces/robot && freecad canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd
```

### Thay đổi so với v1

1. **Lật motor 2**: xoay 180° quanh trục đứng qua tâm 4 ốc bắt holder 2 vào horn 1
   (`tam_lat_m2` = (−0.09, −0.13, 78.48)) → horn 2 sang phía bạc cũ, holder 2 vẫn bắt đúng 4 lỗ horn 1.
   Chữ U đối xứng nên cả phần trên **tịnh tiến `D2` = (21.44, 24.93, 0.00) mm**.
2. **Tay trên mới** = `5. mid link servo bracket-2` → `3. Angle bracket-2` (chữ L, chân đứng áp đế
   bracket-2, 4 lỗ M2 trùng, khe 0.01 mm) → holder 3 + motor 3. **Thân motor 3 bắt cứng lên tay
   trên**, horn 3 tự lật (hướng chân L `huong_d` = (−1, 0, 0)).
3. **Cẳng tay = chữ H mới**: `5. mid link servo bracket-3` (vẫn kẹp trục motor 3) + 1 chữ U mới
   `H34/5. mid link servo bracket` (chép bracket-2) đế-đế. U mới kẹp trục motor 4 y như bracket-2 kẹp
   motor 2; horn 4 cũ (`1. Disk 1 (edited)-9`) **thay** bằng bản chép horn 2 (cùng tên).
4. **Cổ tay** (holder 4, motor 4, holder 5, motor 5, gripper) giữ quan hệ với cẳng tay như v1
   (xoay `goc4` = 270° quanh trục 4 so với cách motor 2 nằm trong bracket-2).
5. **Dựng cẳng tay thẳng đứng** (user 26/09/2026): cẳng tay + cổ tay xoay **`goc3_dung` = −87.555°**
   quanh trục 3, trục 3 → trục 4 thẳng đứng hướng lên, kìm chĩa lên.
6. **Bỏ 15 món** (`bo`): ống `1-1`, đĩa `1. Disk 1 (edited)-5`, `-8`, `3. Angle bracket-1` + 11 ốc
   của chúng (`pan cross head_am 1-32, 34…40, 42…44`).
   **Thêm 18 món** (`them`, tiền tố `H34/`): U mới, horn 4, 2 ốc + 2 tán horn↔càng, bộ trục phụ khớp 4
   (chép bộ trục phụ khớp 2, đặt theo holder 4), 4 ốc + 4 tán đế-đế.
   Tổng: 194 − 15 + 18 − 1 (horn 4 thay) = **196 món**, vẫn 5 holder, 6 servo, 3 chữ U.

Khe hở (`khe_ho`, mm): L ↔ bracket-2 **0.01** · U mới ↔ bracket-3 **0.00** (đế-đế, như chữ H khớp 2–3
của v1) · holder 4 ↔ U mới 0.25 · holder 5 ↔ U mới 1.465 · motor 3 ↔ bracket-2 5.8 · holder 3 ↔
bracket-3 0.25.

### Trục 6 khớp (hệ robot, mm; chiều dương theo quy ước `HUONG_QUY_UOC`)

| Khớp | Qua điểm | Hướng |
|---|---|---|
| 1 | (0, 0, 77.2) | (0, 0, 1) |
| 2 | (10.6249, 37.0672, 92.5971) | (0, 1, 0) |
| 3 | (10.9011, −11.9212, 170.3829) | (0, 1, 0) |
| 4 | (10.9011, 37.5788, 272.3694) | (0, 1, 0) |
| 5 | (38.1963, 15.5626, 314.8051) | (0, 0, 1) — dọc cẳng tay, ra đầu kìm |
| 6 | (34.4631, 2.6081, 343.0552) | (−0.9994, 0.0333, 0) — ảnh của “+Z khi kìm nằm ngang” qua phép dựng cẳng tay |

Điểm cuối (hai ngón kìm chạm nhau) tại base: **`tcp_mm` = (33.242, 18.4291, 428.2297)**.

### ⚠️ Hệ quả phải biết

1. **Tư thế base = tay trên + cẳng tay thẳng đứng, kìm chĩa lên** (cẳng tay đã xoay `goc3_dung` =
   −87.555° quanh trục 3 so với cách lắp nằm ngang).
2. **Giới hạn URDF mọi khớp ±90°** (user chốt), giữ ±90° vì cánh tay thật user làm riêng; va chạm trên MÔ HÌNH CAD (quét bước 10°,
   `gioi_han_hinh_hoc`): **khớp 4 chỉ −60°…+10°** (holder motor 5 đâm càng U mới), khớp 2 −100°…+90°,
   khớp 3 −120°…+120°. Gazebo không kiểm tự va chạm nên sim vẫn quay đủ ±90°.
3. **Tay trên 77.8 mm, cẳng tay 102.0 mm** (khoảng cách trục 2→3, 3→4; v1: 102 / 130), cả cánh tay
   dời `D2`.
4. **Horn 2, 3, 4 lắp lại → xung base khớp 2, 3, 4, 5 phải dò lại** trên robot thật.
5. **Chưa có bảng DH** — URDF không dùng DH: mỗi joint = 1 phép tịnh tiến + 1 trục quay lấy thẳng
   từ CAD, q = 0 = tư thế trong FreeCAD.

### ROS 2 / Gazebo (`ros2/canhtay_nhom7/`, gói ament_python)

- `urdf/canhtay.urdf.xacro`, `meshes/*.stl`, `config/khop.json`: **sinh** bởi
  `script/xuat_ros2_nhom7.py` (đừng sửa tay). 7 link, khối lượng tổng 0.541 kg (xấp xỉ hộp bao).
- `arm_controller` quản lý **đủ 6 khớp**; mọi lệnh gửi đủ 6 tên, `joint_5`, `joint_6` luôn `0.0`;
  lệnh thiếu tên bị từ chối cả lệnh.
- **Cổng lệnh** (`cong_lenh`, 27/09/2026; bỏ sàn 04/10/2026): mọi lệnh vào
  `/arm_controller/joint_trajectory` đi qua node này trước khi tới `arm_controller` (controller nghe
  topic ẩn `/arm_controller/_lenh_da_loc`). Cổng **chỉ còn 2 việc**, giống CT3:
  - góc vượt ±90° → **kẹp về đúng giới hạn**; quỹ đạo nhiều điểm được kẹp từng điểm;
  - lệnh có `NaN`/`inf` → bỏ, tay đứng yên.

  **Không còn thớt/sàn** (world không có model nào, user chốt 04/10/2026). Tay đi tới đúng góc đã gửi,
  kể cả khi đầu tay xuống **dưới mặt đế** (z âm) và khi các khâu xuyên qua nhau (Gazebo không kiểm va
  chạm giữa các khâu). Bản 27/09 cắt lệnh cách mặt 2 mm và có lỗi xuyên sàn; bản đó đã bỏ hẳn.
  `cong_lenh.py` và `kiem_cong_lenh.py` **y hệt từng byte** bản của `canhtay_kit_v2`
  (`test_hai_ban_sao_y_het` chặn lệch).
- Vì sao vẫn cần kẹp: DART 6.13 (Jazzy) **bỏ lệnh servo khi khớp nằm trên giới hạn** → trọng lực đè
  khớp dính luôn (vụ "xoay xong đứng yên luôn": khớp 4 lên +90° rồi kẹt; khớp 2, 3, 5 cũng vậy). Nên
  Gazebo nhận URDF **nới giới hạn 5°** (chỉ lúc spawn, `noi_rong_gioi_han`), lệnh bị kẹp ở ±90° nên
  không bao giờ chạm chặn vật lý. World giữ bộ giải **PGS** (Dantzig từng abort Gazebo, exit 134).
- **Kiểm trên Gazebo thật** (04/10/2026, headless, domain 89, RTF 1.00): `ros2 run canhtay_nhom7
  kiem_cong_lenh` rồi `ros2 run canhtay_nhom7 kiem_gioi_han`. Kết quả: `kiem_cong_lenh=0
  kiem_gioi_han=0`, Gazebo không chết, 44 + 104 OK, 0 FAIL. Log ở `kiem_chung/`.
  - Vượt giới hạn: từng khớp ±(90° + 0.5 rad) dừng đúng ±90.00°, về 0 được. Mọi khớp +3 rad dừng đúng
    +90° (đầu tay z = −54.6 mm), −3 rad dừng đúng −90°. Gửi lại 3 lần thì tay đứng yên, Gazebo vẫn
    chạy, lệnh sau vẫn tới đích.
  - Dưới mặt đế: lệnh `[0, 70, 70, 0, 0, 0]°` đi hết, `/tcp_pose` z = **−92.9 mm**, lệch đáp án tính
    độc lập từ `khop.json` 0.001 mm.
  - Kiểm lại vụ "đứng yên luôn": khớp 2, 3, 4, 5 lần lượt **giữ 10 s ở từng giới hạn** dưới tải trọng
    lực, 2 vòng (16 lần). Cả 16 lần đọc đúng ±90.00°, về 0 được (xa nhất 0.001°) và lệnh tiếp theo
    vẫn chạy.
- Điểm cuối: link `tcp` + plugin `gz-sim-pose-publisher-system` → `/model/canhtay_nhom7/pose`
  (bắc cầu thành `tf2_msgs/TFMessage`, giữ tên link) → node `tcp_gazebo` → **`/tcp_pose`**
  (`PointStamped`, `base_link`). Không qua động học.
- Đã chạy thật (26/09/2026, `kiem_gazebo`): `/tcp_pose` tại base lệch CAD 0.00 mm; khớp 4 tới
  −0.5 rad; khớp 5, 6 giữ 0; lệnh 4 tên bị từ chối.
- **Trang vẽ 2D** (`ve_2d`, 06/10/2026): node chạy kèm `gazebo.launch.py`, đọc `/tcp_pose` và vẽ đường
  đầu tay nhìn từ trên xuống lên trang web `http://<IP máy robot>:<8000 + ROS_DOMAIN_ID>/` (ID 2 → 8002).
  - Dải viết |z| ≤ `nguong_z_mm` (mặc định 10 mm) là nét, tô theo z, 21 bậc: đen = đúng mặt, xanh
    dương = cao hơn, cam → đỏ thẫm = thấp hơn. z < −10 mm tô **tím** (xuyên quá), z > +10 mm **xám đứt**
    (nhấc bút, ẩn được). Đầu trang có thang màu.
  - Nút **Lượt mới (xoá hết)** bấm 2 lần, hoặc `ros2 service call /ve_2d/xoa std_srvs/srv/Trigger`.
  - **Xem / phóng to:** mở ra là thấy trọn vùng tay với tới (đĩa nét đứt ≈ 345 mm). Lăn chuột (điện
    thoại: chụm 2 ngón) để phóng to/thu nhỏ quanh chỗ trỏ, kéo để dời, nhấp đúp để phóng ×2. Nút
    **Toàn mặt** về lại toàn vùng, **Vừa nét** tự bám theo nét đang viết.
  - Launch arg: `ve_2d:=false` (tắt), `cong_ve:=…` (0 = 8000 + ID), `nguong_z_mm:=…`. Launch đặt
    `tam_voi_mm = 345.0`: tầm với đo được **342 mm** (FK từ URDF, 8 triệu tư thế ngẫu nhiên trong giới
    hạn khớp, giữ điểm có |z| ≤ 10 mm: x −316…341, y −337…335 mm).
  - `ve_2d.py`, `kiem_ve_2d.py` **y hệt từng byte** bản `canhtay_kit_v2/ghi_de/canhtay_kit/`
    (`test_hai_ban_sao_y_het`). `test/test_ve_2d.py` có 20 test; cả gói **58 passed**.
  - **Kiểm trên Gazebo thật** (06/10/2026, headless, domain 81, RTF 0.58): `ros2 run canhtay_nhom7
    kiem_ve_2d --duoi 70 70` → `KET QUA: DAT`, 20 OK, 0 FAIL, `gazebo_chet=0`, còn 0 tiến trình sót.
    Log ở `kiem_chung/ve_2d/`.
    - Chia đôi hệ số t (nhân với góc `--duoi`) cho z = 0 / +20 / −20 / −5 mm: t = 0.82910 / 0.79752 /
      0.86215 / 0.83736.
    - Điểm ghi trên trang: 940 trong dải viết, 896 xuyên quá, 1468 nhấc bút. Mọi điểm trùng một mẫu
      `/tcp_pose` thật (x, y, z), không sót mẫu nào ở cả 3 mức.
    - Nét 1 (z ≈ 0): 269 điểm, lệch tối đa 0.10 mm. Nét 2 (z ≈ −5): 270 điểm, lệch tối đa 0.00 mm. Chỗ
      nhấc bút: 0 điểm lọt vào. Đếm được 3 nét (nét thứ 3: lúc đi từ z = −20 lên +20, đầu tay băng qua
      dải viết). z sâu nhất −20.0 mm.

### Chạy lại (từ gốc repo)

```bash
cd /home/ncd/learnspaces/robot

# 1) Dung ban H tu v1 (~15-25 phut vi quet va cham 3 khop)
NHOM7_MAIN=1 timeout 3000 freecad.cmd canhtay_nhom7/script/dung_nhom7_h.py 2>&1 | grep -E "^KHE|^QUET|^BO|^THEM|^LAT|^TRUC|^TCP|^DA LUU|xception"

# 2) Chup anh + luu camera toan canh (can GUI that; print khong ra terminal -> xem anh/h_*.png)
NHOM7_MAIN=1 DISPLAY=:1 timeout 180 freecad canhtay_nhom7/script/chup_nhom7_h.py

# 3) Xuat ROS 2: mesh, quan tinh, URDF, khop.json
NHOM7_MAIN=1 timeout 1800 freecad.cmd canhtay_nhom7/script/xuat_ros2_nhom7.py 2>&1 | grep -E "^STL|TONG|^KHOP|^TCP|^DA GHI|xception"

# 4) Test FreeCAD (18 test, ~5 phut)
KIEM_NHOM7=1 freecad.cmd canhtay_nhom7/script/kiem_tra_nhom7_h.py 2>&1 | grep -E "OK|FAIL|TEST|xception"

# 5) colcon build + test (11 test)
cd canhtay_nhom7/ros2 && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install \
  && source install/setup.bash && colcon test --packages-select canhtay_nhom7; colcon test-result --verbose

# 6) Gazebo (terminal 1) + kiem tu dong (terminal 2, cung moi truong)
ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true
ros2 run canhtay_nhom7 kiem_gazebo

# 7) STEP cho goi gui ban
cd /home/ncd/learnspaces/robot && NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/xuat_step_nhom7.py 2>&1 | grep -E "DA LUU|xception"
```

| File | Việc |
|---|---|
| `script/dung_nhom7_h.py` | v1 → bản H: đo, áp biến đổi cứng lên `Placement`, chép chữ U/horn/ốc, quét va chạm, lưu FCStd + JSON |
| `script/kiem_tra_nhom7_h.py` | 18 test FreeCAD cho bản H + xuất URDF |
| `script/chup_nhom7_h.py` | tô màu, chụp `anh/h_*.png`, lưu lại với camera toàn cảnh |
| `script/xuat_ros2_nhom7.py` | chia 7 link, STL, quán tính, URDF, `config/khop.json` |
| `script/xuat_step_nhom7.py` | xuất `goi_gui_ban/freecad/canhtay_nhom7_h.step` |
| `ros2/canhtay_nhom7/` | gói ROS 2: launch Gazebo, controllers, node `tcp_gazebo`, `kiem_gazebo`, test |
| `goi_gui_ban/` | gửi bạn: FCStd + STEP, topic + `.msg` (không code/URDF/mesh/DH) |
| `TONG_QUAN_GUI_BAN.md` | tổng quan ROS 2/Gazebo + cách gửi bạn |
| `command_check_topic.md` | lệnh gõ tay kiểm từng topic trên Gazebo (điều khiển khớp, đọc góc, đọc điểm cuối) |

### Ảnh bản H (`anh/h_*.png`)

| Ảnh | Nội dung |
|---|---|
| `h_iso.png`, `h_truoc.png`, `h_tren.png`, `h_phai.png` | cả cánh tay, 4 hướng |
| `h_tay_tren_iso.png`, `h_tay_tren_truoc.png` | tay trên: bracket-2 + chữ L + holder 3 + motor 3 (tô xanh) |
| `h_chu_H34_iso.png`, `h_chu_H34_truoc.png` | cẳng tay chữ H: bracket-3 + U mới + horn 3 + horn 4 (tô xanh) |
| `h_co_tay_iso.png`, `h_co_tay_truoc.png` | cổ tay: holder 4, holder 5, motor 4, motor 5 (tô xanh) |

### Bẫy mới gặp ở bản H

1. **`distToShape` giữa hai ngón kìm trả 2 nghiệm** (hai ngón chạm theo một đoạn dài 2.75 mm dọc
   trục 6), thứ tự không có nghĩa. `diem_tcp` lấy đầu xa tâm servo 6 — trùng TCP Gazebo của
   `canhtay_moi` (lệch < 0.01 mm); lấy `cap[0]` thì lệch 2.75 mm.
2. **Đế bracket-2 trong mô hình nghiêng 0.186°** (pháp tuyến (0.0032, 0, 1)). Áp chữ L theo Z tuyệt
   đối thì mép L lún 0.03 mm vào đế (giao 1.86 mm³) → áp theo pháp tuyến thật của mặt đế.
3. **Bộ trục phụ khớp 4 phải chép theo holder 4, không theo U mới**: holder 4 lệch 270° quanh trục 4
   so với holder 2 ↔ bracket-2, theo U mới thì vít trục phụ đâm holder 4 4.60 mm³ (v1: 2.97).
4. **Thư mục (`App::DocumentObjectGroup`) kế thừa `Visibility=false` từ v1** → `chup_nhom7_h.py` bật
   lại trước khi lưu, không thì cây mô hình mở lên toàn mục ẩn.
5. **colcon chỉ chạy pytest khi `setup.py` khai báo** `extras_require={'test': ['pytest']}` —
   `test_depend` trong `package.xml` không đủ; thiếu thì “NO TESTS RAN”, exit 5.
6. **Bridge Jazzy ghi tên link dạng `canhtay_nhom7/tcp`** (dấu `/`, `frame_id = canhtay_nhom7`), không
   phải `canhtay_nhom7::tcp`. `tim_link` nhận cả hai.
7. **Tắt Gazebo đúng nhóm tiến trình**: `$!` của `setsid ... &` không phải PGID của `ros2 launch`
   (setsid fork thêm một lần) — lấy PGID thật bằng `ps -eo pid,pgid,cmd`, rồi `kill -- -<pgid>`;
   luôn `export ROS_DOMAIN_ID=77 GZ_PARTITION=nhom7_kiem` khi thử để khỏi đụng Gazebo phiên khác.

---

## Bản v1 (`mo_hinh/canhtay_nhom7.FCStd`)

Bản thiết kế dựng từ `canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd` (tư thế base,
q = 0 của URDF). Có hai thay đổi:

1. **Cổ tay:** bỏ thanh nhôm chữ U giữa motor 4 và 5. Motor 5 được treo **sát dưới** motor 4
   bằng một miếng holder nữa, cùng loại với miếng đang ôm motor 1–4.
2. **Ốc phía ổ bi/bạc** của motor 2 và 3 được dời về đúng trục bạc.

File nguồn trong `canhtay_moi/` **không bị sửa**. Mọi con số dưới đây lấy từ
`mo_hinh/bao_cao_nhom7.json` do script đo trên hình học CAD, không gõ tay.

### Mở xem

```bash
cd /home/ncd/learnspaces/robot && freecad canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd
```

### Thay đổi so với bản nguồn

#### 1. Cổ tay: motor 5 treo dưới motor 4

| | Bản nguồn | nhom7 |
|---|---|---|
| Nối motor 4 → 5 | thanh chữ U `7. top link servo bracket-1` bắt vào horn motor 4, giữ thân motor 5 | holder `Servo assembly 1-6/4. intermidiate servo holder- independent-1` ôm motor 5, mặt đế áp vào đáy holder motor 4 |
| Bắt ốc | — | **2 lỗ Ø3 (M3)** có sẵn trên 2 mặt đế trùng nhau; diện tích 2 đế chồng lên nhau 906.6 mm² |
| Tâm horn khớp 5 (mm) | (185.91, −22.30, 204.90) | (163.20, −8.93, 175.39) |
| Horn khớp 5 dời | | **D = (−22.72, +13.37, −29.51)**, tức gripper hạ **29.5 mm**, lùi về 22.7 mm, lệch ngang 13.4 mm |
| Thân motor 5 | | **lật 180° quanh trục ra của nó** + nghiêng **1.35°** cho 2 mặt đế áp phẳng |
| Gripper (link_5 + link_6, 43 món) | | **không lật**, chỉ nghiêng 1.35° và dời theo horn 5 như một khối cứng |

Khe hở đo sau khi lắp:

| Cặp | mm |
|---|---|
| holder 5 ↔ holder 4 | **0.000** (áp sát) |
| holder 5 ↔ `3. Angle bracket-1` | 4.655 |
| holder 5 ↔ horn motor 4 | 3.685 |
| thân motor 5 ↔ thân motor 4 | 7.294 |
| thân motor 5 ↔ `3. Angle bracket-1` | 9.530 |

**Bỏ 17 món:** thanh chữ U; 4 ốc + 4 tán bắt thanh U vào horn motor 4 (`pan cross head_am 1-49…52`,
`hex nut style 1_am-30/32/33/34`); 4 ốc cũ bắt tai motor 5 vào thanh U
(`hex flange machine screw_am-1…4`); bộ ốc trục phụ motor 4 (`pan cross head_am 1-54`,
`hex nut style 1_am-48`, `flat washer narrow_am-4`, `flat washer regular_am-5`), vì bộ này chỉ
kẹp cạnh sau của thanh U.

**Thêm 13 món:** holder mới cùng 4 ốc, 4 tán, 4 long đền bắt tai motor 5. Tất cả chép từ cụm của
motor 4 (`Servo assembly 1-5`), đặt tên `Servo assembly 1-6/...`.

Tổng: 198 − 17 + 13 = **194 món**, gồm 5 holder và 6 servo.

#### 2. Ốc trục phụ (phía ổ bi/bạc) motor 2, 3

Trong file STEP gốc, lỗ Ø3 ở vách sau holder lệch trục khớp **1.50 mm**, nên ốc, tán và long đền
thường cũng lệch theo. Bạc (long đền hẹp) và lỗ ổ bi Ø8 trên bracket thì đúng trục. Lỗi này có sẵn
từ file STEP, `canhtay.FCStd` cũng cho ra số y hệt. nhom7 dời **từng món** về trục bạc. Long đền
lệch theo hướng khác con ốc nên không dùng chung một vector dời được.

| Món | Dời (mm) |
|---|---|
| khớp 2: `pan cross head_am 1-22`, `hex nut style 1_am-13` | (0.51, 0, 1.24) = 1.34 |
| khớp 2: `flat washer regular_am-3` | (1.14, 0, 0.33) = 1.18 |
| khớp 3: `pan cross head_am 1-53`, `hex nut style 1_am-47` | (−0.89, 0, 1.21) = 1.51 |
| khớp 3: `flat washer regular_am-4` | (−0.64, 0, 1.36) = 1.51 |

Sau khi dời, cả 6 món lệch trục bạc < 0.05 mm. Ảnh so sánh: `anh/truc_phu_khop2_cu.png` và
`anh/truc_phu_khop2_moi.png` (khớp 3 tương tự).

### ⚠️ Hệ quả phải biết

1. **Khớp 4 không còn tác dụng.** Holder 5 bắt cứng vào holder 4, nên horn motor 4 quay mà không
   kéo gì. Cánh tay còn **5 bậc tự do**. Đây là lựa chọn của user (25/09/2026).
2. **Xung base khớp 5 phải dò lại.** Thân motor 5 lật 180° quanh trục, horn phải lắp lại. Gripper
   vẫn đúng hướng cũ nhưng góc servo ứng với hướng đó đã khác.
3. **Ốc trục phụ chỉ được dời cho thẳng.** Lỗ Ø3 ở vách sau holder trong mô hình vẫn lệch 1.5 mm,
   nên ốc chồng vào vách holder. User chọn không sửa holder. Ngoài đời muốn ốc thẳng trục thì phải
   nong lỗ.
4. **Bộ ốc trục phụ motor 4 đã bỏ** cùng thanh U.
5. **Chưa sửa URDF / bảng DH / xung.** `canhtay_moi/script/xuat_ros2.py` cố ý báo lỗi khi chạy trên
   file này (thiếu thanh U), để không xuất URDF sai. Thứ tự làm việc: xem FreeCAD → đo robot thật →
   rồi mới sửa DH.

### Chạy lại

Luôn chạy từ gốc repo:

```bash
cd /home/ncd/learnspaces/robot

# 1) Dung file moi tu ban nguon (~2 phut)
NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/dung_nhom7.py 2>&1 | grep -E "^BO|^THEM|^HORN|^KHE|^TRUC|^DA LUU|xception"

# 2) Test (15 test, ~5 phut)
KIEM_NHOM7=1 freecad.cmd canhtay_nhom7/script/kiem_tra_nhom7.py 2>&1 | grep -E "OK|FAIL|TEST|xception"

# 3) To mau + chup anh (can GUI that, ~20 giay, FreeCAD bat len roi tu tat)
NHOM7_MAIN=1 DISPLAY=:1 freecad canhtay_nhom7/script/chup_nhom7.py
```

| File | Việc |
|---|---|
| `script/hinh_hoc.py` | hàm hình học: hệ trục servo (horn + PCA thân), mặt đế holder, lỗ trên mặt đế, tìm vị trí bắt ốc, độ lệch trục |
| `script/dung_nhom7.py` | dựng file: đo trên bản nguồn, áp biến đổi cứng lên `Placement`, lưu `mo_hinh/` |
| `script/kiem_tra_nhom7.py` | 15 test chạy trong FreeCAD |
| `script/chup_nhom7.py` | tô màu, lưu lại (để mở lên có màu), chụp `anh/` |

Test ghim: servo 4 → 5 trùng khít; holder ôm servo cùng một kiểu ở mọi cụm; holder 5 áp sát
holder 4 và ôm vừa motor 5; ≥ 2 lỗ M3 trùng; motor 5 nằm dưới motor 4 và horn 5 dời đúng
(−22.76, 13.33, −29.51) ± 0.5 mm; gripper đi theo như khối cứng; không va chạm giữa phần di chuyển và
phần đứng yên; không sinh thêm ốc lơ lửng; ốc cụm mới không chồng ốc khác; ốc trục phụ thẳng trục
bạc; phần còn lại không xê dịch; `xuat_ros2` báo lỗi rõ trên file này; mở file lên thấy cả cánh
tay (camera lưu kèm bao trọn tay, không món nào bị ẩn).

### Ảnh (`anh/`)

| Ảnh | Nội dung |
|---|---|
| `iso.png`, `truoc.png`, `tren.png`, `phai.png` | cả cánh tay, 4 hướng |
| `co_tay_iso.png`, `co_tay_truoc.png` | cận cảnh cổ tay (cụm holder 4 / holder 5 / motor 4 / motor 5 tô xanh) |
| `truc_phu_khop2_cu.png` / `_moi.png` | ốc trục phụ khớp 2 trước / sau khi dời |
| `truc_phu_khop3_cu.png` / `_moi.png` | ốc trục phụ khớp 3 trước / sau khi dời |

### Bẫy mới gặp (ghi lại kẻo quên)

1. **`freecad.cmd -c "<chuỗi dài>"` crash** ("Application unexpectedly terminated") khi chuỗi dài
   khoảng 5 KB trở lên. Dùng file script, hoặc đưa qua stdin:
   `cat x.py | freecad.cmd -c "import sys; exec(sys.stdin.read())"`.
2. **`print` trong FreeCAD giao diện không ra terminal.** Muốn biết `chup_nhom7.py` chạy xong chưa
   thì xem file trong `anh/`.
3. **Luật "ốc chạm thanh U < 0.05 mm" bỏ sót ốc xuyên lỗ có khe hở** (cách 0.25–0.5 mm). 4 ốc tai
   cũ của motor 5 thoát được luật đó và chồng lên ốc của holder mới, đến khi test
   `test_oc_cum_moi_khong_chong_oc_khac` bắt được.
4. Lưu bằng FreeCAD giao diện sẽ sinh file `.FCBak` cạnh file `.FCStd`. Đó là bản sao lưu tự động,
   xoá được.
5. **FreeCAD lưu luôn góc camera vào file.** `chup_nhom7.py` từng lưu sau ảnh cận cảnh cuối, nên
   camera chỉ rộng 23 mm. Mở file lên chỉ thấy một mảng xám, trông như "không có cánh tay". Nay script
   đưa về nhìn toàn cảnh trước lần lưu cuối, và `test_file_mo_len_thay_ca_canh_tay` ghim lỗi này.
   Nếu vẫn gặp thì trong FreeCAD bấm phím `V` rồi `F` (Fit all).
