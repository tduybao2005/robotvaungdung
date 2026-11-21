# canhtay_kit_v2 — canhtay_moi với hộp trắng ôm link

`canhtay_kit_v2` là **bản sao sinh tự động** của gói `canhtay_moi/ros2/canhtay_kit`. Chỉ một thứ khác:
hệ trục của link_1…link_6 được **xoay thẳng theo hình link**. Nhờ vậy hộp trắng Gazebo vẽ ra khi bấm vào
một link ôm khít link, thay vì bị xéo như ở canhtay_moi.

Động học, tên gói, tên topic, tên frame không đổi. Kiểm trên Gazebo thật ở mục
[Kết quả kiểm](#kết-quả-kiểm-04102026).

## Vì sao hộp ở canhtay_moi bị xéo

Hộp trắng là hộp bao trong **khung toạ độ của link**. Từ commit `7a9df3f`, canhtay_moi nướng góc tư thế
base vào `rpy` của từng joint, nên khung link_2…6 nghiêng so với mesh và hộp bao bị xéo theo.

v2 đặt lại từng khung:
- trục z mới = trục khớp, giữ chiều dương;
- trục x mới = góc quay quanh z cho hộp bao mesh nhỏ nhất (quét 0.25°);
- gốc link giữ nguyên.

Mọi số đều **suy ra từ URDF gốc**, không đo lại CAD. Với `C_i = R_cũ^T R_mới`, là hằng số và lưu trong
`C_he_truc.npy`:
- mesh: `v' = C^T v`;
- quán tính: `c' = C^T c`, `I' = C^T I C`;
- khớp: `origin`/`rpy` tính lại, `axis = 0 0 1`;
- `tcp_joint`: `T' = C6^T T`. Điểm tcp giữ nguyên **vị trí và hướng** trong thế giới.

| link   | hộp bao theo hệ CŨ (mm)  | hộp bao theo hệ MỚI (mm) | nhỏ đi  |
|--------|--------------------------|--------------------------|---------|
| link_1 | 55.4 × 63.7 × 31.2       | 56.8 × 60.9 × 31.2       | 1.0 lần |
| link_2 | 79.3 × 107.8 × 101.8     | 25.1 × 130.0 × 61.2      | 4.4 lần |
| link_3 | 82.5 × 165.6 × 126.9     | 191.5 × 29.8 × 56.8      | 5.4 lần |
| link_4 | 70.7 × 84.7 × 30.5       | 82.2 × 25.0 × 60.8       | 1.5 lần |
| link_5 | 72.1 × 56.9 × 50.4       | 71.4 × 48.8 × 54.0       | 1.1 lần |
| link_6 | 52.5 × 102.1 × 17.6      | 100.7 × 52.1 × 12.1      | 1.5 lần |

Kiểm offline 2000 tư thế ngẫu nhiên (URDF cũ so với URDF mới):
- gốc link lệch tối đa 1.91e-09 mm;
- **điểm cuối lệch tối đa 2.20e-09 mm**;
- hướng tcp lệch 1.4e-12.

## Thư mục

```
canhtay_kit_v2/
├── script/xoay_he_truc.py      sinh lại toàn bộ ros2/canhtay_kit từ canhtay_moi (+ chép đè ghi_de/)
├── script/test_xoay_he_truc.py test cho chính script (va() phải DỪNG khi nguồn canhtay_moi đổi)
├── script/so_2_phien.py        đo điểm cuối 1 phiên Gazebo
├── script/chay_so_sanh.sh      chạy A (gốc, domain 77) rồi B (v2, domain 87), tổng kết
├── script/tom_tat.py           so A với B, in bảng + DAT/HONG
├── script/kiem_gazebo_that.sh  1 phiên Gazebo headless: kiem_cong_lenh + kiem_gioi_han, tắt đúng PGID
├── ghi_de/                     file riêng của v2, chép đè lên gói sau khi xoay
├── C_he_truc.npy               6 ma trận C_i (sinh)
├── robot_that/xung_base.json   chép từ canhtay_moi/robot_that, test_dong_hoc dùng
├── kiem_chung/                 log + json kết quả Gazebo (sinh)
├── ws/src/canhtay_kit → ../../ros2/canhtay_kit   workspace riêng (build/install/log bị gitignore)
└── ros2/canhtay_kit/           GÓI SINH RA — không sửa tay
```

`ros2/canhtay_kit/` bị **xoá và sinh lại** mỗi lần chạy script. Muốn đổi gì thì sửa
`script/xoay_he_truc.py` hoặc thêm file vào `ghi_de/`, rồi sinh lại.

## Sinh lại, build

```bash
cd ~/learnspaces/robot && python3 canhtay_kit_v2/script/xoay_he_truc.py
cd canhtay_kit_v2/ws && source /opt/ros/jazzy/setup.bash && colcon build
```

- Sinh lại xong **phải build lại**: build không dùng `--symlink-install`, giống kit gốc.
- Nếu canhtay_moi đổi đúng đoạn mà script vá, script dừng với `AssertionError` chỉ ra file và đoạn đó.
  Nó không âm thầm bỏ qua.

v2 giữ **tên gói `canhtay_kit`** để topic y nguyên. Vì vậy:
- v2 build trong workspace riêng `canhtay_kit_v2/ws`, **không bao giờ** bỏ vào `ros2_ws`;
- đừng source `ros2_ws` và `canhtay_kit_v2/ws` trong **cùng một terminal**.

## Chạy

```bash
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=78 GZ_PARTITION=thu_moi
source /opt/ros/jazzy/setup.bash
source ~/learnspaces/robot/canhtay_kit_v2/ws/install/setup.bash
ros2 launch canhtay_kit gazebo.launch.py bang:=false
```

Xem hộp trắng: trong Gazebo mở **Entity Tree**, chọn `canhtay_kit`, rồi chọn `link_2` (hoặc bấm thẳng
vào link_2 trên hình). Hộp trắng ôm theo thân link.

## Test

```bash
cd ~/learnspaces/robot/canhtay_kit_v2/ros2/canhtay_kit
env -u AMENT_PREFIX_PATH -u PYTHONPATH bash -c "source /opt/ros/jazzy/setup.bash && \
  source ../../ws/install/setup.bash && python3 -m pytest test -q -p no:cacheprovider"
python3 -m pytest ~/learnspaces/robot/canhtay_kit_v2/script/test_xoay_he_truc.py -q
```

Trước khi build, bộ test của v2 và của gói gốc cho cùng kết quả: `83 passed, 22 skipped`. Test nào pass
ở gốc thì cũng pass ở v2.

Có đúng 4 chỗ test được **cố ý sửa** (script vá bằng `va()`), vì test gốc ghi cứng quy ước hệ link cũ:

1. `test_dong_hoc.py::test_rpy_khong_lam_lech_truc_khop`: trước kiểm `rpy` không làm lệch trục khớp.
   Giờ kiểm `<axis>` của mọi khớp = `0 0 1`, vì khung link đã thẳng theo trục khớp.
2. `test_dong_hoc.py::test_lat_chieu_khong_lam_xe_dich_vi_tri_ung_voi_moi_xung`: điểm cũ ghi trong hệ
   link_6 cũ, nên đổi sang `dh.R_TCP @ DIEM_TCP_TRUOC_KHI_LAT`. `R_TCP = C6^T` là hằng mới trong
   `dong_hoc.py` của v2. Kèm theo đó `bang_dh.py` dùng `T_tcp[:3, :3] = RL[-1] @ dh.R_TCP` để hướng tcp
   không đổi.
3. `test_duoi_thang.py::_momen_khop_2` (cùng test góc ở dòng 100): trục khớp 2 lấy bằng
   `_truc_the_gioi(khop, q, 2)`, tức trục **thế giới**. Bản gốc dùng nhầm vector `rpy` (`khop[1][2]`)
   làm trục khớp.
4. `test_duoi_thang.py::test_base_nhe_hon_han_tu_the_duoi_ngang`: ngưỡng `m_base < 4.0` (cũ `< 2.0`),
   tỉ số `> 1.8` (cũ `> 4.0`).

**Phát hiện khi sửa mục 3–4:** test gốc ra mô-men khớp 2 ở tư thế BASE = 1.43 kgf·cm chỉ vì dùng nhầm
`rpy` làm trục. Tính với trục đúng thì **cả bản gốc lẫn v2** đều ra BASE = **3.59 kgf·cm**, duỗi ngang
= 6.77 kgf·cm (tỉ số 1.9, không phải > 4). Đây là số thật của cánh tay, không phải lỗi v2. Test gốc trong
canhtay_moi vẫn giữ con số sai cũ (canhtay_moi chỉ đọc).

## Kết quả kiểm (04/10/2026)

### Điểm cuối và topic trên Gazebo thật

Chạy `bash canhtay_kit_v2/script/chay_so_sanh.sh`:
- **A** = gói gốc (`ros2_ws/install`), domain 77;
- **B** = v2 (`canhtay_kit_v2/ws/install`), domain 87;
- cả hai headless, chạy lần lượt.

Mỗi lệnh gửi tới khi tay đứng yên, rồi so với **động học gói GỐC** tại đúng `q` đo được:
- `poses[0]` của `/model/canhtay_kit/pose` (= link `tcp`);
- `/tcp_pose`.

Kết quả lưu ở `kiem_chung/so_sanh.json`.

| lệnh (rad URDF)                     | A: poses[0] lệch (mm) | B: poses[0] lệch (mm) | B: hướng lệch (°) | B: /tcp_pose lệch (mm) |
|-------------------------------------|-----------|-----------|--------|-----|
| [0, 0, 0, 0, 0, 0]                  | 0.0000    | 0.0000    | 0.0002 | 0 |
| [0.3, −0.2, −0.3, 0, 0, 0]          | 0.0000    | 0.0000    | 0.0000 | 0 |
| [−0.5, 0.25, −0.4, 0.4, −0.3, 0.2]  | 0.0000    | 0.0000    | 0.0138 | 0 |
| [0.8, 0.1, −0.6, −0.5, 0.6, −0.4]   | 0.0000    | 0.0000    | 0.0000 | 0 |
| [0, 1.2, −1.4, 0.6, 0, 0]           | 0.0000    | 0.0000    | 0.0000 | 0 |
| [−0.9, 0.4, −0.2, −0.8, 1.0, 0.5]   | 0.0000    | 0.0000    | 0.0000 | 0 |
| [0, 0, 0, 0, 0, 0]                  | 0.0000    | 0.0000    | 0.0000 | 0 |

Tổng kết `TAT CA DAT`:
- **B lệch vị trí lớn nhất 1.65e-09 mm** (A: 7.8e-12 mm). Ngưỡng là 0.01 mm.
- `/tcp_pose` trùng bảng DH.
- Hướng tcp của B lệch tối đa 0.014°. A lệch tối đa 0.23°: khớp giả `tcp_joint` bị khoá vẫn nhúc nhích
  nhẹ, có ở cả hai bản.
- **`ros2 topic list -t` giống hệt (23 topic)**, tên frame TF giống hệt (7 frame), PoseArray cùng 8 phần
  tử theo cùng thứ tự (`tcp`, `link_6` … `base_link`).
- Sau mỗi phiên còn 0 tiến trình sót.

Chỗ duy nhất khác so với bản gốc: **hướng** của link_1…6 trên `/tf` và trong PoseArray (các phần tử
≠ 0). Đó chính là việc làm hộp thẳng. Vị trí gốc link, vị trí và hướng tcp, cùng mọi topic đều giữ
nguyên.

## Cổng lệnh và world (từ 04/10/2026)

v2 **không còn thớt/sàn** (user chốt 04/10/2026, giống CT3). File riêng của v2 nằm ở `ghi_de/` và được
chép đè lên gói sau khi xoay:

- `ghi_de/worlds/ban_ve.sdf`: world **không có model nào**. Giữ bộ giải PGS, GUI và đèn như gốc.
- `ghi_de/canhtay_kit/cong_lenh.py`, `kiem_cong_lenh.py`: **y hệt từng byte** bản của
  `canhtay_nhom7`, lấy từ cổng CT3. `test_hai_ban_sao_y_het` của nhom7 chặn lệch. Cổng chỉ còn 2 việc:
  - kẹp góc từng khớp vào `[lower, upper]` của URDF, quỹ đạo nhiều điểm kẹp từng điểm;
  - bỏ lệnh có `NaN`/`inf`.

  Tay đi tới đúng góc đã kẹp, kể cả khi đầu tay xuống **dưới mặt đế** (z âm) và khi các khâu xuyên qua
  nhau (Gazebo không kiểm va chạm giữa các khâu).
- `ghi_de/canhtay_kit/kiem_gioi_han.py`: kiểm trên Gazebo thật, chạy bằng `ros2 run canhtay_kit
  kiem_gioi_han`. Đáp án độc lập là **BANG_DH đo trên CAD**, so với cả `/tcp_pose` lẫn **điểm cuối
  Gazebo** (`poses[0]` của `/model/canhtay_kit/pose`).
- `ghi_de/test/test_cong_lenh.py`: test cổng riêng của kit (giới hạn lệch, không đối xứng).
- `ghi_de/canhtay_kit/ve_2d.py`, `kiem_ve_2d.py` (06/10/2026): trang vẽ 2D đường đầu tay trên mặt
  z = 0, **y hệt từng byte** bản của `canhtay_nhom7` (`test_hai_ban_sao_y_het` của nhom7 giờ chặn 4
  file). Trang ở `http://<IP máy robot>:<8000 + ROS_DOMAIN_ID>/` (ID 1 → 8001): dải |z| ≤ 10 mm tô theo
  z (đen = đúng mặt, xanh dương = cao hơn, cam → đỏ thẫm = thấp hơn), tím = xuyên quá −10 mm, xám đứt =
  nhấc bút; nút **Lượt mới (xoá hết)** bấm 2 lần hoặc `ros2 service call /ve_2d/xoa std_srvs/srv/Trigger`.
  **Xem / phóng to:** mở ra là thấy trọn vùng tay với tới (đĩa nét đứt ≈ 400 mm). Lăn chuột (điện
  thoại: chụm 2 ngón) để phóng to/thu nhỏ quanh chỗ trỏ, kéo để dời, nhấp đúp để phóng ×2. Nút
  **Toàn mặt** về lại toàn vùng, **Vừa nét** tự bám theo nét đang viết. Test của module nằm ở nhom7
  (`test_ve_2d.py`, 20 test).
- Script xoá `test/test_the_gioi.py` của gốc (test kích thước thớt, giờ vô nghĩa) và thêm entry
  `kiem_gioi_han` vào `setup.py`. Từ 06/10/2026 thêm các `va()` cho trang vẽ 2D:
  - `setup.py`: entry `ve_2d`, `kiem_ve_2d`;
  - `package.xml`: `<exec_depend>std_srvs</exec_depend>`;
  - `launch/gazebo.launch.py`: node `ve_2d` (`ten = 'canhtay_kit_v2'`, `tam_voi_mm = 400.0`) chạy cùng
    lúc với `cong_lenh`/`tcp_pose`, và 3 launch arg `ve_2d:=false` (tắt), `cong_ve:=…` (0 = 8000 + ID),
    `nguong_z_mm:=…` (mặc định 10.0). Tầm với đo được **396 mm** (FK từ URDF, 8 triệu tư thế ngẫu
    nhiên trong giới hạn khớp, giữ điểm có |z| ≤ 10 mm: x −283…395, y −380…395 mm).

Gốc `canhtay_moi/ros2/canhtay_kit` (domain 1 của bạn bè) vẫn giữ cổng cũ có chặn sàn. Chỉ v2 và nhom7
bỏ sàn.

Ngoài 4 chỗ ở mục Test, script còn thay một khối của `test/test_urdf.py`. Các test này chỉ chạy khi gói
đã build.
- Bản gốc dùng mẹo của hệ link cũ: "ở tư thế CAD mọi hệ thân trùng hệ thế giới", nên chỉ cộng dồn `xyz`
  mà bỏ `rpy`. Hệ link của v2 đã xoay nên mẹo đó sai.
- v2 thay bằng động học thuận đầy đủ tại `Q_CAD = −góc base`. Góc base lấy từ `rpy` gốc quanh chính
  trục khớp.
- Khối bị thay được ghim bằng md5: nếu canhtay_moi đổi khối đó, script dừng.
- `test_truc_khop_dung_nhu_trong_freecad` **fail y hệt ở bản gốc** khi đã build `ros2_ws`, đo ngày
  04/10/2026: trục joint_2 và joint_3 trong URDF ngược dấu so với `CAD_TRUC`, còn vị trí 6 khớp lệch
  ≤ 0.004 mm ở cả hai bản. v2 đánh dấu test này `xfail(strict=True)` kèm lý do. canhtay_moi chỉ đọc nên
  không sửa ở đó.

Test sau khi build: **114 passed, 1 xfailed**.

### Kết quả trên Gazebo thật (04/10/2026)

Chạy `script/kiem_gazebo_that.sh canhtay_kit 87 kiem_v2 …` (headless, domain 87, RTF 1.00). Log ở
`kiem_chung/v2/`.

`KET QUA: kiem_cong_lenh=0 kiem_gioi_han=0 gazebo_chet=0`, còn 0 tiến trình sót. 44 + 125 OK, 0 FAIL.

| Kiểm | Kết quả |
|---|---|
| Từng khớp vượt giới hạn 0.5 rad, cả hai phía | dừng đúng giới hạn URDF (joint_1 +101.40 / −69.00°, joint_2 +130.00 / −21.10°, joint_3 +1.00 / −178.90°, joint_4 +114.20 / −53.10°, joint_5, joint_6 ±180.00°), về 0 được |
| Lệnh có NaN | bị bỏ, tay đứng yên, Gazebo vẫn chạy, lệnh sau tới đích |
| Mọi khớp +3 rad / −3 rad | mọi khớp dừng đúng giới hạn (khớp 5, 6: 3 rad còn trong tầm nên tới 171.89°). Đầu tay z = −64.4 mm ở +3 rad. Gửi lại 3 lần thì đứng yên, lệnh sau vẫn chạy |
| Dưới mặt đế: góc người dùng `[0, −100, 60, 0, 0, 0]°` | đi hết, **điểm cuối Gazebo z = −106.3 mm** |
| Điểm cuối Gazebo so với BANG_DH (mọi lần đo) | lệch tối đa **0.0035 mm** (`/tcp_pose` lệch 0.0000 mm) |
| Giữ 10 s ở từng giới hạn khớp 2, 3, 4, 5 dưới trọng lực, 2 vòng | 16/16 đọc đúng giới hạn, về 0 được, lệnh tiếp theo vẫn chạy (16/16) |

Lúc tắt phiên bằng SIGINT, `cong_lenh` và `tcp_pose` in traceback `ExternalShutdownException` (exit 1).
Việc này xảy ra **sau** khi kiểm xong, có ở cả node `tcp_pose` không đổi của gốc, và không ảnh hưởng lúc
chạy.

### Trang vẽ 2D trên Gazebo thật (06/10/2026)

Chạy `script/kiem_gazebo_that.sh canhtay_kit 88 kiem_ve_v2 … kiem_ve_2d --duoi 100 -60` (headless,
domain 88, RTF 0.58). `--duoi 100 -60` là góc URDF ứng với góc người dùng `[0, −100, 60]°`, z = −106.3 mm.
Log ở `kiem_chung/ve_2d/`. Script nhận thêm tham số tuỳ chọn `[lenh ...]`: có thì chỉ chạy lệnh đó, không
thì chạy `kiem_cong_lenh` + `kiem_gioi_han` như cũ.

`KET QUA: DAT`, `kiem_ve_2d=0 gazebo_chet=0`, còn 0 tiến trình sót. 20 OK, 0 FAIL.

| Kiểm | Kết quả |
|---|---|
| Chia đôi hệ số t (nhân góc `--duoi`) cho z = 0 / +20 / −20 / −5 mm | t = 0.70703 / 0.65248 / 0.76196 / 0.72076 |
| Service `/ve_2d/xoa` và nút web (POST `/xoa`) | đều xoá hết: service còn 1 điểm (chỗ đầu tay đang nhấc bút), nút web còn ≤ 1 điểm |
| Điểm ghi trên trang | 873 trong dải viết, 592 xuyên quá, 731 nhấc bút. Mọi điểm trùng một mẫu `/tcp_pose` thật (x, y, z), không sót mẫu nào ở cả 3 mức |
| Nét 1 (z ≈ 0) / nét 2 (z ≈ −5) | 254 điểm, lệch tối đa 0.10 mm / 251 điểm, lệch tối đa 0.10 mm |
| Chỗ nhấc bút giữa 2 nét | 0 điểm lọt vào; đếm được 3 nét (nét thứ 3: lúc đi từ z = −20 lên +20, đầu tay băng qua dải viết) |
| z sâu nhất | −20.1 mm |
