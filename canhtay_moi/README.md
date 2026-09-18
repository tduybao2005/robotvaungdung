# Cánh tay robot mới (kit 6 DOF)

Toàn bộ phần **cánh tay mới** nằm gọn trong thư mục này: file CAD gốc của kit, script dựng lại
trong FreeCAD, mô hình đã lắp, và bản vẽ kích thước từng chi tiết để đo đối chiếu với robot thật.

Phần cũ **không** nằm ở đây: mô hình tham số `cad/khung_robot/` và gói ROS2
`ros2_ws/src/canhtay_arm/` vẫn ở chỗ cũ — đó là bản dựng bằng tay theo số đo, còn thư mục này
là bản dựng từ file CAD thật của nhà sản xuất.

## Thư mục có gì

```
canhtay_moi/
├── README.md                 ← đang đọc: tổng quan + cách chạy
├── GHI_CHU_KY_THUAT.md       ← chi tiết kỹ thuật + các cái bẫy đã gỡ
├── nguon/                    ← nguyên liệu đầu vào
│   ├── 2. 6 DOF ARM ASSEMBLY.step        (10.3 MB, 246 solid — nguồn duy nhất)
│   ├── arm-kit-1.snapshot.1/             (26 file SolidWorks gốc, KHÔNG đọc được)
│   └── HUONG_DAN_CONVERT_SLDPRT_SANG_STEP.md
├── script/                   ← code
│   ├── dung_kit.py           dựng tài liệu FreeCAD từ STEP
│   ├── doc_kit.py            đo kích thước + chiếu hình → JSON
│   ├── ve_ban_ve.py          JSON → PNG bản vẽ + bảng đo
│   ├── chup_gui.py           chụp ảnh cả cánh tay
│   ├── chup_de.py            chụp cận cảnh cụm đế + khớp 1
│   ├── phan_tich_khop.py     dựng đồ thị tiếp xúc + tìm 6 trục khớp
│   ├── xuat_ros2.py          tách link, xuất STL, sinh URDF cho ROS2
│   ├── tinh_quan_tinh.py     khối lượng + quán tính mỗi link (cho Gazebo)
│   ├── do_bang_dh.py         đo thông số dài của bảng DH từ CAD
│   ├── kiem_tra_kit.py       12 test (chạy trong FreeCAD)
│   ├── test_ve_ban_ve.py     24 test (pytest thường)
│   ├── du_lieu_kit.json      dữ liệu trung gian giữa 2 stage
│   └── do_thi_tiep_xuc.json  đồ thị tiếp xúc 198 món (tính 1 lần, dùng lại)
├── mo_hinh/
│   ├── canhtay.FCStd             ← MỞ FILE NÀY để xem
│   └── canhtay_nguyen_ban.FCStd  bản đối chiếu, lắp y như file STEP gốc
├── ban_ve/                   ← 24 bản vẽ chi tiết + BANG_DO_DAC.md + ảnh chụp
├── ros2/canhtay_kit/         ← gói ROS2 riêng: URDF mesh, RViz, Gazebo, bảng chỉnh khớp
└── robot_that/               ← điều khiển servo thật: bang_xung.py, pca9685.py
```

Ba mảng — **FreeCAD**, **ROS2/Gazebo**, **robot thật** — đều nằm trong thư mục này.
`ros2_ws/src/canhtay_kit` chỉ là symlink trỏ về `ros2/canhtay_kit` để `colcon build` thấy.

## Mở xem

```bash
cd /home/ncd/learnspaces/robot && freecad canhtay_moi/mo_hinh/canhtay.FCStd
```

Xoay 3D: giữ **chuột giữa** rồi bấm thêm **chuột trái**, kéo. Hoặc kéo khối lập phương góc trên
phải. Phím `1`–`6` về hướng chuẩn, `0` phối cảnh. Cây bên trái chia theo loại chi tiết — chọn
nhóm rồi bấm **Space** để ẩn/hiện (tắt 55 con tán với 62 con ốc đi thì nhìn khung rõ hơn).

## Tình trạng hiện tại

| | |
|---|---|
| Nguồn | file STEP đầy đủ, **246 solid → 198 món → 23 loại chi tiết** |
| Servo | **6** (đủ 6 bậc tự do), đã đối chiếu servo ↔ khớp bằng hình học |
| Ốc vít | **62 ốc + 55 tán + 22 long đen + 20 ốc vai** |
| Liên kết | cả cánh tay là **1 khối liền**, không còn cụm rời |
| Hệ trục | gốc nằm trên **trục khớp 1**, `z = 0` tại mặt đáy đế, **+Z hướng lên** |
| Cách lắp khớp 1 | đã chốt: **xoay +90°, bắt vào lỗ giữa tấm Base-2** |
| Tầm với | 207.4 mm |
| Cao tổng | 261.95 mm |
| Test | 12 (FreeCAD) + 24 (bản vẽ) + 11 (ROS2) + 27 (robot thật) — tất cả đạt |

## Chạy lại

Luôn chạy từ gốc repo (`cd /home/ncd/learnspaces/robot`):

```bash
# 1) Dung tai lieu FreeCAD tu STEP -> canhtay_moi/mo_hinh/canhtay.FCStd
KIT_MAIN=1 freecad.cmd canhtay_moi/script/dung_kit.py

# 2) Stage 1 - doc STEP, do kich thuoc, chieu hinh -> JSON      (can FreeCAD)
KIT_MAIN=1 freecad.cmd canhtay_moi/script/doc_kit.py

# 3) Stage 2 - JSON -> PNG + bang do dac                        (chi can Pillow)
canhtay/venv/bin/python canhtay_moi/script/ve_ban_ve.py

# 4) To mau + chup anh (~20 giay moi lenh, can GUI that)
KIT_MAIN=1 DISPLAY=:1 freecad canhtay_moi/script/chup_gui.py   # ca canh tay
KIT_MAIN=1 DISPLAY=:1 freecad canhtay_moi/script/chup_de.py    # can canh cum de

# Ban doi chieu: lap Y NHU file STEP goc (khop 1 chua doi cho)
KIT_MAIN=1 KIT_NGUYEN_BAN=1 freecad.cmd canhtay_moi/script/dung_kit.py
KIT_MAIN=1 KIT_NGUYEN_BAN=1 DISPLAY=:1 freecad canhtay_moi/script/chup_de.py

# Test
KIEM_KIT=1 freecad.cmd canhtay_moi/script/kiem_tra_kit.py
canhtay/venv/bin/python -m pytest canhtay_moi/script/test_ve_ban_ve.py -q
```

## ROS2 + Gazebo

Cánh tay có mặt trong ROS2 dưới dạng **mesh lấy thẳng từ file CAD** (không phải hình khối
xấp xỉ), nên hình trong RViz và Gazebo đúng y bản vẽ FreeCAD:

```bash
cd /home/ncd/learnspaces/robot/ros2_ws
colcon build --packages-select canhtay_kit && . install/setup.bash
ros2 launch canhtay_kit rviz.launch.py       # chi xem hinh
ros2 launch canhtay_kit gazebo.launch.py     # Gazebo (co vat ly) + bang chinh khop
```

Khối lượng và quán tính lấy từ chính hình học CAD (`tinh_quan_tinh.py`): **tổng 0.550 kg**,
khối lượng riêng đặt theo vai trò (servo 1.15, nhôm 2.70, thép 7.85 g/cm³). Nhờ vậy tay đứng
vững ở `q = 0` trong Gazebo (sai số 1e-13 rad) chứ không nhũn xuống.

Chi tiết gói ROS2 và bảng chỉnh khớp: `ros2/canhtay_kit/README.md`.
Ảnh: `ban_ve/rviz_kit.png`, `ban_ve/gazebo_kit.png`.

`canhtay_moi/script/xuat_ros2.py` tách 198 món thành 7 link (base + link_1..6), xuất 1 STL mỗi
link rồi sinh `ros2/canhtay_kit/urdf/canhtay.urdf.xacro`. Gốc mỗi link nằm **trên trục khớp dẫn
động nó**, hướng trục trùng hệ thế giới — nhờ vậy `q = 0` cho ra **đúng tư thế trong file CAD**,
và mỗi joint trong URDF chỉ là một phép tịnh tiến.

Kiểm chứng bằng `ros2/canhtay_kit/test/test_urdf.py`: ghép lại 7 file STL tại `q = 0` rồi so bao
với bản CAD — khớp trong 1.5 mm.

Chưa mô hình hoá: cơ cấu ngón kìm (hình bình hành 4 khâu) đang gộp thành 1 khối cứng trong
`link_6`, nên `q6` xoay cả cụm ngón — chỉ đúng tại `q6 = 0`.

## Bảng DH đã sửa theo số đo từ CAD

`canhtay_moi/script/do_bang_dh.py` đo trực tiếp 6 trục khớp từ mô hình CAD rồi đối chiếu với
bảng DH đang dùng. Kết quả (mm), đã áp vào `dong_hoc_v2.py` + `canhtay.urdf.xacro` +
`cad/khung_robot/thong_so.py`:

| Thông số | Cũ (đo tay) | Từ CAD | Đã áp? |
|---|---|---|---|
| `d1` cao khớp 1 | 45.50 | **77.20** | ✅ (CAD có 2 tấm nhôm chữ U cao 29 mm làm chân đế) |
| `d2` khớp 1 → mp khớp 2 | 15.50 | 15.40 | ❌ giữ 15.5 — lệch 0.1 mm là nhiễu, số này suy ra từ kích thước chi tiết |
| `a3` lệch ngang | 21.00 | **10.81** | ✅ |
| `a_dot_23` khớp 2→3 | 104.00 | **101.99** | ✅ |
| `a_dot_34` khớp 3→4 | 98.00 | **130.51** | ✅ — lệch nhiều nhất, cẳng tay CAD dài hơn 32.5 mm |
| `a7` khớp 4→5 | 24.00 | 0.00 | ❌ **chưa áp** — xem bên dưới |

**Vì sao `a7` chưa áp.** Trong CAD, trục khớp 4 và khớp 5 **cắt nhau** (a7 = 0). Nhưng mô hình
hình-khối cũ (`canhtay.urdf.xacro`) được dựng quanh giả định *"servo 5 treo ngay dưới servo 4"*:
đặt `a7 = 0` làm tấm treo servo 5 co từ 48.5 xuống 24.5 mm (mất chỗ bắt bu-lông) và hai thân
servo lồng vào nhau. Muốn theo CAD thì phải **thiết kế lại cổ tay** của mô hình đó. Mô hình
**mesh** (`canhtay_kit.urdf.xacro`) không vướng gì vì nó là hình thật.

**Hệ quả tốt:** `d1` tăng 31.7 mm nên đoạn nâng cần thêm để bút chạm mặt thớt giảm từ
**130 mm xuống 59 mm** (`quy_dao.DOAN_NANG_CAN`).

✅ **ĐÃ XÁC NHẬN 18/09/2026:** user đối chiếu từng chi tiết trong FreeCAD với robot thật và
báo *"giống y đúc"*. Nên hai số lệch lớn (`d1` +31.7, `a_dot_34` +32.5) là **đúng**, không phải
sai số của bộ kit — số cũ (45.5 / 98) mới là số đo tay sai.

Hệ quả: `a7 = 0` cũng là **thật** — trục khớp 4 và khớp 5 trên robot thật cắt nhau. Mô hình
hình-khối cũ (`canhtay.urdf.xacro`) vẽ servo 5 treo dưới servo 4 là **vẽ sai cổ tay**; muốn
dùng tiếp thì phải thiết kế lại chỗ đó. Mô hình mesh (`ros2/canhtay_kit/`) không vướng.

## Việc tiếp theo

1. ~~Đo robot thật theo `ban_ve/BANG_DO_DAC.md`~~ — **XONG 18/09/2026**, kích thước khớp hết.
2. **Đang chờ:** user dò xung servo trên robot thật (`robot_that/bang_xung.py`) để lấy
   **xung base** và **xung min/max** của từng khớp. Có số rồi thì:
   - `xung_base.json` tự nối vào bảng chỉnh khớp ROS2 (không phải sửa code)
   - min/max đổi sang rad để thay giới hạn khớp TẠM THỜI ±90° trong URDF mesh
3. ~~Báo số nào lệch~~ → nếu sau này còn lệch thì sửa vào `cad/khung_robot/thong_so.py` (mm) và
   `ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro` (m) — hai nơi, phải sửa cả hai.
   Xem `docs/HUONG_DAN_XEM_VA_SUA_KICH_THUOC.md`.
3. **Sau khi kích thước khớp rồi** mới sang ROS2: sửa bảng DH và số xung mỗi khớp.

Chi tiết kỹ thuật, lý do từng quyết định và các cái bẫy đã gỡ: **`GHI_CHU_KY_THUAT.md`**.
