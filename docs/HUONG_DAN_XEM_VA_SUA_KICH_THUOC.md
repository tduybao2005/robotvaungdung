# Hướng dẫn xem mô hình & sửa kích thước trước khi vào ROS2

Tài liệu này dành cho bạn khi cầm thước đi đo robot thật rồi muốn sửa lại mô hình cho khớp.
Mọi lệnh đều chạy được ngay, copy-paste vào terminal.

---

## 1. Mở FreeCAD xem mô hình

```bash
cd /home/ncd/learnspaces/robot
KHUNG_MAIN=1 freecad.cmd cad/khung_robot/lap_rap.py   # dung lai file .FCStd
freecad cad/khung_robot.FCStd                          # mo GUI
```

⚠️ **Cảnh báo đã biết** (cũng ghi trong `cad/README.md`): file lưu từ `freecad.cmd` **không có
ViewObject** → mở bằng GUI có thể thấy màn hình trống trơn. Hai cách chữa:

- Chọn `base_link` trong cây model rồi bấm phím **Space** để bật hiển thị; hoặc
- Dán đoạn này vào **Python console** của FreeCAD (menu `View → Panels → Python console`):

```python
import os; os.chdir('/home/ncd/learnspaces/robot')
exec(open('cad/khung_robot/lap_rap.py').read()); main()
```

Cách thứ hai dựng lại mô hình ngay trong GUI nên chắc chắn nhìn thấy, và có màu đầy đủ.

---

## 2. Đo kích thước ngay trong FreeCAD 1.1

- Menu **Tools → Measure** (hoặc bấm phím **`M`**).
- Rê chuột vào một **mặt** hoặc **cạnh** → FreeCAD hiện luôn chiều dài / đường kính / diện tích.
- Bấm vào **2 điểm** liên tiếp để đo khoảng cách giữa chúng.
- Bấm **`Esc`** để thoát chế độ đo.

---

## 3. Xoay khớp để xem tư thế khác

Mô hình có sẵn một **Spreadsheet tên `goc_khop`** trong cây model:

1. Double-click vào `goc_khop` để mở bảng.
2. Sửa các ô `q1`, `q2`, … `q6` — **đơn vị là ĐỘ**, không phải radian.
3. Bấm **Ctrl+R** (Recompute) để mô hình cập nhật.

Ví dụ: `q3 = 40`, `q6 = 57` → khuỷu gập, kìm mở song song.

---

## 4. Số nằm ở đâu — bảng tra "1 chỗ sửa ↔ 2 file"

Đây là phần quan trọng nhất. Mỗi kích thước tồn tại **2 bản**: bản mm cho CAD và bản mét cho ROS2.

| Muốn sửa | `cad/khung_robot/thong_so.py` (mm) | `ros2_ws/.../urdf/canhtay_khung.xacro` (m) |
|---|---|---|
| Đường kính thớt gỗ | `THO_DK` | `tho_dk` |
| Dày thớt gỗ | `THO_DAY` | `tho_day` |
| Đế vuông đen | `DE_CANH`, `DE_DAY` | `de_canh`, `de_day` |
| Thân servo | `SV_DAI` / `SV_RONG` / `SV_CAO` | `sv_dai` / `sv_rong` / `sv_cao` |
| Bản nhôm chữ U | `TAM_RONG`, `TAM_DAY` | `tam_rong`, `tam_day` |
| Khe chữ U rộng | `NUA_KHE_RONG` | `nua_khe_rong` |
| Motor 2 → motor 3 | `DAI_DOT_23` | `a_dot_23` (trong `canhtay.urdf.xacro`) |
| Motor 3 → motor 4 | `DAI_DOT_34` | `a_dot_34` (trong `canhtay.urdf.xacro`) |
| Lệch ngang motor 1 | `A3` | `a3` (trong `canhtay.urdf.xacro`) |
| Khớp 5 thấp hơn khớp 4 | `A7` | `a7` (trong `canhtay.urdf.xacro`) |
| Khớp 5 → tâm má kẹp | `D10` (suy ra) | `d10` (suy ra) |

> ### 🔑 Quy tắc vàng
> **Sửa số ở bản mm thì phải sửa đúng số đó ở bản mét (chia 1000), rồi chạy test cả hai phía.**
> Bỏ sót một bên là mô hình CAD và mô hình ROS2 lệch nhau ngầm — rất khó phát hiện về sau.

---

## 5. Cách đo thớt gỗ cho đúng

Hiện `THO_DK = 350` và `THO_DAY = 40` mới chỉ là **số tạm**, chờ bạn đo thật.

- **`THO_DAY`** = độ dày thớt. Đo bằng thước kẹp ở mép thớt.
- **`THO_DK`** = đường kính thớt. Nếu bạn đo kiểu "từ mép tấm nhôm đen ra tới mép thớt" thì:

  ```
  THO_DK = DE_CANH + 2 × (số đo đó)
  ```

  Hai lưu ý khi đo kiểu này:
  - Phải đo theo phương **vuông góc với cạnh** tấm nhôm — **không** đo chéo qua góc tấm.
  - Công thức chỉ đúng nếu tấm đế nằm **đúng giữa** thớt.

- **Ví dụ**: đo được 115 mm → `THO_DK = 120 + 2 × 115 = 350`.

---

## 6. Sửa xong thì chạy gì

```bash
cd /home/ncd/learnspaces/robot
# 1) test CAD
freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA"
# 2) dung lai model + xuat STEP/STL
KHUNG_MAIN=1 freecad.cmd cad/khung_robot/lap_rap.py
rm -rf cad/xuat/step cad/xuat/stl && KHUNG_MAIN=1 freecad.cmd cad/khung_robot/xuat.py
# 3) test ROS2
cd ros2_ws && colcon build --packages-select canhtay_arm && . install/setup.bash
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -q
# 4) xem trong RViz
ros2 launch canhtay_arm display.launch.py
```

**Lưu ý quan trọng**: `kiem_tra_cad.py` có hàm `test_thong_so_trung_xacro` **ghim cứng** các con số.
Sửa `thong_so.py` mà quên sửa test thì test sẽ đỏ. **Đó là cố ý** — nó ép bạn xác nhận lại số mới
thay vì để số trôi đi trong im lặng.

---

## 7. Cảnh báo về bản FreeCAD snap

FreeCAD trên máy này cài bằng snap, nên nó:

- Chỉ đọc/ghi được trong `$HOME`.
- **Không đọc được thư mục ẩn** (`~/.cache` hỏng) và **không đọc được `/tmp`**.

→ **Luôn chạy mọi lệnh FreeCAD từ gốc repo** `/home/ncd/learnspaces/robot`, mọi file tạm để trong
repo (`cad/xuat/_test`), đừng dùng `/tmp`.

Ngoài ra `freecad.cmd` in rất nhiều dòng banner của snap, và **luôn trả exit code 0 kể cả khi script
lỗi** → đừng tin `$?`, hãy lọc output:

```bash
freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"
```
