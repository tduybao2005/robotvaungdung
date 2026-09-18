# Bản vẽ kích thước từ file STEP của kit 6 DOF

Đọc `canhtay/2. 6 DOF ARM ASSEMBLY.step`, dựng lại cánh tay trong FreeCAD và sinh bản vẽ kỹ thuật
(4 hình chiếu + kích thước) cho **từng chi tiết**, để đối chiếu với robot thật trước khi sửa số
vào ROS2.

## Chạy

Luôn chạy từ gốc repo (`cd /home/ncd/learnspaces/robot`):

```bash
# Dung tai lieu FreeCAD tu STEP -> cad/kit_canhtay.FCStd
KIT_MAIN=1 freecad.cmd cad/kit/dung_kit.py

# Stage 1 - doc STEP, do kich thuoc, chieu hinh -> JSON        (can FreeCAD)
KIT_MAIN=1 freecad.cmd cad/kit/doc_kit.py

# Stage 2 - JSON -> PNG + bang do dac                          (chi can Pillow)
canhtay/venv/bin/python cad/kit/ve_ban_ve.py

# To mau + chup anh GUI (~20 giay)
KIT_MAIN=1 DISPLAY=:1 freecad cad/kit/chup_gui.py    # ca canh tay -> gui_*.png
KIT_MAIN=1 DISPLAY=:1 freecad cad/kit/chup_de.py     # can canh cum de -> de_khop1_*.png

# Ban doi chieu: lap Y NHU file STEP goc (khop 1 chua doi cho)
KIT_MAIN=1 KIT_NGUYEN_BAN=1 freecad.cmd cad/kit/dung_kit.py
KIT_MAIN=1 KIT_NGUYEN_BAN=1 DISPLAY=:1 freecad cad/kit/chup_de.py

# Test
KIEM_KIT=1 freecad.cmd cad/kit/kiem_tra_kit.py                 # 12 test phia FreeCAD
canhtay/venv/bin/python -m pytest cad/kit/test_ve_ban_ve.py -q # 24 test phia Pillow
```

Kết quả: `canhtay/ban_ve_kit/<tên chi tiết>.png` (24 file) + `BANG_DO_DAC.md` + `gui_*.png` +
`de_khop1_*.png`, và `cad/kit_canhtay.FCStd` để mở xem/xoay
(`cad/kit_canhtay_nguyen_ban.FCStd` là bản đối chiếu, lắp y như file STEP gốc).

## Bản STEP đầy đủ (18/09/2026) — thay hẳn cách làm cũ

Bản xuất trước từ Onshape bị thiếu (0.9 MB, 47 solid, 2/6 servo, không ốc vít), nên phải lắp tay
bằng datum lỗ — sai số, và 15 chi tiết ngón kìm không bao giờ nối được. **Bản mới xuất đủ**:

| | Bản cũ | Bản mới |
|---|---|---|
| Kích thước file | 0.9 MB | **10.3 MB** |
| Solid | 47 | **246** |
| Món (instance) | — | **198** |
| Loại chi tiết | 16 | **23** |
| Servo | 2 | **6** (đủ 6 bậc tự do) |
| Ốc / tán / long đen | gần như không | **62 ốc + 55 tán + 22 long đen + 20 ốc vai** |
| Cụm rời rạc | 5–8 | **1** (cả cánh tay liền khối) |

Vì mọi chi tiết đã nằm đúng tư thế lắp ráp, **không còn lắp tay nữa**: `dung_kit.py` chỉ đọc vào,
gom solid thành món, xoay về hệ trục robot rồi tô màu. Các script lắp tay cũ (`lap_kit.py`,
`kiem_lap.py`, `xem_lap.py`, `datum.py`) đã bỏ.

## Hệ trục: file STEP nằm nghiêng, phải xoay về hệ robot

File xuất từ SolidWorks nên trục của nó không phải trục robot — đo được:

- trục quay khớp 1 chạy dọc **trục Y** của file (không phải Z)
- mặt đáy đế (2 tấm `2. Base`) là mặt phẳng `y = 38.809`, tổng diện tích 6545.8 mm²

`doc_kit.he_truc_robot()` **đo lại hai thứ đó từ hình học** (không chép số cứng) rồi trả về ma trận
đưa về hệ chuẩn: gốc = giao của trục khớp 1 với mặt đáy đế, **+Z hướng lên** dọc trục khớp 1.
Không xoay thì mở GUI ra cánh tay nằm ngang và "nhìn trước / nhìn trên" đều sai hướng.

## Đặt lại cụm khớp 1 — ĐÃ CHỐT: xoay +90°, sang tấm Base-2

**Đây là cách lắp chính của mô hình** (`doc_kit.GOC_XOAY_KHOP_1 = 90.0`, `bien_doi_lap()` mặc
định bật). Trong file STEP gốc, cụm khớp 1 bắt trên tấm **Base-1**, lỗ Ø8 ở giữa
`(1.25, −0.53, 28)` — chỉ cách trục khớp 1 **1.36 mm**. Nay dời sang lỗ giữa tấm **Base-2**
`(59.25, 0.46, 28)` và xoay **+90° quanh trục đứng**.

Đây là **phép biến đổi cứng**: dời + xoay cả cánh tay như một khối, **không đổi kích thước chi
tiết nào**. Hai tấm nhôm đế đứng yên, mọi món còn lại đi theo (không đi theo thì cánh tay rời ra).
Ghim bằng `test_doi_cho_khop_1_la_phep_bien_doi_CUNG` (thể tích từng món khớp bản nguyên gốc) và
`test_doi_cho_khop_1_giu_truc_dung_va_de_dung_yen`.

**Gốc hệ trục đi theo trục khớp 1 mới.** Sau khi đặt lại, trục khớp 1 rơi vào `(58.72, −0.79)`;
`bien_doi_lap()` dời tiếp gốc về đúng đó, nên **gốc luôn nằm trên trục khớp 1, z = 0 tại mặt đáy
đế** — giống hệt quy ước `base_link` bên ROS2, bảng DH dùng thẳng không phải cộng trừ toạ độ.

**Vì sao +90 chứ không phải −90** — bracket chữ U dài 60 mm mà mặt tấm nhôm chỉ rộng 41 mm theo X,
và lỗ giữa không nằm chính giữa bracket (19.5 mm một bên, 40.5 mm bên kia):

| | Trục khớp 1 trước khi dời gốc | Bracket thừa ra ngoài mép đế | Tầm với |
|---|---|---|---|
| Nguyên bản STEP (Base-1) | (0.00, 0.00) | 0.6 mm | 207.4 mm |
| Xoay −90 → Base-2 | (59.79, 1.71) | **28.5 mm** (gần nửa bracket lơ lửng) | 207.4 mm |
| **Xoay +90 → Base-2 (đang dùng)** | (58.72, −0.79) | **8.5 mm** | 207.4 mm |

Trục khớp 1 **vẫn thẳng đứng** ở cả 3 trường hợp → dạng bảng DH giữ nguyên. Tầm với không đổi
(207.4 mm) — đúng như mong đợi của một phép biến đổi cứng. Ghim bằng
`test_bracket_thua_ra_ngoai_de_dung_8_5_mm` và `test_ban_chinh_la_ban_da_dat_lai_khop_1`.

Đổi sang góc khác để thử: `KIT_GOC_KHOP1=-90 KIT_MAIN=1 freecad.cmd cad/kit/dung_kit.py`.

## Vì sao tách 2 stage

FreeCAD bản snap không có Pillow, còn Python hệ thống không có FreeCAD. Stage 1 chỉ trích số ra
JSON, stage 2 vẽ ảnh — nhờ vậy phần vẽ **test được bằng pytest thường**, không phải bật FreeCAD.

## Số liệu mỗi bản vẽ có

Ngoài 4 hình chiếu và kích thước bao, mỗi bản vẽ ghi thêm:

- **Kích thước bao nhỏ nhất** (oriented bbox) — dài/rộng/dày thật, không phụ thuộc tư thế lắp
- **Đường kính lỗ tròn** kèm số lượng
- **Khoảng cách tâm lỗ** (`khoang_cach_lo`) — số đo dễ nhất bằng thước kẹp và là số **quyết định
  chiều dài đốt trong bảng DH**
- **Lắp ở vị trí** — tên trong file STEP, có ghi khớp nào nếu là chi tiết của cụm servo

## Sáu servo ↔ sáu khớp

`doc_kit.KHOP_CUA_SERVO` gán theo tên trong file STEP. Việc gán này **đã đối chiếu lại bằng hình
học** (`test_gan_servo_dung_khop_theo_hinh_hoc`), đo trong hệ robot:

| Khớp | Tên trong STEP | Cách đế (mm) | Cách kìm (mm) |
|---|---|---|---|
| 1 (xoay thân) | `Servo assembly 1-1` | 4.5 | 191.5 |
| 2 (vai) | `Servo assembly 1-2` | 53.6 | 159.0 |
| 3 (khuỷu) | `Servo assembly 1-3` | 141.5 | 173.9 |
| 4 (cổ tay 1) | `Servo assembly 1-5` | 183.4 | 51.8 |
| 5 (cổ tay 2) | `Servo 3-2` | 203.2 | 2.5 |
| 6 (kìm kẹp) | `Servo 3-3` | 182.6 | **0.0** |

Cặp kề nhau dính rất sát: 1–2 = 4.3 mm, 4–5 = 4.2 mm, 5–6 = 17.0 mm. Tư thế trong file là tư thế
**gập**, nên cụm cổ tay 4/5/6 dồn cục lại — vì vậy test chỉ kiểm thứ tự theo khoảng cách đến đế cho
khớp 1..5, còn khớp 6 nhận ra bằng việc nó chạm cụm kìm.

## Đối chiếu sơ bộ với robot thật

⚠️ Đây là **suy đoán của Claude khi ghép tên chi tiết kit với hằng số trong
`cad/khung_robot/thong_so.py`** — chưa đo thật, bạn phải kiểm lại:

| Chi tiết kit | Kit (mm) | Hằng robot | Robot (mm) | Lệch |
|---|---|---|---|---|
| `Servo 3` | 57.88 × 44.75 × 20.00 | `SV_DAI+2*TAI_DAI` × `SV_CAO` × `SV_RONG` | 56 × 40.5 × 20 | +1.9 / +4.3 / **0** |
| `1. Disk 1 (edited)` (horn) | Ø21 × 3.5 | `HORN_R*2` × `HORN_H` | Ø20 × 3.5 | +1 / **0** |
| `5./7. servo bracket` | dày 25 | `TAM_RONG` | 25 | **0** |
| `3. gear_link` | dày 2 | `TAM_DAY` | 2 | **0** |
| `5./7. servo bracket` | rộng 57 | khe chữ U ngoài (`NUA_KHE_RONG*2+TAM_DAY`) | 55.6 | +1.4 |

Bốn số **dày 25 / dày 2 / horn 3.5 / servo rộng 20** trùng khít → kit đúng là dòng robot của bạn.
Các số lệch 1–4 mm là chỗ cần đo tay để chốt.

## Các cái bẫy đã gỡ (ghi lại kẻo quên)

1. **Chi tiết trong STEP nằm ở tư thế lắp ráp**, nên `BoundBox` toàn cục KHÔNG phải kích thước
   thật (cùng một cái horn cho ra 3 bbox khác nhau). `ve_goc_toa_do()` đưa mỗi chi tiết về hệ trục
   riêng và **căn trục**: z = pháp tuyến mặt phẳng lớn nhất, x = cạnh thẳng dài nhất trên mặt đó.
   Cụm lắp ráp thì **không** căn trục — nó dùng ma trận hệ robot ở trên.
2. **`Import.insert` trả về 246 `Part::Feature` phẳng, không có `App::Part` nào.** Quan hệ cha–con
   nằm trong NHÃN: `'Servo assembly 1-5/Servo 3-1-solid9'`. `RX_NHAN` tách ra để gom
   246 solid → 198 món → 23 loại.
3. **`GeomCylinder.Center` KHÔNG phải tâm lỗ** — nó là điểm gốc tham số của mặt trụ, nằm tuỳ ý
   trên trục. Bằng chứng: horn dày 3.5 mm (z = 0..3.5) báo tâm lỗ Ø6 ở z = −6.70, tức ngoài cả
   chi tiết. Phải chiếu `Face.CenterOfMass` lên đường trục mới ra điểm giữa lỗ.
4. **`TechDraw.projectEx` tự chọn hệ 2D theo hướng chiếu.** Đo bằng hộp 10(X) × 20(Y) × 30(Z):
   chiếu theo `(0,0,1)` ra 2D = (X, Y) — đúng ý; chiếu theo `(0,1,0)` ra 2D = **(Z, X)**, lệch 90°;
   chiếu theo `(1,0,0)` ra (Z, Y). Nên `chieu()` **xoay hình về tư thế mong muốn trước rồi luôn
   chiếu theo `(0,0,1)`**. Ghim bằng `test_chieu_dung_huong_khong_lech_90_do`.
5. **Khoảng cách tâm lỗ phải lọc rác**: hai mặt trụ của CÙNG một lỗ (vát mép, ren, khoét bậc) cho
   ra khoảng cách 0.5 mm vô nghĩa. Lọc bằng ràng buộc vật lý: hai lỗ cùng cỡ, song song trục, không
   lồng nhau thì tâm phải cách nhau **≥ 1 đường kính**.
6. **`freecad.cmd` đặt `__name__` = tên file**, nên các script dùng biến môi trường làm guard
   (`KIT_MAIN`, `KIEM_KIT`). Import một module như vậy khi biến đang bật sẽ **chạy lại `main()`
   của nó** — phải `os.environ.pop()` trước khi import.
7. **`freecad.cmd` nuốt stdout nếu không `flush()`** trước khi thoát — `kiem_tra_kit.py` in ra
   không thấy gì cho tới khi thêm `sys.stdout.flush()`.
8. **`freecad.cmd` in `Exception while processing file:` nhưng vẫn trả exit code 0** — phải grep
   output, đừng tin `$?`.
9. **Snap FreeCAD không đọc được `/tmp` và thư mục ẩn** (`~/.cache`) → script phải nằm trong `$HOME`
   không ẩn, chạy từ gốc repo.

## Chụp ảnh bằng GUI (`chup_gui.py`)

Cần GUI thật (không phải `freecad.cmd`) vì `saveImage` đòi có 3D view.

**Ba cái bẫy của GUI đã gỡ:**

1. **Hộp thoại "Save changes before closing?"** — script cũ `saveAs()` TRƯỚC rồi mới đặt màu và
   bật hiển thị, nên tài liệu bị đánh dấu đã sửa → lúc thoát FreeCAD hỏi, và **treo luôn ở modal**
   (người dùng thấy hộp thoại lạ nhảy ra). Nay `doc.save()` lại SAU khi đã có ViewObject.
2. **`Gui.getMainWindow().close()` không kết thúc tiến trình** — đo được: treo tới hết timeout,
   `exit=124`, phải `kill`. Nay đã `save()` rồi nên `os._exit(0)` thẳng là an toàn. 400s → 20s.
3. **Lưu sau khi có ViewObject còn chữa luôn lỗi "mở lên trắng màn hình"**: file lưu từ
   `freecad.cmd` không có `GuiDocument.xml`. Kiểm chứng: `kit_canhtay.FCStd` nay có ViewProvider
   cho cả 198 món, còn `khung_robot.FCStd` (dựng bằng `freecad.cmd`) thì không có file đó.

## Đổi file STEP khác

Sửa hằng `FILE_STEP` trong `doc_kit.py` và `dung_kit.py` rồi chạy lại. Các con số ghim trong
`kiem_tra_kit.py` (198 món, 23 loại, 6 servo, 55 tán…) sẽ đỏ ngay nếu file mới khác — **đó là cố ý**,
nó ép bạn xác nhận lại bộ số mới thay vì âm thầm vẽ ra bản vẽ sai.
