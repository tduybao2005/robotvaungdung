# Bản vẽ kích thước từ file STEP của kit 6 DOF

Sinh bản vẽ kỹ thuật (4 hình chiếu + kích thước) cho **từng chi tiết** trong
`canhtay/2. 6 DOF ARM ASSEMBLY.step`, để đối chiếu với robot thật trước khi sửa số vào ROS2.

## Chạy

Luôn chạy từ gốc repo (`cd /home/ncd/learnspaces/robot`), hai bước:

```bash
# Stage 1 - doc STEP, do kich thuoc, chieu hinh -> JSON   (can FreeCAD)
KIT_MAIN=1 freecad.cmd cad/kit/doc_kit.py

# Stage 2 - JSON -> PNG + bang do dac                     (chi can Pillow)
canhtay/venv/bin/python cad/kit/ve_ban_ve.py

# Test stage 2
canhtay/venv/bin/python -m pytest cad/kit/test_ve_ban_ve.py -q
```

Kết quả: `canhtay/ban_ve_kit/<tên chi tiết>.png` (16 file) + `canhtay/ban_ve_kit/BANG_DO_DAC.md`.

## Vì sao tách 2 stage

FreeCAD bản snap không có Pillow, còn Python hệ thống không có FreeCAD. Stage 1 chỉ trích số ra
JSON, stage 2 vẽ ảnh — nhờ vậy phần vẽ **test được bằng pytest thường**, không phải bật FreeCAD.

## Hai cái bẫy đã xử lý

1. **Chi tiết trong STEP nằm ở tư thế lắp ráp**, nên `BoundBox` toàn cục KHÔNG phải kích thước
   thật (cùng một cái horn cho ra 3 bbox khác nhau: 15.43×19.30×21.27 / 21.24×21.09×8.30 / …).
   `ve_goc_toa_do()` đưa mỗi chi tiết về hệ trục riêng và **căn trục**: z = pháp tuyến mặt phẳng
   lớn nhất, x = cạnh thẳng dài nhất trên mặt đó. Không căn thì 3 hình chiếu vỡ vụn.
2. **Cụm servo** là `App::Part` gom 9 solid, `Placement` của nó là identity nên reset không có
   tác dụng — phải gỡ theo hệ trục của chi tiết con. Sau khi căn: 57.88 × 20.00 × 44.75.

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

## ⚠️ File STEP KHÔNG chứa cánh tay hoàn chỉnh (đã kiểm chứng)

File có giữ vị trí lắp ráp của cả 47 solid, nhưng **chúng không nối thành một cánh tay liền**.
Nhóm 47 solid theo khoảng cách (coi là dính nhau nếu cách < 1.5 mm) cho ra **5 cụm rời rạc**:

| Cụm | Số solid | Bao (mm) |
|---|---|---|
| 1 | 35 | 194 × 52 × 114 |
| 2 | 5 | 107 × 77 × 46 |
| 3 | 4 | 108 × 102 × 79 |
| 4 | 2 | 82 × 29 × 90 |
| 5 | 1 | 21 × 4 × 21 (một cái horn lẻ) |

Cộng thêm: đếm được **8 horn nhưng chỉ 2 cụm servo** (tay 6 DOF phải có 6 servo).

**Không thể tự ghép lại thành cánh tay hoàn chỉnh** từ file này: định dạng STEP chỉ lưu *vị trí*
chứ không lưu *ràng buộc lắp ráp* (mặt nào áp mặt nào, lỗ nào trùng lỗ nào), nên không có thông
tin để suy ra cách ghép các cụm còn thiếu.

**Cánh tay hoàn chỉnh nằm ở `cad/khung_robot/`** — mô hình tham số dựng từ số đo thực tế, đủ 6
khớp, xoay được. Dùng file STEP này **chỉ để đối chiếu kích thước từng món**, và **đừng** dùng nó
suy khoảng cách giữa các khớp — số đó đã đo thật (`DAI_DOT_23 = 104`, `DAI_DOT_34 = 98`).

## Ốc vít

Trong file gần như **không có ốc vít**. Chỉ 6 con ốc tí hon (2.00 × 2.66 × 5.22 mm, thể tích
8.8 mm³) nằm bên trong 2 cụm servo — là ốc bắt horn vào trục. Không có bu-lông/đai ốc nào để nối
các bracket. Mô hình `cad/khung_robot/` có sẵn chi tiết `oc()` nếu cần vẽ ốc.

## Thêm chi tiết mới / đổi file STEP

Sửa hằng `FILE_STEP` trong `doc_kit.py` rồi chạy lại cả 2 stage. Script gom chi tiết trùng tên
bằng `ten_goc()` (bỏ hậu tố `-1`, `-003`, `<2>`), nên mỗi loại chỉ vẽ 1 lần kèm số lượng dùng.

## Lap lai canh tay tu chi tiet that (`lap_kit.py`) — ĐANG DỞ

```bash
KIT_MAIN=1 freecad.cmd cad/kit/lap_kit.py   # -> cad/kit_canhtay.FCStd
freecad cad/kit_canhtay.FCStd               # mở xem
KIT_MAIN=1 freecad.cmd cad/kit/xem_lap.py   # -> JSON để vẽ ảnh kiểm tra
```

**Kiểm chứng bằng số** (`kiem_lap.py`, rẻ hơn nhìn ảnh ~15 lần):

```
LECH TRUNG BINH: 0.7 mm tren 12 chi tiet
servo_1..6  0.0 mm   horn_1 1.8   horn_2/3/4 0.0   horn_5 1.8   de_kim 4.9
```

Cây khớp DH khớp chính xác số đo thực tế — `link_1 (0,0,45.5)`, `link_4 (21,0,61)`,
`link_5 (21,−104,61)`, `link_6 (21,−202,61)`, `link_9 (21,−202,37)`. Có Spreadsheet `goc_khop`
nên **xoay khớp được**. 26 chi tiết thật của kit đều đặt vào.

**Bù chi tiết kit không có** (`bu_tu_chuan`): file STEP thiếu HẲN ốc vít (nằm trong "24 dependent
files not found" của GrabCAD) và thiếu các chữ U bắc cầu giữa các khớp → không bù thì cánh tay rời
từng khúc (đo được: 8 cụm rời rạc). Nay copy 56 chi tiết từ mô hình chuẩn sang, **tô màu CAM/BẠC**
để nhìn phát biết món nào là hàng kit (đen/tím), món nào là đồ vá vào.

Kết quả: **77 chi tiết, 37 ốc vít + chốt, cụm chính dính liền 62 món** (trước khi bù: 9).

**Đã tắt 5 chi tiết kit** (`bracket_1/2/3`, `ong_noi`, `flange`) — đặt bằng datum đoán, không đối
chiếu được với mô hình chuẩn nên trôi lơ lửng. Code vẫn còn, đang comment trong `lap_kit.py`.

**Còn rời:** 15 chi tiết của cơ cấu ngón kìm (`ngon_*`, `theo_*`, `chot_*`). Tâm đặt đúng 0.0 mm so
với mô hình chuẩn, nhưng hình học kit (`5. holder`, `6. link1`) khác hình đơn giản hoá bên chuẩn nên
khớp bản lề không chạm chốt. Cần chỉnh tay hoặc lấy STEP export đầy đủ.

### Hai cái bẫy đã gỡ (ghi lại kẻo quên)

1. **`GeomCylinder.Center` KHÔNG phải tâm lỗ** — nó là điểm gốc tham số của mặt trụ, nằm tuỳ ý
   trên trục. Bằng chứng: horn dày 3.5 mm (z = 0..3.5) báo tâm lỗ Ø6 ở z = −6.70, tức ngoài cả
   chi tiết. Phải chiếu `Face.CenterOfMass` lên đường trục mới ra điểm giữa lỗ.
2. **Đặt theo 1 lỗ còn thừa 1 bậc tự do** (xoay quanh chính trục đó) → chi tiết quay lung tung.
   Khoá bằng lỗ thứ hai: servo dùng lỗ Ø15.84 ở đầu đối diện lỗ trục Ø13.5 để biết thân nằm bên nào.
3. **Dò tay từng số là ngõ cụt** — sửa được servo_2 thì servo_3/4 tệ đi (15.8 → 31.5 mm vì đoán sai
   dấu). Cách đúng: `dat_nhu_chuan()` lấy thẳng hướng quay + tâm bbox của chi tiết tương ứng trong
   `cad/khung_robot/` (đã hiệu chỉnh theo robot thật). Sai số tụt 12.8 → 0.7 mm ngay.
4. **`dat_nhu_chuan` trả toạ độ TOÀN CỤC** nhưng chi tiết bỏ vào container link → FreeCAD nhân
   thêm Placement của container, biến đổi HAI LẦN (lệch tới 321 mm). Phải truyền `cha=` để gỡ
   `cha.getGlobalPlacement().inverse()` ra trước.

## Chụp ảnh bằng GUI (`chup_gui.py`)

```bash
cd /home/ncd/learnspaces/robot
KIT_MAIN=1 DISPLAY=:1 freecad cad/kit/chup_gui.py   # ~18 giay
```
→ `canhtay/ban_ve_kit/gui_iso.png` + `gui_truoc/tren/phai.png`

Cần GUI thật (không phải `freecad.cmd`) vì `saveImage` đòi có 3D view.

**Ba cái bẫy của GUI đã gỡ:**

1. **Hộp thoại "Save changes before closing?"** — script cũ `saveAs()` TRƯỚC rồi mới đặt màu và
   bật hiển thị, nên tài liệu bị đánh dấu đã sửa → lúc thoát FreeCAD hỏi, và **treo luôn ở modal**
   (người dùng thấy hộp thoại lạ nhảy ra). Nay `doc.save()` lại SAU khi đã có ViewObject.
2. **`Gui.getMainWindow().close()` không kết thúc tiến trình** — đo được: treo tới hết timeout,
   `exit=124`, phải `kill`. Nay đã `save()` rồi nên `os._exit(0)` thẳng là an toàn. 400s → 18s.
3. **Lưu sau khi có ViewObject còn chữa luôn lỗi "mở lên trắng màn hình"**: file lưu từ
   `freecad.cmd` không có `GuiDocument.xml`. Kiểm chứng: `kit_canhtay.FCStd` nay có 222
   ViewProvider, còn `khung_robot.FCStd` (dựng bằng `freecad.cmd`) thì không có file đó.
