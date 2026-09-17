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

## ⚠️ File STEP này có vẻ KHÔNG đủ cả cánh tay

Đếm được trong file: **8 cái horn** nhưng chỉ **2 cụm servo**. Cánh tay 6 DOF phải có 6 servo.
Nên nhiều khả năng bản export từ Onshape mới ra một phần, hoặc file gốc chỉ là cụm con.
Không ảnh hưởng việc đo kích thước **từng món** (mỗi loại chỉ cần 1 mẫu là đủ), nhưng **đừng**
dùng file này để suy ra khoảng cách giữa các khớp — số đó đã đo thực tế và nằm trong
`thong_so.py` (`DAI_DOT_23 = 104`, `DAI_DOT_34 = 98`).

## Thêm chi tiết mới / đổi file STEP

Sửa hằng `FILE_STEP` trong `doc_kit.py` rồi chạy lại cả 2 stage. Script gom chi tiết trùng tên
bằng `ten_goc()` (bỏ hậu tố `-1`, `-003`, `<2>`), nên mỗi loại chỉ vẽ 1 lần kèm số lượng dùng.
