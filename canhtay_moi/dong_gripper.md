# Khép kim: dò ngược cơ cấu 4 khâu và chốt tư thế đóng làm mặc định

Ghi lại cách xác định tư thế **hai ngón kim chạm nhau** và vì sao nó trở thành mặc định
cho mesh Gazebo lẫn `DIEM_TCP` trong `dong_hoc.py`.

Code: `script/dong_gripper.py`. Chốt ngày 22/09/2026.

---

## 1. Vì sao đổi

File CAD của nhà sản xuất lưu kim ở tư thế **mở sẵn 18.03mm** (đo bằng
`Shape.distToShape()` giữa hai khối rắn `5. holder-1` và `5. holder-2`). Trước đây `DIEM_TCP`
lấy **trung điểm khe hở** đó.

Sau khi đo thực tế trên robot thật ở nhiều tư thế khớp khác nhau, user xác nhận điểm đầu
kim thật nằm gần **vị trí hai ngón chạm nhau** hơn là trung điểm khe hở. Hai định nghĩa
lệch nhau **2.50mm** (không đổi ở mọi tư thế, vì chỉ là dời một điểm cố định trong hệ
link_6), nên chốt lấy tư thế đóng.

> Ghi chú: comment cũ trong `dong_hoc.py` ghi "hở 24.42mm" — đó là khoảng cách giữa **hai
> đỉnh cụ thể** đo trên mesh STL đã tam giác hóa, không phải khoảng cách ngắn nhất thật
> giữa hai ngón. Số đúng để so với thước là **18.03mm**.

---

## 2. Cơ cấu thật — dò ngược từ CAD

File CAD không có ràng buộc khớp (`Assembly::Joint`), chỉ là các khối rắn rời đặt đúng chỗ.
Nên phải dò cơ cấu bằng cách **tìm các lỗ tròn trùng tâm giữa hai chi tiết** — hai chi tiết
dùng chung một lỗ nghĩa là chúng nối nhau bằng chốt tại đó.

Bảy chi tiết của `link_6`:

| chi tiết | vai trò |
|---|---|
| `1. Disk 1 (edited)-11` | đĩa horn servo 6 — **đứng yên**, định nghĩa trục khớp 6 |
| `3. gear_link-2` | bánh răng dẫn động, quay quanh đúng trục khớp 6 |
| `4. gear link smal hole-2` | bánh răng bị dẫn, quay quanh trục riêng |
| `5. holder-1`, `5. holder-2` | hai ngón kim |
| `6. link1-2`, `6. link1-1` | hai thanh truyền, mỗi thanh có 1 chốt cố định |

**Mọi trục lỗ đều song song với trục khớp 6** → cơ cấu phẳng, giải được bằng hình học 2D.

Ghép cặp lỗ trùng tâm cho ra hai cơ cấu 4 khâu đối xứng gương:

```
ngón 1:  A (trục khớp 6) --gear_link-2--> B --holder-1--> C --link1-2--> D (chốt cố định)
ngón 2:  E (trục bánh bị dẫn) --gear-smal--> F --holder-2--> H --link1-1--> G (chốt cố định)
```

Kiểm đối xứng (mm):

| khâu | ngón 1 | ngón 2 | lệch |
|---|---|---|---|
| crank | 31.0493 | 31.0496 | 0.0003 |
| coupler (thân ngón) | 24.0208 | 24.0208 | 0.0000 |
| rocker (thanh truyền) | 33.4642 | 33.4644 | 0.0003 |

Lệch dưới 0.0003mm → hai bên **giống hệt nhau**, tỉ số bánh răng **1:1**, hai crank quay
**ngược chiều** cùng một góc.

---

## 3. Giải bài toán 4 khâu

Với góc crank cho trước, vị trí chốt coupler là giao của hai đường tròn:

```
B = A + r_crank · (cos φ, sin φ)             (chốt crank, quay quanh A)
|C − D| = r_rocker                            (C nằm trên đường tròn quanh chốt cố định D)
|C − B| = L_coupler                           (thân ngón là khối cứng, dài không đổi)
```

Hai đường tròn cắt nhau tại **2 điểm** → luôn chọn nghiệm gần vị trí cũ, không thì cơ cấu
"lật" sang nhánh lắp ráp kia và ra hình hoàn toàn khác.

Có `B`, `C` mới rồi thì thân ngón đi theo phép dời hình cứng đưa `(B₀, C₀) → (B, C)`.

**Bẫy đã mắc:** ban đầu tôi xoay thân ngón **thuần túy quanh chốt cũ `B₀`** — sai, vì phép
đó giữ nguyên `B₀` tại chỗ, trong khi chốt đó phải **di chuyển theo crank** sang `B`. Phải
dùng phép **vừa xoay vừa tịnh tiến**.

---

## 4. Tìm góc đóng

Không dùng `DIEM_TCP` để đo (điểm đó lấy từ mesh STL, lệch vài mm so với đỉnh thật trên
khối rắn). Thay vào đó quét góc crank và đo trực tiếp `Shape.distToShape()` giữa hai khối
rắn ngón kim:

| góc crank | khe hở |
|---|---|
| 0° | 18.03 mm |
| 10° | 7.63 mm |
| 15° | 2.51 mm |
| **17.5627°** | **0.001 mm** ← chạm khít |
| 20° | 0 (đã đâm xuyên) |
| 24.75° | 0 (đâm xuyên sâu) |

Chia đôi trên [15°, 20°] với tiêu chí "khoảng cách vừa bằng 0" cho ra **17.562681°**. Kiểm
lại tại góc đó: thể tích giao giữa hai ngón = **0 mm³** — chạm nhau, chưa lồng vào nhau.

Góc này được dò khi trục quay còn làm tròn 3 chữ số; sau khi đổi sang đọc trục thẳng từ
hình học, khe hở còn dư **0.001mm (1 micron)** — nhỏ hơn dung sai lưới hóa mesh (0.8mm)
hàng trăm lần, không đáng chỉnh lại.

Điểm chạm (hệ CAD): `(67.088125, 195.601111, 258.995782)` mm
Trừ gốc link_6 `(62.660407, 109.330613, 252.341685)` mm
→ `DIEM_TCP = (4.427718, 86.270498, 6.654097)` mm

---

## 5. Cách gắn vào pipeline

`canhtay.FCStd` gốc **không bị sửa**. Việc khép kim chạy trong bộ nhớ mỗi lần xuất:

```
xuat_ros2.py      -> dong_gripper.dong_kim(doc)  trước khi chia link/xuất mesh
tinh_quan_tinh.py -> dong_gripper.dong_kim(doc)  để quán tính khớp với mesh
tu_the_base.py    -> dong_gripper.dong_kim(doc)  để file xem trong FreeCAD cũng khép
```

Chạy riêng để xuất file xem bằng mắt:
```
KIT_MAIN=1 freecad.cmd canhtay_moi/script/dong_gripper.py
-> canhtay_moi/mo_hinh/canhtay_gripper_dong.FCStd
```

**Ốc vít đi theo:** 10 con ốc ở các chốt được dời cùng chi tiết nó bám vào (dò bằng đúng
cách `chia_link()` gán ốc), không thì mesh có ốc lơ lửng giữa không khí.

**Thứ tự bắt buộc:** khép kim **trước** khi xoay về tư thế base. Về vật lý hai phép này
giao hoán (khép kim là chuyển động nội bộ trong link_6, xoay base là xoay cả khối), nhưng
hàm đọc trục quay từ hình học hiện tại nên gọi đúng thứ tự vẫn an toàn hơn.

---

## 6. Hệ quả

| thứ | đổi gì |
|---|---|
| `meshes/link_6.stl` | hình kim khép lại |
| `meshes/link_5.stl` | 2 con ốc ranh giới đổi chỗ cho nhau giữa link_5/link_6 |
| `urdf/canhtay.urdf.xacro` | **trục khớp không đổi một ký tự nào** — chỉ quán tính link_6 đổi chút |
| `dong_hoc.py` `DIEM_TCP` | `(0.003098, 0.084953, 0.005000)` → `(0.004428, 0.086270, 0.006654)` |
| `dong_hoc.py` `BANG_DH` | **hàng 1–6 giữ nguyên** (trục khớp không đổi), chỉ hàng 7–8 đổi |
| TCP tại base | `(297.11, −18.56, 216.27)` → `(298.72, −19.69, 217.80)` mm |

Chênh TCP là **2.50mm ở mọi tư thế** — vì chỉ dời một điểm cố định trong hệ link_6.

**Không đụng tới bảng DH hàng 1–6**: trục khớp lấy từ lỗ Ø21 trên đĩa horn, mà đĩa horn
đứng yên khi khép kim. Đã xác nhận bằng cách so URDF trước/sau: giống nhau từng ký tự.

---

## 7. Mốc lịch sử giữ nguyên có chủ ý

`test_lat_chieu_khong_lam_xe_dich_vi_tri_ung_voi_moi_xung` ghim các mốc TCP chụp từ mô hình
**trước đợt lật chiều 20/09/2026**, để chứng minh đợt lật đó chỉ đổi quy ước dấu chứ không
động vào hình học. Test này **cố ý dùng `DIEM_TCP` cũ** (`DIEM_TCP_TRUOC_KHI_LAT` trong file
test), không chạy theo `dh.DIEM_TCP` hiện tại — sửa số trong đó là phá đúng thứ nó sinh ra
để bảo vệ.
