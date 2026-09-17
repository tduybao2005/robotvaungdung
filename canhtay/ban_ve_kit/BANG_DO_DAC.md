# Bảng đo đạc thực tế — kit 6 DOF

Sinh tự động từ `canhtay/2. 6 DOF ARM ASSEMBLY.step`. Mỗi chi tiết có 1 ảnh cùng tên trong
thư mục này. Bạn cầm thước kẹp đo món thật rồi điền vào cột **Đo thực tế**.

Cột "Kit" là số lấy từ file STEP — chưa chắc đúng với robot của bạn, đó là việc cần kiểm.

| # | Chi tiết | SL | Kit: Dài × Rộng × Dày (mm) | Lỗ Ø (mm) | Đo thực tế | Khớp? |
|---|---|---|---|---|---|---|
| 1 | `0. TOAN BO CANH TAY (cum lap rap)` | 1 | 297.79 × 260.60 × 147.07 | — |  |  |
| 2 | `1` | 1 | 50.00 × 12.00 × 12.00 | Ø12 |  |  |
| 3 | `1. Disk` | 1 | 21.00 × 21.00 × 3.50 | Ø21, Ø6, Ø3 |  |  |
| 4 | `1. Disk 1 (edited)` | 7 | 21.00 × 21.00 × 3.50 | Ø21, Ø6, Ø3 |  |  |
| 5 | `1. cylinder` | 2 | 10.00 × 4.00 × 4.00 | Ø4, Ø3 |  |  |
| 6 | `2. Base` | 2 | 90.00 × 41.00 × 29.00 | Ø8, Ø4, Ø3, Ø1.2 |  |  |
| 7 | `3. Angle bracket` | 2 | 37.00 × 28.00 × 25.00 | Ø25.02, Ø8, Ø3.67, Ø3 |  |  |
| 8 | `3. gear_link` | 1 | 49.94 × 26.81 × 2.00 | Ø25, Ø9.01, Ø6, Ø3 |  |  |
| 9 | `4. gear link smal hole` | 1 | 49.94 × 26.81 × 2.00 | Ø25, Ø9.01, Ø3, Ø1.16 |  |  |
| 10 | `5. holder` | 2 | 61.39 × 19.99 × 3.00 | Ø53.79, Ø15.57, Ø12, Ø10 |  |  |
| 11 | `5. mid link servo bracket` | 2 | 65.00 × 57.00 × 25.00 | Ø25, Ø8, Ø2 |  |  |
| 12 | `6. link1` | 2 | 37.46 × 4.00 × 2.00 | Ø4, Ø2 |  |  |
| 13 | `7. top link servo bracket` | 1 | 65.00 × 57.00 × 25.00 | Ø25, Ø8, Ø3, Ø2 |  |  |
| 14 | `8. gear link holder` | 3 | 4.00 × 4.00 × 4.00 | Ø4, Ø2 |  |  |
| 15 | `9. gripper_new_base 2` | 1 | 70.00 × 48.00 × 12.00 | Ø16, Ø8, Ø4.2, Ø4 |  |  |
| 16 | `Flange 2` | 1 | 20.00 × 19.00 × 9.50 | Ø20, Ø19, Ø10, Ø6 |  |  |
| 17 | `Servo 3` | 2 | 57.88 × 44.75 × 20.00 | Ø19, Ø15.84, Ø13.5, Ø10 |  |  |

## Cách đo cho khớp với số trong bảng

- Cột "Kit" là **kích thước bao nhỏ nhất** (oriented bounding box) — tức chiều dài/rộng/dày
  thật của món đó, không phụ thuộc nó nằm nghiêng thế nào trong bộ lắp ráp.
- Đo bằng thước kẹp, lấy tới 0.1 mm. Đo 2–3 lần ở vị trí khác nhau rồi lấy số hay lặp lại nhất.
- Lỗ tròn: đo bằng hàm trong của thước kẹp, hoặc lùa mũi khoan vào thử.
- Cột "Khớp?" ghi `OK` nếu lệch dưới 0.5 mm, ghi số lệch nếu khác.

## Xong rồi thì làm gì

Nhắn cho Claude bảng này đã điền. Những số lệch sẽ được sửa vào
`cad/khung_robot/thong_so.py` và `ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro`
(xem `docs/HUONG_DAN_XEM_VA_SUA_KICH_THUOC.md`).
