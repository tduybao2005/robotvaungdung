# Góc khớp — dáng base và giới hạn min/max

Không cung cấp chiều dài khâu — tự đo từ `freecad/canhtay_nhom7_h.step`. File này chỉ cung cấp góc.

## Gốc toạ độ (`base_link`)

Tâm đế (lỗ tròn ở giữa), ngay trên trục khớp 1, nằm ở **mặt dưới** tấm đế (mặt đặt xuống bàn,
z = 0). Trục Z thẳng đứng lên trên. Mọi toạ độ điểm cuối tính từ đây.

## Dáng base (q = 0)

Cả 6 khớp = 0° đúng ở tư thế lưu trong file FreeCAD/STEP đã gửi: tay trên và cẳng tay
**thẳng đứng**, kìm chĩa lên.

## Trục Z từng khớp (chiều dương theo quy tắc bàn tay phải)

**Chỗ đứng để nhìn:** ở tư thế base, **motor 6** (servo kìm, hộp đen nằm ngang ngay dưới hai
ngón kìm ở đỉnh tay) chìa hẳn ra **một phía** của cột cánh tay; tấm đế thì chìa ra phía ngược
lại. Đứng ở **phía motor 6**, nhìn thẳng vào cột cánh tay:

- **joint_1**: chỉ lên trên. Góc dương = nhìn từ trên xuống thấy tay quay ngược chiều kim đồng hồ.
- **joint_2, joint_3, joint_4**: nằm ngang, chỉ sang **tay phải** của bạn. Góc dương = phần tay
  phía trên khớp đó **ngả về phía bạn** (về phía motor 6).
- **joint_5**: dọc cẳng tay, chỉ **lên trên**, hướng ra đầu kìm. Góc dương = nhìn từ trên xuống
  thấy kìm quay ngược chiều kim đồng hồ.
- **joint_6**: nằm ngang, dọc theo thân motor 6, chỉ **từ phía bạn vào cột cánh tay** (ra xa
  bạn) — trục servo kìm.

## Giới hạn min/max

| Khớp | Min | Max |
|---|---|---|
| joint_1 | -90.0° | 90.0° |
| joint_2 | -90.0° | 90.0° |
| joint_3 | -90.0° | 90.0° |
| joint_4 | -90.0° | 90.0° |
| joint_5 | -90.0° | 90.0° |
| joint_6 | -90.0° | 90.0° |

- Mọi khớp: base = 0°, cho xoay **±90°** (giới hạn trong mô phỏng).
- joint_5, joint_6: khoá cố định tại 0° (luôn gửi 0.0).
- Ghi chú (chỉ trên mô hình CAD, quét va chạm bước 10°): joint_2 tự do −100°…+90°, joint_3 −120°…+120°,
  **joint_4 chỉ −60°…+10°** (`tam_hinh_hoc_do` = `{'2': [-100, 90], '3': [-120, 120], '4': [-60, 10]}`).
  joint_4 hẹp vì holder motor 5 đâm càng chữ U quá tầm đó; Gazebo không kiểm va chạm giữa các
  khâu nên trong mô phỏng vẫn quay đủ ±90°.
