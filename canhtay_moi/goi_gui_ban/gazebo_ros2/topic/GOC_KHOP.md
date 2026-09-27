# Góc khớp — dáng base và giới hạn min/max

Không cung cấp chiều dài từng khâu — tự đo từ file STEP (`freecad/canhtay_tu_the_base.step`).
File này chỉ cung cấp góc.

## Gốc toạ độ (`base_link`) — nơi mọi toạ độ điểm cuối tính từ đó

**Tâm mặt đế, tâm lỗ tròn nằm giữa, ngay trên trục khớp 1** — đây là gốc
Trục Z của gốc này **thẳng đứng lên trên** 
## Dáng base (q = 0)

Toàn bộ 6 khớp = **0°** ở đúng tư thế lưu trong file STEP/FreeCAD đã gửi. Tư thế
đó chính là mốc góc 0 — không lệch đi đâu cả.

| Khớp | joint_1 | joint_2 | joint_3 | joint_4 | joint_5 | joint_6 |
|---|---|---|---|---|---|---|
| Góc base | 0° | 0° | 0° | 0° | 0° | 0° |

## Trục Z từng khớp (hướng xoay, chiều dương theo quy tắc bàn tay phải)

- **joint_1**: chỉ **lên trên**
- **joint_2, joint_3, joint_4**: đứng đối diện cánh tay (đầu kìm chĩa về phía mình) thì trục chỉ sang **phải**
- **joint_5**: chỉ **về phía trước**, hướng ra đầu kìm
- **joint_6**: gần như dọc theo **thân kìm**, hướng từ cổ tay ra đầu ngón kìm

## Giới hạn min/max (đo thật trên robot, tính theo đúng trục Z ở trên)

| Khớp | Min | Max |
|---|---|---|
| joint_1 | -69.0° | 101.4° |
| joint_2 | -21.1° | 130.0° |
| joint_3 | -178.9° | 1.0° |
| joint_4 | -53.1° | 114.2° |
| joint_5 | -180.0° | 180.0° (xoay tự do) |
| joint_6 | -180.0° | 180.0° (xoay tự do) |

`joint_5`, `joint_6` luôn gửi `0.0` (cánh tay thật không dùng 2 khớp này — vẫn phải nêu
tên chúng trong mỗi lệnh, xem `TOPIC_DIEU_KHIEN.md`), nhưng giới hạn cơ khí thật của chúng
vẫn là xoay tự do 360°, không phải 0°.
