# Góc khớp — dáng base và giới hạn min/max (CT3_Robot_2)

File này không cung cấp chiều dài khâu: bạn tự đo từ `cad/CT3_Robot_2.STEP`. Ở đây chỉ có gốc toạ độ, góc và hướng trục.

## Gốc toạ độ (`base_link`)

Gốc (0, 0, 0) của file STEP: tâm lỗ tròn nhỏ (Ø10) xuyên tấm đế ở **đầu đế phía mũi nhọn**, tại **mặt dưới** tấm đế (z = 0). Trục Z thẳng đứng lên trên; trục X dọc theo đế, hướng về phía mũi nhọn ở dáng base.

Mọi toạ độ đọc trên topic (`/tcp_pose`, `/tf`) đều **cùng hệ trục với file STEP**: đo trong STEP là so thẳng được.

## Dáng base (q = 0)

Mọi khớp = 0 đúng ở dáng lưu trong file STEP: khâu 1 nằm ngang trên đế, cột (khâu 2) thẳng đứng, khâu 3 (thanh cong) và khâu 4 (mũi nhọn) vươn ngang về phía +X.

## Trục quay từng khớp (chiều dương theo quy tắc bàn tay phải)

**Chỗ đứng để nhìn:** ở dáng base, đứng ở phía **mũi nhọn**, nhìn ngược về cột:

- **joint_1**: chỉ lên trên, đi qua chốt nối đế với khâu 1 (đầu đế phía xa bạn). Góc dương = nhìn từ trên xuống thấy tay quay ngược chiều kim đồng hồ.
- **joint_2**: chỉ lên trên, dọc cột đứng (khâu 2). Góc dương: như joint_1.
- **joint_3, joint_4**: nằm ngang, chỉ sang **tay trái** của bạn. Góc dương = phần tay phía sau khớp đó **nâng lên** (mũi nhọn đi lên).

## Giới hạn min/max

| Khớp | Min | Max |
|---|---|---|
| joint_1 | -90.0° | 90.0° |
| joint_2 | -90.0° | 90.0° |
| joint_3 | -90.0° | 90.0° |
| joint_4 | -90.0° | 90.0° |

- Mọi khớp: base = 0°, cho xoay **±90°**. Lệnh vượt thì khớp dừng đúng giới hạn (xem `gazebo_ros2/TOPIC_DIEU_KHIEN.md`).
- Điểm cuối (`/tcp_pose`): đỉnh mũi nhọn của khâu cuối. Ở dáng base nằm tại `(258.313, -16.000, 251.121)` mm trong hệ trục file STEP.
