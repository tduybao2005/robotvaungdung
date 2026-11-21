# Góc khớp — dáng base và giới hạn min/max (CT3_Robot_1)

File này không cung cấp chiều dài khâu: bạn tự đo từ `cad/CT3_Robot_1.STEP`. Ở đây chỉ có gốc toạ độ, góc và hướng trục.

## Gốc toạ độ (`base_link`)

Gốc (0, 0, 0) của file STEP: ở **mặt dưới** tấm đế (mặt đặt xuống sàn, z = 0), gần như ngay dưới trục khớp 1 (đúng như trong file STEP). Trục Z thẳng đứng lên trên.

Mọi toạ độ đọc trên topic (`/tcp_pose`, `/tf`) đều **cùng hệ trục với file STEP**: đo trong STEP là so thẳng được.

## Dáng base (q = 0)

Mọi khớp = 0 đúng ở dáng lưu trong file STEP: tay trên và cẳng tay **thẳng đứng**, kìm chĩa lên.

## Trục quay từng khớp (chiều dương theo quy tắc bàn tay phải)

**Chỗ đứng để nhìn:** ở dáng base, **servo kìm** (hộp đen nằm ngang ngay dưới hai ngón kìm ở đỉnh tay) chìa hẳn ra một phía của cột cánh tay. Đứng ở phía servo kìm, nhìn thẳng vào cột:

- **joint_1**: chỉ lên trên. Góc dương = nhìn từ trên xuống thấy tay quay ngược chiều kim đồng hồ.
- **joint_2, joint_3, joint_4**: nằm ngang, chỉ sang **tay phải** của bạn. Góc dương = phần tay phía trên khớp đó **ngả về phía bạn** (về phía servo kìm).
- **joint_5**: dọc cẳng tay, chỉ lên trên (hướng ra đầu kìm). Góc dương = nhìn từ trên xuống thấy kìm quay ngược chiều kim đồng hồ.
- **joint_6** (trục servo kìm): nằm ngang, chỉ **ra xa bạn** (từ servo kìm vào phía cột). Góc dương = nhìn từ chỗ bạn đứng thấy cụm kìm (đĩa servo, bánh răng, hai ngón) quay cùng chiều kim đồng hồ.
- **joint_5, joint_6: khoá cố định tại 0° (luôn gửi 0.0)**, giống cánh tay của nhóm. Lệnh vẫn phải có đủ 6 tên; gửi khác 0 thì khớp vẫn quay.

## Giới hạn min/max

| Khớp | Min | Max |
|---|---|---|
| joint_1 | -90.0° | 90.0° |
| joint_2 | -90.0° | 90.0° |
| joint_3 | -90.0° | 90.0° |
| joint_4 | -90.0° | 90.0° |
| joint_5 | -90.0° | 90.0° |
| joint_6 | -90.0° | 90.0° |

- Mọi khớp: base = 0°, cho xoay **±90°**. Lệnh vượt thì khớp dừng đúng giới hạn (xem `gazebo_ros2/TOPIC_DIEU_KHIEN.md`).
- Điểm cuối (`/tcp_pose`): điểm giữa đoạn hai ngón kìm chạm nhau. Ở dáng base nằm tại `(33.733, 18.011, 428.544)` mm trong hệ trục file STEP.
