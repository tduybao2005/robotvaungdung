# Góc khớp — dáng base và giới hạn min/max ({{TEN}})

File này không cung cấp chiều dài khâu: bạn tự đo từ `cad/{{STEP}}`. Ở đây chỉ có gốc toạ độ, góc và hướng trục.

## Gốc toạ độ (`base_link`)

{{GOC_TOA_DO}}

Mọi toạ độ đọc trên topic (`/tcp_pose`, `/tf`) đều **cùng hệ trục với file STEP**: đo trong STEP là so thẳng được.

## Dáng base (q = 0)

{{DANG_BASE}}

## Trục quay từng khớp (chiều dương theo quy tắc bàn tay phải)

{{HUONG_TRUC}}

## Giới hạn min/max

| Khớp | Min | Max |
|---|---|---|
{{BANG_GIOI_HAN}}

- Mọi khớp: base = 0°, cho xoay **±90°**. Lệnh vượt thì khớp dừng đúng giới hạn (xem `gazebo_ros2/TOPIC_DIEU_KHIEN.md`).
- Điểm cuối (`/tcp_pose`): {{TCP_LA}}. Ở dáng base nằm tại `{{TCP_MM}}` mm trong hệ trục file STEP.
