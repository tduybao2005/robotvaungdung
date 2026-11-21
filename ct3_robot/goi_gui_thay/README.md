# CT3 — host 2 cánh tay trên Gazebo cho sinh viên (gói gửi thầy)

> **Chỉ cần 2 lệnh ở 2 terminal:** xem `HOST_2_TERMINAL.md`.

Chạy trên **Ubuntu 24.04**. Giải nén ở đâu cũng được, kể cả thư mục có dấu cách hoặc tiếng Việt như `~/Tải về`.

| Robot | Thiết kế | Khớp | `ROS_DOMAIN_ID` | Gửi sinh viên |
|---|---|---|---|---|
| CT3_Robot_1 | `CT3_Robot_1.STEP`: cánh tay servo, kìm ở khâu cuối | 6 (`joint_1`…`joint_6`, khớp 5/6 luôn gửi 0.0) | **3** | `gui_sinh_vien/ct3_robot_1.zip` |
| CT3_Robot_2 | `CT3_Robot_2.STEP`: cánh tay 4 khâu, mũi nhọn ở khâu cuối | 4 (`joint_1`…`joint_4`) | **4** | `gui_sinh_vien/ct3_robot_2.zip` |

## 1. Cài đặt (không bắt buộc làm trước)

`bash host.sh 1` / `bash host.sh 2` tự cài nếu máy thiếu ROS 2 Jazzy: hỏi mật khẩu `sudo` ở một terminal, terminal kia tự đợi. Muốn cài trước thì chạy:

```bash
cd <thư mục này>
bash cai_dat.sh
```

Lệnh này cài ROS 2 Jazzy + Gazebo Harmonic + các gói điều khiển (có hỏi mật khẩu `sudo`), rồi build 2 gói. Lâu nhất là bước tải `ros-jazzy-desktop` (vài GB). Muốn cài tay từng bước thì xem `CAI_DAT.md`.

## 2. Mỗi buổi: mở 2 terminal

Máy thầy và máy sinh viên phải **cùng một mạng** (cùng router, Wi-Fi hoặc dây LAN).

```bash
# Terminal 1 — CT3_Robot_1
cd <thư mục này> && bash host.sh 1
```

```bash
# Terminal 2 — CT3_Robot_2
cd <thư mục này> && bash host.sh 2
```

- Lần đầu `host.sh` tự build (1–2 phút). Mở 2 terminal cùng lúc vẫn chỉ build một lần.
- Mỗi terminal mở một cửa sổ Gazebo. Đợi ~15 giây tới khi terminal in `Configured and activated arm_controller` rồi báo sinh viên vào.
- Không ghi gì thêm thì **có cửa sổ Gazebo** (mặc định `headless:=false`). Chọn rõ bằng `true`/`false`:
  - Có cửa sổ Gazebo (GUI): `bash host.sh 1 headless:=false` / `bash host.sh 2 headless:=false`
  - Không cửa sổ (headless, nhẹ máy): `bash host.sh 1 headless:=true` / `bash host.sh 2 headless:=true`
- Tắt: bấm Ctrl+C trong từng terminal.
- Dòng khung đầu terminal ghi sẵn ID, IP máy thầy và file zip cần gửi.

## 3. Gửi gì cho sinh viên

Gửi đúng file zip của robot (Zalo, Drive, USB…) kèm số ID:

| File | Sinh viên gõ |
|---|---|
| `gui_sinh_vien/ct3_robot_1.zip` | `export ROS_DOMAIN_ID=3` |
| `gui_sinh_vien/ct3_robot_2.zip` | `export ROS_DOMAIN_ID=4` |

Trong zip có: file STEP gốc, tên topic + định dạng gói tin (`.msg`), và các hướng dẫn `.md` (cài đặt, điều khiển, gốc toạ độ / hướng trục / giới hạn, kết quả chạy thật). **Không có** bảng DH, URDF, mesh, code động học hay code publish/subscribe. Sinh viên làm theo `README.md` trong zip: cài ROS 2, `export ROS_DOMAIN_ID=...`, rồi `ros2 topic list`.

## 4. Cánh tay phản ứng thế nào với lệnh của sinh viên

- Mọi khớp ±90°. Góc vượt giới hạn thì khớp đó dừng **đúng** ở giới hạn, các khớp khác vẫn tới đích.
- **Không có sàn hay vật cản**: tay đi tới đúng góc đã kẹp, kể cả khi đầu tay xuống dưới mặt đế (z âm). Gazebo không kiểm va chạm, kể cả giữa các khâu.
- Lệnh có NaN bị bỏ, tay đứng yên.
- Lệnh kế tiếp luôn chạy bình thường và Gazebo không tắt.
- Lệnh phải có **đủ tên mọi khớp**, thiếu tên thì bị từ chối cả lệnh.
- Nhiều sinh viên cùng một ID là cùng điều khiển một cánh tay: lệnh sau đè lệnh trước.
- Toạ độ điểm cuối (`/tcp_pose`) lấy thẳng từ plugin Gazebo, không qua động học.

Chi tiết: `TONG_QUAN.md`.

## 5. Kiểm nhanh trên máy thầy

Xem `command_check_topic.md`. Có lệnh tự kiểm: `ros2 run ct3_robot_1 kiem_gazebo`.

## 6. Sinh viên không thấy topic

Xem `KET_NOI_MANG.md`: kiểm theo thứ tự, gồm Wi-Fi cách ly máy khách, tường lửa và WSL2.

## 7. Đổi ID

```bash
ID_ROBOT_1=13 bash host.sh 1        # rồi báo sinh viên: export ROS_DOMAIN_ID=13
```

## 8. Trong thư mục này

| | |
|---|---|
| `README.md` | file này |
| `TONG_QUAN.md` | ROS 2 / Gazebo đang làm gì, danh sách topic, gói gửi sinh viên |
| `CAI_DAT.md` | cài tay từng bước (thay cho `bash cai_dat.sh`) |
| `KET_NOI_MANG.md` | mạng LAN, ID, xử lý khi sinh viên không thấy topic, Tailscale (tuỳ chọn) |
| `command_check_topic.md` | lệnh kiểm từng topic của 2 robot |
| `cai_dat.sh` / `host.sh` | cài 1 lần / host mỗi buổi |
| `mo_cho_ban.sh` | `host.sh` tự nạp; chỉ có tác dụng khi máy cài Tailscale |
| `ros2_ws/src/` | 2 gói ROS 2 `ct3_robot_1`, `ct3_robot_2` (launch, URDF, mesh, controller, world, node, test) |
| `gui_sinh_vien/` | 2 gói gửi sinh viên (thư mục + zip) |
