# Host 2 cánh tay CT3: chỉ cần 2 lệnh

**Yêu cầu:**
- Ubuntu 24.04 + ROS 2 Jazzy. Máy mới tinh cũng được, lần đầu tự cài. Kiểm bằng `echo $ROS_DISTRO; lsb_release -ds`: máy đã cài thì in `jazzy` và `Ubuntu 24.04…`.
- Máy thầy và máy sinh viên **cùng một mạng LAN / Wi-Fi**.
- Máy Ubuntu 22.04 / ROS 2 Humble **không chạy trực tiếp được**, vì Humble dùng Gazebo Fortress khác đời. `host.sh` báo rõ rồi dừng, không cài gì. Khi đó báo lại người gửi gói.

## Bước 0: mở 2 terminal trong thư mục này

1. Giải nén `goi_gui_thay.zip` (hoặc tải cả thư mục `goi_gui_thay`) vào đâu cũng được, kể cả `~/Tải về`.
2. Chuột phải thư mục `goi_gui_thay`, chọn **Open in Terminal**. Làm 2 lần để có 2 terminal.

## Bước 1: chạy 2 lệnh

Terminal 1 (CT3_Robot_1, ID 3):

```bash
bash host.sh 1
```

Terminal 2 (CT3_Robot_2, ID 4):

```bash
bash host.sh 2
```

Không ghi gì thêm thì **có cửa sổ Gazebo** (giống `headless:=false`). Muốn chọn rõ:

| | Terminal 1 | Terminal 2 |
|---|---|---|
| Có cửa sổ Gazebo (GUI) | `bash host.sh 1 headless:=false` | `bash host.sh 2 headless:=false` |
| Không cửa sổ (headless, nhẹ máy) | `bash host.sh 1 headless:=true` | `bash host.sh 2 headless:=true` |

## Lần đầu

- Máy chưa có ROS 2 Jazzy thì `host.sh` **tự cài**. Nó hỏi mật khẩu `sudo` ở **một** terminal, terminal kia tự đợi. Phải tải vài GB, mất khoảng 15–40 phút tuỳ mạng.
- Cài xong thì tự build 2 gói (1–2 phút), rồi mở Gazebo.
- Các lần sau chạy ngay, khoảng 15 giây.

## Khi nào đã sẵn sàng

- Terminal in dòng `Configured and activated arm_controller`.
- Khung ở đầu terminal ghi tên robot, `ROS_DOMAIN_ID`, chế độ (GUI hoặc headless), IP máy thầy và file zip cần gửi.

## Gửi sinh viên

| Robot | File gửi | Sinh viên gõ |
|---|---|---|
| CT3_Robot_1 | `gui_sinh_vien/ct3_robot_1.zip` | `export ROS_DOMAIN_ID=3` |
| CT3_Robot_2 | `gui_sinh_vien/ct3_robot_2.zip` | `export ROS_DOMAIN_ID=4` |

## Tắt

Bấm Ctrl+C trong từng terminal.

## Gặp lỗi

- Sinh viên không thấy topic: xem `KET_NOI_MANG.md`.
- Muốn cài tay: xem `CAI_DAT.md`.
