# Điều khiển robot thật (PCA9685 qua CP2112)

| | |
|---|---|
| `bang_xung.py` | bảng dò xung servo trực tiếp — kéo thanh trượt là servo chạy ngay |
| `pca9685.py` | driver PCA9685 qua cầu USB–I2C CP2112 |
| `xung_base.json` | **sinh ra khi bạn bấm "LƯU MỐC HIỆN TẠI LÀM BASE"** |

```bash
cd /home/ncd/learnspaces/robot
canhtay/venv/bin/python canhtay_moi/robot_that/bang_xung.py
canhtay/venv/bin/python -m pytest canhtay_moi/robot_that -q
```

## Vì sao file này quan trọng với ROS2

`xung_base.json` là **cầu nối giữa mô phỏng và robot thật**: nó cho biết mỗi khớp ở góc 0
ứng với độ rộng xung bao nhiêu. Gói `canhtay_kit` đọc chính file này
(`canhtay_kit/xung.py`) để bảng chỉnh khớp hiện xung tương ứng với góc đang đặt.

Khớp nào chưa dò thì bảng hiện `chua do` thay vì đoán — đoán sai là servo đâm cơ khí.

## Nút `+/-` luôn ra số tròn

Bốn nút `-10 -1 +1 +10` **chốt về lưới của bước nhỏ trước khi cộng**, nên bấm nút bao giờ
cũng ra số tròn: đơn vị **Độ** → số nguyên độ, **Xung** → số nguyên µs, **Radian** → bội
của 0.01. Đang ở góc lẻ (vừa gõ thẳng một giá trị xung) thì nút kéo về lưới luôn — ví dụ
đang `-10.016` bấm `+10` ra đúng `0`, không phải `-0.016`.

Ô **độ** và **radian** cắt đuôi `.00` thừa (`-10` chứ không phải `-10.00`) nhưng **không
làm tròn**: gõ thẳng xung `2124` thì ô độ vẫn hiện `-10.02`, vì đó là số lẻ **thật**.

Còn `-0` thì bị bỏ dấu: đó là dấu âm của một số **bằng không** sau khi làm tròn, gặp
thật ở khớp 1 tại base — `(1690 − 1690) / −11.7331 = −0.0` vì `us_moi_do` âm.

Bảng Gazebo (`canhtay_kit/bang_khop.py`) làm y hệt, để đặt cùng một số lên hai bên là so
sánh được ngay. Hai hàm `chot_luoi()` và `so_gon()` **có bản sao ở cả hai file** — sửa bên
này phải sửa luôn bên kia.

### Cái bẫy đã gỡ

Trước 20/09/2026 bấm `-10` từ base khớp 2 lại ra **`-10.02`** độ. Hai lỗi chồng lên nhau:

1. `-10°` = `2124.193 µs`, mà thanh trượt chỉ có độ phân giải **1 µs**
2. Tk **hoãn** lệnh `command` của `Scale` sang vòng idle, nên cờ `_dang_dat` trong
   `_ve_lai()` không chặn kịp — lúc `keo()` chạy thì khối `finally` đã trả cờ về `False`
   từ lâu, và nó ghi đè `self.xung` thành `2124.0`, **mất phần `.193`**

Giờ `keo()` nhận ra "tiếng vang" của chính mình bằng cách so với số đã `set`, nên phần lẻ
µs được giữ nguyên. Số lẻ đó vô hại với phần cứng: PCA9685 @ 50 Hz có 1 đếm = **4.88 µs**
(≈ 0.4° khớp 2), cả `2124.193` lẫn `2124.000` đều ra cùng đếm 435. Ghim bằng
`test_bang_xung.py`.
