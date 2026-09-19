# Thông số motor — đo trên robot thật

> **Phần mềm đọc file này rồi chốt số vào `canhtay_moi/robot_that/xung_base.json`.**
> Sửa số ở đây thì phải tính lại hệ số bên đó (mục `nguon_so` ghi rõ cách tính).
> Cập nhật 19/09/2026, sau khi cánh tay đã được giữ cứng để khớp 1 không vẹo.

## Kết quả đã chốt

| khớp | base (xung) | us mỗi độ (theo góc URDF) | tầm góc URDF | ghi chú |
|---|---|---|---|---|
| 1 | 1690 | −11.4131 | −71.0 … +104.3 | **còn lệch 6°, xem dưới** |
| 2 | 2245 | +12.1699 | −129.0 … +21.0 | bảng đo sạch nhất (sai số 0.1°) |
| 3 | 500 | +10.7778 | 0 … +185.6 | base nằm ngay đáy thang xung |
| 4 | 1135 | +11.7667 | −54.0 … +116.0 | dấu lật vì trục URDF ngược chiều |
| 5 | 1570 | *không cần* | — | **cố định, đã khoá** |
| 6 | 1660 | *không cần* | — | **cố định, đã khoá** |

## Ba chỗ tôi phải diễn giải lại số của bạn

1. **Motor 2, dòng min: bạn ghi `130 độ`, tôi hiểu là `−130 độ`.** Chỉ với dấu âm thì ba
   điểm (675, 2245, 2500) mới thẳng hàng — sai số còn 1 µs. Và nó mới khớp với chính câu
   bạn viết: xuống 675 thì đụng thớt gỗ, tức xung giảm là tay **hạ xuống**, nên góc phải
   âm. Để nguyên dấu dương thì bảng tự mâu thuẫn (cả +130 lẫn −90 đều ra xung nhỏ hơn base).

2. **Motor 4, dòng `max (2500): -77 độ` — tôi bỏ dòng này.** Nó là rác còn sót từ motor 1
   (bốn dòng của motor 4/5/6 trước đây copy y hệt motor 1: `97 / -77 / 610`). Giữ lại thì
   bảng hết đơn điệu: 2265 µs = −90° mà 2500 µs = −77°, tức góc tăng mà xung cũng tăng,
   ngược với phần còn lại. Nếu đây thật sự là số bạn đo thì báo tôi, tôi tính lại.

3. **Motor 2 đã bị sai DẤU trong json cũ** (−12.64, giờ là +12.17). Lần trước tôi tưởng
   1200 µs là tư thế duỗi thẳng ngang (q2 = +90). Thật ra 1200 µs là q2 ≈ −94, tức tay
   chúi xuống trước. Hệ quả của lỗi này: servo thật sẽ chạy **ngược hướng** so với Gazebo.

## Khớp 5 và 6: cố định, đã khoá

Bạn chốt hai khớp này không dùng, nên phần mềm **khoá hẳn** chứ không còn báo "chưa đo
hệ số" nữa — chúng đâu cần hệ số. Trên cả hai bảng, hai hàng đó xám đi, ô nhập và nút
`+/-` vô hiệu, và cột xung hiện thẳng **1570 / 1660** (trước đây hiện "chưa đo").

Ba đường vào đều bị chặn: gõ vào ô, bấm nút, kéo thanh trượt — đều không đổi được.
`bang_xung.py` vẫn phát xung base xuống kênh 4 và 5 để hai servo giữ nguyên vị trí.

Trong URDF chúng **vẫn là `revolute`**, không đổi thành `fixed`. Lý do: khớp 6 chính là
trục đóng/mở kìm — sau này muốn dùng thì chỉ việc bỏ cờ `co_dinh` trong
`xung_base.json`, không phải sinh lại mô hình và sửa lại controller.

Hệ quả: bài toán đối chiếu sim ↔ thật giờ chỉ còn **4 biến** (khớp 1–4), và cả bốn đều
đã có hệ số đo được. Có một test ghim đúng điều này.

## Lưu ý khi đọc số trên hai bảng

Cả `bang_xung.py` (robot thật) lẫn bảng trong Gazebo đều hiển thị **góc URDF** — cùng
một quy ước, nên đặt cùng một số lên hai bên là so sánh được ngay. Với khớp 1, 2, 3 thì
góc URDF trùng luôn quy ước trong sổ tay của bạn.

**Riêng khớp 4 thì ngược dấu với sổ tay.** Trục khớp 4 trong URDF ngược chiều trục khớp
2/3 (tích vô hướng −0.9995), nên chỗ bạn ghi `min 500 = +60 độ` thì bảng sẽ hiện
`−54 độ`. Cùng một tư thế, chỉ khác dấu. Đừng sửa — sửa là Gazebo với robot thật lệch nhau.

## Còn tồn: khớp 1 lệch 6°

Ba số bạn đo cho motor 1 (500↔+97, 2500↔−77, 610↔+90) **rất nhất quán với nhau**
(sai số 1.3°) nhưng chúng suy ra base = **1621.8 µs**, trong khi base đang lưu là
**1690 µs**. Chênh 68 µs = 6.0°.

Tôi giữ 1690 vì đó là tư thế bạn đã lưu và đã nhìn thấy khớp hình dáng trong Gazebo, còn
độ dốc thì lấy từ bảng đo. Nhưng **cánh tay giờ đã được giữ cứng**, nên đo lại motor 1
lúc này sẽ sạch hơn hẳn lần trước (lần trước cánh tay đã vẹo sẵn và số "90 độ = 610 xung"
là đã vặn ngược lại để bù). Khớp 3 và 4 cũng lệch tương tự (−5.6° và −6.0°).

Cách đo lại: mở `bang_xung.py`, bấm **VỀ BASE**, rồi gõ thẳng vào ô **độ** giá trị +90 và
−90, xem cánh tay có đúng vuông góc không.

## Số thô bạn đo

Lưu ý là các thông số độ mà t ghi chính là xoay quay trục z của motor đó ấy nha, còn hướng của trục thì vẫn giống như robot cũ. Và các góc là được tính từ base của từng motor, vì base của motor là sẽ là ứng với 0 độ (do t chọn)
motor 1: 
- base: theo file json
- min (500): 97 độ
- max (2500): -77 độ 
- 90 độ: 610 xung 
- -90 độ: không thể 

motor 2: 
- base: 2245 xung 
- min (675 tại sẽ đụng thớt gỗ nên 675 là min, 675 khi khớp 3 2175, còn không thì sẽ đụng thớt gỗ trước khi 675): 130 độ    
- max (2500): 20 độ 
- 90 độ: không thể
- -90 độ: 1160 xung 

motor 3: 
- min (500): base (khoảng 93 độ so với base khớp 2, nếu dựng đứng lên thì kéo về khoảng 87 độ ấy)
- max (2500): 180 độ 
- 90 độ: 1530 xung 
- -90 độ: không thể  

motor 4: 
- base: 1135 
- min (500): 60 độ
- max (2500): -77 độ 
- 90 độ: không thể 
- -90 độ: 2265 xung

motor 5: 
- base cố định không đổi: 1570 xung 

motor 6: 
- base cố định không đổi: 1660 xung 
