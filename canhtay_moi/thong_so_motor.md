# Thông số motor — đo trên robot thật

> **Phần mềm đọc file này rồi chốt số vào `canhtay_moi/robot_that/xung_base.json`.**
> Sửa số ở đây thì phải tính lại hệ số bên đó (mục `nguon_so` ghi rõ cách tính).
> Cập nhật 19/09/2026, sau khi cánh tay đã được giữ cứng để khớp 1 không vẹo.

## Kết quả đã chốt

**Quy tắc tính (đã sửa 19/09/2026):** `base_us` **neo vào số bạn đo trực tiếp**, chỉ có
độ dốc là khớp bình phương tối thiểu qua điểm đó.

Lý do tách đôi như vậy, đúng như bạn chỉ ra: `base_us` phụ thuộc **lần lắp horn vào trục
răng** — nó là đặc tính LẮP RÁP, chỉ đo trực tiếp mới biết, không suy ra được. Còn độ dốc
là đặc tính của chính servo, lắp lại horn không làm nó đổi — nên khớp nó từ các cặp
(góc, xung) mới là đúng chỗ.

| khớp | base (xung) | us mỗi độ (góc URDF) | tầm góc URDF | sai số lớn nhất |
|---|---|---|---|---|
| 1 | 1690 | +11.7331 | −101.4 … +69.0 | **8.0°** |
| 2 | 2245 | +12.0807 | −130.0 … +21.1 | 1.1° |
| 3 | 500 | +11.1778 | 0 … +178.9 | 2.1° |
| 4 | 1135 | −11.9487 | −114.2 … +53.1 | **6.9°** |
| 5 | 1570 | *không cần* | — | cố định, đã khoá |
| 6 | 1660 | *không cần* | — | cố định, đã khoá |

## Lệch nằm ở số đo nào

Lấy từng số đo một, hỏi "riêng nó thì base phải là bao nhiêu":

| khớp | min | max | ±90° |
|---|---|---|---|
| 1 | −4.4° | **−8.0°** | −2.0° |
| 2 | +0.0° | +1.1° | +0.2° |
| 3 | *= base* | −1.1° | +2.1° |
| 4 | **+6.9°** | *(dòng rác, đã bỏ)* | +4.6° |

Đọc ra: chỗ lệch **không phải số đo ±90°** mà là **hai đầu min/max**. Với khớp 1, số
+90° chỉ lệch 2.0° trong khi max lệch 8.0°.

Hợp lý về mặt vật lý: ở 500/2500 µs servo đang nằm sát đáy/trần thang xung, chỗ mà xung
ra lệnh và góc thật bắt đầu rời nhau — servo có thể đã chạm chặn trong rồi mà xung vẫn
tăng. Chính bạn cũng ghi khớp 2 bị **thớt gỗ** chặn ở min chứ không phải hết xung.

**Nên đo lại:** khớp 1 dòng `max (2500) = −77 độ`, và khớp 4 dòng `min (500) = +60 độ`.
Khớp 2 và 3 không cần đụng tới.

## Base khớp 1 = 1690 — ĐÃ CHỐT

Trước đây có ba ứng viên vì khớp fit tự do (để base làm ẩn) cho ra 1621.8 µs, lệch 6° so
với 1690 đang lưu. Giải quyết xong bằng **một phép đo hình học**, không phải đo xung.

Ở tư thế base, đo toạ độ Y của đầu kìm so với trục khớp 1 (thả dọi hai điểm xuống mặt
thớt, đo dọc hàng 3 lỗ). Độ nhạy: **5.19 mm mỗi độ khớp 1** — nên ba ứng viên dự báo ba
số cách nhau rất xa:

| base_us | y dự báo |
|---|--:|
| 1622 | −48.5 mm |
| **1690** | **−18.6 mm** ✓ đo được |
| 1732 | 0.0 mm |

Đo thực tế ra −18.6 mm. **1690 đúng.** Ba số đọc góc (97 / −77 / +90) mới là cái lệch,
không phải base — đúng như khớp 3 đã cảnh báo: phép fit ít điểm luôn kéo base đi.

**Còn tồn:** dư sai 8° giữa ba số đọc min/max/±90° của khớp 1 vẫn chưa giải thích được,
nên **độ dốc −11.7331 chưa chắc đúng**. Base thì chốt rồi, độ dốc thì chưa. Đo lại hai
đầu min/max là xong.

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

Cả `bang_xung.py` (robot thật) lẫn bảng trong Gazebo đều hiển thị **góc người dùng** —
cùng một quy ước, nên đặt cùng một số lên hai bên là so sánh được ngay. (Góc URDF chỉ
sống ở hai chỗ giáp ranh ROS trong `bang_khop.py`; phần dấu nằm ở `dong_hoc.DAU`.)

## Lật chiều khớp 1 và 4 — 20/09/2026

Chốt quy ước: **góc dương = quay cùng chiều kim đồng hồ**, đồng nhất cho mọi khớp. Đo
bằng chính FK ở tư thế base thì khớp 2/3 vốn đã đúng, chỉ khớp 1 và khớp 4 ngược — đã lật
trục hai khớp đó trong `xuat_ros2.LAT_TRUC` rồi sinh lại URDF.

**Không có gì trong mô hình vật lý đổi.** Diff URDF chỉ gồm `<axis>` và `<limit>`;
`<origin xyz>` và `<origin rpy>` giống hệt từng chữ số (vì `R(−trục, −góc) ≡ R(+trục, +góc)`),
mesh không bị đụng. Kiểm bằng `test_lat_chieu_khong_lam_xe_dich_vi_tri_ung_voi_moi_xung`:
9 mốc xung chụp từ mô hình *trước* khi lật, đối chiếu lại sau khi lật, lệch `< 1e-4 mm`.

Hệ quả, tất cả đều là **đổi dấu con số chứ không đổi vị trí**:

| | trước | sau |
|---|---|---|
| `us_moi_do` khớp 1 | −11.7331 | **+11.7331** |
| `us_moi_do` khớp 4 | +11.9487 | **−11.9487** |
| tầm góc khớp 1 | −69.0 … +101.4 | **−101.4 … +69.0** |
| tầm góc khớp 4 | −53.1 … +114.2 | **−114.2 … +53.1** |
| `DUOI_THANG['joint_1']` | +75.53 | **−75.53** |

**Số đo thô của bạn ở mục dưới KHÔNG sửa một chữ số nào** — chúng là phép đo vật lý, không
phụ thuộc quy ước dấu. Chỗ quy đổi nằm ở dấu `s` trong `BANG_DO` của `test_dong_hoc.py`
(khớp 1: `+1 → −1`, khớp 4: `−1 → +1`).

**Khớp 4 đã hết ngược dấu.** Trước 20/09/2026 trục khớp 4 trong URDF ngược chiều trục
khớp 2/3 (tích vô hướng −0.9995) nên nó một mình lệch pha với sổ tay. Đã lật trục — giờ
`+10 độ` ở khớp 4 **nâng đầu kìm lên** 30.6 mm, giống hệt khớp 2 và 3.

## Trả lại chiều khớp 1 — 22/09/2026

Bạn bỏ quy ước "cùng chiều kim đồng hồ cho mọi khớp" ở **riêng khớp 1**: mũi tên trục Z
của khớp 1 chỉa **LÊN**, nên phải theo đúng quy tắc bàn tay phải —

> **góc dương = xoay NGƯỢC chiều kim đồng hồ** (nhìn từ trên xuống), góc âm = cùng chiều.

Khớp 2, 3, 4 **không đụng tới**: `+` vẫn là nâng tay lên, và khớp 4 vẫn giữ bản lật
20/09. Đây chỉ là đổi dấu con số của khớp 1, không đổi vật lý gì — `<axis>` của joint_1
vẫn là `0 0 1` như cũ, dấu nằm ngoài ở `dong_hoc.DAU[0]` nên mũi tên vẫn vẽ chỉa lên.

| | sau 20/09 | **nay** |
|---|---|---|
| `dong_hoc.DAU[0]` | −1 | **+1** |
| `us_moi_do` khớp 1 | +11.7331 | **−11.7331** |
| tầm góc khớp 1 | −101.4 … +69.0 | **−69.0 … +101.4** |
| `DUOI_THANG['joint_1']` | −75.53 | **+75.53** |
| `s` của khớp 1 trong `BANG_DO` | −1 | **+1** |

Hai thứ phải lật **cùng lúc** thì sim mới khớp thật: `DAU[0]` (chiều quay trong Gazebo)
và `us_moi_do` khớp 1 (chiều quay của servo). Lật một cái thôi là Gazebo và robot thật
chạy ngược nhau. `test_lat_chieu_khong_lam_xe_dich_vi_tri_ung_voi_moi_xung` vẫn xanh:
ứng với mỗi xung, đầu kìm vẫn nằm đúng chỗ cũ tới `< 1e-4 mm`.

Hệ quả trên phiếu đối chiếu: khớp 1 `+30°` giờ ra **1338 µs** (trước là 2042), và
`−30°` ra **2042 µs**.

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
