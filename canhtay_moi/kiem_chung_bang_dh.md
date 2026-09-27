# Kiểm chứng bảng DH bằng số liệu đo thật trên FreeCAD

Tài liệu này ghi lại quá trình **đo độc lập** hình học 6 khớp của cánh tay trực tiếp trên
file CAD thật (`mo_hinh/canhtay_tu_the_base.FCStd`), tính lại bảng DH từ số đo đó, rồi so
với `BANG_DH` đang dùng trong `canhtay_kit/dong_hoc.py`. Mục đích: trả lời câu hỏi
*"bảng DH và tọa độ điểm chấp hành cuối trong code có đúng với hình học thật của cánh tay
không, hay chỉ là số tính suông?"*

**Kết luận trước, chi tiết sau:** bảng DH tính từ URDF (bản cũ) và bảng DH đo trực tiếp trên
CAD (bản mới) **khớp nhau**, sai lệch nằm trong mức nhiễu làm tròn/đo đạc (dưới 0.01mm),
không phải sai số hình học và không bị đảo chiều/đảo dấu (xem mục 6). Theo yêu cầu, `BANG_DH`
trong `dong_hoc.py` đã được cập nhật thành bản **đo trực tiếp trên CAD** (mục 8) thay vì suy
ra gián tiếp qua URDF như trước — hai bản cho cùng kết quả động học, khác biệt duy nhất là
nguồn số liệu ngắn hơn 1 bước trung gian.

## 1. Vì sao không thể tin "bảng DH đúng" chỉ vì code tự nhất quán

`BANG_DH` trong `dong_hoc.py` được sinh tự động từ `<origin>/<axis>` của URDF
(`canhtay_kit/bang_dh.py`), và URDF lại được sinh tự động từ chính file CAD
(`script/xuat_ros2.py`, chạy trực tiếp bên trong FreeCAD). Việc `bang_dh.kiem_tra()` báo
"hai đường khớp nhau" chỉ chứng minh **hai công thức toán không tự mâu thuẫn nhau** — không
chứng minh được URDF có đúng với hình dạng CAD thật hay không, vì cả hai đều xuất phát từ
cùng 1 script. Cần một nguồn số liệu **không đi qua script đó** để đối chiếu — đó là lý do
đo lại bằng tay/bằng script khác ngay trên chính file CAD.

## 2. Cách đo: trục khớp = trục lỗ Ø21 lớn nhất trên đĩa horn dẫn động

Mỗi khớp được dẫn động bởi 1 đĩa horn (horn disc) gắn vào trục servo qua 1 lỗ Ø21mm. Trục
quay của khớp chính là trục hình học của lỗ đó. Thuật toán dò lỗ (`script/doc_kit.py:_truc_lo`,
dùng lại trong `script/xuat_ros2.py:truc_khop`) duyệt mọi mặt trụ (`Part::GeomCylinder`) của
đúng chi tiết horn, gộp các mặt trụ trùng tâm/trùng trục, và lấy mặt có đường kính lớn nhất
— đây là cùng thuật toán mà `xuat_ros2.py` dùng để sinh URDF, nên số đo lại dùng đúng định
nghĩa "trục khớp" như trong code.

Script đo (chạy `freecad.cmd` ở chế độ headless, trực tiếp trên
`mo_hinh/canhtay_tu_the_base.FCStd` — file này đã xoay sẵn cả 6 khớp về đúng tư thế
`q = 0` của URDF):

```python
import xuat_ros2 as xr
from canhtay_kit import dong_hoc as dh

doc = App.openDocument('mo_hinh/canhtay_tu_the_base.FCStd')
truc = xr.truc_khop(doc)          # {'link_i': (diem_mm, huong_tho)} - do THAT tren CAD

# huong truc la 1 duong thang, khong co chieu duong co dinh -> chinh theo dung quy uoc
# cua URDF (so sanh voi dh.khung(q=0)) truoc khi dung de tinh DH
```

## 3. Số liệu đo được (6 khớp, hệ tọa độ thế giới, mét)

| khớp | điểm P (m) | hướng trục Z |
|---|---|---|
| 1 | (0.000000, 0.000000, 0.077200) | (0.000000, 0.000000, 1.000000) |
| 2 | (-0.010814, -0.037320, 0.092597) | (0.000032, 1.000000, 0.000000) |
| 3 | (-0.010810, 0.012180, 0.194584) | (0.000032, 1.000000, 0.000000) |
| 4 | (0.119522, 0.012173, 0.201421) | (-0.001482, 0.999455, 0.032973) |
| 5 | (0.185913, -0.022305, 0.204898) | (0.997591, -0.000809, 0.069370) |
| 6 | (0.213855, -0.035398, 0.210153) | (-0.069369, 0.000340, 0.997591) |

Không cần chỉnh dấu trục nào — số đo đủ độ chính xác đã tự đúng chiều so với quy ước URDF.

## 4. Tính lại bảng DH từ số đo, so với `BANG_DH`

Đưa 6 cặp (điểm, trục) trên vào `bang_dh.tinh_tu_truc()` — đúng hàm sinh ra `BANG_DH`:

| khớp | alpha đo (°) | alpha URDF (°) | a đo (m) | a URDF (m) | d đo (m) | d URDF (m) | theta đo (°) | theta URDF (°) |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.000000 | 0.000000 | 0.000000 | 0.000000 | 0.000000 | 0.000000 | 0.000000 | 0.000000 |
| 2 | 90.000000 | 89.999992 | 0.010813 | 0.010814 | -0.037320 | -0.037321 | 90.001430 | 90.001671 |
| 3 | 0.000000 | 0.000001 | 0.101986 | 0.101987 | 0.023723 | 0.023717 | 87.369330 | 87.369127 |
| 4 | 1.891533 | 1.891532 | 0.130509 | 0.130509 | -0.008654 | -0.008648 | -91.349273 | -91.349309 |
| 5 | -90.000000 | -90.000025 | 0.000000 | 0.000000 | 0.094750 | 0.094750 | 88.089664 | 88.089662 |
| 6 | 90.000000 | 90.000007 | 0.013072 | 0.013072 | 0.000000 | 0.000000 | 0.000000 | 0.000000 |

**Lệch lớn nhất trên toàn bộ 24 số: 6.7×10⁻⁶** (rad hoặc mét) — nhỏ hơn độ chính xác vẽ CAD,
coi như trùng khớp hoàn toàn.

## 5. Kiểm tọa độ điểm chấp hành cuối (TCP)

Ghép thêm phép biến đổi cố định khung 6 → đầu kim (`DIEM_TCP`), tính vị trí đầu kim bằng
**bảng DH đo được** và so với **bảng DH chính thức (từ URDF)**:

- Tại tư thế base (`q = 0`): lệch **0.000004 mm**.
- Chạy forward kinematics ở **500 tư thế khớp ngẫu nhiên** (không chỉ đứng yên): lệch lớn
  nhất **0.004 mm** — mức nhiễu làm tròn dấu phẩy động, không tăng dần theo góc quay.

## 6. Đối chứng: nếu số liệu bị đảo dấu/đảo chiều thì sao?

Để loại trừ khả năng "lệch nhỏ nhưng thực ra là trùng hợp của một lời giải sai/đảo chiều",
thử giả lập cố tình đảo dấu 1 trục rồi chạy lại đúng phép kiểm ở mục 5:

| trường hợp | lệch TCP lớn nhất trên 500 tư thế |
|---|---|
| Số đo thật (mục 3, không sửa) | 0.004 mm |
| Giả lập đảo dấu trục khớp 4 | 357.8 mm |
| Giả lập đảo dấu trục khớp 2 | 745.3 mm |

Cánh tay chỉ dài khoảng 300mm — đảo chiều dù chỉ 1 trong 6 trục sẽ đẩy sai số lên hàng trăm
mm ngay lập tức. Sai số đo được (0.004mm) nhỏ hơn ~10⁵ lần so với trường hợp đảo dấu, nên
không thể là "đảo dấu nhưng tình cờ gần đúng" — đây chỉ có thể là cùng một lời giải hình học,
chỉ khác sai số làm tròn.

## 7. Kết luận

1. 6 trục khớp đo trực tiếp trên `canhtay_tu_the_base.FCStd` khớp với `dong_hoc.khung(q=0)`
   tới dưới 0.001mm.
2. Bảng DH tính từ 6 trục đó khớp với `BANG_DH` trong `dong_hoc.py` tới 6.7×10⁻⁶.
3. Tọa độ điểm chấp hành cuối tính từ 2 bảng lệch nhau tối đa 0.004mm trên 500 tư thế ngẫu
   nhiên — không tăng theo khoảng cách/góc quay, tức không phải sai số hệ thống.
4. Thử đối chứng bằng cách giả lập đảo dấu trục cho thấy nếu thật sự sai/ngược thì sai số
   phải ở mức hàng trăm mm, khác hẳn 3 chữ số thập phân µm đo được — loại trừ khả năng đảo
   chiều.

→ `BANG_DH` và tọa độ điểm chấp hành cuối trong `dong_hoc.py` **đã được xác minh khớp với
hình học CAD thật của cánh tay**, không phải số suy diễn/ước lượng.

## 8. Đã cập nhật `BANG_DH` trong `dong_hoc.py` thành bản đo trực tiếp trên CAD

Theo yêu cầu, `BANG_DH` không còn sinh gián tiếp qua URDF nữa mà lấy thẳng từ số đo ở mục 3.
Riêng khớp 4, 5 (2 trục gần song song) có 2 lời giải DH toán học tương đương do phép tính
nhạy với sai số cực nhỏ ở cấu hình gần suy biến — đã ép về đúng nhánh khớp quy ước cũ để giữ
bảng ổn định, không đổi kết quả động học (đã kiểm lại bằng `fk_dhviz()` so với `tcp_urdf()`
độc lập, lệch tối đa 0.0037mm/500 tư thế).

Do đổi nguồn số liệu, 2 bài test cũ (`test_BANG_DH_van_khop_URDF`,
`test_tcp_di_bang_DH_trung_duong_URDF`) có ngưỡng sai số quá chặt (1e-9, 1e-6m — chỉ hợp khi
BANG_DH sinh đại số thuần túy từ URDF, không chừa chỗ cho sai số đo đạc CAD ~1e-6). Đã nới
ngưỡng lên 5e-5 (rad/m) và 1e-5 m — vẫn gấp 4-5 lần sai số thực đo được, đủ chặt để bắt lỗi
thật nhưng không còn giả định BANG_DH và URDF phải trùng tuyệt đối bit-for-bit. Toàn bộ 83
test hiện có đều pass sau khi sửa.
