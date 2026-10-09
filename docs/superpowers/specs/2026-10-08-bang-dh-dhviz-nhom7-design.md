# Bảng DH kiểu DHViz (Modified DH / Craig) cho động học ngược canhtay_nhom7: thiết kế

Ngày: 08/10/2026. Trạng thái: user đã duyệt thiết kế trong chat. Spec này chờ user xem lại.

## 1. Vấn đề

`canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` đang dùng bảng **Standard DH**: mỗi hàng là `Rz(θ)·Tz(d)·Tx(a)·Rx(α)`. DHViz (dr-rodriguez-molina.com/dhviz) và mọi bảng DH cũ của repo dùng **Modified DH (Craig)**: mỗi hàng là `Rx(α_{i-1})·Tx(a_{i-1})·Rz(θ_i)·Tz(d_i)`. Các bảng cũ đó gồm `canhtay/KIEN_THUC_DH.md`, `canhtay/dong_hoc_v2.py` và `canhtay_moi/ros2/canhtay_kit/canhtay_kit/bang_dh.py` (có `bang_dhviz()`), cùng ảnh `canhtay_moi/DHVIZ.png`.

User nhận xét: bảng trong file IK "không phải bảng DH cánh tay nếu dựng trên DHViz". Đã đo 08/10/2026 và thấy đúng. Gõ nguyên 6 hàng hiện tại vào DHViz thì ở q = 0 đầu bút ra (159.785, 102.782, 205.013) mm, còn tay thật ở (33.242, 18.429, 428.230) mm.

## 2. Đã chốt với user (08/10/2026)

- **Đổi thẳng bảng cũ sang Craig** bằng quy tắc của `KIEN_THUC_DH.md` mục 6:
  - cặp (d, θ) giữ nguyên hàng;
  - cặp (α, a) dời xuống hàng sau;
  - hàng 1 có (α₀, a₀) = (0, 0);
  - (α₆, a₆) của bảng cũ thành **hàng 7 cố định** (DHViz bắt hàng cuối cố định).
- Không suy lại từ URDF.

  Bảng mới (độ, mm). Đã thử 08/10/2026 trên 3000 tư thế: đầu bút lệch bảng cũ 1.3e-13 mm.

  | i | α_{i-1} (độ) | a_{i-1} (mm) | d_i (mm) | θ_i lệch (độ) | khớp |
  |---|---|---|---|---|---|
  | 1 | 0 | 0 | 92.5970 | 0.000000 | q1 |
  | 2 | −90 | 10.6250 | 0 | −89.796704 | q2 |
  | 3 | 0 | 77.7865 | 0 | −0.203296 | q3 |
  | 4 | 0 | 101.9860 | 15.5630 | 90.000000 | q4 |
  | 5 | 90 | 27.2950 | 70.6860 | −91.910309 | q5 (luôn 0) |
  | 6 | 90 | 13.0722 | 5.0468 | 100.490408 | q6 (luôn 0) |
  | 7 | 0 | 86.6229 | 0 | 0 | cố định: gốc khung 7 = đầu bút |

- Trong code giữ **mm và độ** như cũ. README và file giải thích có thêm bảng **mét / radian, 6 chữ số thập phân** để gõ vào DHViz.
  - Số đo 08/10/2026: gõ 6 chữ số thì đầu bút lệch ≤ 0.00085 mm; 4 chữ số lệch 0.12–0.14 mm; **3 chữ số (đúng như DHViz hiển thị) lệch tới 1.6–1.7 mm** (tuỳ tập tư thế thử).
- Cánh tay, URDF, Gazebo, `controllers.yaml`, `cong_lenh` **không đổi**. Khớp 5, 6 vẫn luôn gửi 0.
- User dặn thêm (08/10): **"test lại xem có bị sai số không, test lại đảm bảo"**. Xem mục 5.

## 3. Thay đổi code (`dong_hoc_nguoc.py`)

- `BANG_DH_DO`: 7 hàng, cột theo thứ tự DHViz `[α_{i-1} (độ), a_{i-1} (mm), d_i (mm), θ_i lệch (độ)]`. Khối comment đầu file và docstring đổi theo.
- `_A_dh(i, q)` = `Rx(α_{i-1})·Tx(a_{i-1})·Rz(θ_i + q)·Tz(d_i)`. Hàng 7 gọi với q = 0.
- `khung_dh(q6)` trả **8 khung** ⁰T₀ = I, ⁰T₁ … ⁰T₇. Khung i (1..6) nằm trên trục khớp i; khung 7 có gốc ở đầu bút.
- `diem_cuoi(q4)` đọc cột 4 của khung 7.
- `jacobi(q4)`: cột i = z_i × (p − o_i) với khung i = 1..4. Trong Craig, trục khớp i là z của chính khung i, không phải khung i−1.
- Hướng bút (trục khớp 5) là z₅ = cột 3 của ⁰T₅ (trước là z₄).
- **Không đổi:** IK, Bézier, chọn nút, vận tốc khớp, `tao_lenh`, `gui`, `main`, hằng số. Quỹ đạo gửi đi phải giống hệt (mục 5).
- Người dùng ngoài file: `ve_hinh_giai_thich.py` (hình 1) và `test_dong_hoc_nguoc.py`. `xem_sai_so.py` và `kiem_gazebo_tdbao.py` không gọi hàm DH nào. Đã grep 08/10.

## 4. Tài liệu

- `GIAI_THICH_DONG_HOC_NGUOC.md`, viết lại Phần 1 theo Craig:
  - công thức 4 phép biến đổi và ma trận khai triển;
  - ví dụ hàng 1 / hàng 2;
  - FK nhân 7 hàng;
  - Jacobi z_i × (p − o_i) theo khung Craig;
  - gốc 8 khung tại nút 340;
  - hướng bút z₅.
- Thêm 2 mục:
  - **"Gõ bảng vào DHViz"**: bảng m/rad 6 chữ số do code in ra (doctest), dấu hiệu nhập đúng ở q = 0 (0.033242, 0.018429, 0.428230) m, và sai số khi gõ ít chữ số;
  - **"Vì sao bảng Standard DH cũ gõ vào DHViz ra cánh tay khác"**: hai quy ước, quy tắc đổi, số (159.785, 102.782, 205.013).
- Phần 2–5 giữ nội dung (số liệu không đổi). Mọi liên kết dòng, khối trích và doctest đo lại theo code mới, rồi chạy thử toàn văn trước khi đưa vào plan.
- `TRUYEN_NHAN_GAZEBO.md`: chỉ sửa số dòng / trích trỏ vào `dong_hoc_nguoc.py`; nội dung không đổi.
- `README.md` mục 3: bảng Craig mới, bảng DHViz m/rad, câu cảnh báo số chữ số, đường dẫn tới mục DHViz của file giải thích. Mục 1 sửa số test.
- Hình 1 (`ve_hinh_giai_thich.py`): 8 gốc khung o₀..o₇; mũi tên hướng bút = z₅; nhãn không đè nhau.
- Hai plan ngày 07/10 trong `docs/superpowers/plans/` là bản lịch sử, không sửa.

## 5. Kiểm sai số (yêu cầu của user)

Mỗi mục dưới đây là một test pytest giữ lâu dài, hoặc một bước có bằng chứng ghi vào báo cáo.

| # | Kiểm | Ngưỡng | Hình thức |
|---|---|---|---|
| 1 | Bảng Craig mô tả **cùng cánh tay** với bảng Standard DH cũ: FK của bảng cũ chép vào test (công thức Standard viết riêng trong test) vs `khung_dh` mới, 3000 tư thế ±90° | ≤ 1e-9 mm | test mới |
| 2 | FK bảng mới vs URDF gốc (`test_bang_dh_khop_urdf_goc`, 3000 tư thế) | ≤ 0.017 mm | test có sẵn |
| 3 | Đúng là bảng Craig như DHViz vẽ: ở q = 0, z của khung i (i = 1..6) **cùng chiều** trục khớp i trong URDF, lệch ≤ 0.003° (do làm tròn trục), gốc khung i cách trục đó ≤ 0.005 mm. Đo 08/10/2026: lệch tối đa 0.0018° (khớp 2), cách tối đa 0.0012 mm | như bên | test mới |
| 4 | Bảng DHViz (m/rad, 6 chữ số) tính bằng công thức Craig **viết lại độc lập** trong test (không dùng `_A_dh`) vs `diem_cuoi`, 3000 tư thế | ≤ 0.001 mm | test mới |
| 5 | Jacobi vs đạo hàm số của FK | như test cũ | test có sẵn |
| 6 | **Quỹ đạo trước / sau**: trước khi sửa code, lưu `lap_quy_dao()` (P, t, Q, Qd) ra scratchpad; sau khi sửa so lại. Số nút 404 và `doan_manh` không đổi, lech_noi_suy 0.0049 | P, t, doan_s ≤ 1e-9; Q ≤ 1e-8 rad; Qd ≤ 1e-4 rad/s; FK các nút lệch ≤ 1e-9 mm; đường spline khớp (FK) lệch ≤ 1e-5 mm | bước trong plan |

Sửa ngưỡng mục 6 (08/10/2026), dựa trên bản thử trong scratchpad:
- Đo được: P, t, doan_s lệch 0. Q lệch 4.6e-9 rad, Qd lệch 6.1e-5 rad/s (0.0035 độ/s). FK các nút lệch 1.6e-12 mm, đường spline khớp lệch 1.3e-6 mm.
- Vì sao Q và Qd lệch: thứ tự nhân ma trận khác đi nên FK lệch 1e-13 mm, và IK `least_squares` dừng ở nghiệm khác một chút, vẫn trong dung sai (cỡ 1e-9 rad).
- `van_toc_khop` chia hiệu này cho 2ε = 0.002 mm nên phóng đại lên. Phần lệch nằm dọc không gian null (khớp 2, 3, 4 gập tay), đầu bút gần như không dịch.
- Ngưỡng 1e-9 cho Q và Qd ghi ban đầu là quá chặt so với dung sai của chính IK.
| 7 | **Gazebo thật** chạy lại, headless, domain trống (không đụng domain 2 của user và domain của phiên Claude khác), từ bản sao `dong_hoc_nguoc/` trong scratchpad để không ghi đè bằng chứng 06/10 mà file giải thích đang dẫn. `kiem_gazebo_tdbao` ĐẠT; `--ve --luu-anh` sai số lớn nhất; so với 06/10 ((e) 0.016 mm, `--ve` 0.007 mm) | (e) ≤ 0.10 mm, EXIT 0 | bước trong plan; log + 2 ảnh chép vào `kiem_chung/craig_08_10/` (file mới) |
| 8 | Cả thư mục test (dự kiến 80 + 3 mới + 9 test file giải thích = 92) và 2 lệnh doctest trực tiếp của 2 file giải thích | 0 fail | bước cuối |

## 6. Cách làm

Plan trong `docs/superpowers/plans/` (cần `git add -f` khi commit). Toàn văn code và hai file `.md` được chạy thử trong scratchpad trước khi viết plan. Thực thi bằng **1 subagent** (memory `mot-subagent-cho-moi-plan`), sau đó controller tự kiểm lại độc lập. Chỉ commit khi user đồng ý.
