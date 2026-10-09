# Động học ngược giải tích canhtay_nhom7: viết "TDBAO" lên mặt z = 0

## 1. Chương trình làm gì

`dong_hoc_nguoc.py` là file Python chạy độc lập, không nằm trong gói ROS. Luồng chạy:

1. **Toạ độ khai báo sẵn**: `toa_do_tdbao.py` là bảng 96 mảnh Bézier của chữ "TDBAO" (font Arial, chữ cao 30 mm). Mỗi mảnh có 2 điểm (đoạn thẳng) hoặc 3 điểm (cong bậc 2), đơn vị mm, nằm trên mặt z = 0. Bảng được sinh **một lần** bằng `tao_toa_do_tdbao.py`, nên chương trình chính không đọc font.
2. **Đường bút**: với mỗi vòng viền, chương trình thêm 3 kiểu đoạn: hạ bút (z 15 → 0), nhấc bút (z 0 → 15) và đi trên cao sang vòng sau. Tổng cộng 125 mảnh.
3. **Lấy điểm + động học ngược giải tích**:
   - lấy các điểm cách nhau ≤ 0.5 mm trên phương trình `C(s)` của mỗi mảnh;
   - mỗi điểm giải IK bằng **công thức đóng**, với góc bút cố định φ = q2 + q3 + q4 = 151°;
   - tổng cộng 2588 điểm, tính hết trước khi gửi.
4. **Dừng từng mảnh**: mỗi mảnh là 1 lệnh `JointTrajectory` (chỉ có positions) gửi vào `/arm_controller/joint_trajectory`. Tay đi liền theo đường cong và dừng ở cuối mảnh. Chương trình đọc `/tcp_pose` tới khi tay đứng yên, in một dòng ra terminal, vẽ lên cửa sổ 3D (`--ve`), rồi mới gửi mảnh sau. Có 126 lệnh: lệnh 0 đưa tay về trên điểm đầu chữ, lệnh 1..125 là 125 mảnh.

**Giải IK chi tiết từng bước** (ma trận từng hàng DH, ma trận cuối ⁰T₇, 4 phương trình lấy từ đâu, giải từng ẩn, ví dụ số): đọc [`GIAI_IK_TUNG_BUOC.md`](GIAI_IK_TUNG_BUOC.md).

**Lệnh mở 2 terminal** (Gazebo + chương trình vẽ): đọc [`CHAY_2_TERMINAL.md`](CHAY_2_TERMINAL.md).

| File | Nội dung |
|---|---|
| `dong_hoc_nguoc.py` | bảng DH kiểu DHViz (Craig) + `bang_dhviz()`, FK, **IK giải tích** `dong_hoc_nguoc(p, phi)`, đường bút, lấy điểm + IK (`tinh_ca_chu`), gửi lệnh + chờ dừng (`KetNoiGazebo`, `da_dung`), sai số, `main` (`--chi-tinh`, `--ve`, `--luu-anh`) |
| `toa_do_tdbao.py` | **bảng khai báo** 10 vòng, 96 mảnh (34 thẳng, 62 cong) |
| `tao_toa_do_tdbao.py` | sinh lại `toa_do_tdbao.py` từ font Arial (chạy một lần, khi muốn đổi chữ) |
| `xem_3d.py` | cửa sổ matplotlib 3D: khung trái là cả cánh tay (que = FK), khung phải phóng vào chữ (xanh = mong muốn, đỏ = Gazebo). **Bấm vào chấm cuối lệnh** ở khung phải để xem lệnh thứ mấy, toạ độ mong muốn, toạ độ `/tcp_pose` và 4 góc khớp gửi Gazebo |
| `GIAI_IK_TUNG_BUOC.md` | giải IK từng bước, ví dụ chạy được (doctest) |
| `CHAY_2_TERMINAL.md` | lệnh cho 2 terminal |
| `test_dong_hoc_nguoc.py`, `test_xem_3d.py`, `test_giai_ik.py` | test pytest, gồm cả vòng dừng-từng-mảnh qua DDS thật với "Gazebo giả" |
| `kiem_chung/` | bằng chứng chạy trên Gazebo thật: log terminal + ảnh cửa sổ 3D |

Bản cũ (nút thích nghi + vận tốc khớp + spline, cửa sổ 2D, IK số `least_squares`) nằm ở commit `b41f061`.

## 2. Cách chạy

Chạy cùng `ROS_DOMAIN_ID` với Gazebo của canhtay_nhom7 (mặc định là 2). Lệnh đầy đủ ở `CHAY_2_TERMINAL.md`.

```bash
python3 dong_hoc_nguoc.py --chi-tinh      # chỉ tính IK + in tóm tắt, không cần Gazebo
python3 dong_hoc_nguoc.py --chi-tinh --ve # xem que cánh tay đi qua cuối từng mảnh, không cần Gazebo
python3 dong_hoc_nguoc.py                 # gửi từng mảnh, in 1 dòng/mảnh
python3 dong_hoc_nguoc.py --ve            # như trên + cửa sổ 3D (kéo chuột trái để xoay)
python3 dong_hoc_nguoc.py --ve --luu-anh a.png   # không mở cửa sổ: chạy hết rồi lưu ảnh
```

Mỗi lệnh in 2–3 dòng. Ví dụ lấy từ lần chạy Gazebo thật ngày 09/10/2026:

```
lenh  15/125  vong  2  viet  cong bac 2   14 diem IK  t = 0.358 s
  dich   ( 224.561,   27.227,   0.000) mm   q = [  2.240,  46.732,  42.459,  61.808] do   q2+q3+q4 = 151.000
  Gazebo ( 224.560,   27.227,  -0.001) mm   sai so diem dung 0.0017 mm   sai so vet 0.0030 mm
```

- `dich`: điểm cuối mảnh (mong muốn) và góc khớp IK của nó;
- `Gazebo`: điểm `/tcp_pose` đọc về lúc tay đã dừng;
- `sai so diem dung`: khoảng cách từ điểm Gazebo tới đích;
- `sai so vet`: khoảng cách lớn nhất từ mọi mẫu `/tcp_pose` lúc chạy mảnh đó tới đường cong mong muốn.

Mã thoát:
- `0`: xong;
- `1`: một trong các trường hợp sau:
  - có điểm ngoài tầm (`KHONG GUI: ...`);
  - sau 10 s chưa thấy Gazebo, tức không ai nghe lệnh hoặc chưa có `/tcp_pose` (`KHONG GUI DUOC: ...`);
  - quá hạn chờ tay dừng (`DUNG GIUA CHUNG: ...`);
- `2`: sai cờ, ví dụ `--luu-anh` mà thiếu `--ve`.

Chạy test (`MPLBACKEND=Agg` để test cửa sổ không cần màn hình; `ROS_DOMAIN_ID` riêng để không đụng Gazebo đang chạy):

```bash
env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
    -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg \
    bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest -q -p no:cacheprovider"
```

## 3. Bảng DH kiểu DHViz (Modified DH / Craig)

Mỗi hàng: `i-1_T_i = Rx(α_{i-1}) · Tx(a_{i-1}) · Rz(θ_i) · Tz(d_i)`, với `θ_i = q_i + θ_lệch_i`. Cột theo đúng thứ tự của [DHViz](https://dr-rodriguez-molina.com/dhviz/).

| i | α(i−1) (độ) | a(i−1) (mm) | d(i) (mm) | θ_lệch(i) (độ) | khớp |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 92.5970 | 0.000000 | joint_1 (đế) |
| 2 | −90 | 10.6250 | 0 | −89.796704 | joint_2 (vai) |
| 3 | 0 | 77.7865 | 0 | −0.203296 | joint_3 (khuỷu) |
| 4 | 0 | 101.9860 | 15.5630 | 90.000000 | joint_4 (cổ tay) |
| 5 | 90 | 27.2950 | 70.6860 | −91.910309 | joint_5, luôn 0 |
| 6 | 90 | 13.0722 | 5.0468 | 100.490408 | joint_6, luôn 0 |
| 7 | 0 | 86.6229 | 0 | 0 | cố định: gốc khung 7 = đầu bút |

Gõ vào DHViz bằng `bang_dhviz()` (mét, radian). Phải gõ **6 chữ số**; gõ 3 chữ số như ô DHViz hiển thị thì đầu bút lệch tới 1.7 mm.

## 4. IK giải tích tóm tắt

Chi tiết và ví dụ số nằm trong `GIAI_IK_TUNG_BUOC.md`. Dưới đây là phần tóm tắt.

- Khớp 2, 3, 4 có trục song song, nên trong mặt phẳng đứng chúng tạo thành một tay phẳng 2 khâu (a₂ = 77.79, a₃ = 101.99 mm) cộng thêm một khâu cứng 157.454 mm từ khớp 4 tới đầu bút. Mặt phẳng này lệch ngang E = 18.429 mm.
- Có 4 ẩn mà chỉ 3 toạ độ, nên phải thêm **góc bút** φ = q2 + q3 + q4 = 151°.
- Các bước giải:
  1. θ₁ = atan2(y, x) − atan2(E, ρ), với ρ = √(x² + y² − E²).
  2. u = ρ − a₁, v = d₁ − z.
  3. Bỏ phần khâu bút (đã biết vì φ đã biết), được w_u, w_v.
  4. cos θ₃ từ định lý cosin.
  5. θ₂ = atan2(w_v, w_u) − atan2(a₃ sin θ₃, a₂ + a₃ cos θ₃).
  6. θ₄ = φ − θ₂ − θ₃.
  7. qᵢ = θᵢ − θ_lệch.
- Chữ được xoay −90° (chạy theo −y, khung x 194.5..225.5, y −70.8..70.8 mm). Nếu chữ chạy theo +x như bản cũ thì không có góc bút cố định nào viết hết chữ được.
- Giới hạn ±88°: URDF cho ±90°, chừa 2° để node `cong_lenh` không phải kẹp.
