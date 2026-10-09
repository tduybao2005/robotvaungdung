# Động học ngược canhtay_nhom7: viết "TDBAO" (Arial) lên mặt z = 0

## 1. File làm gì

`dong_hoc_nguoc.py` là một file Python chạy độc lập, không nằm trong gói ROS. Trong file có **bảng DH kiểu DHViz (Modified DH / Craig) của canhtay_nhom7** (mục 3). Bút đi **đúng theo phương trình đường cong của font** (Bézier), không băm viền chữ thành các đoạn thẳng 1 mm (mục 9). File làm 4 bước:

1. **Lấy phương trình viền chữ "TDBAO" font Arial** thẳng từ font (matplotlib `TextPath.iter_bezier`, không lấy mẫu, không xấp xỉ): **96 mảnh Bézier**, gồm **34 đoạn thẳng** và **62 đường cong bậc 2**. Mỗi mảnh có các điểm điều khiển P₀, P₁ (, P₂), tham số s chạy từ 0 tới 1:
   - bậc 1 (đoạn thẳng): `C(s) = (1 − s)·P₀ + s·P₁`;
   - bậc 2 (cong): `C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂`.

   Chữ hoa cao 30 mm, tâm khung chữ ở (210, 0) mm. Chữ chạy theo +x, đầu chữ hướng +y, nên nhìn từ trên xuống (x sang phải, y lên trên) chữ đọc xuôi.
2. **Tạo đường bút** gồm **125 mảnh 3D nối tiếp**: với từng vòng viền thì đi trên cao (z = 15 mm) tới trên điểm đầu vòng, hạ bút thẳng đứng (z = 0), đi hết các mảnh viền, nhấc bút, rồi sang vòng sau (9 mảnh đi, 10 hạ, 96 viết, 10 nhấc). "TDBAO" có 10 vòng (T 1, D 2, B 3, A 2, O 2). Tay **dừng hẳn (vận tốc 0) ở 30 góc nhọn** (chỗ nối 2 mảnh lệch hướng > 10°), ở đầu/cuối vòng và ở hai đầu mỗi đoạn hạ/nhấc/đi; ở 66 chỗ nối trơn còn lại tay chạy liền.
3. **Chọn nút ngay trên phương trình** (cách nhau tối đa 5 mm theo độ dài cung, chèn thêm nút ở đoạn nào mà spline khớp lệch đường cong > 0.005 mm), **tính động học ngược** cho từng nút theo bảng DH và **vận tốc khớp** tại từng nút, rồi **in ra terminal** bảng mảnh (phương trình) và bảng nút (toạ độ, góc khớp, vận tốc khớp) (mục 2). Chỉ dùng khớp 1–4; khớp 5 = khớp 6 = 0 theo quy ước gửi lệnh của nhóm.
4. **Gửi cả quỹ đạo trong một bản tin** `trajectory_msgs/JointTrajectory` vào `/arm_controller/joint_trajectory`: đủ 6 tên `joint_1..joint_6`, mỗi điểm có 6 `positions` + 6 `velocities` + `time_from_start`. Có vận tốc nên controller nối **spline bậc 3** giữa 2 nút (chỉ có positions thì nó nối thẳng trong không gian khớp). File chờ DDS báo đã nhận rồi **thoát**. Controller tự chạy hết quỹ đạo, tay viết khoảng 79 s.

Nếu ai gửi lệnh khác vào topic trong lúc tay đang viết, lệnh đó sẽ đè lên quỹ đạo này.

**Muốn hiểu từng phép tính** (bảng DH kiểu DHViz và cách gõ vào DHViz, FK, Jacobi, IK, phương trình Bézier của font, chọn nút, vận tốc khớp, spline của controller) và **dòng code** làm phép tính đó: đọc [`GIAI_THICH_DONG_HOC_NGUOC.md`](GIAI_THICH_DONG_HOC_NGUOC.md).

**Muốn biết gửi gì vào Gazebo, gửi bằng cách nào, và `/tcp_pose` được đọc về rồi vẽ lên matplotlib ra sao** (topic, kiểu bản tin, đơn vị, luồng, từng dòng code): đọc [`TRUYEN_NHAN_GAZEBO.md`](TRUYEN_NHAN_GAZEBO.md).

Các file trong thư mục:

| File | Nội dung |
|---|---|
| `dong_hoc_nguoc.py` | bảng DH kiểu DHViz (Craig) + `bang_dhviz()`, FK, Jacobi, IK, phương trình viền chữ Arial (mảnh Bézier), góc nhọn, đường bút 125 mảnh, nút thích nghi + IK + vận tốc khớp (`QuyDao`), in bảng mảnh + bảng nút, gửi `JointTrajectory` (positions + velocities), `main` (`--chi-tinh`, `--ve`, `--luu-anh`) |
| `xem_sai_so.py` | cửa sổ matplotlib so sánh đường cong mong muốn (vẽ từ phương trình, chấm = nút đưa vào IK) với đường Gazebo `/tcp_pose`, bấm vào nét để xem toạ độ, góc + vận tốc khớp, phương trình mảnh (mục 8) |
| `test_dong_hoc_nguoc.py` | 61 test pytest (DH so với URDF, IK, Bézier + đạo hàm + độ dài cung, 96 mảnh font, 30 góc nhọn, 125 mảnh đường bút, spline Hermite giống controller, nút trên phương trình + dung sai, vận tốc khớp, bản tin 6 velocities, gửi thật qua DDS, bảng mảnh / bảng nút, `main` với `--ve` / `--luu-anh`) |
| `test_xem_sai_so.py` | 16 test pytest (hình học đoạn thẳng, ghi mẫu Gazebo, nghe `/tcp_pose` thật qua DDS, cửa sổ: bấm nét, ẩn màu, sự kiện chuột, lưu ảnh, đường xanh từ phương trình, bấm khúc cong ra phương trình + s, sai số tới đường cong, bố cục chữ không đè nhau) |
| `test_kiem_gazebo_tdbao.py` | 3 test pytest (mẫu đúng viền chữ, bắt được cắt góc nhọn, `--tu-file` không cần ROS và không ghi đè) |
| `GIAI_THICH_DONG_HOC_NGUOC.md` | giải thích chi tiết động học ngược + cách lấy toạ độ "TDBAO" từ font và tính góc khớp đi theo đường cong, mỗi bước trỏ tới dòng code, ví dụ số chạy được (doctest) |
| `ve_hinh_giai_thich.py` | vẽ 4 hình của file giải thích vào `hinh_giai_thich/` từ đúng dữ liệu `lap_quy_dao()` |
| `test_giai_thich.py` | 5 test pytest giữ file giải thích đúng với code (liên kết dòng, đoạn trích, doctest, LaTeX, hình) |
| `TRUYEN_NHAN_GAZEBO.md` | giải thích đường đi của dữ liệu: bản tin `JointTrajectory` gửi vào Gazebo (giá trị, cách gửi, `cong_lenh`, controller), `/tcp_pose` đọc về (PosePublisher, bridge, `tcp_gazebo`, `GhiTcp`, `GhiMau`) và vẽ lên matplotlib (`XemSaiSo`), mỗi bước trỏ tới dòng code, ví dụ chạy được (doctest) |
| `test_truyen_nhan_gazebo.py` | 4 test pytest giữ `TRUYEN_NHAN_GAZEBO.md` đúng với code (liên kết dòng, đoạn trích, doctest, LaTeX + ảnh) |
| `kiem_gazebo_tdbao.py` | ghi `/tcp_pose` lúc tay viết trên Gazebo, so với phương trình viền Arial (tiêu chí (a)–(e), mục 6), vẽ ảnh, kết luận ĐẠT/HỎNG; `--tu-file` chấm lại mẫu đã lưu |
| `kiem_chung/` | bản hiện tại: `kiem.log`, `tdbao_gazebo.png`, `tdbao_tcp.npy` (mục 6); `xem_sai_so.log`, `xem_sai_so_gazebo.png`, `xem_sai_so_bam.png`, `xem_sai_so_bam.txt` (mục 8). Cách cũ (băm 1 mm): 7 file cùng tên thêm `_cach_cu` (`kiem_cach_cu.log`, `tdbao_gazebo_cach_cu.png`, `tdbao_tcp_cach_cu.npy`, `xem_sai_so_cach_cu.log`, `xem_sai_so_gazebo_cach_cu.png`, `xem_sai_so_bam_cach_cu.png`, `xem_sai_so_bam_cach_cu.txt`) và `kiem_cach_cu_cham_lai.log` (mẫu cách cũ chấm lại theo tiêu chí mới). Kiểm lại trên Gazebo sau khi đổi bảng DH sang Craig (08/10/2026): thư mục `craig_08_10/` (`kiem.log`, `tdbao_gazebo.png`, `tdbao_tcp.npy`, `xem_sai_so.log`, `xem_sai_so_gazebo.png`, `cham_lai_06_10.log`) |

## 2. Cách chạy

Chạy cùng `ROS_DOMAIN_ID` với canhtay_nhom7 (mặc định là 2):

```bash
cd ~/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/jazzy/setup.bash          # Humble cũng chạy được
export ROS_DOMAIN_ID=2

python3 dong_hoc_nguoc.py --chi-tinh      # chỉ tính nút + IK + vận tốc và in bảng, không gửi gì
python3 dong_hoc_nguoc.py                 # tính -> in bảng mảnh + bảng nút -> gửi 1 quỹ đạo -> thoát
python3 dong_hoc_nguoc.py --ve            # như trên + mở cửa sổ matplotlib so sánh mong muốn / Gazebo (mục 8)
python3 dong_hoc_nguoc.py --chi-tinh --ve # chỉ xem đường mong muốn + góc khớp, không cần Gazebo
```

Mã thoát:
- `0`: đã gửi xong (hoặc `--chi-tinh` tính xong). Với `--ve`: lúc đóng cửa sổ; với `--ve --luu-anh a.png`: lúc tay đã viết xong và ảnh đã lưu.
- `1`: không gửi gì. Có hai trường hợp. Một là có điểm ngoài tầm tay, khi đó in `KHONG GUI: ... ngoai tam ...`. Hai là sau 10 s không thấy ai nghe topic, khi đó in `KHONG GUI DUOC ... ROS_DOMAIN_ID = ...`; kiểm lại `ROS_DOMAIN_ID` và xem Gazebo của nhom7 đã chạy chưa (với `--ve` thì cửa sổ cũng đóng, không treo). `--ve --luu-anh` hết 600 s mà tay chưa viết xong cũng trả `1`.

`--luu-anh` chỉ dùng cùng `--ve` (thiếu `--ve` thì báo lỗi, mã thoát 2).

**Bảng mảnh (phương trình).** Sau khi tính, chương trình in **mọi mảnh** của đường bút, mỗi mảnh một dòng bắt đầu bằng `#`. 3 dòng đầu của bảng thật và một mảnh cong (lấy từ `kiem_chung/xem_sai_so.log`):

```
PHUONG TRINH MANH (s = 0..1): bac 1  C(s) = (1-s) P0 + s P1   |   bac 2  C(s) = (1-s)^2 P0 + 2s(1-s) P1 + s^2 P2
#manh vong pha  bac   dai mm doan dung | diem dieu khien (mm)
#   1    1 ha     1    15.00    6 D>D  | P0=( 149.12,  -15.01,  15.00)  P1=( 149.12,  -15.01,   0.00)
...
#  15    2 viet   2     5.37    2 ->-  | P0=( 177.43,   14.99,   0.00)  P1=( 180.93,   14.99,   0.00)  P2=( 182.77,   14.56,   0.00)
```

Các cột:
- `manh`: số thứ tự mảnh (1..125); `vong`: vòng viền chữ (1..10); `pha`: `di` = đi trên cao giữa 2 vòng, `ha` = hạ bút, `viet` = bút chạm mặt, `nhac` = nhấc bút;
- `bac`: 1 = đoạn thẳng, 2 = cong bậc 2; `dai mm`: độ dài cung của mảnh;
- `doan`: mảnh được chia thành mấy đoạn giữa 2 nút (cộng cả bảng lại = số nút − 1);
- `dung`: tay dừng (`D`, vận tốc 0) hay chạy liền (`-`) ở đầu `>` cuối mảnh: `D>D` dừng cả 2 đầu, `->-` chạy liền qua cả 2 đầu (chỗ nối trơn), `D>-` / `->D` dừng một đầu (góc nhọn, đầu/cuối vòng);
- `P0..P2`: điểm điều khiển (mm) trong phương trình của mảnh.

**Bảng nút.** Tiếp theo là **mọi nút** của quỹ đạo, mỗi nút một dòng; giữa 2 vòng viền có một dòng trống. 6 dòng đầu của bảng thật (lấy từ `kiem_chung/xem_sai_so.log`):

```
     i vong pha     t (s) |     x mm     y mm     z mm |    q1 do    q2 do    q3 do    q4 do |  w1 do/s  w2 do/s  w3 do/s  w4 do/s | manh
     0    1 di      3.000 |   149.12   -15.01    15.00 |   -12.81    27.46    56.38    87.79 |     0.00     0.00     0.00     0.00 |    -
     1    1 ha      3.125 |   149.12   -15.01    13.12 |   -12.81    28.06    56.61    87.27 |    -0.00     4.82     1.90    -4.22 |    1
     2    1 ha      3.250 |   149.12   -15.01    11.25 |   -12.81    28.66    56.85    86.74 |    -0.00     4.83     1.87    -4.27 |    1
     3    1 ha      3.500 |   149.12   -15.01     7.50 |   -12.81    29.87    57.31    85.66 |    -0.00     4.84     1.80    -4.36 |    1
     4    1 ha      3.750 |   149.12   -15.01     3.75 |   -12.81    31.09    57.75    84.56 |    -0.00     4.86     1.73    -4.45 |    1
```

Các cột:
- `i`: chỉ số nút (0..403); `vong`: vòng viền chữ thứ mấy (1..10);
- `pha`: kiểu đoạn **đi vào** nút đó (như bảng mảnh). Nút 0 là `di` (đoạn từ tư thế hiện tại tới điểm đầu);
- `t (s)`: thời điểm tới nút đó (`time_from_start`);
- `x, y, z mm`: toạ độ **mong muốn** đưa vào IK, nằm đúng trên phương trình mảnh;
- `q1..q4 do`: góc khớp 1..4 IK tính ra, đơn vị **độ** (khớp 5 = khớp 6 = 0 nên không in);
- `w1..w4 do/s`: **vận tốc khớp gửi kèm** (độ/s), bằng 0 ở chỗ tay dừng (mục 9);
- `manh`: mảnh chứa đoạn đi vào nút đó (số ở cột `manh` của bảng mảnh).

Nút cách nhau không đều: đoạn hạ bút 15 mm ở trên được chia thành 6 đoạn, dày hơn ở hai đầu (nơi vận tốc về 0) vì ở đó spline khớp lệch nhiều hơn và phải chèn nút.

Kết quả `--chi-tinh` (06/10/2026); bảng mảnh và bảng nút (404 dòng) ở giữa rút gọn thành `...`:

```
chu "TDBAO" Arial, chu hoa cao 30 mm: 10 vong, 96 manh vien (34 doan thang, 62 cong bac 2), 30 goc nhon
khung chu (z = 0): x 139.2..280.8 mm, y -15.5..15.5 mm
...
IK (bang DH): lech toi da 7.1e-07 mm; goc khop 1..4 (do) tu [-12.8  27.5  41.1  32.5] den [-0.6 57.4 59.  87.8]
NUT: 125 manh -> 404 nut (cach <= 5 mm, chen them khi spline khop lech > 0.005 mm); spline khop lech duong cong toi da 0.0049 mm; tay viet het 79 s
```

Chạy test (cả thư mục, 92 test; `MPLBACKEND=Agg` để test cửa sổ không cần màn hình):

```bash
env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
    -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg \
    bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest -q -p no:cacheprovider"
```

## 3. Bảng DH kiểu DHViz (Modified DH / Craig) của canhtay_nhom7

Mỗi hàng: `i-1_T_i = Rx(α_{i-1}) · Tx(a_{i-1}) · Rz(θ_i) · Tz(d_i)`, với `θ_i = q_i + θ_lệch_i`. Đây là quy ước của web [DHViz](https://dr-rodriguez-molina.com/dhviz/) và của các bảng DH cũ trong repo (`canhtay/KIEN_THUC_DH.md`). Cột ghi theo đúng thứ tự của DHViz.

| i | α_{i-1} (độ) | a_{i-1} (mm) | d_i (mm) | θ_i lệch (độ) | khớp |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 92.5970 | 0.000000 | joint_1 (đế, quay quanh z) |
| 2 | −90 | 10.6250 | 0 | −89.796704 | joint_2 (vai) |
| 3 | 0 | 77.7865 | 0 | −0.203296 | joint_3 (khuỷu) |
| 4 | 0 | 101.9860 | 15.5630 | 90.000000 | joint_4 (cổ tay gật lên xuống) |
| 5 | 90 | 27.2950 | 70.6860 | −91.910309 | joint_5 (xoay kìm), luôn 0 |
| 6 | 90 | 13.0722 | 5.0468 | 100.490408 | joint_6 (servo kìm), luôn 0 |
| 7 | 0 | 86.6229 | 0 | 0 | cố định: gốc khung 7 = điểm cuối |

- Khung 0 là `base_link` (gốc ở tâm mặt dưới đế, z hướng lên).
- **Khung i (1..6) nằm trên trục khớp i:** trục z của nó chính là trục khớp i, cùng chiều `<axis>` trong URDF và đúng như `goi_gui_ban/gazebo_ros2/topic/GOC_KHOP.md`. Ở q = 0: z₁ và z₅ chỉ lên, z₂ = z₃ = z₄ = +y, z₆ ≈ −x. Vì vậy góc gửi đi là góc URDF, không đổi dấu.
- Trục z₅ là trục khớp 5, tức hướng kìm; ở q = 0 kìm chĩa thẳng lên.
- **Hàng 7 cố định** đưa gốc khung 7 tới điểm cuối (chỗ hai ngón kìm chạm nhau), nên không cần thêm ma trận dụng cụ. Điểm cuối ở q = 0 là (33.242, 18.429, 428.230) mm.

**Gõ vào DHViz** (mét, radian; in bằng `python3 -c "import dong_hoc_nguoc as d; print(d.bang_dhviz())"`):

| hàng | α_{i-1} (rad) | a_{i-1} (m) | d_i (m) | θ_i (rad) | loại |
|---|---|---|---|---|---|
| 1 | 0.000000 | 0.000000 | 0.092597 | 0.000000 | R |
| 2 | −1.570796 | 0.010625 | 0.000000 | −1.567248 | R |
| 3 | 0.000000 | 0.077787 | 0.000000 | −0.003548 | R |
| 4 | 0.000000 | 0.101986 | 0.015563 | 1.570796 | R |
| 5 | 1.570796 | 0.027295 | 0.070686 | −1.604138 | R |
| 6 | 1.570796 | 0.013072 | 0.005047 | 1.753888 | R |
| 7 | 0.000000 | 0.086623 | 0.000000 | 0.000000 | cố định (hàng cuối) |

- Gõ **đủ 6 chữ số**: đầu bút lệch dưới 0.001 mm. Gõ 3 chữ số như ô nhập DHViz hiện ra thì lệch tới 1.7 mm (đo 08/10/2026).
- Nhập đúng thì ở q = 0 đầu bút ở khoảng (0.033, 0.018, 0.428) m.

**Bảng này lấy từ đâu.**
- Trước 08/10/2026, file dùng bảng **Standard DH** (`Rz(θ_i) · Tz(d_i) · Tx(a_i) · Rx(α_i)`). Bảng đó suy từ `ros2/canhtay_nhom7/urdf/canhtay.urdf.xacro`, có làm tròn trục khớp về hướng lý tưởng: trục joint_2 lệch 0.002° và joint_5 lệch 0.0014°, là nhiễu CAD. Nếu không làm tròn thì d₂ ra 8662 mm.
- Gõ nguyên bảng cũ vào DHViz thì ra cánh tay khác: ở q = 0 đầu bút ở (159.8, 102.8, 205.0) mm.
- Bảng trên **đổi thẳng** từ bảng cũ (`canhtay/KIEN_THUC_DH.md` mục 6): cặp (d, θ) giữ hàng, cặp (α, a) dời xuống hàng sau, cặp (α, a) của hàng 6 cũ thành hàng 7 cố định. Hai bảng là **cùng một cánh tay**.

Các phép kiểm (đo 08/10/2026):

| Kiểm | Kết quả | Test |
|---|---|---|
| Điểm cuối bảng mới so với bảng Standard DH cũ, 3000 tư thế ±90° | lệch 1.3e-13 mm | `test_bang_craig_cung_canh_tay_voi_bang_chuan_cu` |
| Điểm cuối so với URDF gốc, 3000 tư thế | lệch tối đa 0.017 mm | `test_bang_dh_khop_urdf_goc` |
| z khung i so với trục khớp i của URDF ở q = 0 | lệch ≤ 0.0018°, gốc khung cách trục ≤ 0.0012 mm | `test_khung_craig_nam_tren_truc_khop_urdf` |
| Bảng DHViz 6 chữ số qua công thức Craig viết riêng, 3000 tư thế | lệch tối đa 0.00085 mm | `test_bang_dhviz_go_vao_ra_dung_diem_cuoi` |
| Quỹ đạo TDBAO tính lại so với bảng cũ | 404 nút; toạ độ nút lệch 1.6e-12 mm; đường spline lệch 1.3e-6 mm | so một lần lúc đổi bảng |
| Gazebo thật chạy lại với bảng mới (headless, RTF 1.00) | ĐẠT: (a) 0.100 mm, (e) góc nhọn 0.013 mm (TB 0.002), `--ve` lúc z < 5 mm lớn nhất 0.007 mm (06/10: (e) 0.016, `--ve` 0.007) | `kiem_chung/craig_08_10/` |

Cách đổi bảng và từng phép tính có trong `GIAI_THICH_DONG_HOC_NGUOC.md` mục 1.2.

IK dùng `scipy.optimize.least_squares` cho khớp 1–4, giới hạn ±88° (URDF cho ±90°; chừa 2° để node `cong_lenh` không kẹp làm méo chữ). Có 4 khớp cho 3 tọa độ nên có vô số nghiệm. IK chọn nghiệm gần tư thế tham chiếu `[0, 45, 45, 45]°`, với trọng số rất nhỏ (`LAM = 0.01`) nên vị trí vẫn đúng tuyệt đối. Mỗi nút xuất phát từ nghiệm của nút trước, nhờ vậy quỹ đạo trơn: giữa 2 nút (cách ≤ 5 mm) góc khớp đổi tối đa 0.033 rad (đo 06/10/2026), không nhảy nghiệm. Vận tốc khớp tại mỗi nút lấy bằng đạo hàm số của chính nghiệm IK dọc đường cong (mục 9). IK lệch quá 0.01 mm thì coi là không tới được và báo lỗi.

## 4. Các hằng đổi được (đầu file `dong_hoc_nguoc.py`)

| Hằng | Mặc định | Ý nghĩa |
|---|---|---|
| `CHU` | `'TDBAO'` | chữ cần viết |
| `CAO_CHU_MM` | `30.0` | chiều cao chữ hoa (mm) |
| `TAM_CHU` | `(210.0, 0.0)` | tâm khung bao cả dòng chữ (mm) |
| `Z_NHAC` | `15.0` | độ cao nhấc bút (mm); trang 2D coi z > 10 mm là nhấc bút |
| `V_VIET` | `15.0` | tốc độ khi bút chạm mặt (mm/s); xem mục 6 vì sao không phải 20 |
| `GOC_GAY_DO` | `10.0` | chỗ nối 2 mảnh lệch hướng hơn số độ này là góc nhọn, tay dừng ở đó. "TDBAO": 30 góc nhọn 67.7°–152.8°, 66 chỗ nối trơn lệch ≤ 0.48°, nên ngưỡng nào trong 1°–60° cũng tách đúng |
| `BUOC_NUT_MM` | `5.0` | 2 nút liền nhau cách tối đa bao nhiêu mm (theo độ dài cung) |
| `DUNG_SAI_MM` | `0.005` | spline khớp giữa 2 nút lệch đường cong quá mức này thì chia đôi đoạn đó |

Lưu ý tầm với: để hướng bút tự do thì ở z = 0 tay với tới bán kính khoảng **84–330 mm**, ở z = 15 mm khoảng 100–335 mm. Đổi `TAM_CHU` hoặc `CAO_CHU_MM` quá tay thì sẽ có điểm ngoài vùng này. Khi đó IK báo `ngoai tam` và chương trình **không gửi gì**, không gửi nửa quỹ đạo.

Font Arial lấy từ `/usr/share/fonts/truetype/msttcorefonts/Arial.ttf`. Máy nào thiếu font thì chương trình báo lỗi và chỉ cách cài (`sudo apt install ttf-mscorefonts-installer`), không tự lấy font khác. Arial không có bản nét đơn, nên bút đi theo **đường viền** từng chữ (chữ rỗng).

## 5. Vì sao bút không thẳng đứng

Nếu bắt bút thẳng đứng tuyệt đối thì đầu bút chỉ chạm được z = 0 trong dải bán kính 100–136 mm, và từ đó chỉ nhấc lên được 14 mm. Không đủ chỗ cho dòng chữ dài 141.5 mm. Vì vậy hướng bút để tự do: IK chỉ ràng buộc vị trí điểm cuối, còn tư thế chọn gần `[0, 45, 45, 45]°`. Khi viết, bút nghiêng khoảng 3–49° so với phương thẳng đứng.

## 6. Kết quả kiểm trên Gazebo (06/10/2026)

Mỗi lần chạy headless riêng (lần 1, 2: domain 79, `GZ_PARTITION=kiem_tdbao`; lần 3: domain 81, `GZ_PARTITION=kiem_net_cong`, `headless:=true ve_2d:=false`), không đụng hai phiên Gazebo đang dùng (domain 1, 2). `kiem_gazebo_tdbao.py` ghi `/tcp_pose` trong lúc tay viết rồi so với viền Arial lấy từ phương trình. Tiêu chí:

- (a) mọi mẫu z < 5 mm cách viền chữ ≤ 1.5 mm;
- (b) mọi điểm viền chữ (lấy mẫu 1 mm, kể cả đỉnh góc) có mẫu z < 3 mm cách ≤ 1.5 mm;
- (c) ≥ 90% mẫu z < 5 mm có |z| ≤ 1 mm;
- (d) z lớn nhất trong [13, 18] mm;
- (e) mỗi đỉnh góc nhọn (30 đỉnh) có mẫu z < 1 mm cách ≤ 0.10 mm (không cắt góc).

| | Lần 1: `V_VIET = 20` (cách cũ) | Lần 2: `V_VIET = 15` (cách cũ) | Lần 3: phương trình + vận tốc (bản hiện tại) |
|---|---|---|---|
| RTF Gazebo (đo trước khi chạy) | 0.83 | 0.66 | 1.00 |
| Số điểm quỹ đạo / thời gian viết | 1163 điểm / 65 s | 1163 điểm / 78 s | 404 nút / 79 s (78.7 s) |
| Số mẫu `/tcp_pose` ghi được | 61367 | 64027 | 86800 |
| (a) mẫu gần mặt xa viền nhất | 0.258 mm, OK | 0.259 mm, OK | 0.100 mm, OK |
| (b) điểm viền xa mẫu nhất | 0.096 mm, OK | 0.065 mm, OK | 0.016 mm, OK |
| (c) tỉ lệ \|z\| ≤ 1 mm | **0.888, FAIL** | **0.912, OK** | **0.922, OK** |
| (d) z lớn nhất | 15.00 mm, OK | 15.00 mm, OK | 15.00 mm, OK |
| (e) đỉnh góc nhọn xa mẫu nhất | (không còn mẫu để chấm) | **0.369 mm, FAIL** (TB 0.155 mm; chấm lại) | **0.016 mm, OK** (TB 0.002 mm) |
| Kết luận | HỎNG | ĐẠT theo (a)–(d); chấm lại có (e): **HỎNG** | **ĐẠT** |

Lần 2 chạy trước khi có tiêu chí (e). Hàng (e) của lần 2 là chấm lại mẫu đã lưu (`kiem_chung/tdbao_tcp_cach_cu.npy`, 53331 mẫu từ lúc bút chạm mặt lần đầu) bằng `--tu-file`, log ở `kiem_chung/kiem_cach_cu_cham_lai.log`. Chấm lại theo viền mới (lấy từ phương trình, có đủ đỉnh góc) thì (a) = 0.248 mm, (b) = 0.369 mm, (c) = 0.912, (d) = 15.00 mm, (e) = 0.369 mm FAIL, kết luận HỎNG, mã thoát 1.

**Vì sao lần 1 trượt (c), và vì sao chỉ hạ `V_VIET`.** Tay không hề trễ: z thấp nhất là −0.006 mm, và trong lúc đang viết (xy đang di chuyển) 100% mẫu có |z| ≤ 0.17 mm. Mọi mẫu nằm trong dải 1 < z < 5 mm đều rơi vào lúc hạ hoặc nhấc bút, khi xy đứng yên. Tiêu chí (c) tính theo thời gian, nên 20 lần hạ/nhấc bút (mỗi lần đi qua dải 1–5 mm hết 4 mm / 15 mm/s ≈ 0.27 s) kéo tỉ lệ xuống, **kể cả với quỹ đạo lệnh lý tưởng**. Tính trên quỹ đạo lệnh: ở `V_VIET = 20` tỉ lệ lý tưởng là 0.888, trùng với số đo trên Gazebo (0.8883). Viết chậm hơn thì thời gian bút chạm mặt dài ra: ở `V_VIET = 15` tỉ lệ lý tưởng là 0.913, đo được 0.912. Tiêu chí kiểm và `controllers.yaml` không đổi.

**Vì sao lần 2 trượt (e).** Cách cũ lấy mẫu viền đều 1 mm rồi nối thẳng, điểm 1 mm không rơi đúng đỉnh góc nên đường lệnh cắt góc (tính trên lệnh: đỉnh cách đường lệnh tối đa 0.363 mm); Gazebo bám đúng đường lệnh đó nên đỉnh xa mẫu nhất 0.369 mm. Lần 3 có nút đúng tại 30 đỉnh, vận tốc 0 ở đó: (e) còn 0.016 mm (mục 9).

Ảnh `kiem_chung/tdbao_gazebo.png` (lần 3; ảnh cách cũ ở `kiem_chung/tdbao_gazebo_cach_cu.png`):

![canhtay_nhom7 viết TDBAO trên Gazebo](kiem_chung/tdbao_gazebo.png)

Cách đọc ảnh:
- dải xám dày là viền Arial;
- chấm xám đậm mảnh là đoạn đi trên cao (z ≥ 5 mm);
- chấm màu là mẫu z < 5 mm, tô theo z.

Chữ đọc xuôi "TDBAO", không lật, không ngược. Chấm đỏ là các điểm hạ/nhấc bút (z 1–5 mm). Nét viết ở z ≈ 0 có màu gần trùng màu dải xám, nên phải phóng to mới thấy: đó là một vệt sáng chạy đúng giữa dải xám ở mọi vòng. Số (a), (b), (e) ở trên mới là bằng chứng định lượng.

Muốn kiểm lại trên Gazebo của mình: chạy `kiem_gazebo_tdbao.py` **trước**, cùng `ROS_DOMAIN_ID`, rồi mới chạy `dong_hoc_nguoc.py`. Cả hai lệnh phải chạy sau khi đã `source` ROS:

```bash
source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=<domain Gazebo thử>
python3 kiem_gazebo_tdbao.py > kiem.log 2>&1 &
sleep 3; python3 dong_hoc_nguoc.py; wait; cat kiem.log
```

Chấm lại mẫu đã lưu, không cần ROS, không ghi đè gì trong `kiem_chung/`:

```bash
python3 kiem_gazebo_tdbao.py --tu-file kiem_chung/tdbao_tcp.npy
```

## 7. Xem trên trang 2D

Trang vẽ 2D của nhom7 (node `ve_2d`, `http://<IP máy robot>:8002/` với domain 2) vẽ đường `/tcp_pose` nhìn từ trên xuống. Trên trang:
- nét viết z ≈ 0 hiện **đen**; nếu cao hơn một chút thì ngả xanh, thấp hơn thì ngả cam/đỏ;
- đoạn nhấc bút 15 mm (z > 10 mm) hiện **xám đứt**;
- chữ "TDBAO" đọc xuôi, nằm trong khung x 139–281 mm, y −15.5…15.5 mm.

Bấm "Lượt mới" trước khi chạy để xóa nét của người trước.

## 8. Xem sai số trên matplotlib (`--ve`)

`python3 dong_hoc_nguoc.py --ve` tính nút + IK + vận tốc, in bảng, gửi quỹ đạo, rồi mở một cửa sổ matplotlib (code ở `xem_sai_so.py`) nhìn mặt z = 0 từ trên xuống (x sang phải, y lên trên, mm). Cửa sổ bắt đầu nghe `/tcp_pose` **trước** khi gửi quỹ đạo nên không sót mẫu đầu. Đường đỏ hiện dần, cập nhật 4 lần/giây; bấm chuột được cả lúc tay đang viết; viết xong cửa sổ vẫn mở để soi, đóng cửa sổ thì chương trình thoát. `--chi-tinh --ve` chỉ vẽ đường mong muốn và góc khớp, không cần Gazebo.

**Màu và nét:**
- **XANH** (nét dày) là **đường cong mong muốn**, vẽ thẳng từ phương trình từng mảnh (điểm cách nhau ≤ 0.25 mm trên khúc cong), không phải nối thẳng các nút. **Chấm xanh** là các **nút** `P[i]` đưa vào IK (bảng nút trong terminal): dày ở sát góc nhọn, thưa ở đoạn thẳng. **ĐỎ** (nét mảnh, nằm trên) là toạ độ **thực tế** Gazebo đọc từ `/tcp_pose`.
- Nét liền là bút chạm mặt (xanh: z = 0; đỏ: mẫu z < 5 mm). Nét đứt là nhấc bút.
- **Xám chấm** là đoạn tay đi từ tư thế cũ tới điểm đầu quỹ đạo. Đoạn này không nằm trên đường mong muốn nên **không tính sai số**; chỉ tính từ lúc tay đã tới gần điểm đầu (≤ 2 mm) và bắt đầu rời xa nó.
- Vòng tròn đỏ là đầu tay hiện tại.

**Cách bấm:** bấm chuột trái vào một nét. Nét đỏ được ưu tiên (mẫu Gazebo gần chỗ bấm nhất, trong 8 pixel); không trúng nét đỏ thì lấy chỗ gần nhất trên đường cong xanh. Ô chữ phía dưới hiện (tới 10 dòng):
- đoạn A → B của quỹ đạo (đoạn j là phần đường cong từ nút `P[j]` tới `P[j+1]`): số đoạn, vòng, pha, thời điểm t tại A và B;
- toạ độ A, B (mm) và góc khớp IK `q_A`, `q_B`, góc xoay `Δq = q_B − q_A` (độ, khớp 1..4);
- **vận tốc khớp gửi kèm** `ω_A`, `ω_B` (độ/s);
- **phương trình mảnh** chứa đoạn đó: số mảnh, loại (đoạn thẳng / cong bậc 2), độ dài, khoảng s của đoạn, công thức `C(s)` và các điểm điều khiển P₀, P₁ (, P₂);
- bấm nét xanh: điểm bấm trên đường mong muốn (đúng trên phương trình) và tham số `s` của nó;
- bấm nét đỏ: toạ độ mẫu Gazebo, điểm gần nhất trên **đường cong** mong muốn (kèm `s`) và **sai số** (mm, kèm dx, dy, dz). Sai số đo tới chính đường cong, không tới dây cung giữa 2 nút. Trên hình có vệt xanh mờ đánh dấu đoạn A → B (chạy theo đường cong), chữ A/B, dấu × ở chỗ bấm và vectơ sai số đen.

Cùng nội dung đó in ra terminal để chép lại. Bấm vào chỗ trống thì xoá đánh dấu.

**Thanh công cụ** của matplotlib: kính lúp để phóng to vùng chọn, mũi tên 4 chiều để kéo, ngôi nhà để về khung đầu. Khi đang bật kính lúp hoặc kéo thì bấm chuột không chọn nét. **Ô tick** ở góc phải dưới ẩn/hiện từng màu (ẩn xanh thì ẩn cả chấm nút); nét đang ẩn thì không bấm trúng.

**Dòng trạng thái** (ngay trên ô chữ) ghi giai đoạn (đang viết / ĐÃ VIẾT XONG), số mẫu Gazebo đã tính, sai số tới đường mong muốn trung bình và lớn nhất, và lớn nhất riêng lúc z < 5 mm. Mẫu cách mẫu trước dưới 0.05 mm bị bỏ (tay gần như đứng yên), nên số mẫu nhỏ hơn số bản tin `/tcp_pose`.

`--ve --luu-anh a.png` không mở cửa sổ: ghi tới khi tay viết xong (dừng cách điểm cuối ≤ 1 mm liền 2 s, tối đa 600 s), lưu ảnh rồi in dòng trạng thái. Dùng để kiểm không cần màn hình.

### Kết quả trên Gazebo thật (06/10/2026, bản phương trình + vận tốc)

Chạy headless riêng (domain 81, `GZ_PARTITION=kiem_net_cong`, `headless:=true ve_2d:=false`), không đụng phiên domain 1, 2. RTF đo trước khi chạy: 1.00. Lần 1 chạy cùng lúc với `kiem_gazebo_tdbao.py` (lần 3 ở mục 6).

| | Lần 1: `--ve --luu-anh` (tay bắt đầu từ tư thế spawn) | Lần 2: bấm thật (tay bắt đầu từ cuối lần 1) |
|---|---|---|
| Kết thúc | `ĐÃ VIẾT XONG`, mã thoát 0 | `ĐÃ VIẾT XONG`, mã thoát 0 |
| Mẫu "đi từ tư thế cũ" (xám, không tính) | có (từ tư thế spawn) | 1651 mẫu |
| Mẫu Gazebo tính sai số | 20137 | 20173 |
| Sai số tới đường mong muốn: TB / lớn nhất | 0.002 mm / 0.007 mm | 0.002 mm / 0.007 mm |
| Lớn nhất lúc z < 5 mm | **0.007 mm** | **0.007 mm** |

Cách cũ (1163 điểm, chỉ positions, cùng cách đo) là TB 0.002 mm / lớn nhất 0.056 mm, lúc z < 5 mm lớn nhất 0.036 mm (`kiem_chung/xem_sai_so_cach_cu.log`); số đó đo tới đường gấp khúc nối các điểm lệnh, còn bản hiện tại đo tới đường cong vẽ từ phương trình.

Lần 1 in đủ 125 dòng mảnh và 404 dòng nút, `IK (bang DH): lech toi da 7.1e-07 mm`, `DA GUI 404 diem (kem van toc)`; log đầy đủ ở `kiem_chung/xem_sai_so.log`. Dòng trạng thái cuối:

```
ĐÃ VIẾT XONG · 20137 mẫu Gazebo · sai số tới đường mong muốn: TB 0.002 mm, lớn nhất 0.007 mm (lúc z < 5 mm: lớn nhất 0.007 mm)
```

Ảnh lần 1 `kiem_chung/xem_sai_so_gazebo.png`: chữ "TDBAO" đọc xuôi, đường cong xanh dày có chấm nút, nét đỏ mảnh chồng khít ở mọi vòng, đoạn nhấc bút xanh và đỏ đều là nét đứt, đoạn xám chấm đi từ tư thế spawn tới điểm đầu (149.1, −15.0) mm.

![Lần 1: mong muốn (xanh) và Gazebo (đỏ) chồng khít](kiem_chung/xem_sai_so_gazebo.png)

Lần 2: viết xong thì phóng to quanh giữa đoạn cong thứ 4 của vòng 9 (vòng ngoài chữ O) rồi bấm vào mẫu đỏ gần điểm giữa đoạn nhất. Khung đặt 8 × 6 mm nhưng hiện khoảng 16 × 6 mm, vì trục x/y giữ cùng tỉ lệ nên x tự nới cho vừa khung vẽ. Vệt xanh mờ A → B cong theo chữ O. Sai số chỗ bấm chỉ 0.002 mm nên vectơ sai số ngắn hơn 1 pixel, không thấy trên ảnh. Ảnh `kiem_chung/xem_sai_so_bam.png`:

![Lần 2: bấm vào mẫu Gazebo trên khúc cong chữ O, hiện đoạn A -> B, góc + vận tốc khớp, phương trình mảnh và sai số](kiem_chung/xem_sai_so_bam.png)

Chữ thông tin khi bấm (`kiem_chung/xem_sai_so_bam.txt`, giống hệt ô chữ trên ảnh và dòng in ra terminal):

```
Đoạn #340: điểm 339 → 340 · vòng 9 · viết · t = 64.79 → 65.08 s
  A = ( 252.425,    3.801,    0.000) mm   q_A = [  -3.32,   48.26,   47.01,   45.45] độ
  B = ( 253.698,    7.818,    0.000) mm   q_B = [  -2.40,   48.64,   46.78,   44.86] độ
  góc khớp xoay A → B: Δq = [  +0.92,   +0.38,   -0.24,   -0.59] độ   (khớp 1..4; khớp 5 = khớp 6 = 0)
  vận tốc khớp gửi kèm: ω_A = [   3.39,    0.82,   -0.51,   -1.28] độ/s   ω_B = [   3.13,    1.92,   -1.19,   -2.97] độ/s
Mảnh #102 (cong bậc 2, dài 12.68 mm; đoạn này s = 0.301 → 0.639): C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂
  P₀ = (252.062, -0.403, 0.000)   P₁ = (252.062, 7.069, 0.000)   P₂ = (256.070, 11.293, 0.000)
Gazebo (mẫu bấm) = (252.943, 5.893, -0.002) mm
  điểm gần nhất trên đường mong muốn = (252.944, 5.893, 0.000) mm   (s = 0.469)
  sai số = 0.002 mm  (dx -0.001, dy -0.000, dz -0.002 mm)
```

Ảnh và chữ của cách cũ vẫn giữ ở `kiem_chung/xem_sai_so_gazebo_cach_cu.png`, `kiem_chung/xem_sai_so_bam_cach_cu.png`, `kiem_chung/xem_sai_so_bam_cach_cu.txt`.

## 9. Đi theo phương trình đường cong (cách 1, 06/10/2026)

**Vì sao.** Cách cũ lấy điểm trên viền chữ rồi bỏ phương trình: lấy mẫu lại đều 1 mm, nối các điểm bằng đoạn thẳng (1163 điểm), giải IK từng điểm và chỉ gửi `positions`. Có hai cái dở:
- điểm 1 mm không rơi đúng đỉnh góc nên **cắt góc nhọn**: tính trên đường lệnh, đỉnh cách đường lệnh tối đa 0.363 mm (TB 0.147 mm); trên Gazebo đo được 0.369 mm (tiêu chí (e), mục 6);
- chỉ có positions thì `joint_trajectory_controller` nối **thẳng trong không gian khớp** giữa 2 điểm, vận tốc khớp nhảy ở mỗi điểm.

**Phương trình.** Font TrueType lưu viền chữ bằng các mảnh Bézier: đoạn thẳng `C(s) = (1 − s)·P₀ + s·P₁` và cong bậc 2 `C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂`, s = 0..1; đạo hàm `C′(s)` cho hướng tiếp tuyến. "TDBAO" có 96 mảnh (34 thẳng, 62 cong), mỗi vòng nối tiếp tuyệt đối. Ở 96 chỗ nối giữa 2 mảnh: 30 chỗ là góc nhọn (lệch hướng 67.7°–152.8°), 66 chỗ nối trơn (lệch ≤ 0.48°). Code giữ nguyên các phương trình này tới lúc chọn nút (`manh_chu`, `Manh`, `duong_but`).

**Chọn nút thích nghi.** Mỗi mảnh chia đều theo độ dài cung, mỗi đoạn ≤ 5 mm. Với mỗi đoạn, chương trình tính đúng spline bậc 3 mà controller sẽ chạy giữa 2 nút (`hermite_khop`), đưa qua FK rồi đo khoảng cách 3D (kể cả z) tới phương trình (`lech_noi_suy`); lệch > 0.005 mm thì chèn nút ở giữa và thử lại. Đỉnh góc nhọn luôn là một nút vì nó là đầu mảnh. Đo 06/10/2026, so với chia **đều** (không chèn), chỉ tính phần viết:

| Cách chọn nút | Số nút cả quỹ đạo | Spline khớp lệch đường cong tối đa (phần viết) |
|---|---|---|
| đều ≤ 1 mm | 1287 | 0.0037 mm |
| đều ≤ 2 mm | 676 | 0.0147 mm |
| đều ≤ 3 mm | 471 | 0.0343 mm |
| đều ≤ 5 mm | 305 | 0.1122 mm |
| đều ≤ 8 mm | 207 | 0.2103 mm |
| **thích nghi ≤ 5 mm, chèn khi > 0.005 mm** | **404** | **0.0049 mm** (cả quỹ đạo) |

Chia đều thì lệch lớn nằm ở đoạn sát góc nhọn: ở đó vận tốc về 0 nên spline khớp cắt vào trong. Thích nghi chỉ chèn nút ở những chỗ đó: 404 nút (265 đoạn viết), 2 nút liền nhau cách 0.53–5.00 mm, tính hết khoảng 3 s.

**Vận tốc khớp.** Tại mỗi nút, vận tốc khớp lấy bằng đạo hàm số của chính nghiệm IK dọc tiếp tuyến đường cong (`van_toc_khop`): `q̇ = v · (IK(p + ε·h) − IK(p − ε·h)) / (2ε)`, với h là hướng tiếp tuyến, v là tốc độ viết. Cách này giữ đúng nghiệm mà IK chọn (4 khớp cho 3 toạ độ). Ở chỗ nối trơn giữa 2 mảnh, h là trung bình 2 tiếp tuyến. Vận tốc bằng 0 ở 30 góc nhọn, ở đầu/cuối vòng và hai đầu mỗi đoạn hạ/nhấc/đi: tổng cộng 62 nút có vận tốc 0, kể cả nút đầu và nút cuối. Vận tốc khớp lớn nhất 0.309 rad/s (URDF cho 2 rad/s).

**Controller.** `joint_trajectory_controller` của Jazzy nối **spline bậc 3** giữa 2 điểm khi điểm có cả positions và velocities (chỉ positions thì nối tuyến tính). Với cấu hình mặc định (`allow_nonzero_velocity_at_trajectory_end = false`), **điểm cuối phải có vận tốc 0**, nếu không controller từ chối cả lệnh và tay đứng yên. Vì vậy mỗi điểm gửi 6 positions + 6 velocities (khớp 5, 6 = 0) và điểm cuối có vận tốc 0 (test `test_tao_lenh_du_6_khop_kem_van_toc`). Node `cong_lenh` của nhom7 chỉ kẹp positions, velocities đi qua nguyên.

**So sánh trên Gazebo** (số từ `kiem_chung/kiem_cach_cu_cham_lai.log` và `kiem_chung/kiem.log`):

| | Cách cũ (băm 1 mm, chỉ positions) | Cách 1 (phương trình + vận tốc) |
|---|---|---|
| Số điểm / nút gửi đi | 1163 | 404 |
| Thời gian viết | 78 s | 79 s (78.7 s) |
| (e) đỉnh góc nhọn xa mẫu: TB / lớn nhất | 0.155 mm / **0.369 mm, FAIL** | 0.002 mm / **0.016 mm, OK** |
| (a) mẫu gần mặt xa viền nhất | 0.248 mm | 0.100 mm |
| (c) tỉ lệ \|z\| ≤ 1 mm | 0.912 | 0.922 |
| Kết luận | HỎNG | ĐẠT |

Ghi chú về (a): tiêu chí này đo từ mỗi mẫu tới **điểm** viền gần nhất trên lưới 0.2 mm, nên không thể xuống dưới khoảng 0.1 mm (một nửa bước lưới). 0.100 mm của cách 1 là sàn đo đó, không phải sai số của tay. Đo cùng mẫu tới viền lấy dày 0.01 mm thì mẫu z < 5 mm xa viền nhất **0.0076 mm**, khớp với sai số cửa sổ `--ve` (lớn nhất 0.007 mm, mục 8).
