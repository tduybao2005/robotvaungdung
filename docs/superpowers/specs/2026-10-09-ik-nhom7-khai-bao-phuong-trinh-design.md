# Động học ngược canhtay_nhom7: khai báo sẵn phương trình chữ, dừng từng mảnh, cửa sổ 3D — thiết kế

Ngày: 09/10/2026. Trạng thái: user đã chọn "cách 1" trong chat. Spec này chờ user xem lại.

## 1. Vấn đề

`canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (bản Bézier, đã commit ở b41f061) đi qua quá nhiều bước trước khi tới động học ngược. Lúc chạy, nó đọc font Arial, tách thành mảnh Bézier, dựng bảng độ dài cung và chọn nút thích nghi. Sau đó nó tính vận tốc khớp bằng đạo hàm số của IK, kiểm spline Hermite rồi chèn thêm nút, và cuối cùng gửi một quỹ đạo 404 điểm trong một lần. Thầy muốn bài **xoáy vào động học ngược**.

Cửa sổ `xem_sai_so.py` chỉ có 2D và vẽ lại mỗi 250 ms. Trong 250 ms tay đã đi qua mấy nút liền, nên vệt đỏ trông như nhảy cóc từ nút 1 sang nút 4–5.

## 2. Đã chốt với user (09/10/2026)

- **Toạ độ khai báo sẵn**: phương trình viền chữ "TDBAO" lấy từ font một lần, rồi ghi thành bảng số trong code. Bảng có 96 mảnh, mỗi mảnh là các điểm điều khiển P₀, P₁ (thêm P₂ nếu cong), mm, trên mặt z = 0. Chương trình chính không đọc font nữa.
- **Mỗi mảnh**:
  1. lấy điểm cách ≤ 0.5 mm trên `C(s)`;
  2. chạy IK cho từng điểm;
  3. gửi cả mảnh trong một lệnh;
  4. tay đi liền theo đường cong và **dừng ở cuối mảnh**;
  5. đọc `/tcp_pose` (cả vệt lúc chạy);
  6. vẽ lên cửa sổ, rồi mới sang mảnh sau.
- **Tốc độ giữ nguyên**: viết, hạ và nhấc bút 15 mm/s, đi trên cao 40 mm/s.
- **Cửa sổ 3D xoay bằng chuột** gồm 2 khung:
  - khung trái: cả cánh tay, có que nối các khớp (FK theo bảng DH với góc IK);
  - khung phải: phóng vào chữ, nét xanh là đường mong muốn, vệt đỏ là Gazebo;
  - một ô chữ hiện thông tin mảnh đang chạy, thay cho chức năng bấm vào nét của bản 2D.
- **Bản cũ**: user chọn "commit bản cũ rồi ghi đè". Đã commit ở b41f061, gồm 92 test, 2 file giải thích, bằng chứng `kiem_chung/` và các plan/spec 06–08/10.
- File `.md` ghi lệnh mở 2 terminal (Gazebo + chương trình vẽ).

Giữ nguyên, không đổi:
- bảng DH Craig 7 hàng, FK, Jacobi, IK `least_squares`, `bang_dhviz()`;
- chữ "TDBAO" Arial cao 30 mm, tâm (210, 0);
- giới hạn IK ±88°: URDF cho ±90°, chừa 2° để `cong_lenh` không phải kẹp. TDBAO dùng tối đa q4 ≈ 87.8°, nên cận này không chặn điểm nào;
- khớp 5 = khớp 6 = 0, gửi vào `/arm_controller/joint_trajectory` qua `cong_lenh`;
- gói ROS, URDF, Gazebo, `controllers.yaml`.

## 3. Số đã đo trước khi thiết kế (09/10/2026)

- Viền chữ dài 782 mm. Hạ và nhấc bút 300 mm, đi trên cao 143 mm. Đường bút có 125 mảnh: 9 đi, 10 hạ, 96 viết, 10 nhấc.
- Lấy điểm cách ≤ 0.5 mm thì tổng cộng có khoảng **2514 điểm IK**. IK 830 điểm mất 1.7 s, nên cả bộ khoảng 5 s.
- Controller (lệnh chỉ có positions) nối **thẳng trong không gian khớp** giữa 2 điểm. Đo trên các đoạn thẳng của chữ, độ lệch khỏi đường thẳng Descartes như sau:
  - 2 điểm cách 1 mm: lệch 0.0008 mm;
  - cách 5 mm: lệch 0.019 mm.

  Với 0.5 mm, lệch nhỏ hơn 0.001 mm.
- 30 góc nhọn đều là chỗ nối giữa 2 mảnh. Tay dừng ở cuối mỗi mảnh, nên không cắt góc. Bản băm 1 mm cũ chạy liền qua góc và cắt góc tới 0.369 mm.
- Ví dụ mảnh #15 (chữ D, cong, dài 5.37 mm):
  - lấy 11 đoạn trên `C(s)`;
  - đầu mảnh (177.430, 14.987, 0), q = (−1.113, 34.413, 55.853, 74.167)°;
  - cuối mảnh (182.773, 14.561, 0), q = (−1.214, 35.000, 55.391, 72.326)°;
  - tới cuối mảnh ở t = 0.358 s.

## 4. Thiết kế

### 4.1 File trong `canhtay_nhom7/dong_hoc_nguoc/` sau khi đổi

| File | Nội dung |
|---|---|
| `toa_do_tdbao.py` | **BẢNG KHAI BÁO**: `VONG_1` … `VONG_10` (T 1 vòng, D 2, B 3, A 2, O 2). Mỗi vòng là list mảnh, mỗi mảnh là list 2 hoặc 3 điểm `(x, y)` mm, 3 chữ số thập phân. Có `CHU_TDBAO = [VONG_1, …, VONG_10]`. Comment đầu file giải thích P₀/P₁/P₂ và hai công thức `C(s)`, ghi file này sinh một lần bằng `tao_toa_do_tdbao.py` ngày nào, và chương trình chính không đọc font. |
| `tao_toa_do_tdbao.py` | Script chạy **một lần**: font Arial → mảnh Bézier (matplotlib `TextPath.iter_bezier`, cùng cách bản cũ: chữ hoa cao 30 mm, tâm khung (210, 0), bỏ mảnh dài 0) → ghi `toa_do_tdbao.py`. Chỉ dùng khi muốn đổi chữ. `dong_hoc_nguoc.py` **không import** file này. |
| `dong_hoc_nguoc.py` | Chương trình chính, chia khối BƯỚC 1–6 (mục 4.2). |
| `xem_3d.py` | Cửa sổ matplotlib 3D (mục 4.4). |
| `test_dong_hoc_nguoc.py`, `test_xem_3d.py` | Test mới (mục 5). |
| `README.md` | Viết lại ngắn: luồng mới, bảng DH (độ/mm + bảng gõ DHViz), **IK `least_squares` là gì** (mục 4.5), cách chạy, mã thoát, lệnh test. |
| `CHAY_2_TERMINAL.md` | Lệnh 2 terminal (mục 4.6). |
| `kiem_chung/` | Bằng chứng Gazebo mới: log terminal + ảnh PNG cửa sổ 3D. |

**Xoá khỏi thư mục**, nhưng vẫn còn trong b41f061: `xem_sai_so.py`, `kiem_gazebo_tdbao.py`, `ve_hinh_giai_thich.py`, `GIAI_THICH_DONG_HOC_NGUOC.md`, `TRUYEN_NHAN_GAZEBO.md`, `hinh_giai_thich/`, `kiem_chung/` cũ và 5 file test cũ. Hai file giải thích trỏ tới số dòng của code cũ, nên giữ lại thì sẽ sai. Phần IK trong đó được viết gọn lại vào README.

### 4.2 `dong_hoc_nguoc.py`

- **BƯỚC 1 – Bảng DH + FK + Jacobi**: giữ nguyên `BANG_DH_DO`, `_A_dh`, `khung_dh`, `diem_cuoi`, `jacobi`, `bang_dhviz`.
- **BƯỚC 2 – IK 1 điểm**: giữ nguyên `dong_hoc_nguoc(p, q_dau)`, gồm `GIOI_HAN` ±88°, `Q_THAM_CHIEU`, `LAM`, `SAI_SO_MM`.
- **BƯỚC 3 – Đường bút từ bảng khai báo**: `duong_but(chu=toa_do_tdbao.CHU_TDBAO)` trả list 125 `Manh`. Mỗi `Manh` gồm: `C` (n+1 × 3 mm), `vong`, `pha` (`di`/`ha`/`viet`/`nhac`), `v` (mm/s). Với mỗi vòng:
  1. đi trên cao từ trên điểm đầu vòng trước tới trên điểm đầu vòng này, ở z = 15 (vòng 1 không có bước này);
  2. hạ bút (z 15 → 0);
  3. các mảnh viền ở z = 0;
  4. nhấc bút (z 0 → 15).

  Hạ, nhấc và đi đều là đoạn thẳng 2 điểm suy ra từ điểm đầu vòng.
- **BƯỚC 4 – Lấy điểm + IK** (tính hết **trước khi** gửi; có điểm ngoài tầm thì báo lỗi và không gửi gì):
  - `bezier(C, s)`: công thức tổng Bernstein, như bản cũ.
  - `diem_tren_manh(C, buoc=0.5)`:
    - n = max(1, ⌈bậc · max_k |P_{k+1} − P_k| / buoc⌉). Vì |C′(s)| ≤ bậc · max_k |P_{k+1} − P_k| nên 2 điểm liền nhau cách ≤ buoc (chia theo độ dài đa giác thì có mảnh cong cách tới ~1 mm);
    - s chia đều n đoạn, trả `C(s)` với (n+1) điểm;
    - điểm đầu và điểm cuối trùng đúng P₀ và P_cuối.
  - `tinh_ca_chu(manh, q_dau)` trả list `LenhManh`, mỗi phần tử gồm `manh`, `P` (n+1 × 3), `Q` (n+1 × 4 rad), `t` (n+1, s). Cách tính:
    - IK từng điểm, khởi đầu từ nghiệm điểm trước;
    - `t[0] = 0`, `t[j] = t[j−1] + |P[j] − P[j−1]| / v`.
  - Thêm một lệnh đầu tiên, **"về điểm đầu"**: 1 điểm tới trên điểm đầu vòng 1 (z = 15) trong `T_DAU` = 3 s, từ tư thế hiện tại. Lệnh này không tính sai số. Tổng cộng 126 lệnh.
- **BƯỚC 5 – Nối Gazebo** (lớp `KetNoiGazebo`):
  - publisher `/arm_controller/joint_trajectory`;
  - subscriber `/tcp_pose` chạy ở luồng nền, ghi mẫu `(stamp giây sim, x, y, z mm)`, cách join luồng như `GhiTcp` cũ;
  - `tao_lenh(Q, t)`: 6 tên khớp, chỉ có positions (khớp 5, 6 = 0), bỏ điểm j = 0 (chỗ tay đang đứng);
  - `gui(lenh)`;
  - `cho_dung(T, cho)`: trả vệt mẫu từ lúc gửi tới lúc dừng. `cho(giây)` là hàm giữ cửa sổ sống (`plt.pause`) hoặc `time.sleep` khi không có cửa sổ.

  Hàm thuần `da_dung(mau, t_gui, T)` quyết định "đã dừng", để test được không cần ROS. Điều kiện:
  - mẫu mới nhất có stamp ≥ `t_gui + T`, theo **giờ sim** (stamp của `/tcp_pose` là giờ Gazebo, nên RTF < 1 vẫn đúng);
  - các mẫu trong `CUA_SO_DUNG_S` = 0.1 s sim gần nhất xê dịch ≤ `DUNG_YEN_MM` = 0.005 mm.

  Ba ngưỡng sẽ đo lại trên Gazebo:
  - `CUA_SO_DUNG_S`, `DUNG_YEN_MM`: cách đo ghi trong plan;
  - hạn chờ: 10 s + 4·T giờ thật. Quá hạn thì in lỗi và thoát 1.

  Chưa có mẫu `/tcp_pose` nào sau 10 s, hoặc không ai nghe topic lệnh, thì thoát 1 với lời nhắc kiểm `ROS_DOMAIN_ID` / Gazebo.
- **BƯỚC 6 – Vòng chính**, đọc như mô tả của user:

  ```python
  for k, lenh in enumerate(cac_lenh):
      ket_noi.gui(tao_lenh(lenh.Q, lenh.t))
      vet = ket_noi.cho_dung(lenh.t[-1], cho=xem.cho)        # tay di roi DUNG
      g = vet[-1]                                             # diem dung doc ve tu /tcp_pose
      xem.ve_manh(k, vet); xem.dat_tay(lenh.Q[-1]); xem.hien(chu_manh(k, lenh, vet))
      print(chu_manh(k, lenh, vet))
  ```

- **Đánh số**: lệnh 0 = "về điểm đầu", lệnh 1..125 = mảnh 1..125 của đường bút. Ô chữ và terminal ghi "lệnh k/125"; lệnh 0 ghi "về điểm đầu".
- **In ra terminal**:
  - Lúc đầu in tóm tắt: số vòng/mảnh, khung chữ, IK lệch tối đa, góc khớp nhỏ/lớn nhất, số điểm IK, thời gian di chuyển dự kiến.
  - Sau mỗi lần dừng in một dòng: lệnh k/125, vòng, pha, bậc, dài, số điểm IK, đích (x, y, z), q1..q4 (độ), điểm đo (x, y, z), **sai số điểm dừng** (|đo − đích|) và **sai số vệt** (khoảng cách lớn nhất từ mẫu tới đường cong của mảnh). Lệnh "về điểm đầu" không có sai số vệt.
  - Hết thì in tổng kết: sai số điểm dừng lớn nhất, sai số vệt lớn nhất lúc z < 5 mm, thời gian chạy.
- **Tuỳ chọn dòng lệnh**:
  - không cờ: gửi + đợi + in, không mở cửa sổ;
  - `--ve`: như trên + cửa sổ 3D, chạy xong vẫn giữ cửa sổ tới khi user đóng;
  - `--chi-tinh`: chỉ tính + in tóm tắt, không ROS;
  - `--chi-tinh --ve`: mở cửa sổ 3D, que cánh tay đi qua cuối từng mảnh, không có vệt đỏ;
  - `--ve --luu-anh a.png`: backend Agg, chạy hết rồi lưu ảnh, dùng để lấy bằng chứng khi không có màn hình.
- **Mã thoát**: 0 = xong; 1 = ngoài tầm / không nối được / quá hạn chờ dừng; 2 = sai cờ.

### 4.3 Vì sao tay đi cong mà không cần vận tốc khớp

IK chỉ trả lời "đầu bút ở p thì góc khớp là bao nhiêu" cho từng điểm. Đường đi giữa 2 điểm là do controller nối thẳng trong không gian khớp. Các điểm cách ≤ 0.5 mm nằm đúng trên `C(s)`, và đoạn nối giữa chúng lệch < 0.001 mm (mục 3), nên đầu bút đi theo đường cong. Lệnh chỉ có positions nên tới điểm cuối mảnh thì lệnh đứng yên và tay dừng.

### 4.4 `xem_3d.py` – cửa sổ 3D

- Lớp `Xem3D(cac_lenh)`:
  - **Khung trái `ax_tay`** (Axes3D, "cả cánh tay"):
    - que xám nối gốc các khung 0..7 của `khung_dh([*q, 0, 0])`, có chấm ở mỗi khớp và chấm đỏ ở đầu bút;
    - đường mong muốn xanh mảnh;
    - vệt đỏ.
  - **Khung phải `ax_chu`** ("phóng vào chữ"):
    - đường mong muốn vẽ sẵn từ đầu bằng các điểm `P` của mọi lệnh: xanh, nét liền khi z = 0, nét đứt khi nhấc bút;
    - chấm xanh nhỏ ở cuối mỗi mảnh;
    - mảnh đang chạy tô đậm;
    - vệt đỏ thêm dần, chấm đỏ ở điểm dừng.
  - Cả 2 khung có **tỉ lệ trục bằng nhau** (`set_box_aspect` theo khoảng dữ liệu) để chữ không méo.
  - Chuột theo mặc định của matplotlib 3D: kéo trái để xoay, kéo phải để phóng to/thu nhỏ.
  - **Ô chữ** dưới 2 khung hiện thông tin mảnh vừa dừng (cùng nội dung dòng terminal, nhiều dòng) và dòng trạng thái (lệnh k/125, thời gian, sai số lớn nhất tới giờ).
- Các hàm:
  - `ve_manh(k, vet)`: thêm vệt đỏ. Vệt được lọc bỏ mẫu cách mẫu trước < 0.05 mm để không vẽ hàng chục nghìn điểm.
  - `dat_tay(q4)`;
  - `hien(chu)`;
  - `cho(giay)`: `plt.pause`, để trong lúc tay chạy vẫn xoay được. Hình **chỉ thêm sau khi dừng**.
  - `luu(png)`;
  - `giu_mo()`: `plt.show()`.
- Font ô chữ dùng `['monospace', 'DejaVu Sans']`, vì DejaVu Sans Mono thiếu một số chữ Việt (bẫy đã gặp 06/10).

### 4.5 README: "IK least_squares là gì"

Viết gọn, có công thức và trỏ tới hàm:
- Bài toán: tìm q (4 góc) sao cho `FK(q) = p`. Có 3 phương trình (x, y, z) mà 4 ẩn nên vô số nghiệm. Thêm số hạng nhỏ `LAM·(q − Q_THAM_CHIEU)` để chọn nghiệm gần tư thế tham chiếu (0, 45, 45, 45)°.
- Hàm mục tiêu: `min ½‖FK(q) − p‖² + ½·LAM²·‖q − q_ref‖²` với q trong [−88°, 88°]⁴.
- Cách `scipy.optimize.least_squares` giải: lặp. Mỗi vòng tuyến tính hoá `FK(q + Δq) ≈ FK(q) + J·Δq` (J = `jacobi`, 3×4), giải ra bước Δq trong vùng tin cậy (phương pháp `trf`, phản xạ ở biên ±88°), dừng khi thay đổi < 1e-10.
- Khởi đầu từ nghiệm điểm trước, nên các điểm liền nhau có góc liền nhau. Lệch > 0.01 mm thì coi là ngoài tầm.
- Vì sao ±88° chứ không ±90°.

### 4.6 `CHAY_2_TERMINAL.md`

- **Terminal 1, Gazebo có giao diện**:

  ```bash
  cd ~/learnspaces/robot/canhtay_nhom7/ros2
  unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  export ROS_DOMAIN_ID=2 GZ_PARTITION=canhtay_nhom7_2
  ros2 launch canhtay_nhom7 gazebo.launch.py
  ```

  Ghi thêm lệnh `colcon build` cho lần đầu.
- **Terminal 2, chương trình vẽ**:

  ```bash
  cd ~/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc
  unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
  source /opt/ros/jazzy/setup.bash
  export ROS_DOMAIN_ID=2
  python3 dong_hoc_nguoc.py --ve
  ```

- Kèm thêm:
  - cách kiểm Gazebo đã sẵn sàng: `ros2 topic hz /tcp_pose`, `ros2 topic info /arm_controller/joint_trajectory`;
  - cách chạy lại (tay đang ở cuối chữ thì vẫn chạy được, lệnh đầu tự đưa tay về điểm đầu);
  - nếu Gazebo domain 2 đã bật sẵn bằng `ket_noi_tu_xa/chay_may_robot.sh` thì bỏ qua terminal 1;
  - lỗi thường gặp: khác `ROS_DOMAIN_ID`, chưa source.

## 5. Kiểm chứng

- **Test pytest** (`MPLBACKEND=Agg`, `ROS_DOMAIN_ID` riêng):
  - Bảng DH:
    - khớp FK với URDF (lấy lại test của bản cũ);
    - `bang_dhviz` 6 chữ số.
  - IK:
    - tới đúng điểm (≤ 1e-3 mm), nằm trong ±88°;
    - điểm ngoài tầm thì ValueError.
  - Bảng khai báo:
    - 10 vòng, 96 mảnh (34 thẳng, 62 cong);
    - các mảnh nối liền và vòng kín;
    - khung chữ x 139.2..280.8, y −15.5..15.5 mm;
    - `tao_toa_do_tdbao.py` sinh lại **giống hệt** file (bỏ qua nếu máy không có Arial).
  - `duong_but`: 125 mảnh 9/10/96/10, z đúng.
  - `diem_tren_manh`:
    - 2 đầu đúng P₀ và P_cuối;
    - cách ≤ 0.5 mm;
    - mỗi điểm đúng công thức Bézier.
  - Cả chữ:
    - nối thẳng khớp giữa 2 điểm liền lệch < 0.002 mm;
    - IK lệch ≤ 1e-3 mm;
    - t tăng dần, tốc độ đúng v.
  - `tao_lenh`: 6 tên, khớp 5/6 = 0, không có velocities, bỏ điểm 0.
  - `da_dung` với mẫu giả:
    - đang chạy thì chưa dừng;
    - đứng yên trước T thì chưa dừng;
    - đứng yên sau T thì dừng.
  - **Vòng dừng-từng-mảnh qua DDS thật với "Gazebo giả"**: node giả nhận lệnh rồi phát `/tcp_pose` = FK điểm cuối, stamp tiến nhanh. Kiểm:
    - đủ 126 lệnh, gửi tuần tự;
    - mỗi lệnh chỉ gửi sau khi tay giả đã dừng;
    - mã thoát 0.
  - `main --chi-tinh` in tóm tắt và thoát 0. Không thấy ai nghe thì thoát 1.
  - `test_xem_3d.py`:
    - có 2 Axes3D;
    - đường xanh đủ điểm;
    - `ve_manh` thêm vệt;
    - `dat_tay` đặt que đúng gốc 8 khung FK;
    - ô chữ không đè khung;
    - lưu được PNG.
- **Gazebo thật** (headless, domain trống, kiểm `/proc/*/environ` trước): chạy `--ve --luu-anh`, lưu log + PNG vào `kiem_chung/`. Báo số thật của:
  - sai số điểm dừng lớn nhất;
  - sai số vệt lớn nhất lúc viết (z < 5 mm);
  - 30 góc nhọn: điểm dừng cách đỉnh;
  - thời gian chạy và RTF;
  - thời gian chờ dừng trung bình.

  Ngưỡng ĐẠT (theo số đo bản cũ: DH lệch URDF ≤ 0.017 mm, tay bám ≤ 0.036 mm):
  - điểm dừng ≤ 0.05 mm;
  - vệt lúc viết ≤ 0.1 mm;
  - mọi lệnh đều dừng trước hạn.

  Trượt ngưỡng thì báo user, không tự chỉnh controller.

## 6. Ngoài phạm vi

- Không sửa gói ROS, `cong_lenh`, `ve_2d`, controller. Không đổi IK sang công thức giải tích.
- Không đụng `canhtay_kit_v2` và `canhtay_moi`.
- Không commit bản mới khi user chưa đồng ý.
