# IK giải tích canhtay_nhom7, khai báo sẵn phương trình chữ, dừng từng mảnh, cửa sổ 3D — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Viết lại `canhtay_nhom7/dong_hoc_nguoc/`. Toạ độ chữ "TDBAO" được khai báo sẵn (96 mảnh Bézier). Mỗi điểm giải IK **giải tích** với góc bút cố định 151°. Mỗi mảnh gửi 1 lệnh, chờ tay **dừng**, đọc `/tcp_pose`, rồi vẽ lên cửa sổ matplotlib **3D** xoay được. Kèm file giải IK từng bước và file lệnh 2 terminal.

**Architecture:**
- `toa_do_tdbao.py` (sinh một lần bằng `tao_toa_do_tdbao.py`) chỉ chứa bảng số.
- `dong_hoc_nguoc.py` chạy 6 bước: bảng DH → IK giải tích → đường bút 125 mảnh → lấy điểm ≤ 0.5 mm + IK (126 lệnh, tính hết trước) → `KetNoiGazebo` (gửi 1 lệnh, chờ dừng theo **giờ sim** của `/tcp_pose`) → vòng chính.
- `xem_3d.py` vẽ 2 khung 3D: khung trái là cả cánh tay (que = FK), khung phải phóng vào chữ.
- Toàn bộ code trong Phụ lục **đã viết và chạy thử ngày 09/10/2026**:
  - 40 test đạt;
  - Gazebo thật headless (domain 83): 126 lệnh trong 146 s, sai số điểm dừng ≤ 0.0068 mm, vệt lúc viết ≤ 0.0104 mm.

  Người thực thi **trích nguyên văn** từ Phụ lục (không gõ lại) rồi kiểm sha256.

**Tech Stack:** Python 3.12, numpy 1.26, matplotlib 3.10 (pip, chạy cùng bản apt 3.6, xem mục Global Constraints), ROS 2 Jazzy (rclpy, trajectory_msgs, geometry_msgs), Gazebo Harmonic qua gói `canhtay_nhom7`, pytest.

**Spec:** `docs/superpowers/specs/2026-10-09-ik-nhom7-khai-bao-phuong-trinh-design.md` (commit 38c4c35, c0b7701, 302ef92).

## Global Constraints

- Thư mục làm việc: `/home/ncd/learnspaces/robot`. Mọi file mới nằm trong `canhtay_nhom7/dong_hoc_nguoc/`.
- **Không commit code mới**: spec mục 6 ghi "Không commit bản mới khi user chưa đồng ý". Chỉ được `git rm` file cũ (Task 1) và tạo file mới. Bản cũ nằm ở commit `b41f061`.
- **Không sửa** gói ROS `canhtay_nhom7/ros2/`, `cong_lenh`, `ve_2d`, `controllers.yaml`, `canhtay_kit_v2/`, `canhtay_moi/`.
- Các hằng số cố định:

  | Hằng số | Giá trị |
  |---|---|
  | `GOC_BUT_DO` (φ = q2 + q3 + q4) | 151.0° |
  | `GIOI_HAN` | ±88° |
  | `BUOC_IK_MM` | 0.5 |
  | `V_VIET`, `V_HA`, `V_DI` | 15, 15, 40 mm/s |
  | `T_DAU` | 3 s |
  | `CUA_SO_DUNG_S` | 0.1 s (giờ sim) |
  | `DUNG_YEN_MM` | 0.005 |
  | `CHO_TCP_S` | 10 s |

- Chữ đã xoay −90° quanh (210, 0): khung x 194.5..225.5, y −70.8..70.8 mm, T ở phía +y.
- Số lượng: 126 lệnh (lệnh 0 = về điểm đầu + 125 mảnh), 2588 điểm IK.
- Chỉ dùng **1 subagent** cho cả plan (user dặn). Subagent **không ghi file báo cáo** (harness chặn), mà trả báo cáo bằng text.
- Test luôn chạy bằng lệnh sau (domain 97, backend Agg):

  ```bash
  cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg timeout 900 bash -c "source /opt/ros/jazzy/setup.bash || exit 9; python3 -m pytest -q -p no:cacheprovider <FILE>"
  ```

- Lệnh dài (Gazebo, chạy chữ) phải chạy bằng `run_in_background`, rồi chờ bằng `timeout N bash -c "until grep -q ...; do sleep 5; done"`. **Không dùng** `sleep 60` trơn. Không đặt `rm -f` bên trong `bash -c` (harness chặn).
- Máy có **2 bản matplotlib**: bản apt `python3-matplotlib` 3.6 có `mpl_toolkits/__init__.py`, nên che mất bản pip 3.10 → "Unable to import Axes3D". `xem_3d.nap_3d()` đã xử lý chuyện này. **Không** cài/gỡ gói hệ thống.

## Review Focus

1. **Cửa sổ thật (QtAgg) trên màn hình**: trong lúc tay chạy (`plt.pause` trong vòng chờ) vẫn phải xoay được, và hình chỉ thêm sau khi tay dừng. Không test tự động được khi headless. Task 6 dặn user kiểm bằng `CHAY_2_TERMINAL.md`. Subagent **không** mở cửa sổ lên DISPLAY của user.
2. **Ctrl+C giữa chừng** phải đóng nút ROS gọn gàng, không abort 134 → `test_ctrl_c_giua_chung_van_dong_ket_noi` (Task 2).
3. **Máy có 2 bản matplotlib**: import `xem_3d` không được in "Unable to import Axes3D" → `test_import_khong_con_canh_bao_axes3d` (Task 3).
4. **Gazebo chưa bật / sai `ROS_DOMAIN_ID`**: phải thoát mã 1 trong ≤ 10 s, không treo → `test_khong_co_gazebo_thoat_1_khong_treo` (Task 2).
5. **Gazebo chậm hơn thời gian thực (RTF < 1)** hoặc tay đang ở tư thế bất kỳ khi bắt đầu: "đã dừng" tính theo stamp giờ sim, và lệnh 0 đưa tay về điểm đầu → `test_da_dung_dung_luc` + `test_vong_chinh_gui_tung_manh_cho_dung_qua_dds` (Gazebo giả bắt đầu ở tư thế (0, 45, 45, 45)°) (Task 2).

---

## Cách lấy file từ Phụ lục (dùng ở mọi task)

Mỗi file nằm giữa hai dòng `<!-- BAT DAU <ten> -->` và `<!-- HET <ten> -->`, bọc trong một khối code. Lệnh dưới trích ra file **nguyên văn** (bỏ dòng mở và dòng đóng khối code):

```bash
cd /home/ncd/learnspaces/robot && PLAN=docs/superpowers/plans/2026-10-09-ik-nhom7-giai-tich-dung-tung-manh.md && T=<ten> && awk -v t="$T" '$0=="<!-- BAT DAU " t " -->"{f=1;next} $0=="<!-- HET " t " -->"{f=0} f' "$PLAN" | sed '1d;$d' > "canhtay_nhom7/dong_hoc_nguoc/$T" && wc -l "canhtay_nhom7/dong_hoc_nguoc/$T"
```

Kiểm sha256 của các file đã trích. Danh sách mã nằm ở cuối Phụ lục, giữa hai dòng `<!-- BAT DAU SHA256 -->` và `<!-- HET SHA256 -->`:

```bash
cd /home/ncd/learnspaces/robot && PLAN=docs/superpowers/plans/2026-10-09-ik-nhom7-giai-tich-dung-tung-manh.md && awk '$0=="<!-- BAT DAU SHA256 -->"{f=1;next} $0=="<!-- HET SHA256 -->"{f=0} f' "$PLAN" | sed '1d;$d' | grep -F -e "  <ten1>" -e "  <ten2>" | (cd canhtay_nhom7/dong_hoc_nguoc && sha256sum -c)
```

Mọi dòng phải báo `OK`. Có dòng `FAILED` thì trích lại, **không sửa tay**.

---

### Task 1: Dọn bản cũ + bảng khai báo toạ độ

**Files:**
- Delete (`git rm`): toàn bộ file đang được git theo dõi trong `canhtay_nhom7/dong_hoc_nguoc/` (bản Bézier, commit b41f061)
- Create: `canhtay_nhom7/dong_hoc_nguoc/tao_toa_do_tdbao.py`
- Create: `canhtay_nhom7/dong_hoc_nguoc/toa_do_tdbao.py` (sinh bằng script trên, và phải giống hệt bản trong Phụ lục)

**Interfaces:**
- Consumes: font `/usr/share/fonts/truetype/msttcorefonts/Arial.ttf`, matplotlib `TextPath`.
- Produces:
  - `toa_do_tdbao.CHU_TDBAO`: list 10 vòng; mỗi vòng là list mảnh; mỗi mảnh là list 2 hoặc 3 tuple `(x, y)` float mm.
  - Các hàm của `tao_toa_do_tdbao`: `manh_font(chu, cao, font)` → list vòng (mảng numpy); `dat_cho(vongs, tam)` → list vòng đã dịch và xoay; `van_ban(vongs)` → str (nội dung file); hằng `FONT_ARIAL`.

- [ ] **Step 1: Xem rồi xoá bản cũ khỏi thư mục**

```bash
cd /home/ncd/learnspaces/robot && git ls-files canhtay_nhom7/dong_hoc_nguoc | wc -l && git log --oneline -1 -- canhtay_nhom7/dong_hoc_nguoc
```

Expected: `37`. Commit gần nhất là `b41f061 canhtay_nhom7/dong_hoc_nguoc: ban Bezier ...`. Nếu số file khác 37 hoặc commit không phải b41f061 thì DỪNG và báo lại.

```bash
cd /home/ncd/learnspaces/robot && git rm -r -q canhtay_nhom7/dong_hoc_nguoc && ls -A canhtay_nhom7/dong_hoc_nguoc 2>/dev/null; git status --short canhtay_nhom7/dong_hoc_nguoc | wc -l
```

Expected: `ls` chỉ còn `__pycache__` (bị gitignore) hoặc không còn gì. `git status` đếm ra `37` dòng, dòng nào cũng là `D`.

- [ ] **Step 2: Trích `tao_toa_do_tdbao.py` và chạy để sinh bảng**

Trích file theo "Cách lấy file từ Phụ lục" với `T=tao_toa_do_tdbao.py`, rồi:

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && python3 tao_toa_do_tdbao.py && python3 -c "
import toa_do_tdbao as t
C = t.CHU_TDBAO
print(len(C), sum(len(v) for v in C), [len(v) for v in C])
print('noi lien + kin', all(v[i][-1] == v[(i + 1) % len(v)][0] for v in C for i in range(len(v))))"
```

Expected:

```
da ghi /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc/toa_do_tdbao.py
10 96 [8, 12, 10, 14, 9, 10, 8, 5, 11, 9]
noi lien + kin True
```

- [ ] **Step 3: Kiểm bảng sinh ra giống hệt Phụ lục**

Chạy lệnh sha256 với `-e "  tao_toa_do_tdbao.py" -e "  toa_do_tdbao.py"`.

Expected: `tao_toa_do_tdbao.py: OK` và `toa_do_tdbao.py: OK`. Tức là font trên máy cho ra đúng bảng đã thử. Nếu `toa_do_tdbao.py` FAILED thì DỪNG và báo, vì font hoặc matplotlib đã khác. Không chép đè bằng Phụ lục.

---

### Task 2: `dong_hoc_nguoc.py` — IK giải tích, đường bút, lệnh, chờ dừng, vòng chính

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py` (28 test)
- Create: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py`

**Interfaces:**
- Consumes: `toa_do_tdbao.CHU_TDBAO` (Task 1). Với `--ve`, module `xem_3d` (Task 3) được import muộn, chỉ khi có cờ đó.
- Produces (Task 3, 4 và các test dùng):
  - Hằng số: `BANG_DH_DO` (7×4), `_TH0`, `KHOP`, `GIOI_HAN`, `GOC_BUT_DO`, `GOC_BUT`, `Z_VIET`, `Z_NHAC`, `V_VIET`, `V_HA`, `V_DI`, `T_DAU`, `BUOC_IK_MM`, `CUA_SO_DUNG_S`, `DUNG_YEN_MM`, `CHO_TCP_S`, `PHA_DI/HA/VIET/NHAC`.
  - `T_4_7` (4×4), `R_BUT` (3,), `D1`, `A1`, `A2`, `A3`, `E`.
  - Hàm FK và tiện ích:
    - `_A_dh(i, q)` → 4×4;
    - `khung_dh(q6)` → list 8 ma trận 4×4;
    - `diem_cuoi(q4)` → (3,) mm;
    - `bang_dhviz()` → 7×4.
  - `dong_hoc_nguoc(p, phi=None)` → np.ndarray (4,) rad. Báo `ValueError` khi: 'qua sat truc khop 1', 'ngoai tam', 'vuot'.
  - `bezier(C, s)` → (m×d).
  - `class Manh(C, vong, pha, v)` có `.bac`.
  - `duong_but(chu=None)` → list 125 `Manh`.
  - `diem_tren_manh(C, buoc=BUOC_IK_MM)` → (n+1)×d.
  - `class Lenh(so, manh, P_dau, P, Q, t)` có `.T` và `.duong()`.
  - `tinh_ca_chu(manh=None, phi=None)` → list 126 `Lenh`.
  - `tao_lenh(Q, t)` → `JointTrajectory`.
  - `da_dung(mau, t_gui, T, cua_so, dung_yen)` → bool.
  - `class KetNoiGazebo()` có `.san_sang(cho_s=None)` → None hoặc str, `.chay_lenh(lenh, cho)` → vết (n×4), `.dong()`.
  - Các hàm còn lại:
    - `chieu_len_doan(X, A, B)` → (n×m);
    - `sai_so(lenh, vet)` → (float, float hoặc None);
    - `chu_lenh(lenh, vet=None, ss=None)` → str;
    - `in_tom_tat(cac_lenh, ra=None)`;
    - `main(argv=None)` → mã thoát.

- [ ] **Step 1: Trích test**

Trích file theo "Cách lấy file từ Phụ lục" với `T=test_dong_hoc_nguoc.py`.

- [ ] **Step 2: Chạy test, phải ĐỎ**

Chạy lệnh test trong Global Constraints với `<FILE>` = `test_dong_hoc_nguoc.py`.

Expected: lỗi khi collect, `ModuleNotFoundError: No module named 'dong_hoc_nguoc'`.

- [ ] **Step 3: Trích `dong_hoc_nguoc.py`, kiểm sha256 của cả 2 file**

Trích file với `T=dong_hoc_nguoc.py`. Sau đó chạy lệnh sha256 với `-e "  dong_hoc_nguoc.py" -e "  test_dong_hoc_nguoc.py"`.

Expected: cả 2 dòng `OK`.

- [ ] **Step 4: Chạy test, phải XANH**

Chạy lại lệnh test với `test_dong_hoc_nguoc.py`.

Expected: `28 passed`, khoảng 15–25 s. Ba test chạy qua DDS thật (domain 97) với "Gazebo giả" trong tiến trình, mỗi test vài giây.

- [ ] **Step 5: Chạy thử không cần Gazebo**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && python3 dong_hoc_nguoc.py --chi-tinh; echo "exit $?"
```

Expected (đúng 3 dòng + mã thoát):

```
IK giai tich: D1 = 92.5970  A1 = 10.6250  A2 = 77.7865  A3 = 101.9860  E = 18.4290 mm  (rx, ry, rz) = (22.3410, -155.8610, 2.8660) mm  goc but phi = q2+q3+q4 = 151.0 do
chu "TDBAO": 126 lenh = ve diem dau + 125 manh (96 viet: 34 doan thang, 62 cong bac 2); 2588 diem IK
IK: FK(IK) lech toi da 2.7e-13 mm; goc khop 1..4 (do) tu [-23.8  19.3  20.2  50.6] den [13.2 60.5 80.1 70.3]; tay di het 79 s (chua tinh luc dung)
exit 0
```

Con số `2.7e-13` có thể khác ở chữ số cuối (cỡ 1e-13), các số còn lại phải khớp.

---

### Task 3: `xem_3d.py` — cửa sổ matplotlib 3D

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/test_xem_3d.py` (9 test)
- Create: `canhtay_nhom7/dong_hoc_nguoc/xem_3d.py`

**Interfaces:**
- Consumes: `dong_hoc_nguoc.khung_dh`, `diem_cuoi`, `tinh_ca_chu`, `chu_lenh`, `Z_VIET`. Từ `test_dong_hoc_nguoc` lấy `GazeboGia` và fixture `ros`.
- Produces:
  - `xem_3d.nap_3d()`;
  - `class Xem3D(cac_lenh)` có các thuộc tính `.fig`, `.ax_tay`, `.ax_chu`, `.X`, `.l_tay`, `.l_but`, `.l_vet`, `.l_dung`, `.o_chu`, `.trang_thai` và các hàm:
    - `.dat_tay(q4)`;
    - `.ve_lenh(lenh, vet, chu, trang_thai)`;
    - `.cho(giay)`;
    - `.ket_thuc(luu_anh=None)`;
    - `.dong()`.
  - `xem_3d._loc(X, buoc)`.
  - `dong_hoc_nguoc.main` gọi `Xem3D(cac_lenh)`, `.ve_lenh(...)`, `.cho`, `.ket_thuc(a.luu_anh)`, `.dong()`.

- [ ] **Step 1: Trích test**

Trích file theo "Cách lấy file từ Phụ lục" với `T=test_xem_3d.py`.

- [ ] **Step 2: Chạy test, phải ĐỎ**

Chạy lệnh test với `test_xem_3d.py`.

Expected: lỗi khi collect, `ModuleNotFoundError: No module named 'xem_3d'`.

- [ ] **Step 3: Trích `xem_3d.py`, kiểm sha256**

Trích file với `T=xem_3d.py`, rồi chạy sha256 với `-e "  xem_3d.py" -e "  test_xem_3d.py"`.

Expected: 2 dòng `OK`.

- [ ] **Step 4: Chạy test, phải XANH**

Chạy lệnh test với `test_xem_3d.py`.

Expected: `9 passed`.

- [ ] **Step 5: Xem ảnh chế độ chỉ tính**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && mkdir -p kiem_chung && MPLBACKEND=Agg python3 dong_hoc_nguoc.py --chi-tinh --ve --luu-anh kiem_chung/chi_tinh_09_10.png > /dev/null; echo "exit $?"; ls -la kiem_chung/chi_tinh_09_10.png
```

Expected: `exit 0` và file PNG > 100 KB. Mở ảnh bằng Read để kiểm bằng mắt:
- khung trái có que xám (cánh tay) và chữ xanh trên mặt bàn;
- khung phải là chữ "TDBAO" đọc xuôi từ trái sang phải, trục x hướng lên;
- dòng trạng thái đậm ở trên cùng không đè tiêu đề 2 khung;
- ô chữ ở dưới không đè hình.

---

### Task 4: `GIAI_IK_TUNG_BUOC.md` — giải IK từng bước

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/test_giai_ik.py` (3 test)
- Create: `canhtay_nhom7/dong_hoc_nguoc/GIAI_IK_TUNG_BUOC.md`

**Interfaces:**
- Consumes: `dong_hoc_nguoc` (`T_4_7`, `_TH0`, `khung_dh`, `diem_cuoi`, `R_BUT`, `D1`, `A1`, `A2`, `A3`, `E`, `GIOI_HAN`, `dong_hoc_nguoc`, `tinh_ca_chu`).
- Produces: file .md có 37 ví dụ doctest. Nội dung chính:
  - ma trận cuối ⁰T₇, cả phần chữ lẫn phần số;
  - bảng "4 phương trình lấy từ đâu";
  - giải 7 bước, có ví dụ mảnh #15;
  - 4 nghiệm;
  - vì sao chọn φ = 151°.

- [ ] **Step 1: Trích test**

Trích file theo "Cách lấy file từ Phụ lục" với `T=test_giai_ik.py`.

- [ ] **Step 2: Chạy test, phải ĐỎ**

Chạy lệnh test với `test_giai_ik.py`.

Expected: `3 failed`, lỗi `FileNotFoundError ... GIAI_IK_TUNG_BUOC.md`.

- [ ] **Step 3: Trích file .md, kiểm sha256**

Trích file với `T=GIAI_IK_TUNG_BUOC.md`. Trong Phụ lục, file này được bọc bằng 4 dấu backtick vì bên trong có khối 3 backtick; `sed '1d;$d'` vẫn bỏ đúng 2 dòng bọc. Sau đó chạy sha256 với `-e "  GIAI_IK_TUNG_BUOC.md" -e "  test_giai_ik.py"`.

Expected: 2 dòng `OK`.

- [ ] **Step 4: Chạy test, phải XANH**

Chạy lệnh test với `test_giai_ik.py`.

Expected: `3 passed`. Doctest chạy 37 ví dụ, 0 sai.

---

### Task 5: README + lệnh 2 terminal + chạy toàn bộ test

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/README.md`
- Create: `canhtay_nhom7/dong_hoc_nguoc/CHAY_2_TERMINAL.md`

**Interfaces:**
- Consumes: tên file, tên hàm và con số của Task 1–4.
- Produces: tài liệu cho user. Không file nào khác phụ thuộc vào 2 file này.

- [ ] **Step 1: Trích 2 file, kiểm sha256**

Trích file với `T=README.md` rồi `T=CHAY_2_TERMINAL.md`. Sau đó chạy sha256 **không lọc** (bỏ phần `| grep -F ...` trong lệnh sha256).

Expected: đủ 10 dòng `OK`, gồm `tao_toa_do_tdbao.py`, `toa_do_tdbao.py`, `dong_hoc_nguoc.py`, `xem_3d.py`, 3 file test, 3 file .md.

- [ ] **Step 2: Chạy toàn bộ test**

Chạy lệnh test với `<FILE>` để trống (cả thư mục).

Expected: `40 passed`.

- [ ] **Step 3: Kiểm lệnh trong `CHAY_2_TERMINAL.md` có thật**

```bash
cd /home/ncd/learnspaces/robot && ls canhtay_nhom7/ros2/install/setup.bash && grep -n "DeclareLaunchArgument('headless'\|DeclareLaunchArgument('tcp_pose'" canhtay_nhom7/ros2/canhtay_nhom7/launch/gazebo.launch.py && grep -c "python3 dong_hoc_nguoc.py --ve" canhtay_nhom7/dong_hoc_nguoc/CHAY_2_TERMINAL.md
```

Expected: có `setup.bash`, 2 dòng `DeclareLaunchArgument`, và số đếm ≥ 1.

---

### Task 6: Chạy trên Gazebo thật + lưu bằng chứng

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/kiem_chung/gazebo_09_10.log`
- Create: `canhtay_nhom7/dong_hoc_nguoc/kiem_chung/gazebo_09_10.png`
- (Task 3 đã tạo `kiem_chung/chi_tinh_09_10.png`.)

**Interfaces:**
- Consumes: `python3 dong_hoc_nguoc.py --ve --luu-anh ...` (Task 2, 3); gói `canhtay_nhom7` đã build ở `canhtay_nhom7/ros2/install`.
- Produces: số đo thật cho báo cáo cuối.

- [ ] **Step 1: Chọn domain trống**

Repo này hay có phiên Claude khác chạy song song, nên phải xem domain nào đang bận:

```bash
for p in $(pgrep -f "gz sim|ros2 launch|ros2cli.daemon"); do echo "pid $p: $(tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -E '^ROS_DOMAIN_ID|^CLAUDE_CODE_SESSION_ID' | tr '\n' ' ')"; done; uptime
```

Chọn `ID` trong khoảng 84..96 mà **không** trùng `ROS_DOMAIN_ID` nào ở trên. Chỉ so `ROS_DOMAIN_ID`, không so `GZ_PARTITION`. Ghi lại load average.

- [ ] **Step 2: Bật Gazebo headless (chạy nền)**

Thay `<ID>` bằng domain đã chọn. Lệnh này dùng `run_in_background`:

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/ros2 && env -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=<ID> GZ_PARTITION=kiem_ik_<ID> setsid bash -c "source /opt/ros/jazzy/setup.bash || exit 9; source install/setup.bash || exit 9; exec ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true" > /tmp/claude-1000/gz_ik_<ID>.log 2>&1
```

Chờ Gazebo sẵn sàng:

```bash
timeout 180 bash -c "until grep -q 'Configured and activated arm_controller' /tmp/claude-1000/gz_ik_<ID>.log; do sleep 3; done"; echo "cho $?"; env -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=<ID> bash -c "source /opt/ros/jazzy/setup.bash || exit 9; timeout 15 ros2 topic hz /tcp_pose --window 2000 2>&1 | sed -n '2,3p'"
```

Expected: `cho 0`, `average rate` khoảng 900–1000.

- [ ] **Step 3: Chạy chương trình thật (chạy nền), chờ xong**

Lệnh này dùng `run_in_background`:

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=<ID> MPLBACKEND=Agg bash -c "source /opt/ros/jazzy/setup.bash || exit 9; python3 dong_hoc_nguoc.py --ve --luu-anh kiem_chung/gazebo_09_10.png" > kiem_chung/gazebo_09_10.log 2>&1; echo "exit $?" >> kiem_chung/gazebo_09_10.log
```

Chờ (lần thử ngày 09/10 mất 146 s):

```bash
timeout 600 bash -c "until grep -q '^exit ' /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc/kiem_chung/gazebo_09_10.log; do sleep 5; done"; tail -3 /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc/kiem_chung/gazebo_09_10.log
```

Expected: dòng `XONG: 126 lenh trong ... s; sai so diem dung lon nhat X mm (lenh 1..125); sai so vet lon nhat luc viet Y mm`, rồi `exit 0`.

- [ ] **Step 4: Chấm số**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && python3 - kiem_chung/gazebo_09_10.log <<'EOF'
import re, sys
s = open(sys.argv[1]).read()
khoi = re.findall(r'^lenh +(\d+)/125 +(?:vong +\d+ +(\w+) |ve tren).*\n  dich .*\n  Gazebo .*?sai so diem dung ([\d.]+) mm(?:   sai so vet ([\d.]+) mm)?$', s, re.M)
so = [int(k[0]) for k in khoi]
dung = [float(k[2]) for k in khoi if int(k[0]) > 0]
viet = [float(k[3]) for k in khoi if k[1] == 'viet']
print('so lenh %d, dung thu tu %s' % (len(khoi), so == list(range(126))))
print('sai so diem dung lon nhat (lenh 1..125) %.4f mm' % max(dung))
print('sai so vet lon nhat luc viet %.4f mm (%d manh viet)' % (max(viet), len(viet)))
print('DAT' if so == list(range(126)) and max(dung) <= 0.05 and len(viet) == 96 and max(viet) <= 0.1
      and '\nexit 0' in s else 'HONG')
EOF
```

Expected: 4 dòng.
- `so lenh 126, dung thu tu True`;
- sai số điểm dừng ≤ 0.05 mm;
- sai số vết lúc viết ≤ 0.1 mm, `(96 manh viet)`;
- `DAT`.

Script này đã được thử trên log của lần chạy 09/10/2026 và ra `0.0068 mm`, `0.0104 mm`, `DAT`.

**Nếu HONG thì không sửa controller hay ngưỡng.** Báo lại số thật và các dòng log liên quan.

- [ ] **Step 5: Xem ảnh bằng chứng**

Mở `kiem_chung/gazebo_09_10.png` bằng Read và kiểm:
- vệt đỏ phủ đúng lên chữ xanh ở khung phải;
- mỗi cuối mảnh có chấm đỏ;
- que tay ở khung trái đứng ở cuối chữ O.

- [ ] **Step 6: Tắt Gazebo + daemon**

```bash
P=$(for p in $(pgrep -f "ros2 launch canhtay_nhom7"); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -q "^GZ_PARTITION=kiem_ik_<ID>$" && echo $p; done); echo "launch pid: $P"; [ -n "$P" ] && kill -INT -- -$(ps -o pgid= -p $P | tr -d ' '); timeout 60 bash -c "while kill -0 $P 2>/dev/null; do sleep 2; done"; echo "da tat: $?"; env -u RMW_IMPLEMENTATION ROS_DOMAIN_ID=<ID> bash -c "source /opt/ros/jazzy/setup.bash; ros2 daemon stop"; for p in $(pgrep -f "gz sim"); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -q "^GZ_PARTITION=kiem_ik_<ID>$" && echo "CON SOT gz sim $p"; done; true
```

Expected: `da tat: 0`, không có dòng `CON SOT`. Tiến trình của phiên khác (domain khác) thì để nguyên.

- [ ] **Step 7: Báo cáo (bằng text, không ghi file)**

Báo cáo gồm:
- danh sách file đã tạo, kèm kết quả `sha256sum -c` (10 OK);
- output thật của lệnh test toàn thư mục (`40 passed`);
- 3 dòng `--chi-tinh`;
- domain đã dùng và load average;
- dòng `XONG`, kết quả chấm Step 4, nhận xét 2 ảnh;
- mọi chỗ lệch so với plan.

Nhắc user kiểm Review Focus 1: chạy theo `CHAY_2_TERMINAL.md` trên màn hình thật, thử xoay cửa sổ trong lúc tay chạy. **Không commit.**

---

## Self-review (người viết plan, 09/10/2026)

Đối chiếu với spec:

| Spec | Ở đâu trong plan |
|---|---|
| Bảng khai báo + generator | Task 1 |
| IK giải tích 8 bước, φ = 151°, ±88°, hằng số lấy từ bảng DH | Task 2: `dong_hoc_nguoc`, `T_4_7`, `E` |
| Đường bút 125 mảnh | Task 2 |
| Điểm ≤ 0.5 mm, n theo bậc·max\|ΔP\| | Task 2 |
| 126 lệnh tính trước | Task 2 |
| Chờ dừng theo giờ sim | Task 2: `da_dung`, `KetNoiGazebo` |
| Vòng chính, in terminal, mã thoát 0/1/2 | Task 2 |
| Cửa sổ 3D 2 khung + ô chữ + font fallback | Task 3 |
| README có IK | Task 5 |
| `CHAY_2_TERMINAL.md` | Task 5 |
| Gazebo thật + ngưỡng | Task 6 |
| File giải IK user đòi thêm (ma trận cuối, 4 phương trình từ đâu) | Task 4 |

Những chỗ lệch nhỏ so với spec:
- Spec ghi "2712 điểm IK". Số đúng là **2588 điểm gửi đi** (2712 là số đếm cả điểm đầu mảnh, vốn trùng điểm cuối mảnh trước).
- Spec mục 5 có "30 góc nhọn: điểm dừng cách đỉnh". Plan báo **sai số điểm dừng lớn nhất trên mọi mảnh 1..125**. Mỗi góc nhọn là cuối một mảnh viết, nên con số này đã chặn trên cả 30 góc.
- README tóm tắt IK; bản đầy đủ nằm trong `GIAI_IK_TUNG_BUOC.md`, vì user đòi file riêng.
- `dong_hoc_nguoc(p, phi=None)` đọc `GOC_BUT` lúc gọi chứ không phải lúc định nghĩa hàm, để test có thể đổi φ.

---

## Phụ lục — toàn văn các file (đã chạy thử 09/10/2026: 40 test, Gazebo ĐẠT)

### tao_toa_do_tdbao.py

<!-- BAT DAU tao_toa_do_tdbao.py -->
```python
"""
Sinh BANG KHAI BAO toa_do_tdbao.py tu font Arial - CHAY 1 LAN (khi muon doi chu / co chu / cho dat chu).
dong_hoc_nguoc.py KHONG import file nay: chuong trinh chinh chi doc bang da sinh san.

    python3 tao_toa_do_tdbao.py          # ghi de toa_do_tdbao.py
    python3 tao_toa_do_tdbao.py --in     # chi in bang ra man hinh, khong ghi file

Cach lay: matplotlib TextPath.iter_bezier tra THANG cac manh Bezier ma font luu (khong lay mau, khong xap xi):
2 diem = doan thang, 3 diem = cong bac 2. Dat len mat z = 0: chu hoa cao CAO_CHU_MM, tam khung bao = TAM_CHU,
roi XOAY -90 do quanh TAM_CHU: chu chay theo -y (T o phia +y, O o phia -y), dau chu huong +x (ra xa de) ->
dung sau robot nhin ra thi doc xuoi. Vi sao xoay: GIAI_IK_TUNG_BUOC.md muc 8 (chu chay theo +x thi khong co
goc but co dinh nao viet het chu).
"""
import argparse
import os
import sys

import numpy as np

FONT_ARIAL = '/usr/share/fonts/truetype/msttcorefonts/Arial.ttf'
CHU = 'TDBAO'
CAO_CHU_MM = 30.0            # chieu cao chu hoa (chu T)
TAM_CHU = (210.0, 0.0)       # tam khung bao ca dong chu (mm)
SO_VONG = [('T', 1), ('D', 2), ('B', 3), ('A', 2), ('O', 2)]   # moi chu co may duong vien kin (thu tu cua font)
RA = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'toa_do_tdbao.py')


def manh_font(chu=CHU, cao=CAO_CHU_MM, font=FONT_ARIAL):
    """Vien chu theo font: list vong kin, moi vong = list manh (mang 2 x 2 = doan thang, 3 x 2 = cong bac 2, mm),
    goc toa do o dau dong chu (chua dat cho). Bo manh dai 0 (font dong vong bang 1 CLOSEPOLY trung diem dau)."""
    if not os.path.isfile(font):
        raise FileNotFoundError('khong thay font Arial %s - cai: sudo apt install ttf-mscorefonts-installer' % font)
    from matplotlib.font_manager import FontProperties
    from matplotlib.path import Path
    from matplotlib.textpath import TextPath
    fp = FontProperties(fname=font)
    em = cao / TextPath((0, 0), 'T', size=1, prop=fp).vertices[:, 1].max()   # T: day 0 -> dinh = chu hoa
    vongs = []
    for bez, code in TextPath((0, 0), chu, size=em, prop=fp).iter_bezier():
        if code == Path.MOVETO:                 # dau 1 vong moi
            vongs.append([])
            continue
        C = np.array(bez.control_points, float)
        if np.linalg.norm(np.diff(C, axis=0), axis=1).sum() > 1e-9:
            vongs[-1].append(C)
    return [v for v in vongs if v]


def dat_cho(vongs, tam=TAM_CHU):
    """Dich tam khung bao (lay tren chinh duong cong, 200 diem / manh) toi `tam`, roi xoay -90 do quanh `tam`:
    (x, y) -> (tam_x + (y - tam_y), tam_y - (x - tam_x))."""
    s = np.linspace(0.0, 1.0, 201)[:, None]
    tat = np.vstack([_bezier(C, s) for v in vongs for C in v])
    tam = np.asarray(tam, float)
    dich = tam - (tat.min(0) + tat.max(0)) / 2
    ra = []
    for v in vongs:
        vong = []
        for C in v:
            P = C + dich - tam
            vong.append(np.column_stack([tam[0] + P[:, 1], tam[1] - P[:, 0]]))
        ra.append(vong)
    return ra


def _bezier(C, s):
    """Diem tren duong Bezier bac n = len(C) - 1 tai cac tham so s (m x 1) -> (m x 2)."""
    from math import comb
    n = len(C) - 1
    return sum(comb(n, k) * (1.0 - s) ** (n - k) * s ** k * C[k] for k in range(n + 1))


def van_ban(vongs):
    """Noi dung file toa_do_tdbao.py (3 chu so thap phan)."""
    ten = [(c, i + 1, n) for c, n in SO_VONG for i in range(n)]
    if len(ten) != len(vongs):
        ten = [('?', i + 1, len(vongs)) for i in range(len(vongs))]
    so_manh = [len(C) for v in vongs for C in v]
    d = ['"""',
         'BANG KHAI BAO TOA DO chu "%s" (font Arial) cho canhtay_nhom7 - SINH 1 LAN bang tao_toa_do_tdbao.py,' % CHU,
         'KHONG sua tay. dong_hoc_nguoc.py doc thang bang nay, khong doc font.',
         '',
         'Moi MANH = list 2 hoac 3 diem (x, y) mm tren mat z = 0 (mat ban):',
         '    2 diem P0, P1        doan thang    C(s) = (1-s) P0 + s P1',
         '    3 diem P0, P1, P2    cong bac 2    C(s) = (1-s)^2 P0 + 2s(1-s) P1 + s^2 P2        s = 0..1',
         'P0 = dau manh, diem cuoi = cuoi manh = P0 cua manh sau. P1 cua cong KHONG nam tren net: no la diem "keo"',
         'duong cong ve phia no. Moi VONG = 1 duong vien kin: manh cuoi ket thuc dung o P0 cua manh dau.',
         '',
         'Dat cho: chu hoa cao %.0f mm, tam khung bao (%.0f, %.0f) mm, xoay -90 do -> chu chay theo -y (T o phia +y,'
         % (CAO_CHU_MM, TAM_CHU[0], TAM_CHU[1]),
         'O o phia -y), dau chu huong +x (ra xa de). %d vong, %d manh (%d doan thang, %d cong bac 2).'
         % (len(vongs), len(so_manh), so_manh.count(2), so_manh.count(3)),
         '"""',
         '']
    for k, (v, (c, i, n)) in enumerate(zip(vongs, ten), 1):
        d.append('')
        d.append('# Vong %d - chu %s, duong vien %d/%d (%d manh)' % (k, c, i, n, len(v)))
        d.append('VONG_%d = [' % k)
        for C in v:
            d.append('    [%s],' % ', '.join('(%.3f, %.3f)' % (x + 0.0, y + 0.0) for x, y in np.round(C, 3)))
        d.append(']')
    d.append('')
    d.append('CHU_TDBAO = [%s]' % ', '.join('VONG_%d' % k for k in range(1, len(vongs) + 1)))
    return '\n'.join(d) + '\n'


def main(argv=None):
    ap = argparse.ArgumentParser(description='Sinh toa_do_tdbao.py tu font Arial (chay 1 lan)')
    ap.add_argument('--in', dest='chi_in', action='store_true', help='chi in ra man hinh, khong ghi file')
    a = ap.parse_args(argv)
    noi_dung = van_ban(dat_cho(manh_font()))
    if a.chi_in:
        sys.stdout.write(noi_dung)
        return 0
    with open(RA, 'w', encoding='utf-8') as f:
        f.write(noi_dung)
    print('da ghi %s' % RA)
    return 0


if __name__ == '__main__':
    sys.exit(main())
```
<!-- HET tao_toa_do_tdbao.py -->

### toa_do_tdbao.py

<!-- BAT DAU toa_do_tdbao.py -->
```python
"""
BANG KHAI BAO TOA DO chu "TDBAO" (font Arial) cho canhtay_nhom7 - SINH 1 LAN bang tao_toa_do_tdbao.py,
KHONG sua tay. dong_hoc_nguoc.py doc thang bang nay, khong doc font.

Moi MANH = list 2 hoac 3 diem (x, y) mm tren mat z = 0 (mat ban):
    2 diem P0, P1        doan thang    C(s) = (1-s) P0 + s P1
    3 diem P0, P1, P2    cong bac 2    C(s) = (1-s)^2 P0 + 2s(1-s) P1 + s^2 P2        s = 0..1
P0 = dau manh, diem cuoi = cuoi manh = P0 cua manh sau. P1 cua cong KHONG nam tren net: no la diem "keo"
duong cong ve phia no. Moi VONG = 1 duong vien kin: manh cuoi ket thuc dung o P0 cua manh dau.

Dat cho: chu hoa cao 30 mm, tam khung bao (210, 0) mm, xoay -90 do -> chu chay theo -y (T o phia +y,
O o phia -y), dau chu huong +x (ra xa de). 10 vong, 96 manh (34 doan thang, 62 cong bac 2).
"""


# Vong 1 - chu T, duong vien 1/1 (8 manh)
VONG_1 = [
    [(194.987, 60.877), (221.451, 60.877)],
    [(221.451, 60.877), (221.451, 70.759)],
    [(221.451, 70.759), (224.987, 70.759)],
    [(224.987, 70.759), (224.987, 46.980)],
    [(224.987, 46.980), (221.451, 46.980)],
    [(221.451, 46.980), (221.451, 56.902)],
    [(221.451, 56.902), (194.987, 56.902)],
    [(194.987, 56.902), (194.987, 60.877)],
]

# Vong 2 - chu D, duong vien 1/2 (12 manh)
VONG_2 = [
    [(194.987, 42.904), (224.987, 42.904)],
    [(224.987, 42.904), (224.987, 32.570)],
    [(224.987, 32.570), (224.987, 29.073), (224.561, 27.227)],
    [(224.561, 27.227), (223.965, 24.653), (222.413, 22.832)],
    [(222.413, 22.832), (220.403, 20.455), (217.279, 19.283)],
    [(217.279, 19.283), (214.162, 18.104), (210.154, 18.104)],
    [(210.154, 18.104), (206.735, 18.104), (204.096, 18.903)],
    [(204.096, 18.903), (201.457, 19.695), (199.722, 20.946)],
    [(199.722, 20.946), (197.993, 22.197), (196.997, 23.684)],
    [(196.997, 23.684), (196.009, 25.164), (195.498, 27.259)],
    [(195.498, 27.259), (194.987, 29.355), (194.987, 32.079)],
    [(194.987, 32.079), (194.987, 42.904)],
]

# Vong 3 - chu D, duong vien 2/2 (10 manh)
VONG_3 = [
    [(198.530, 38.936), (198.530, 32.531)],
    [(198.530, 32.531), (198.530, 29.565), (199.080, 27.875)],
    [(199.080, 27.875), (199.630, 26.185), (200.639, 25.183)],
    [(200.639, 25.183), (202.046, 23.769), (204.430, 22.983)],
    [(204.430, 22.983), (206.814, 22.197), (210.213, 22.197)],
    [(210.213, 22.197), (214.921, 22.197), (217.449, 23.743)],
    [(217.449, 23.743), (219.977, 25.288), (220.835, 27.495)],
    [(220.835, 27.495), (221.451, 29.093), (221.451, 32.629)],
    [(221.451, 32.629), (221.451, 38.936)],
    [(221.451, 38.936), (198.530, 38.936)],
]

# Vong 4 - chu B, duong vien 1/3 (14 manh)
VONG_4 = [
    [(194.987, 12.800), (224.987, 12.800)],
    [(224.987, 12.800), (224.987, 1.543)],
    [(224.987, 1.543), (224.987, -1.895), (224.077, -3.971)],
    [(224.077, -3.971), (223.166, -6.047), (221.274, -7.219)],
    [(221.274, -7.219), (219.381, -8.398), (217.312, -8.398)],
    [(217.312, -8.398), (215.393, -8.398), (213.690, -7.357)],
    [(213.690, -7.357), (211.994, -6.315), (210.953, -4.207)],
    [(210.953, -4.207), (210.154, -6.925), (208.229, -8.385)],
    [(208.229, -8.385), (206.303, -9.852), (203.684, -9.852)],
    [(203.684, -9.852), (201.575, -9.852), (199.761, -8.961)],
    [(199.761, -8.961), (197.954, -8.071), (196.971, -6.761)],
    [(196.971, -6.761), (195.989, -5.451), (195.485, -3.473)],
    [(195.485, -3.473), (194.987, -1.502), (194.987, 1.360)],
    [(194.987, 1.360), (194.987, 12.800)],
]

# Vong 5 - chu B, duong vien 2/3 (9 manh)
VONG_5 = [
    [(212.380, 8.832), (212.380, 2.342)],
    [(212.380, 2.342), (212.380, -0.297), (212.728, -1.443)],
    [(212.728, -1.443), (213.179, -2.956), (214.221, -3.722)],
    [(214.221, -3.722), (215.269, -4.488), (216.847, -4.488)],
    [(216.847, -4.488), (218.340, -4.488), (219.473, -3.775)],
    [(219.473, -3.775), (220.612, -3.061), (221.031, -1.725)],
    [(221.031, -1.725), (221.451, -0.395), (221.451, 2.833)],
    [(221.451, 2.833), (221.451, 8.832)],
    [(221.451, 8.832), (212.380, 8.832)],
]

# Vong 6 - chu B, duong vien 3/3 (10 manh)
VONG_6 = [
    [(198.530, 8.832), (198.530, 1.360)],
    [(198.530, 1.360), (198.530, -0.559), (198.674, -1.338)],
    [(198.674, -1.338), (198.916, -2.714), (199.486, -3.630)],
    [(199.486, -3.630), (200.062, -4.554), (201.156, -5.143)],
    [(201.156, -5.143), (202.250, -5.739), (203.684, -5.739)],
    [(203.684, -5.739), (205.360, -5.739), (206.598, -4.881)],
    [(206.598, -4.881), (207.842, -4.023), (208.340, -2.498)],
    [(208.340, -2.498), (208.844, -0.972), (208.844, 1.897)],
    [(208.844, 1.897), (208.844, 8.832)],
    [(208.844, 8.832), (198.530, 8.832)],
]

# Vong 7 - chu A, duong vien 1/2 (8 manh)
VONG_7 = [
    [(194.987, -12.024), (224.987, -23.544)],
    [(224.987, -23.544), (224.987, -27.820)],
    [(224.987, -27.820), (194.987, -40.099)],
    [(194.987, -40.099), (194.987, -35.580)],
    [(194.987, -35.580), (204.077, -32.077)],
    [(204.077, -32.077), (204.077, -19.536)],
    [(204.077, -19.536), (194.987, -16.235)],
    [(194.987, -16.235), (194.987, -12.024)],
]

# Vong 8 - chu A, duong vien 2/2 (5 manh)
VONG_8 = [
    [(207.305, -20.682), (207.305, -30.852)],
    [(207.305, -30.852), (215.616, -27.722)],
    [(215.616, -27.722), (219.401, -26.288), (221.837, -25.593)],
    [(221.837, -25.593), (218.949, -25.017), (216.107, -23.976)],
    [(216.107, -23.976), (207.305, -20.682)],
]

# Vong 9 - chu O, duong vien 1/2 (11 manh)
VONG_9 = [
    [(209.597, -42.062), (217.069, -42.062), (221.293, -46.070)],
    [(221.293, -46.070), (225.524, -50.084), (225.524, -56.430)],
    [(225.524, -56.430), (225.524, -60.589), (223.533, -63.922)],
    [(223.533, -63.922), (221.549, -67.255), (217.999, -69.004)],
    [(217.999, -69.004), (214.450, -70.759), (209.944, -70.759)],
    [(209.944, -70.759), (205.386, -70.759), (201.785, -68.912)],
    [(201.785, -68.912), (198.183, -67.072), (196.329, -63.693)],
    [(196.329, -63.693), (194.476, -60.320), (194.476, -56.410)],
    [(194.476, -56.410), (194.476, -52.173), (196.519, -48.833)],
    [(196.519, -48.833), (198.569, -45.500), (202.105, -43.778)],
    [(202.105, -43.778), (205.648, -42.062), (209.597, -42.062)],
]

# Vong 10 - chu O, duong vien 2/2 (9 manh)
VONG_10 = [
    [(209.538, -46.155), (204.116, -46.155), (200.992, -49.069)],
    [(200.992, -49.069), (197.875, -51.990), (197.875, -56.391)],
    [(197.875, -56.391), (197.875, -60.870), (201.025, -63.765)],
    [(201.025, -63.765), (204.175, -66.666), (209.971, -66.666)],
    [(209.971, -66.666), (213.631, -66.666), (216.362, -65.428)],
    [(216.362, -65.428), (219.093, -64.190), (220.599, -61.800)],
    [(220.599, -61.800), (222.105, -59.416), (222.105, -56.450)],
    [(222.105, -56.450), (222.105, -52.239), (219.204, -49.194)],
    [(219.204, -49.194), (216.310, -46.155), (209.538, -46.155)],
]

CHU_TDBAO = [VONG_1, VONG_2, VONG_3, VONG_4, VONG_5, VONG_6, VONG_7, VONG_8, VONG_9, VONG_10]
```
<!-- HET toa_do_tdbao.py -->

### dong_hoc_nguoc.py

<!-- BAT DAU dong_hoc_nguoc.py -->
```python
"""
Dong hoc nguoc GIAI TICH canhtay_nhom7: viet chu "TDBAO" (font Arial) len mat z = 0. Toa do chu KHAI BAO SAN
trong toa_do_tdbao.py (96 manh Bezier lay tu font 1 lan); file nay chi: lay diem tren phuong trinh -> IK -> gui
-> CHO TAY DUNG -> doc /tcp_pose -> ve -> manh sau.

Chay (cung ROS_DOMAIN_ID voi canhtay_nhom7 - mac dinh 2; lenh day du: CHAY_2_TERMINAL.md):
    python3 dong_hoc_nguoc.py                 # gui tung manh, in 1 dong / manh ra terminal
    python3 dong_hoc_nguoc.py --ve            # nhu tren + cua so matplotlib 3D (xem_3d.py), keo chuot de xoay
    python3 dong_hoc_nguoc.py --chi-tinh      # chi tinh IK + in tom tat, khong can Gazebo
    python3 dong_hoc_nguoc.py --chi-tinh --ve # xem que canh tay di qua cuoi tung manh, khong can Gazebo

Cac buoc (moi buoc la 1 khoi "BUOC n" ben duoi):
  1. BANG DH kieu DHViz (Modified DH / Craig) -> dong hoc thuan (FK).
  2. DONG HOC NGUOC GIAI TICH 1 diem: (x, y, z) + goc but phi = q2 + q3 + q4 -> q1..q4 bang cong thuc dong
     (khop 5 = khop 6 = 0 nhu quy uoc gui lenh). Giai chi tiet tung buoc: GIAI_IK_TUNG_BUOC.md.
  3. DUONG BUT tu bang khai bao: 96 manh viet + ha but / nhac but / di tren cao -> 125 manh.
  4. LAY DIEM cach <= 0.5 mm tren phuong trinh moi manh + IK tung diem -> 126 lenh (lenh 0 = ve diem dau).
     Tinh HET truoc khi gui: co diem ngoai tam thi bao loi, khong gui gi.
  5. GAZEBO: gui 1 lenh (1 manh) vao /arm_controller/joint_trajectory, nghe /tcp_pose toi khi tay DUNG.
  6. VONG CHINH: gui -> dung -> doc vet -> in + ve -> lenh sau.
Don vi: mm, rad (bang DH ghi do cho de doc). Goc gui di = goc URDF = goc trong bang DH.
"""
import argparse
import math
import os
import sys
import threading
import time

import numpy as np

import toa_do_tdbao

# ---------------------------------------------------------------------------
#  BANG DH KIEU DHViz (Modified DH / Craig) cua canhtay_nhom7
# ---------------------------------------------------------------------------
#   i-1_T_i = Rx(alpha_{i-1}) . Tx(a_{i-1}) . Rz(theta_i) . Tz(d_i),    theta_i = q_i + theta_lech_i
#   DHViz (dr-rodriguez-molina.com/dhviz) dung DUNG quy uoc nay, cot theo DUNG thu tu duoi day.
#
#  i | alpha(i-1) (do) | a(i-1) (mm) | d(i) (mm) | theta_lech(i) (do) | khop
# ---+-----------------+-------------+-----------+--------------------+---------------------------------
#  1 |        0        |    0        |  92.5970  |      0.000000      | joint_1 (de, quay quanh z)
#  2 |      -90        |   10.6250   |   0       |    -89.796704      | joint_2 (vai)
#  3 |        0        |   77.7865   |   0       |     -0.203296      | joint_3 (khuyu)
#  4 |        0        |  101.9860   |  15.5630  |     90.000000      | joint_4 (co tay gat len xuong)
#  5 |       90        |   27.2950   |  70.6860  |    -91.910309      | joint_5 (xoay kim)  - luon 0
#  6 |       90        |   13.0722   |   5.0468  |    100.490408      | joint_6 (servo kim) - luon 0
#  7 |        0        |   86.6229   |   0       |      0             | CO DINH: goc khung 7 = DIEM CUOI
#
# Khung 0 = base_link (goc = tam mat duoi de, z len). Khung i (1..6) nam TREN truc khop i, cung chieu <axis> URDF.
# Truc z5 = huong kim (q = 0: chia thang len). Go vao DHViz: bang_dhviz() (met, radian, 6 chu so).
BANG_DH_DO = np.array([
    [0.0, 0.0, 92.5970, 0.000000],
    [-90.0, 10.6250, 0.0, -89.796704],
    [0.0, 77.7865, 0.0, -0.203296],
    [0.0, 101.9860, 15.5630, 90.000000],
    [90.0, 27.2950, 70.6860, -91.910309],
    [90.0, 13.0722, 5.0468, 100.490408],
    [0.0, 86.6229, 0.0, 0.0],
])
_AL = np.radians(BANG_DH_DO[:, 0])
_A = BANG_DH_DO[:, 1]
_D = BANG_DH_DO[:, 2]
_TH0 = np.radians(BANG_DH_DO[:, 3])

KHOP = ['joint_%d' % i for i in range(1, 7)]
GIOI_HAN = np.radians(88.0)       # URDF +-90 do; chua 2 do de cong_lenh khong phai kep (GIAI_IK_TUNG_BUOC.md muc 7)
GOC_BUT_DO = 151.0                # phi = q2 + q3 + q4 = goc but trong mat phang canh tay (180 = but thang dung)
GOC_BUT = math.radians(GOC_BUT_DO)
# phi = 151 do (do 09/10/2026 tren ca 2712 diem duong but): phi <= 147.5 -> q3 vuot 88 do; phi >= 152 -> goc chu T
# (225.0, 70.8) ngoai tam (khuyu phai duoi qua thang). 151: moi khop cach +-88 do >= 7.9 do, khuyu q3 >= 20.2 do.

Z_VIET, Z_NHAC = 0.0, 15.0        # mm: but cham mat / nhac but
V_VIET, V_HA, V_DI = 15.0, 15.0, 40.0    # mm/s: viet / ha-nhac but / di tren cao (giu nhu ban Bezier)
T_DAU = 3.0                       # s: lenh 0, tu tu the hien tai toi tren diem dau chu
BUOC_IK_MM = 0.5                  # 2 diem IK lien nhau cach <= 0.5 mm -> noi thang khop lech net <= 0.0015 mm
CUA_SO_DUNG_S = 0.1               # "tay dung" = moi mau /tcp_pose trong 0.1 s (gio sim) cuoi ...
DUNG_YEN_MM = 0.005               # ... nam trong hop canh <= 0.005 mm
CHO_TCP_S = 10.0                  # s: cho Gazebo (nguoi nghe lenh + mau /tcp_pose dau tien)
PHA_DI, PHA_HA, PHA_VIET, PHA_NHAC = 'di', 'ha', 'viet', 'nhac'   # 4 kieu manh cua duong but


# ===========================================================================
#  BUOC 1 - DONG HOC THUAN (FK) theo BANG DH
# ===========================================================================
def _A_dh(i, q):
    """Ma tran hang i+1 (Craig, nhu DHViz): Rx(alpha_{i-1}) Tx(a_{i-1}) Rz(theta_i) Tz(d_i), theta_i = _TH0[i] + q."""
    t = _TH0[i] + q
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(_AL[i]), np.sin(_AL[i])
    return np.array([[ct, -st, 0.0, _A[i]],
                     [st * ca, ct * ca, -sa, -sa * _D[i]],
                     [st * sa, ct * sa, ca, ca * _D[i]],
                     [0.0, 0.0, 0.0, 1.0]])


def khung_dh(q6):
    """8 khung 4x4 (mm): khung 0 (base_link), khung 1..6 (tren truc khop 1..6), khung 7 (diem cuoi)."""
    T = np.eye(4)
    ds = [T]
    for i, q in enumerate([*q6, 0.0]):                  # hang 7 co dinh: q = 0
        T = T @ _A_dh(i, q)
        ds.append(T)
    return ds


def diem_cuoi(q4):
    """Diem cuoi (mm) khi khop 1..4 = q4, khop 5 = khop 6 = 0."""
    return khung_dh([*q4, 0.0, 0.0])[7][:3, 3]


def bang_dhviz():
    """Bang DH de GO VAO DHViz: 7 hang [alpha(i-1) rad, a(i-1) m, d(i) m, theta(i) rad] (thu tu cot DHViz, q = 0),
    lam tron 6 chu so -> diem cuoi lech <= 0.001 mm (do 08/10/2026)."""
    B = BANG_DH_DO
    return np.column_stack([np.radians(B[:, 0]), B[:, 1] / 1000.0, B[:, 2] / 1000.0, np.radians(B[:, 3])]).round(6)


# ===========================================================================
#  BUOC 2 - DONG HOC NGUOC GIAI TICH cho 1 diem (giai chi tiet: GIAI_IK_TUNG_BUOC.md)
# ===========================================================================
#  Hang so lay THANG tu bang DH (khong go tay):
#    khop 5 = khop 6 = 0 -> 3 hang cuoi nhan lai thanh 1 ma tran CO DINH 4_T_7; cot 4 cua no = dau but trong khung 4.
T_4_7 = _A_dh(4, 0.0) @ _A_dh(5, 0.0) @ _A_dh(6, 0.0)
R_BUT = T_4_7[:3, 3]              # (rx, ry, rz) = (22.341, -155.861, 2.866) mm
D1, A1, A2, A3 = _D[0], _A[1], _A[2], _A[3]  # 92.597, 10.625, 77.7865, 101.986 mm
E = _D[3] + R_BUT[2]              # lech ngang khoi mat phang canh tay = d4 + rz = 18.429 mm
#  He phuong trinh (cot 4 cua ma tran cuoi 0_T_7, theta_i = q_i + theta_lech_i, phi = theta2 + theta3 + theta4):
#    x = cos(t1) (A1 + u) - sin(t1) E          u = A2 cos(t2) + A3 cos(t2+t3) + rx cos(phi) - ry sin(phi)
#    y = sin(t1) (A1 + u) + cos(t1) E          v = A2 sin(t2) + A3 sin(t2+t3) + rx sin(phi) + ry cos(phi)
#    z = D1 - v
#  Phuong trinh thu 4: phi = GOC_BUT (do nghieng cua but, hang 3 cua phan xoay 0_R_7 chi phu thuoc phi).


def dong_hoc_nguoc(p, phi=None):
    """Goc khop 1..4 (rad) dua diem cuoi (theo BANG DH) toi p = (x, y, z) mm voi goc but phi = q2 + q3 + q4 (rad,
    mac dinh GOC_BUT); khop 5 = khop 6 = 0. Cong thuc DONG, khong lap. He co 4 nghiem (+-rho x +-theta3): chon rho > 0 (voi ve phia
    truoc) va theta3 > 0 (khuyu q3 > 0). Diem ngoai tam / can khop vuot +-GIOI_HAN -> ValueError."""
    phi = GOC_BUT if phi is None else float(phi)
    x, y, z = (float(c) for c in p)
    # (1) theta1: binh phuong + cong 2 phuong trinh x, y -> (A1 + u)^2 = x^2 + y^2 - E^2 = rho^2
    rho2 = x * x + y * y - E * E
    if rho2 <= 0.0:
        raise ValueError('diem (%.1f, %.1f, %.1f) mm qua sat truc khop 1 (x^2 + y^2 <= E^2)' % (x, y, z))
    rho = math.sqrt(rho2)
    t1 = math.atan2(y, x) - math.atan2(E, rho)
    # (2) toa do trong mat phang canh tay: u nam ngang huong ra, v huong xuong
    u, v = rho - A1, D1 - z
    # (3) bot phan cua khau cuoi (dau but) - da biet vi phi da biet -> con lai bai toan 2 khau (A2, A3)
    wu = u - (R_BUT[0] * math.cos(phi) - R_BUT[1] * math.sin(phi))
    wv = v - (R_BUT[0] * math.sin(phi) + R_BUT[1] * math.cos(phi))
    # (4) theta3: binh phuong + cong -> wu^2 + wv^2 = A2^2 + A3^2 + 2 A2 A3 cos(theta3)
    c3 = (wu * wu + wv * wv - A2 * A2 - A3 * A3) / (2.0 * A2 * A3)
    if abs(c3) > 1.0:
        raise ValueError('diem (%.1f, %.1f, %.1f) mm ngoai tam canhtay_nhom7 voi goc but %.1f do (cos theta3 = %.4f)'
                         % (x, y, z, math.degrees(phi), c3))
    t3 = math.acos(c3)
    # (5) theta2: khai trien cos/sin(theta2 + theta3)
    t2 = math.atan2(wv, wu) - math.atan2(A3 * math.sin(t3), A2 + A3 * math.cos(t3))
    # (6) theta4 tu goc but
    t4 = phi - t2 - t3
    # (7) goc khop = theta - theta_lech, dua ve [-180, 180) do
    q = (np.array([t1, t2, t3, t4]) - _TH0[:4] + math.pi) % (2.0 * math.pi) - math.pi
    vuot = np.flatnonzero(np.abs(q) > GIOI_HAN)
    if len(vuot):
        raise ValueError('diem (%.1f, %.1f, %.1f) mm can khop %d = %.1f do, vuot +-%.0f do'
                         % (x, y, z, vuot[0] + 1, math.degrees(q[vuot[0]]), math.degrees(GIOI_HAN)))
    return q


# ===========================================================================
#  BUOC 3 - DUONG BUT tu BANG KHAI BAO (toa_do_tdbao.py)
# ===========================================================================
def bezier(C, s):
    """Diem tren duong Bezier bac n = len(C) - 1 tai tham so s (so hoac mang m gia tri trong 0..1):
        C(s) = sum_k comb(n, k) (1-s)^(n-k) s^k C[k]
    C: (n+1) x d diem dieu khien -> (m x d)."""
    C = np.asarray(C, float)
    n = len(C) - 1
    s = np.atleast_1d(np.asarray(s, float))[:, None]
    return sum(math.comb(n, k) * (1.0 - s) ** (n - k) * s ** k * C[k] for k in range(n + 1))


class Manh:
    """1 MANH cua duong but = 1 duong Bezier 3D (mm) tay di deu toc do v (mm/s).
      C       diem dieu khien (n+1) x 3: 2 diem = doan thang, 3 diem = cong bac 2
      vong    vong vien chu (1..10);  pha  PHA_DI / PHA_HA / PHA_VIET / PHA_NHAC"""

    def __init__(self, C, vong, pha, v):
        self.C = np.asarray(C, float)
        self.vong, self.pha, self.v = int(vong), pha, float(v)

    @property
    def bac(self):
        return len(self.C) - 1


def duong_but(chu=None):
    """Duong but = list Manh 3D noi tiep, tu bang khai bao (mac dinh toa_do_tdbao.CHU_TDBAO). Moi vong k:
        [di tren cao z = Z_NHAC tu tren dau vong truoc - vong 1 khong co] -> ha but thang dung -> cac manh vien
        (z = Z_VIET) -> nhac but thang dung (ve lai tren diem dau vong). TDBAO: 9 di + 10 ha + 96 viet + 10 nhac."""
    chu = toa_do_tdbao.CHU_TDBAO if chu is None else chu
    ra, tren = [], None
    for k, vong in enumerate(chu, 1):
        x0, y0 = vong[0][0]
        dau, xuong = (x0, y0, Z_NHAC), (x0, y0, Z_VIET)
        if tren is not None:
            ra.append(Manh([tren, dau], k, PHA_DI, V_DI))
        ra.append(Manh([dau, xuong], k, PHA_HA, V_HA))
        for C in vong:
            ra.append(Manh([(x, y, Z_VIET) for x, y in C], k, PHA_VIET, V_VIET))
        ra.append(Manh([xuong, dau], k, PHA_NHAC, V_HA))
        tren = dau
    return ra


# ===========================================================================
#  BUOC 4 - LAY DIEM TREN PHUONG TRINH + IK TUNG DIEM -> LENH
# ===========================================================================
def diem_tren_manh(C, buoc=BUOC_IK_MM):
    """(n+1) diem C(s), s chia deu n doan, 2 dau dung P0 / P_cuoi. n = ceil(bac * max_k |P_{k+1} - P_k| / buoc):
    |C'(s)| <= bac * max_k |P_{k+1} - P_k| nen 2 diem lien nhau cach <= buoc."""
    C = np.asarray(C, float)
    bac = len(C) - 1
    n = max(1, int(math.ceil(bac * np.linalg.norm(np.diff(C, axis=0), axis=1).max() / buoc)))
    P = bezier(C, np.linspace(0.0, 1.0, n + 1))
    P[0], P[-1] = C[0], C[-1]
    return P


class Lenh:
    """1 LENH gui vao Gazebo = 1 manh cua duong but (lenh 0: tu tu the hien tai ve tren diem dau chu).
      so            0..125
      manh          Manh (None voi lenh 0)
      P_dau         diem dau manh = cho tay dang dung (None voi lenh 0)
      P (m x 3 mm)  cac diem tay di qua, nam DUNG tren phuong trinh manh (khong gom P_dau); P[-1] = dich
      Q (m x 4 rad) IK giai tich cua tung diem P
      t (m,) s      time_from_start: |P[j] - P[j-1]| / v cong don (lenh 0: T_DAU)"""

    def __init__(self, so, manh, P_dau, P, Q, t):
        self.so, self.manh, self.P_dau = int(so), manh, None if P_dau is None else np.asarray(P_dau, float)
        self.P, self.Q, self.t = np.asarray(P, float), np.asarray(Q, float), np.asarray(t, float)

    @property
    def T(self):
        """Thoi gian lenh (s) = time_from_start cua diem cuoi."""
        return float(self.t[-1])

    def duong(self):
        """Duong mong muon cua lenh de ve / tinh sai so: P_dau + P (lenh 0: chi P)."""
        return self.P if self.P_dau is None else np.vstack([self.P_dau, self.P])


def tinh_ca_chu(manh=None, phi=None):
    """Lenh 0 (ve tren diem dau, T_DAU) + 1 lenh / manh: diem_tren_manh -> IK giai tich tung diem -> thoi diem.
    Tinh HET truoc khi gui: diem nao ngoai tam -> ValueError (khong gui gi)."""
    manh = duong_but() if manh is None else manh
    phi = GOC_BUT if phi is None else phi
    p0 = manh[0].C[0]
    ra = [Lenh(0, None, None, [p0], [dong_hoc_nguoc(p0, phi)], [T_DAU])]
    for k, m in enumerate(manh, 1):
        D = diem_tren_manh(m.C)
        Q = [dong_hoc_nguoc(p, phi) for p in D[1:]]
        t = np.cumsum(np.linalg.norm(np.diff(D, axis=0), axis=1)) / m.v
        ra.append(Lenh(k, m, D[0], D[1:], Q, t))
    return ra


def tao_lenh(Q, t):
    """1 ban tin JointTrajectory: du 6 ten khop, khop 5 = khop 6 = 0, CHI positions (controller noi thang trong
    khong gian khop giua 2 diem, toi diem cuoi thi dung), time_from_start = t (s)."""
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    m = JointTrajectory()
    m.joint_names = list(KHOP)
    for q, ti in zip(Q, t):
        d = JointTrajectoryPoint()
        d.positions = [float(x) for x in q] + [0.0, 0.0]
        giay = int(ti)
        d.time_from_start = Duration(sec=giay, nanosec=min(int(round((ti - giay) * 1e9)), 999999999))
        m.points.append(d)
    return m


# ===========================================================================
#  BUOC 5 - GAZEBO: GUI 1 LENH, CHO TAY DUNG, DOC VET /tcp_pose
# ===========================================================================
def da_dung(mau, t_gui, T, cua_so=CUA_SO_DUNG_S, dung_yen=DUNG_YEN_MM):
    """mau (n x 4): [stamp (s, GIO SIM cua Gazebo), x, y, z (mm)] theo thu tu nhan, mau[0] = mau cuoi TRUOC khi gui.
    Tay DA DUNG khi: mau moi nhat co stamp >= t_gui + T (lenh da chay het, tinh theo gio sim nen Gazebo cham hon
    thoi gian thuc van dung) VA co du cua_so giay mau, moi mau trong cua_so giay cuoi nam trong hop canh <= dung_yen."""
    mau = np.asarray(mau, float).reshape(-1, 4)
    if not len(mau) or mau[-1, 0] < t_gui + T or mau[0, 0] > mau[-1, 0] - cua_so:
        return False
    cuoi = mau[mau[:, 0] >= mau[-1, 0] - cua_so, 1:]
    return bool(np.ptp(cuoi, axis=0).max() <= dung_yen)


class KetNoiGazebo:
    """Publisher /arm_controller/joint_trajectory + nghe /tcp_pose (geometry_msgs/PointStamped, met, ~1000 Hz) o
    1 luong nen. rclpy chua init thi tu init, dong() tu shutdown."""

    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PointStamped
        from rclpy.executors import SingleThreadedExecutor
        from trajectory_msgs.msg import JointTrajectory
        self._tu_init = not rclpy.ok()
        if self._tu_init:
            rclpy.init()
        self.node = rclpy.create_node('dong_hoc_nguoc_giai_tich')
        self.pub = self.node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self._khoa = threading.Lock()
        self._mau = []                                   # [stamp s, x, y, z mm]
        self.node.create_subscription(PointStamped, '/tcp_pose', self._nhan, 1000)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self.node)
        self._luong = threading.Thread(target=self._ex.spin, daemon=True)
        self._luong.start()

    def _nhan(self, m):
        if m.header.frame_id == 'base_link':
            with self._khoa:
                self._mau.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                  m.point.x * 1000.0, m.point.y * 1000.0, m.point.z * 1000.0))

    def san_sang(self, cho_s=None):
        """Doi toi khi co nguoi nghe lenh (node cong_lenh) VA da co mau /tcp_pose. Tra None neu san sang, chuoi
        bao loi neu het cho_s giay (mac dinh CHO_TCP_S)."""
        het = time.monotonic() + (CHO_TCP_S if cho_s is None else cho_s)
        while time.monotonic() < het:
            with self._khoa:
                co_mau = bool(self._mau)
            if co_mau and self.pub.get_subscription_count() > 0:
                return None
            time.sleep(0.05)
        thieu = []
        if self.pub.get_subscription_count() == 0:
            thieu.append('khong ai nghe /arm_controller/joint_trajectory')
        with self._khoa:
            if not self._mau:
                thieu.append('chua nhan /tcp_pose')
        return '%s (ROS_DOMAIN_ID = %s - nhom7 la 2; Gazebo canhtay_nhom7 da chay?)' % (
            ', '.join(thieu), os.environ.get('ROS_DOMAIN_ID', '0'))

    def chay_lenh(self, lenh, cho=time.sleep):
        """Gui `lenh`, cho (goi cho(0.02) lien tuc - cua so 3D dung plt.pause de van xoay duoc) toi khi tay DUNG
        (da_dung), tra VET (n x 4: stamp s, x, y, z mm) tu mau cuoi truoc khi gui toi mau dung. Qua 10 s + 4 T
        (gio that) ma chua dung -> TimeoutError."""
        with self._khoa:
            self._mau = self._mau[-1:]                   # chi giu mau cuoi: cho tay dang dung truoc lenh
            t_gui = self._mau[0][0]
        self.pub.publish(tao_lenh(lenh.Q, lenh.t))
        het = time.monotonic() + 10.0 + 4.0 * lenh.T
        while True:
            with self._khoa:
                vet = np.array(self._mau, float)
            if da_dung(vet, t_gui, lenh.T):
                return vet
            if time.monotonic() > het:
                raise TimeoutError('lenh %d: sau %.0f s tay van chua dung (Gazebo con chay? /tcp_pose con phat?)'
                                   % (lenh.so, 10.0 + 4.0 * lenh.T))
            cho(0.02)

    def dong(self):
        import rclpy
        self._ex.shutdown()
        # rclpy Jazzy: Executor.shutdown() tra ve NGAY, luong spin con trong code C++ -> phai join truoc khi huy node,
        # khong thi Python thoat giua chung -> 'terminate called without an active exception' (ma 134, 06/10/2026).
        self._luong.join(timeout=5.0)
        self.node.destroy_node()
        if self._tu_init:
            rclpy.try_shutdown()


# ===========================================================================
#  BUOC 6 - SAI SO + CHU IN RA + VONG CHINH
# ===========================================================================
def chieu_len_doan(X, A, B):
    """Khoang cach (n x m) tu MOI diem X (n x 3) toi MOI doan A[m] -> B[m] (m x 3)."""
    X = np.atleast_2d(np.asarray(X, float))
    A, B = np.asarray(A, float), np.asarray(B, float)
    AB = B - A
    L2 = np.einsum('mk,mk->m', AB, AB)
    u = np.einsum('nmk,mk->nm', X[:, None, :] - A[None, :, :], AB) / np.where(L2 > 0, L2, 1.0)
    u = np.clip(np.where(L2 > 0, u, 0.0), 0.0, 1.0)
    return np.linalg.norm(X[:, None, :] - (A[None, :, :] + u[:, :, None] * AB[None, :, :]), axis=2)


def sai_so(lenh, vet):
    """(sai so diem dung, sai so vet) mm: |mau cuoi - dich| va khoang cach lon nhat tu moi mau cua vet toi duong cong
    MONG MUON cua manh (lay day 0.05 mm tren phuong trinh). Lenh 0 (tu tu the bat ky): sai so vet = None."""
    g = vet[-1, 1:]
    dung = float(np.linalg.norm(g - lenh.P[-1]))
    if lenh.manh is None:
        return dung, None
    day = diem_tren_manh(lenh.manh.C, 0.05)
    return dung, float(chieu_len_doan(vet[:, 1:], day[:-1], day[1:]).min(axis=1).max())


def _goc(q):
    return '[' + ', '.join('%7.3f' % v for v in np.degrees(q)) + ']'


def chu_lenh(lenh, vet=None, ss=None):
    """Thong tin 1 lenh (in terminal + o chu cua so): dich, goc khop IK, diem Gazebo doc ve, sai so."""
    q, p = lenh.Q[-1], lenh.P[-1]
    if lenh.manh is None:
        d = ['lenh   0/125  ve tren diem dau chu  t = %.1f s' % lenh.T]
    else:
        m = lenh.manh
        d = ['lenh %3d/125  vong %2d  %-4s  %s  %3d diem IK  t = %.3f s'
             % (lenh.so, m.vong, m.pha, 'doan thang' if m.bac == 1 else 'cong bac 2', len(lenh.P), lenh.T)]
    d.append('  dich   (%8.3f, %8.3f, %7.3f) mm   q = %s do   q2+q3+q4 = %.3f'
             % (p[0], p[1], p[2], _goc(q), math.degrees(q[1:].sum())))
    if vet is not None:
        g = vet[-1, 1:]
        d.append('  Gazebo (%8.3f, %8.3f, %7.3f) mm   sai so diem dung %.4f mm%s'
                 % (g[0], g[1], g[2], ss[0], '' if ss[1] is None else '   sai so vet %.4f mm' % ss[1]))
    return '\n'.join(d)


def in_tom_tat(cac_lenh, ra=None):
    """Hang so IK + so manh / diem + goc khop nho / lon nhat + thoi gian du kien."""
    ra = ra or sys.stdout
    Q = np.vstack([l.Q for l in cac_lenh])
    P = np.vstack([l.P for l in cac_lenh])
    lech = max(np.linalg.norm(diem_cuoi(q) - p) for q, p in zip(Q, P))
    viet = [l for l in cac_lenh if l.manh is not None and l.manh.pha == PHA_VIET]
    print('IK giai tich: D1 = %.4f  A1 = %.4f  A2 = %.4f  A3 = %.4f  E = %.4f mm  (rx, ry, rz) = (%.4f, %.4f, %.4f)'
          ' mm  goc but phi = q2+q3+q4 = %.1f do' % (D1, A1, A2, A3, E, *R_BUT, GOC_BUT_DO), file=ra)
    print('chu "TDBAO": %d lenh = ve diem dau + %d manh (%d viet: %d doan thang, %d cong bac 2); %d diem IK'
          % (len(cac_lenh), len(cac_lenh) - 1, len(viet), sum(l.manh.bac == 1 for l in viet),
             sum(l.manh.bac == 2 for l in viet), len(P)), file=ra)
    print('IK: FK(IK) lech toi da %.1e mm; goc khop 1..4 (do) tu %s den %s; tay di het %.0f s (chua tinh luc dung)'
          % (lech, np.round(np.degrees(Q.min(0)), 1), np.round(np.degrees(Q.max(0)), 1),
             sum(l.T for l in cac_lenh)), file=ra)


def main(argv=None):
    ap = argparse.ArgumentParser(description='IK giai tich canhtay_nhom7: viet "TDBAO" (Arial) len mat z = 0')
    ap.add_argument('--chi-tinh', action='store_true', help='chi tinh IK + in tom tat, khong gui')
    ap.add_argument('--ve', action='store_true', help='mo cua so matplotlib 3D (keo chuot trai de xoay)')
    ap.add_argument('--luu-anh', metavar='PNG', help='cung --ve: khong mo cua so - chay het roi luu anh PNG')
    a = ap.parse_args(argv)
    if a.luu_anh and not a.ve:
        ap.error('--luu-anh chi dung cung --ve')
    if a.luu_anh:
        import matplotlib
        matplotlib.use('Agg')                   # luu anh: khong can man hinh
    try:
        cac_lenh = tinh_ca_chu()
    except ValueError as e:
        print('KHONG GUI: %s' % e)
        return 1
    in_tom_tat(cac_lenh)
    xem = None
    if a.ve:
        import xem_3d
        xem = xem_3d.Xem3D(cac_lenh)
    if a.chi_tinh:
        try:
            if xem is not None:                 # mo phong: que tay di qua cuoi tung manh, khong co vet do
                for lenh in cac_lenh:
                    xem.ve_lenh(lenh, None, chu_lenh(lenh), 'chi tinh (khong Gazebo): lenh %d/125' % lenh.so)
                    xem.cho(0.02)
                xem.ket_thuc(a.luu_anh)
            return 0
        finally:
            if xem is not None:
                xem.dong()
    ket_noi = KetNoiGazebo()
    try:
        loi = ket_noi.san_sang()
        if loi:
            print('KHONG GUI DUOC: %s' % loi)
            return 1
        bat_dau = time.monotonic()
        dung_max, vet_max = 0.0, 0.0
        for lenh in cac_lenh:
            vet = ket_noi.chay_lenh(lenh, cho=time.sleep if xem is None else xem.cho)
            ss = sai_so(lenh, vet)
            dung_max = max(dung_max, ss[0]) if lenh.manh is not None else dung_max
            if lenh.manh is not None and lenh.manh.pha == PHA_VIET:
                vet_max = max(vet_max, ss[1])
            chu = chu_lenh(lenh, vet, ss)
            print(chu, flush=True)
            if xem is not None:
                xem.ve_lenh(lenh, vet, chu, 'lenh %d/125   %.0f s   sai so diem dung lon nhat %.4f mm   sai so vet '
                            'luc viet lon nhat %.4f mm' % (lenh.so, time.monotonic() - bat_dau, dung_max, vet_max))
        print('XONG: %d lenh trong %.0f s; sai so diem dung lon nhat %.4f mm (lenh 1..125); sai so vet lon nhat luc '
              'viet %.4f mm' % (len(cac_lenh), time.monotonic() - bat_dau, dung_max, vet_max), flush=True)
        if xem is not None:
            xem.ket_thuc(a.luu_anh)
        return 0
    except TimeoutError as e:
        print('DUNG GIUA CHUNG: %s' % e)
        return 1
    finally:
        ket_noi.dong()
        if xem is not None:
            xem.dong()


if __name__ == '__main__':
    sys.exit(main())
```
<!-- HET dong_hoc_nguoc.py -->

### test_dong_hoc_nguoc.py

<!-- BAT DAU test_dong_hoc_nguoc.py -->
```python
"""dong_hoc_nguoc.py (canhtay_nhom7, IK GIAI TICH): bang DH dung URDF, IK giai tich dung + khu hoi + bao loi,
bang khai bao toa_do_tdbao.py dung font, duong but, lay diem tren phuong trinh, lenh, cho tay dung, vong dung-tung-
manh qua DDS that voi 'Gazebo gia'."""
import math
import os
import re
import threading
import time

import numpy as np
import pytest

import dong_hoc_nguoc as dh
import toa_do_tdbao

THU_MUC = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(THU_MUC, '..', 'ros2', 'canhtay_nhom7', 'urdf', 'canhtay.urdf.xacro')


# ---------------------------------------------------------------------------
#  BUOC 1 - bang DH
# ---------------------------------------------------------------------------
def _urdf_chuoi():
    """(origin mm, truc) cua joint_1..6 + tcp_joint, dung thu tu trong file (moi rpy = 0)."""
    s = open(URDF).read()
    return [(np.array(o.split(), float) * 1000.0, np.array(a.split(), float))
            for o, a in re.findall(r'<joint name="\w+" type="revolute">.*?<origin xyz="([^"]+)"'
                                   r'.*?<axis xyz="([^"]+)"', s, re.S)]


def _quay(truc, g):
    k = truc / np.linalg.norm(truc)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(g) * K + (1 - math.cos(g)) * K @ K


def _fk_urdf(chuoi, q6):
    """Diem cuoi (mm) tinh thang tu URDF goc (khong qua DH)."""
    R, p = np.eye(3), np.zeros(3)
    for (o, a), qi in zip(chuoi, list(q6) + [0.0]):
        p = p + R @ o
        R = R @ _quay(a, qi)
    return p


def _Rx(g):
    c, s = math.cos(g), math.sin(g)
    return np.array([[1.0, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def _Rz(g):
    c, s = math.cos(g), math.sin(g)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]])


def _T(x=0.0, z=0.0):
    T = np.eye(4)
    T[0, 3], T[2, 3] = x, z
    return T


def test_bang_dh_khop_urdf_goc():
    chuoi = _urdf_chuoi()
    assert len(chuoi) == 7                                  # 6 khop + tcp_joint
    rng = np.random.default_rng(0)
    lech = 0.0
    for _ in range(3000):
        q = rng.uniform(-math.pi / 2, math.pi / 2, 6)
        lech = max(lech, np.linalg.norm(dh.khung_dh(q)[7][:3, 3] - _fk_urdf(chuoi, q)))
    assert lech < 0.05, lech                                # do 06/10 + 08/10/2026: 0.017 mm


def test_q0_la_dang_base_kim_chia_len():
    assert np.allclose(dh.diem_cuoi(np.zeros(4)), [33.242, 18.429, 428.230], atol=0.01)
    assert np.allclose(dh.khung_dh(np.zeros(6))[5][:3, 2], [0.0, 0.0, 1.0], atol=1e-6)   # z5 = huong kim


def test_bang_dhviz_go_vao_ra_dung_diem_cuoi():
    """bang_dhviz() (met, radian, 6 chu so) qua cong thuc Craig VIET LAI o day ra dung diem cuoi."""
    B = dh.bang_dhviz()
    assert B.shape == (7, 4)
    rng = np.random.default_rng(3)
    lech = 0.0
    for k in range(3001):
        q = np.zeros(6) if k == 0 else rng.uniform(-math.pi / 2, math.pi / 2, 6)
        T = np.eye(4)
        for (al, a, d, th), qi in zip(B, [*q, 0.0]):           # Craig: Rx(alpha) Tx(a) Rz(theta) Tz(d)
            T = T @ _Rx(al) @ _T(x=a) @ _Rz(th + qi) @ _T(z=d)
        if k == 0:
            assert np.allclose(T[:3, 3], [0.033242, 0.018429, 0.428230], atol=1e-6)
        lech = max(lech, np.linalg.norm(T[:3, 3] * 1000.0 - dh.khung_dh(q)[7][:3, 3]))
    assert lech < 0.001, lech


# ---------------------------------------------------------------------------
#  BUOC 2 - IK giai tich
# ---------------------------------------------------------------------------
def test_hang_so_ik_lay_tu_bang_dh():
    assert np.allclose([dh.D1, dh.A1, dh.A2, dh.A3], [92.597, 10.625, 77.7865, 101.986])
    assert np.allclose(dh.R_BUT, [22.341, -155.861, 2.866], atol=5e-4)
    assert abs(dh.E - 18.429) < 5e-4
    assert abs(dh._TH0[1:4].sum()) < 1e-12                  # tong theta_lech khop 2..4 = 0 -> phi = q2 + q3 + q4
    rng = np.random.default_rng(5)
    for _ in range(200):                                    # 4_T_7 khong doi theo q1..q4: dau but trong khung 4
        q = rng.uniform(-1.5, 1.5, 4)
        K = dh.khung_dh([*q, 0.0, 0.0])
        assert np.allclose(np.linalg.solve(K[4], K[7][:, 3])[:3], dh.R_BUT, atol=1e-9)


def test_he_phuong_trinh_cot_4_trung_fk():
    """3 phuong trinh x, y, z viet trong comment BUOC 2 (va GIAI_IK_TUNG_BUOC.md) = FK nhan ma tran DH."""
    rng = np.random.default_rng(6)
    for _ in range(2000):
        q = rng.uniform(-math.pi / 2, math.pi / 2, 4)
        t1, t2, t3, t4 = q + dh._TH0[:4]
        phi = t2 + t3 + t4
        rx, ry, _ = dh.R_BUT
        u = dh.A2 * math.cos(t2) + dh.A3 * math.cos(t2 + t3) + rx * math.cos(phi) - ry * math.sin(phi)
        v = dh.A2 * math.sin(t2) + dh.A3 * math.sin(t2 + t3) + rx * math.sin(phi) + ry * math.cos(phi)
        p = [math.cos(t1) * (dh.A1 + u) - math.sin(t1) * dh.E, math.sin(t1) * (dh.A1 + u) + math.cos(t1) * dh.E,
             dh.D1 - v]
        assert np.allclose(p, dh.diem_cuoi(q), atol=1e-9)


def test_ik_khu_hoi_ra_dung_goc():
    """Tu the ngau nhien thuoc nhanh code chon (rho = A1 + u > 0, theta3 > 0): IK(FK(q), phi = q2+q3+q4) = q."""
    rng = np.random.default_rng(7)
    so = 0
    while so < 2000:
        q = rng.uniform(-dh.GIOI_HAN, dh.GIOI_HAN, 4)
        t = q + dh._TH0[:4]
        K = dh.khung_dh([*q, 0.0, 0.0])
        if np.linalg.solve(K[1], K[7][:, 3])[0] <= 0 or t[2] <= 0:   # x trong khung 1 = A1 + u
            continue
        so += 1
        assert np.allclose(dh.dong_hoc_nguoc(dh.diem_cuoi(q), t[1:].sum()), q, atol=1e-9)


def test_ik_moi_diem_tdbao_dung_va_goc_but_151():
    for lenh in dh.tinh_ca_chu():
        for p, q in zip(lenh.P, lenh.Q):
            assert np.linalg.norm(dh.diem_cuoi(q) - p) < 1e-9
            assert abs(math.degrees(q[1:].sum()) - 151.0) < 1e-9
            assert np.abs(q).max() <= dh.GIOI_HAN


def test_ik_vi_du_manh_15():
    """Vi du trong spec + GIAI_IK_TUNG_BUOC.md: dau va cuoi manh #15 (chu D, cong bac 2)."""
    l = dh.tinh_ca_chu()[15]
    assert l.manh.bac == 2 and l.manh.vong == 2
    assert np.allclose(l.P_dau, [224.987, 32.570, 0.0])
    assert np.allclose(np.degrees(dh.dong_hoc_nguoc(l.P_dau)), [3.587, 47.994, 40.487, 62.519], atol=1e-3)
    assert np.allclose(l.P[-1], [224.561, 27.227, 0.0])
    assert np.allclose(np.degrees(l.Q[-1]), [2.240, 46.732, 42.459, 61.808], atol=1e-3)
    assert len(l.P) == 14 and abs(l.T - 0.358) < 1e-3


@pytest.mark.parametrize('p, chu', [((400.0, 0.0, 0.0), 'ngoai tam'),
                                    ((5.0, 5.0, 0.0), 'qua sat truc khop 1'),
                                    ((60.0, 0.0, 0.0), 'vuot')])
def test_ik_bao_loi_ro_rang(p, chu):
    with pytest.raises(ValueError, match=chu):
        dh.dong_hoc_nguoc(p)


# ---------------------------------------------------------------------------
#  BUOC 3 - bang khai bao + duong but
# ---------------------------------------------------------------------------
def test_bang_khai_bao_10_vong_96_manh_noi_lien_va_kin():
    C = toa_do_tdbao.CHU_TDBAO
    assert len(C) == 10 and [len(v) for v in C] == [8, 12, 10, 14, 9, 10, 8, 5, 11, 9]
    so = [len(m) for v in C for m in v]
    assert len(so) == 96 and so.count(2) == 34 and so.count(3) == 62
    for v in C:
        for i, m in enumerate(v):
            assert m[-1] == v[(i + 1) % len(v)][0]          # cuoi manh i = dau manh i+1, cuoi vong = dau vong


def test_bang_khai_bao_dung_cho_xoay_doc_xuoi():
    tat = np.vstack([dh.diem_tren_manh(np.array(m), 0.2) for v in toa_do_tdbao.CHU_TDBAO for m in v])
    assert np.allclose(tat.min(0), [194.5, -70.8], atol=0.1) and np.allclose(tat.max(0), [225.5, 70.8], atol=0.1)
    tam = [np.vstack([np.array(m) for m in v]).mean(0) for v in toa_do_tdbao.CHU_TDBAO]
    assert tam[0][1] > 40 and tam[-1][1] < -40               # T o phia +y, O o phia -y (doc xuoi khi dung sau robot)
    T = np.vstack([np.array(m) for m in toa_do_tdbao.CHU_TDBAO[0]])
    assert T[:, 0].max() - T[:, 0].min() > 29.0              # chu T cao 30 mm doc theo x (dau chu huong +x)


def test_tao_toa_do_sinh_lai_giong_het_file():
    import tao_toa_do_tdbao as tt
    if not os.path.isfile(tt.FONT_ARIAL):
        pytest.skip('may khong co font Arial')
    with open(os.path.join(THU_MUC, 'toa_do_tdbao.py'), encoding='utf-8') as f:
        assert tt.van_ban(tt.dat_cho(tt.manh_font())) == f.read()


def test_tao_toa_do_thieu_font_bao_ro(tmp_path):
    import tao_toa_do_tdbao as tt
    with pytest.raises(FileNotFoundError, match='ttf-mscorefonts-installer'):
        tt.manh_font(font=str(tmp_path / 'khong_co.ttf'))


def test_duong_but_125_manh():
    M = dh.duong_but()
    pha = [m.pha for m in M]
    assert len(M) == 125 and pha.count('di') == 9 and pha.count('ha') == 10 and pha.count('viet') == 96 \
        and pha.count('nhac') == 10
    for a, b in zip(M[:-1], M[1:]):
        assert np.allclose(a.C[-1], b.C[0])                  # noi tiep
    for m in M:
        z = m.C[:, 2]
        if m.pha == 'viet':
            assert np.all(z == dh.Z_VIET) and m.v == dh.V_VIET
        elif m.pha == 'di':
            assert np.all(z == dh.Z_NHAC) and m.v == dh.V_DI
        else:
            assert sorted(z) == [dh.Z_VIET, dh.Z_NHAC] and np.allclose(m.C[0, :2], m.C[1, :2])


# ---------------------------------------------------------------------------
#  BUOC 4 - lay diem + lenh
# ---------------------------------------------------------------------------
def test_bezier_cong_thuc():
    C = np.array([[0.0, 0.0], [2.0, 4.0], [4.0, 0.0]])
    s = np.array([0.0, 0.25, 0.5, 1.0])
    ky_vong = ((1 - s) ** 2)[:, None] * C[0] + (2 * s * (1 - s))[:, None] * C[1] + (s ** 2)[:, None] * C[2]
    assert np.allclose(dh.bezier(C, s), ky_vong)
    assert np.allclose(dh.bezier(C[[0, 2]], s), (1 - s)[:, None] * C[0] + s[:, None] * C[2])


def test_diem_tren_manh_dung_phuong_trinh_cach_toi_da_0_5():
    for m in dh.duong_but():
        P = dh.diem_tren_manh(m.C)
        assert np.array_equal(P[0], m.C[0]) and np.array_equal(P[-1], m.C[-1])
        assert np.linalg.norm(np.diff(P, axis=0), axis=1).max() <= 0.5 + 1e-12
        n = len(P) - 1
        assert np.allclose(P, dh.bezier(m.C, np.linspace(0, 1, n + 1)), atol=1e-12)


def test_tinh_ca_chu_126_lenh_thoi_gian_dung_toc_do():
    L = dh.tinh_ca_chu()
    assert len(L) == 126 and L[0].manh is None and L[0].T == dh.T_DAU
    assert np.allclose(L[0].P[-1], L[1].P_dau)
    assert sum(len(l.P) for l in L) == 2588
    for l in L[1:]:
        D = l.duong()
        assert np.all(np.diff(np.r_[0.0, l.t]) > 0)
        assert np.allclose(np.linalg.norm(np.diff(D, axis=0), axis=1) / np.diff(np.r_[0.0, l.t]), l.manh.v)
    for a, b in zip(L[1:-1], L[2:]):
        assert np.allclose(a.P[-1], b.P_dau)                 # lenh sau bat dau dung cho lenh truoc dung


def test_noi_thang_khop_giua_2_diem_lech_net_rat_nho():
    """Controller noi THANG trong khong gian khop giua 2 diem lien: dau but lech doan thang Descartes < 0.002 mm
    (do 09/10/2026: 0.0015 mm) -> di dung duong cong ma khong can van toc khop."""
    lech = 0.0
    for l in dh.tinh_ca_chu()[1:]:
        D = l.duong()
        Q = np.vstack([dh.dong_hoc_nguoc(D[0]), l.Q])
        for j in range(len(l.P)):
            X = np.array([dh.diem_cuoi(Q[j] + u * (Q[j + 1] - Q[j])) for u in (0.25, 0.5, 0.75)])
            lech = max(lech, dh.chieu_len_doan(X, D[j:j + 1], D[j + 1:j + 2]).max())
    assert lech < 0.002, lech


def test_tao_lenh_6_khop_chi_positions():
    L = dh.tinh_ca_chu()[15]
    m = dh.tao_lenh(L.Q, L.t)
    assert m.joint_names == ['joint_%d' % i for i in range(1, 7)] and len(m.points) == len(L.P)
    for d, q, t in zip(m.points, L.Q, L.t):
        assert np.allclose(d.positions, [*q, 0.0, 0.0]) and len(d.velocities) == 0
        assert abs(d.time_from_start.sec + d.time_from_start.nanosec * 1e-9 - t) < 1e-9


# ---------------------------------------------------------------------------
#  BUOC 5 - cho tay dung
# ---------------------------------------------------------------------------
def _mau(t0, t1, dt, p):
    t = np.arange(t0, t1 + 1e-9, dt)
    return np.column_stack([t, np.tile(p, (len(t), 1))])


def test_da_dung_dung_luc():
    dung = _mau(10.0, 11.0, 0.001, [1.0, 2.0, 3.0])
    assert dh.da_dung(dung, 10.0, 0.5)                       # qua T, dung yen 0.1 s
    assert not dh.da_dung(dung, 10.0, 1.5)                   # chua qua T (gio sim)
    chay = dung.copy()
    chay[:, 1] += np.linspace(0.0, 1.0, len(chay))           # dang chay 1 mm/s
    assert not dh.da_dung(chay, 10.0, 0.5)
    ngan = _mau(10.0, 10.05, 0.001, [1.0, 2.0, 3.0])
    assert not dh.da_dung(ngan, 10.0, 0.01)                  # chua du 0.1 s mau
    assert not dh.da_dung(np.empty((0, 4)), 0.0, 0.0)
    rung = dung.copy()
    rung[-50:, 2] += 0.006                                   # nhich 0.006 mm trong 0.1 s cuoi -> chua dung
    assert not dh.da_dung(rung, 10.0, 0.5)


# ---------------------------------------------------------------------------
#  BUOC 5 + 6 - qua DDS that voi "Gazebo gia"
# ---------------------------------------------------------------------------
class GazeboGia:
    """Node gia: nghe /arm_controller/joint_trajectory, phat /tcp_pose = FK diem cuoi cua lenh moi nhat, stamp
    (gio sim gia) tien 0.05 s moi lan phat (200 Hz gio that -> gio sim chay nhanh 10 lan). Ghi lai luc nhan moi lenh
    va luc lenh truoc da chay het (de kiem gui TUAN TU)."""

    def __init__(self, rclpy):
        from geometry_msgs.msg import PointStamped
        from rclpy.executors import SingleThreadedExecutor
        from trajectory_msgs.msg import JointTrajectory
        self.node = rclpy.create_node('gazebo_gia')
        self.pub = self.node.create_publisher(PointStamped, '/tcp_pose', 10)
        self.node.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory', self._lenh, 10)
        self.t_sim, self.p = 100.0, dh.diem_cuoi(np.radians([0.0, 45.0, 45.0, 45.0]))
        self.nhan = []                                         # (t_sim nhan, T lenh, dich mm)
        self._PS = PointStamped
        self.node.create_timer(0.005, self._phat)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self.node)
        self._luong = threading.Thread(target=self._ex.spin, daemon=True)
        self._luong.start()

    def _lenh(self, m):
        d = m.points[-1]
        dich = dh.diem_cuoi(np.array(d.positions[:4]))
        self.nhan.append((self.t_sim, d.time_from_start.sec + d.time_from_start.nanosec * 1e-9, dich))
        self.p = dich

    def _phat(self):
        self.t_sim += 0.05
        m = self._PS()
        m.header.frame_id = 'base_link'
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(int(round(self.t_sim * 1e9)), 1000000000)
        m.point.x, m.point.y, m.point.z = (float(c) / 1000.0 for c in self.p)
        self.pub.publish(m)

    def dong(self):
        self._ex.shutdown()
        self._luong.join(timeout=5.0)
        self.node.destroy_node()


@pytest.fixture
def ros():
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.try_shutdown()


def test_vong_chinh_gui_tung_manh_cho_dung_qua_dds(ros, capsys):
    gia = GazeboGia(ros)
    try:
        assert dh.main([]) == 0
    finally:
        gia.dong()
    L = dh.tinh_ca_chu()
    assert len(gia.nhan) == 126
    for (t_nhan, _, dich), l in zip(gia.nhan, L):
        assert np.allclose(dich, l.P[-1], atol=1e-6)        # lenh k dua tay toi dung dich cua lenh k
    for (t0, T0, _), (t1, _, _) in zip(gia.nhan[:-1], gia.nhan[1:]):
        # lenh sau CHI gui khi lenh truoc da chay het (gio sim). t_gui = mau cuoi TRUOC khi gui, co the som hon luc
        # Gazebo gia nhan lenh toi 1 nhip phat (0.05 s) -> chua 1 nhip.
        assert t1 >= t0 + T0 - 0.05 - 1e-9
    ra = capsys.readouterr().out
    assert ra.count('\nlenh ') == 126 and 'XONG: 126 lenh' in ra and 'sai so diem dung lon nhat 0.0000 mm' in ra


def test_ctrl_c_giua_chung_van_dong_ket_noi(ros, monkeypatch):
    """Ctrl+C luc dang cho tay dung: KeyboardInterrupt di ra ngoai, nhung KetNoiGazebo.dong() van chay (khong de luong
    spin ROS song luc Python thoat -> abort 134)."""
    gia = GazeboGia(ros)
    da_dong = []
    goc_dong = dh.KetNoiGazebo.dong

    def ngat(self, lenh, cho=None):
        raise KeyboardInterrupt

    def dong(self):
        da_dong.append(True)
        goc_dong(self)
    monkeypatch.setattr(dh.KetNoiGazebo, 'chay_lenh', ngat)
    monkeypatch.setattr(dh.KetNoiGazebo, 'dong', dong)
    try:
        with pytest.raises(KeyboardInterrupt):
            dh.main([])
    finally:
        gia.dong()
    assert da_dong == [True]


def test_khong_co_gazebo_thoat_1_khong_treo(ros, monkeypatch, capsys):
    monkeypatch.setattr(dh, 'CHO_TCP_S', 1.0)
    t0 = time.monotonic()
    assert dh.main([]) == 1
    assert time.monotonic() - t0 < 10.0
    assert 'KHONG GUI DUOC' in capsys.readouterr().out


# ---------------------------------------------------------------------------
#  main khong ROS
# ---------------------------------------------------------------------------
def test_main_chi_tinh_in_tom_tat(capsys):
    assert dh.main(['--chi-tinh']) == 0
    ra = capsys.readouterr().out
    assert 'E = 18.4290 mm' in ra and '126 lenh' in ra and '2588 diem IK' in ra and 'phi = q2+q3+q4 = 151.0' in ra


def test_main_luu_anh_phai_kem_ve():
    with pytest.raises(SystemExit) as e:
        dh.main(['--luu-anh', 'a.png'])
    assert e.value.code == 2


def test_main_diem_ngoai_tam_khong_gui(monkeypatch, capsys):
    monkeypatch.setattr(dh, 'GOC_BUT', math.radians(160.0))   # phi 160: goc chu T ngoai tam
    assert dh.main(['--chi-tinh']) == 1
    assert 'KHONG GUI' in capsys.readouterr().out
```
<!-- HET test_dong_hoc_nguoc.py -->

### xem_3d.py

<!-- BAT DAU xem_3d.py -->
```python
"""
xem_3d.py - cua so matplotlib 3D cho dong_hoc_nguoc.py (khong chay truc tiep: python3 dong_hoc_nguoc.py --ve).
  Khung TRAI  "ca canh tay": que xam noi goc 8 khung DH (FK theo bang DH voi goc IK cua lenh vua chay), cham do
               = dau but, chu tren mat z = 0.
  Khung PHAI  "phong vao chu": XANH = duong mong muon (cac diem dua vao IK, vach san tu dau; net lien = viet,
               net dut = nhac but), cham xanh = cuoi moi manh, net vang = manh vua chay; DO = vet /tcp_pose
               Gazebo, them SAU MOI LAN TAY DUNG, cham do = diem dung.
  Chuot (mac dinh matplotlib 3D): keo trai = xoay, keo phai = phong to / thu nho, keo giua = dich.
Hinh chi them sau khi tay dung; trong luc tay chay, cho() goi plt.pause nen van xoay duoc.
"""
import os
import time

import numpy as np

import dong_hoc_nguoc as dh

XANH = '#1f6fd1'        # duong MONG MUON: toa do dua vao dong hoc nguoc
DO = '#d62728'          # duong THUC TE: /tcp_pose cua Gazebo
VANG = '#f2b705'        # manh vua chay
BUOC_VE_MM = 0.05       # vet Gazebo: bo mau cach mau giu truoc < 0.05 mm (/tcp_pose ~1000 Hz, tay dung yen)
HUONG_DAN = ('Keo chuot trai: xoay   |   keo chuot phai: phong to / thu nho   |   keo chuot giua: dich\n'
             'XANH = diem dua vao IK (mong muon)   DO = /tcp_pose Gazebo, ve sau moi lan tay dung   '
             'VANG = manh vua chay')


def nap_3d():
    """Goi TRUOC khi import matplotlib.pyplot. May co 2 ban matplotlib (apt python3-matplotlib 3.6 + pip 3.10): goi
    mpl_toolkits cua apt co __init__.py nen DE goi mpl_toolkits (namespace) cua pip -> mplot3d 3.6 import loi voi
    matplotlib 3.10 -> 'Unable to import Axes3D', khong co projection '3d' (gap 09/10/2026). Chen thu muc mpl_toolkits
    CUNG CHO voi matplotlib dang dung len dau roi dang ky Axes3D neu chua co."""
    import matplotlib
    import mpl_toolkits
    p = os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)), 'mpl_toolkits')
    if os.path.isdir(p) and p not in list(mpl_toolkits.__path__):
        try:
            mpl_toolkits.__path__.insert(0, p)
        except AttributeError:                  # __path__ kieu namespace khong co insert: da dung cho, bo qua
            pass
    from matplotlib import projections
    from mpl_toolkits.mplot3d import Axes3D
    try:
        projections.get_projection_class('3d')
    except (KeyError, ValueError):
        projections.register_projection(Axes3D)


nap_3d()
import matplotlib.pyplot as plt  # noqa: E402  (phai sau nap_3d)


def _ngat(X, giu):
    """Polyline X (n x 3) -> (x, y, z) chi noi 2 diem lien tiep CUNG giu[i]; cho ngat = NaN (1 Line3D, ve nhanh)."""
    X = np.asarray(X, float)
    giu = np.asarray(giu, bool)
    Y = np.where(giu[:, None], X, np.nan)
    return Y[:, 0], Y[:, 1], Y[:, 2]


def _ti_le_bang(ax, lo, hi):
    """Gioi han truc = hop [lo, hi] va hop ve co ti le DUNG theo mm (chu khong meo)."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(hi - lo)


def _loc(X, buoc=BUOC_VE_MM):
    """Giu mau cach mau giu truoc >= buoc (mm), luon giu mau dau + cuoi."""
    X = np.asarray(X, float).reshape(-1, 3)
    if len(X) < 3:
        return X
    giu, cuoi = [0], X[0]
    for i in range(1, len(X) - 1):
        if np.linalg.norm(X[i] - cuoi) >= buoc:
            giu.append(i)
            cuoi = X[i]
    giu.append(len(X) - 1)
    return X[giu]


class Xem3D:
    """Cua so 2 khung 3D. cac_lenh = dong_hoc_nguoc.tinh_ca_chu()."""

    def __init__(self, cac_lenh):
        self.cac_lenh = cac_lenh
        self._tuong_tac = plt.get_backend().lower() != 'agg'   # Agg (--luu-anh, test): khong ve lai moi lenh
        self.fig = plt.figure(figsize=(15, 8.6))
        if getattr(self.fig.canvas, 'manager', None) is not None:
            self.fig.canvas.manager.set_window_title('IK giai tich - canhtay_nhom7')
        self.ax_tay = self.fig.add_axes([0.0, 0.25, 0.45, 0.67], projection='3d')
        self.ax_chu = self.fig.add_axes([0.45, 0.25, 0.55, 0.67], projection='3d')
        self.trang_thai = self.fig.text(0.01, 0.985, 'chua chay lenh nao', fontsize=10, va='top', weight='bold')
        self.o_chu = self.fig.text(0.01, 0.235, HUONG_DAN, va='top', ha='left', fontsize=9,
                                   family=['monospace', 'DejaVu Sans'])
        # ---- duong MONG MUON (xanh), ve 1 lan tu cac diem dua vao IK cua moi lenh 1..125 ----
        X = np.vstack([l.duong() for l in cac_lenh[1:]])
        cham = np.abs(X[:, 2] - dh.Z_VIET) <= 1e-9
        khac = ~cham
        khac[1:] |= ~cham[:-1]
        khac[:-1] |= ~cham[1:]
        self.X = X
        for ax, lw in ((self.ax_tay, 1.0), (self.ax_chu, 2.0)):
            ax.plot(*_ngat(X, cham), color=XANH, lw=lw, label='mong muon - viet')
            ax.plot(*_ngat(X, khac), color=XANH, lw=lw * 0.6, ls='--', alpha=0.6, label='mong muon - nhac but')
        cuoi = np.array([l.P[-1] for l in cac_lenh[1:]])
        self.ax_chu.plot(cuoi[:, 0], cuoi[:, 1], cuoi[:, 2], 'o', color=XANH, ms=2.5, label='cuoi moi manh')
        # ---- vet DO (Gazebo), manh vua chay (vang), que tay ----
        self._vet = np.empty((0, 3))
        self._dung = np.empty((0, 3))
        self.l_vet_tay, = self.ax_tay.plot([], [], [], color=DO, lw=1.0)
        self.l_vet, = self.ax_chu.plot([], [], [], color=DO, lw=1.2, label='Gazebo /tcp_pose')
        self.l_dung, = self.ax_chu.plot([], [], [], 'o', color=DO, ms=3, label='diem dung')
        self.l_manh, = self.ax_chu.plot([], [], [], color=VANG, lw=5, alpha=0.6, label='manh vua chay')
        self.l_tay, = self.ax_tay.plot([], [], [], '-o', color='0.35', lw=3, ms=5, label='que canh tay (FK)')
        self.l_but, = self.ax_tay.plot([], [], [], 'o', color=DO, ms=7, label='dau but')
        # ---- khung + ti le: trai = de + moi tu the tay + chu; phai = chu ----
        goc = np.vstack([np.array([K[:3, 3] for K in dh.khung_dh([*l.Q[-1], 0.0, 0.0])]) for l in cac_lenh])
        tat = np.vstack([goc, X, np.zeros((1, 3))])
        _ti_le_bang(self.ax_tay, tat.min(0) - 20.0, tat.max(0) + 20.0)
        _ti_le_bang(self.ax_chu, X.min(0) - 5.0, X.max(0) + 5.0)
        self.ax_tay.set_title('ca canh tay (que = FK bang DH voi goc IK)', fontsize=10)
        self.ax_chu.set_title('phong vao chu: XANH = mong muon, DO = Gazebo', fontsize=10)
        for ax in (self.ax_tay, self.ax_chu):
            ax.set_xlabel('x (mm)')
            ax.set_ylabel('y (mm)')
            ax.set_zlabel('z (mm)')
        self.ax_tay.view_init(elev=25, azim=-150)
        self.ax_chu.view_init(elev=60, azim=-180)
        self.ax_chu.legend(loc='upper right', fontsize=8)
        self.dat_tay(cac_lenh[0].Q[-1])

    def dat_tay(self, q4):
        """Que tay = goc 8 khung DH (khop 5 = khop 6 = 0) o tu the q4; cham do = goc khung 7 = dau but."""
        G = np.array([K[:3, 3] for K in dh.khung_dh([*q4, 0.0, 0.0])])
        self.l_tay.set_data_3d(G[:, 0], G[:, 1], G[:, 2])
        self.l_but.set_data_3d(G[-1:, 0], G[-1:, 1], G[-1:, 2])

    def ve_lenh(self, lenh, vet, chu, trang_thai):
        """Sau khi tay DUNG o cuoi lenh: to vang duong mong muon cua lenh, them vet DO (vet = n x 4 [stamp, x, y, z mm]
        hoac None khi chi tinh) + cham do o diem dung, dat que tay vao goc IK cuoi lenh, hien chu + trang thai."""
        D = lenh.duong()
        self.l_manh.set_data_3d(D[:, 0], D[:, 1], D[:, 2])
        if vet is not None and lenh.manh is not None:     # lenh 0 di tu tu the bat ky: khong ve vet
            V = _loc(np.asarray(vet, float)[:, 1:])
            self._vet = np.vstack([self._vet, np.full((1, 3), np.nan), V])
            self._dung = np.vstack([self._dung, V[-1:]])
            for l in (self.l_vet, self.l_vet_tay):
                l.set_data_3d(self._vet[:, 0], self._vet[:, 1], self._vet[:, 2])
            self.l_dung.set_data_3d(self._dung[:, 0], self._dung[:, 1], self._dung[:, 2])
        self.dat_tay(lenh.Q[-1])
        self.o_chu.set_text(chu + '\n\n' + HUONG_DAN)
        self.trang_thai.set_text(trang_thai)
        if self._tuong_tac:
            self.fig.canvas.draw_idle()

    def cho(self, giay):
        """Giu cua so song (xoay duoc) trong `giay` giay - dong_hoc_nguoc goi lien tuc luc cho tay dung."""
        if self._tuong_tac:
            plt.pause(giay)
        else:
            time.sleep(giay)

    def ket_thuc(self, luu_anh=None):
        """Chay xong: luu_anh -> luu PNG; khong thi giu cua so toi khi user dong."""
        if luu_anh:
            self.fig.savefig(luu_anh, dpi=110)
        else:
            plt.show()

    def dong(self):
        plt.close(self.fig)
```
<!-- HET xem_3d.py -->

### test_xem_3d.py

<!-- BAT DAU test_xem_3d.py -->
```python
"""xem_3d.py: nap duoc projection 3d (ke ca may co 2 ban matplotlib), 2 khung 3D, duong xanh du diem, que tay = FK,
ve vet sau khi dung, chu khong de khung, luu PNG."""
import os
import subprocess
import sys

import matplotlib
import numpy as np
import pytest

matplotlib.use('Agg')
import dong_hoc_nguoc as dh  # noqa: E402
import xem_3d  # noqa: E402
from test_dong_hoc_nguoc import GazeboGia, ros  # noqa: E402,F401  (fixture ros dung lai)


@pytest.fixture(scope='module')
def cac_lenh():
    return dh.tinh_ca_chu()


@pytest.fixture
def xem(cac_lenh):
    x = xem_3d.Xem3D(cac_lenh)
    yield x
    x.dong()


def test_co_projection_3d():
    from matplotlib import projections
    assert projections.get_projection_class('3d').__name__ == 'Axes3D'


def test_import_khong_con_canh_bao_axes3d():
    """May co 2 ban matplotlib (apt 3.6 + pip 3.10): import xem_3d trong tien trinh MOI khong duoc in
    'Unable to import Axes3D' va phai tao duoc khung 3d."""
    r = subprocess.run([sys.executable, '-c', 'import xem_3d, matplotlib.pyplot as plt; '
                        'print(plt.figure().add_subplot(projection="3d").name)'],
                       cwd=os.path.dirname(os.path.abspath(__file__)), capture_output=True, text=True,
                       env={**os.environ, 'MPLBACKEND': 'Agg'}, timeout=60)
    assert r.returncode == 0 and r.stdout.strip() == '3d', r.stderr
    assert 'Unable to import Axes3D' not in r.stderr


def test_hai_khung_3d_va_duong_xanh_du_diem(xem, cac_lenh):
    assert xem.ax_tay.name == '3d' and xem.ax_chu.name == '3d'
    so = sum(len(l.duong()) for l in cac_lenh[1:])
    assert len(xem.X) == so
    x, y, z = xem.ax_chu.lines[0].get_data_3d()                 # net lien = cac diem z = 0
    assert np.nanmax(np.abs(z)) == 0.0 and np.isfinite(x).sum() == (np.abs(xem.X[:, 2]) <= 1e-9).sum()


def test_que_tay_la_goc_8_khung_fk(xem, cac_lenh):
    q = cac_lenh[15].Q[-1]
    xem.dat_tay(q)
    x, y, z = xem.l_tay.get_data_3d()
    G = np.array([K[:3, 3] for K in dh.khung_dh([*q, 0.0, 0.0])])
    assert np.allclose(np.column_stack([x, y, z]), G)
    assert np.allclose(np.ravel(xem.l_but.get_data_3d()), dh.diem_cuoi(q))


def test_ve_lenh_them_vet_do_va_chu(xem, cac_lenh):
    l = cac_lenh[15]
    D = l.duong()
    vet = np.column_stack([np.linspace(0, 1, len(D)), D + [0.0, 0.0, 0.001]])
    xem.ve_lenh(l, vet, 'lenh  15/125 ...', 'trang thai thu')
    x, y, z = xem.l_vet.get_data_3d()
    assert np.isfinite(x).sum() == len(xem_3d._loc(D))
    assert np.allclose(np.ravel(xem.l_dung.get_data_3d()), D[-1] + [0.0, 0.0, 0.001])
    assert xem.o_chu.get_text().startswith('lenh  15/125') and xem.trang_thai.get_text() == 'trang thai thu'
    xem.ve_lenh(cac_lenh[0], np.zeros((3, 4)), 'lenh 0', 'tt')    # lenh 0: khong them vet
    assert np.isfinite(xem.l_vet.get_data_3d()[0]).sum() == len(xem_3d._loc(D))


def test_loc_bo_mau_dung_yen():
    X = np.vstack([np.zeros((100, 3)), [[0.1, 0.0, 0.0]], np.tile([0.1, 0.0, 0.0], (50, 1))])
    assert len(xem_3d._loc(X)) == 3                              # dau, diem nhich 0.1 mm, cuoi


def test_chu_khong_de_khung(xem, cac_lenh):
    xem.ve_lenh(cac_lenh[15], None, dh.chu_lenh(cac_lenh[15]), 'x')
    r = xem.fig.canvas.get_renderer()
    o = xem.o_chu.get_window_extent(r)
    tt = xem.trang_thai.get_window_extent(r)
    for ax in (xem.ax_tay, xem.ax_chu):
        k = ax.get_position().transformed(xem.fig.transFigure)
        assert o.y1 <= k.y0 + 1 and tt.y0 >= k.y1 - 1


def test_luu_anh(xem, tmp_path):
    xem.ket_thuc(str(tmp_path / 'a.png'))
    assert os.path.getsize(tmp_path / 'a.png') > 50000


def test_vong_chinh_ve_luu_anh_qua_dds(ros, tmp_path):
    """dong_hoc_nguoc.py --ve --luu-anh voi 'Gazebo gia' qua DDS that: du 126 lenh, luu anh."""
    gia = GazeboGia(ros)
    try:
        assert dh.main(['--ve', '--luu-anh', str(tmp_path / 'a.png')]) == 0
    finally:
        gia.dong()
    assert len(gia.nhan) == 126 and os.path.getsize(tmp_path / 'a.png') > 50000
```
<!-- HET test_xem_3d.py -->

### test_giai_ik.py

<!-- BAT DAU test_giai_ik.py -->
```python
"""GIAI_IK_TUNG_BUOC.md phai DUNG voi code: moi vi du >>> chay ra dung so ghi trong file (doctest ca file, cac khoi
pycon noi tiep nhu 1 phien), LaTeX khong vo. Doi bang DH / goc but / IK ma quen sua file .md -> test do."""
import doctest
import os

MD = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'GIAI_IK_TUNG_BUOC.md')


def _doc():
    with open(MD, encoding='utf-8') as f:
        return f.read()


def test_vi_du_trong_file_chay_ra_dung_so():
    kq = doctest.testfile(MD, module_relative=False, optionflags=doctest.NORMALIZE_WHITESPACE, encoding='utf-8')
    assert kq.failed == 0 and kq.attempted >= 37


def test_latex_khong_vo():
    doc = _doc()
    assert doc.count('$$') % 2 == 0
    assert not [d for d in doc.splitlines() if d.startswith('|') and '$' in d]   # $ trong bang de vo


def test_co_ma_tran_cuoi_va_4_phuong_trinh():
    doc = _doc()
    for chu in ('{}^{0}T_{7} = {}^{0}T_{4}\\;{}^{4}T_{7}', '| (1) | pₓ = x', '| (4) | φ = θ₂ + θ₃ + θ₄ = 151°',
                'r_{33} = 0.999444\\,s_\\varphi', 'p_z = 92.597 - 77.7865\\,s_2'):
        assert chu in doc, chu
```
<!-- HET test_giai_ik.py -->

### GIAI_IK_TUNG_BUOC.md

<!-- BAT DAU GIAI_IK_TUNG_BUOC.md -->
````markdown
# Giải động học ngược (IK) giải tích của canhtay_nhom7, từng bước

File này giải bài toán IK mà `dong_hoc_nguoc.py` dùng: cho điểm đầu bút $(x, y, z)$, tìm góc 4 khớp $q_1..q_4$ bằng **công thức đóng**, không lặp. Các bước:

1. từ bảng DH viết ma trận của từng hàng;
2. nhân ra **ma trận cuối** ${}^{0}T_{7}$, tức là các phương trình;
3. chọn **4 phương trình** cho 4 ẩn;
4. giải từng ẩn bằng đại số.

Mỗi bước có số thật của một điểm trên chữ D. Mọi dòng `>>>` trong file là ví dụ chạy được (`test_giai_ik.py` chạy lại toàn bộ bằng doctest).

Ký hiệu: $c_1 = \cos\theta_1$, $s_1 = \sin\theta_1$, $c_{23} = \cos(\theta_2+\theta_3)$, $c_\varphi = \cos\varphi$, … Độ dài tính bằng mm.

## 1. Bài toán

- Khớp 5 và khớp 6 luôn bằng 0 (quy ước gửi lệnh của nhóm). Chỉ còn 4 ẩn: $q_1, q_2, q_3, q_4$.
- Cho trước điểm đầu bút $p = (x, y, z)$ trên chữ "TDBAO", tìm $q_1..q_4$ sao cho đầu bút tới đúng $p$.
- Góc trong bảng DH: $\theta_i = q_i + \theta_{lệch,i}$. Góc gửi cho Gazebo là $q_i$ (= góc URDF).

## 2. Bảng DH (Modified DH / Craig, như DHViz) và ma trận một hàng

| i | α(i−1) (độ) | a(i−1) (mm) | d(i) (mm) | θ_lệch(i) (độ) | khớp |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 92.5970 | 0.000000 | q1 (đế) |
| 2 | −90 | 10.6250 | 0 | −89.796704 | q2 (vai) |
| 3 | 0 | 77.7865 | 0 | −0.203296 | q3 (khuỷu) |
| 4 | 0 | 101.9860 | 15.5630 | 90.000000 | q4 (cổ tay) |
| 5 | 90 | 27.2950 | 70.6860 | −91.910309 | q5 = 0 |
| 6 | 90 | 13.0722 | 5.0468 | 100.490408 | q6 = 0 |
| 7 | 0 | 86.6229 | 0 | 0 | cố định: gốc khung 7 = đầu bút |

Theo quy ước Craig, mỗi hàng là ${}^{i-1}T_i = R_x(\alpha_{i-1})\,T_x(a_{i-1})\,R_z(\theta_i)\,T_z(d_i)$. Nhân ra ta được:

$$
{}^{i-1}T_{i} =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i & 0 & a_{i-1}\\
\sin\theta_i\cos\alpha_{i-1} & \cos\theta_i\cos\alpha_{i-1} & -\sin\alpha_{i-1} & -d_i\sin\alpha_{i-1}\\
\sin\theta_i\sin\alpha_{i-1} & \cos\theta_i\sin\alpha_{i-1} & \cos\alpha_{i-1} & d_i\cos\alpha_{i-1}\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Trong code đây là hàm `_A_dh(i, q)` của `dong_hoc_nguoc.py`.

## 3. Bảy ma trận của canhtay_nhom7

Thay số của 4 hàng đầu vào. Ở đây $d_1 = 92.597$, $a_1 = 10.625$, $a_2 = 77.7865$, $a_3 = 101.986$, $d_4 = 15.563$.

$$
{}^{0}T_{1}=\begin{bmatrix}c_1&-s_1&0&0\\ s_1&c_1&0&0\\ 0&0&1&d_1\\ 0&0&0&1\end{bmatrix}\quad
{}^{1}T_{2}=\begin{bmatrix}c_2&-s_2&0&a_1\\ 0&0&1&0\\ -s_2&-c_2&0&0\\ 0&0&0&1\end{bmatrix}\quad
{}^{2}T_{3}=\begin{bmatrix}c_3&-s_3&0&a_2\\ s_3&c_3&0&0\\ 0&0&1&0\\ 0&0&0&1\end{bmatrix}\quad
{}^{3}T_{4}=\begin{bmatrix}c_4&-s_4&0&a_3\\ s_4&c_4&0&0\\ 0&0&1&d_4\\ 0&0&0&1\end{bmatrix}
$$

Hàng 5, 6, 7 có $q_5 = q_6 = 0$, nên cả ba là **số cố định**. Nhân chúng lại được một ma trận hằng ${}^{4}T_{7} = {}^{4}T_{5}\,{}^{5}T_{6}\,{}^{6}T_{7}$, trong code là `T_4_7`:

```pycon
>>> import numpy as np
>>> import dong_hoc_nguoc as dh
>>> for hang in dh.T_4_7:
...     print('  '.join('%11.6f' % v for v in hang))
   0.006069     0.032778    -0.999444    22.340986
  -0.983285     0.182071    -0.000000  -155.861033
   0.181970     0.982739     0.033335     2.866046
   0.000000     0.000000     0.000000     1.000000

```

Cột 4 của ma trận này, $(r_x, r_y, r_z) = (22.341, -155.861, 2.866)$ mm, là **vị trí đầu bút nhìn trong khung 4**. Gọi các phần tử của phần xoay 3×3 là $m_{ij}$.

## 4. Nhân ra ma trận cuối ${}^{0}T_{7}$: đây là ma trận chứa các phương trình

**Bước 1: nhân 4 ma trận đầu.** Khớp 2, 3, 4 có trục song song ($\alpha_2 = \alpha_3 = 0$), nên trong tích các góc của chúng cộng lại thành một góc:

$$\varphi = \theta_2 + \theta_3 + \theta_4$$

Nhân ${}^{0}T_{1}\,{}^{1}T_{2}\,{}^{2}T_{3}\,{}^{3}T_{4}$ (đã kiểm bằng sympy):

$$
{}^{0}T_{4}=
\begin{bmatrix}
c_1 c_\varphi & -c_1 s_\varphi & -s_1 & c_1\,(a_1 + a_2 c_2 + a_3 c_{23}) - d_4 s_1\\
s_1 c_\varphi & -s_1 s_\varphi & c_1 & s_1\,(a_1 + a_2 c_2 + a_3 c_{23}) + d_4 c_1\\
-s_\varphi & -c_\varphi & 0 & d_1 - a_2 s_2 - a_3 s_{23}\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

**Bước 2: nhân thêm ma trận hằng ${}^{4}T_{7}$.** Ta được **ma trận cuối**:

$$
{}^{0}T_{7} = {}^{0}T_{4}\;{}^{4}T_{7} =
\begin{bmatrix}
r_{11} & r_{12} & r_{13} & p_x\\
r_{21} & r_{22} & r_{23} & p_y\\
r_{31} & r_{32} & r_{33} & p_z\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

**Cột 4** là vị trí đầu bút. Đặt $E = d_4 + r_z = 15.563 + 2.866 = 18.429$ mm, là độ lệch ngang của cánh tay khỏi mặt phẳng chứa nó:

$$p_x = c_1\,(a_1 + a_2 c_2 + a_3 c_{23} + r_x c_\varphi - r_y s_\varphi) - E\,s_1$$

$$p_y = s_1\,(a_1 + a_2 c_2 + a_3 c_{23} + r_x c_\varphi - r_y s_\varphi) + E\,c_1$$

$$p_z = d_1 - a_2 s_2 - a_3 s_{23} - r_x s_\varphi - r_y c_\varphi$$

Thay số:

$$p_x = c_1\,(10.625 + 77.7865\,c_2 + 101.986\,c_{23} + 22.341\,c_\varphi + 155.861\,s_\varphi) - 18.429\,s_1$$

$$p_y = s_1\,(10.625 + 77.7865\,c_2 + 101.986\,c_{23} + 22.341\,c_\varphi + 155.861\,s_\varphi) + 18.429\,c_1$$

$$p_z = 92.597 - 77.7865\,s_2 - 101.986\,s_{23} - 22.341\,s_\varphi + 155.861\,c_\varphi$$

**Phần xoay 3×3** là hướng của khung đầu bút. Công thức chung: $r_{1j} = c_1(m_{1j}c_\varphi - m_{2j}s_\varphi) - m_{3j}s_1$, $r_{2j} = s_1(m_{1j}c_\varphi - m_{2j}s_\varphi) + m_{3j}c_1$, $r_{3j} = -(m_{1j}s_\varphi + m_{2j}c_\varphi)$. Thay số:

$$r_{11} = c_1\,(0.006069\,c_\varphi + 0.983285\,s_\varphi) - 0.181970\,s_1 \qquad r_{12} = c_1\,(0.032778\,c_\varphi - 0.182071\,s_\varphi) - 0.982739\,s_1 \qquad r_{13} = -0.999444\,c_1 c_\varphi - 0.033335\,s_1$$

$$r_{21} = s_1\,(0.006069\,c_\varphi + 0.983285\,s_\varphi) + 0.181970\,c_1 \qquad r_{22} = s_1\,(0.032778\,c_\varphi - 0.182071\,s_\varphi) + 0.982739\,c_1 \qquad r_{23} = -0.999444\,s_1 c_\varphi + 0.033335\,c_1$$

$$r_{31} = 0.983285\,c_\varphi - 0.006069\,s_\varphi \qquad r_{32} = -0.182071\,c_\varphi - 0.032778\,s_\varphi \qquad r_{33} = 0.999444\,s_\varphi$$

**Kiểm ma trận viết tay so với FK nhân ma trận DH của code**, trên 1000 tư thế ngẫu nhiên. Lệch tới 1e-5 là do các hệ số $m_{ij}$ đã làm tròn 6 chữ số:

```pycon
>>> import math
>>> def ma_tran_cuoi(q):
...     t1, t2, t3, t4 = q + dh._TH0[:4]
...     phi = t2 + t3 + t4
...     c1, s1, c2, s2 = math.cos(t1), math.sin(t1), math.cos(t2), math.sin(t2)
...     c23, s23, cf, sf = math.cos(t2 + t3), math.sin(t2 + t3), math.cos(phi), math.sin(phi)
...     ngang = 10.625 + 77.7865 * c2 + 101.986 * c23 + 22.341 * cf + 155.861 * sf
...     return np.array([
...         [c1 * (0.006069 * cf + 0.983285 * sf) - 0.181970 * s1, c1 * (0.032778 * cf - 0.182071 * sf) - 0.982739 * s1,
...          -0.999444 * c1 * cf - 0.033335 * s1, c1 * ngang - 18.429 * s1],
...         [s1 * (0.006069 * cf + 0.983285 * sf) + 0.181970 * c1, s1 * (0.032778 * cf - 0.182071 * sf) + 0.982739 * c1,
...          -0.999444 * s1 * cf + 0.033335 * c1, s1 * ngang + 18.429 * c1],
...         [0.983285 * cf - 0.006069 * sf, -0.182071 * cf - 0.032778 * sf, 0.999444 * sf,
...          92.597 - 77.7865 * s2 - 101.986 * math.sin(t2 + t3) - 22.341 * sf + 155.861 * cf]])
>>> rng = np.random.default_rng(0)
>>> lech = max(np.abs(ma_tran_cuoi(q) - dh.khung_dh([*q, 0.0, 0.0])[7][:3]).max()
...            for q in rng.uniform(-math.pi / 2, math.pi / 2, (1000, 4)))
>>> print('lech lon nhat %.4f (vi tri mm / phan tu xoay)' % lech)
lech lon nhat 0.0001 (vi tri mm / phan tu xoay)

```

## 5. Bốn phương trình để giải lấy từ đâu

Cho đầu bút tới đúng $p = (x, y, z)$ nghĩa là ma trận cuối phải có cột 4 bằng $p$.

| # | Phương trình | Lấy từ |
|---|---|---|
| (1) | pₓ = x | hàng 1, cột 4 của ⁰T₇ |
| (2) | p_y = y | hàng 2, cột 4 của ⁰T₇ |
| (3) | p_z = z | hàng 3, cột 4 của ⁰T₇ |
| (4) | φ = θ₂ + θ₃ + θ₄ = 151° | **phần xoay** của ⁰T₇: độ nghiêng của bút, do ta chọn |

**Vì sao chỉ có (1)(2)(3) thì chưa đủ.** Có 4 ẩn mà chỉ 3 phương trình, nên vô số nghiệm: cùng một điểm, cánh tay có thể với tới bằng nhiều tư thế, bút nghiêng nhiều kiểu.

**Vì sao phương trình thứ 4 phải lấy từ phần xoay, và chỉ lấy được 1.**
- Một ma trận cuối mô tả 6 thứ: 3 toạ độ vị trí và 3 góc hướng. Tay chỉ có 4 khớp nên không đạt được 6 điều kiện cùng lúc.
- Nhìn phần xoay ở mục 4: mọi $r_{ij}$ chỉ chứa $\theta_1$ và $\varphi$. Mà $\theta_1$ đã bị (1)(2) quyết định (tay phải quay về phía điểm cần tới).
- Vì vậy hướng bút còn đúng **1 bậc tự do là φ**. Hàng 3 của phần xoay ($r_{31}, r_{32}, r_{33}$) chỉ chứa φ: đó là **độ nghiêng của bút so với phương thẳng đứng**.
- Cụ thể, hướng bút là trục $z_5$ (trục kim). Trong khung 4 nó là $(0, -1, 0)$, đọc từ ${}^{4}T_{5}$. Đổi sang khung đế: $z_5 = -(\text{cột 2 của } {}^{0}R_{4}) = (c_1 s_\varphi,\ s_1 s_\varphi,\ c_\varphi)$.
- φ = 180° là bút thẳng đứng chĩa xuống; φ = 0 là bút chĩa thẳng lên (tư thế q = 0).
- Chọn phương trình (4): **bút nghiêng cố định φ = 151°** cho mọi điểm. Vì sao là 151°: mục 8.

Ngoài ra, $\theta_{lệch,2}+\theta_{lệch,3}+\theta_{lệch,4} = -89.796704 - 0.203296 + 90 = 0$, nên $\varphi = q_2 + q_3 + q_4$, tức có thể tính φ thẳng từ góc khớp gửi đi.

```pycon
>>> v = dh.khung_dh(np.radians([10.0, 30.0, 40.0, 50.0, 0.0, 0.0]))[5][:3, 2]     # truc z5 that
>>> c1, s1, sf, cf = (math.cos(math.radians(10)), math.sin(math.radians(10)),
...                   math.sin(math.radians(120)), math.cos(math.radians(120)))  # phi = 30 + 40 + 50
>>> print(np.allclose(v, [c1 * sf, s1 * sf, cf]), round(math.degrees(dh._TH0[1:4].sum()), 9) == 0)
True True

```

## 6. Giải từng ẩn

Đặt $\rho' = a_1 + u$ với

$$u = a_2 c_2 + a_3 c_{23} + r_x c_\varphi - r_y s_\varphi,\qquad v = a_2 s_2 + a_3 s_{23} + r_x s_\varphi + r_y c_\varphi .$$

Hệ (1)(2)(3) viết gọn thành:

$$x = c_1\,\rho' - E\,s_1 \qquad (1)$$

$$y = s_1\,\rho' + E\,c_1 \qquad (2)$$

$$z = d_1 - v \qquad (3)$$

Hình trong mặt phẳng cánh tay (mặt phẳng đứng chứa khớp 2, 3, 4): u nằm ngang hướng ra xa đế, v hướng **xuống**.

```
   khop 2 (vai) o----------------------------------> u (ngang, ra xa de)
                 \ a2 = 77.79
                  \           khop 4 (co tay) = (wu, wv)
          khop 3   o--------------o
           (khuyu)     a3 = 101.99  \
                                     \  khau cung 157.454 mm (khop 4 -> dau but), nghieng theo phi
                                      \
                                       * dau but = (u, v)
                                       |
                                       v  v (xuong)
```

Ví dụ số dùng suốt mục này: điểm đầu mảnh #15 (chữ D) $p = (224.987,\ 32.570,\ 0)$ mm, φ = 151°.

```pycon
>>> x, y, z = 224.987, 32.570, 0.0
>>> phi = math.radians(151.0)
>>> rx, ry, rz = dh.R_BUT
>>> print('%.4f %.4f %.4f %.4f %.4f' % (dh.D1, dh.A1, dh.A2, dh.A3, dh.E))
92.5970 10.6250 77.7865 101.9860 18.4290

```

### Bước 1: θ₁ từ (1) và (2)

- Bình phương (1) và (2) rồi cộng lại: $x^2 + y^2 = \rho'^2 + E^2$, suy ra $\rho' = \pm\rho$ với $\rho = \sqrt{x^2 + y^2 - E^2}$.
- Đặt $x = r\cos\beta,\ y = r\sin\beta$ với $\beta = \operatorname{atan2}(y, x)$, và $\rho' = r\cos\gamma,\ E = r\sin\gamma$ với $\gamma = \operatorname{atan2}(E, \rho')$.
- Khi đó (1) thành $\cos\beta = \cos(\theta_1 + \gamma)$, (2) thành $\sin\beta = \sin(\theta_1+\gamma)$.

$$\boxed{\theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(E,\ \rho)}$$

Đây đúng là công thức θ₁ của robot PUMA 560 trong sách Craig, vì PUMA cũng có vai lệch ngang. Nếu $E = 0$ thì nó rút về $\theta_1 = \operatorname{atan2}(y, x)$ quen thuộc.

```pycon
>>> rho = math.sqrt(x * x + y * y - dh.E ** 2)
>>> t1 = math.atan2(y, x) - math.atan2(dh.E, rho)
>>> print('rho = %.4f   atan2(y,x) = %.4f   atan2(E,rho) = %.4f   theta1 = %.4f do'
...       % (rho, math.degrees(math.atan2(y, x)), math.degrees(math.atan2(dh.E, rho)), math.degrees(t1)))
rho = 226.5840   atan2(y,x) = 8.2371   atan2(E,rho) = 4.6499   theta1 = 3.5873 do

```

### Bước 2: u và v

- Từ $\rho' = \rho$ suy ra $u = \rho - a_1$.
- Từ (3) suy ra $v = d_1 - z$.

```pycon
>>> u, v = rho - dh.A1, dh.D1 - z
>>> print('u = %.4f   v = %.4f' % (u, v))
u = 215.9590   v = 92.5970

```

### Bước 3: bỏ khâu cuối, vì φ đã biết

Hai số hạng chứa $r_x, r_y$ chỉ phụ thuộc φ, nên đã biết. Chuyển chúng sang vế trái:

$$w_u = u - (r_x c_\varphi - r_y s_\varphi) = a_2 c_2 + a_3 c_{23}$$

$$w_v = v - (r_x s_\varphi + r_y c_\varphi) = a_2 s_2 + a_3 s_{23}$$

$(w_u, w_v)$ là vị trí **khớp 4** (cổ tay) trong mặt phẳng, tính từ khớp 2. Phần còn lại là bài toán tay phẳng 2 khâu $a_2, a_3$ quen thuộc.

```pycon
>>> wu = u - (rx * math.cos(phi) - ry * math.sin(phi))
>>> wv = v - (rx * math.sin(phi) + ry * math.cos(phi))
>>> print('wu = %.4f   wv = %.4f   |w| = %.4f' % (wu, wv, math.hypot(wu, wv)))
wu = 159.9360   wv = -54.5533   |w| = 168.9839

```

### Bước 4: θ₃ (bình phương rồi cộng)

$$w_u^2 + w_v^2 = a_2^2 + a_3^2 + 2a_2a_3(c_2c_{23} + s_2s_{23}) = a_2^2 + a_3^2 + 2a_2a_3\,c_3$$

$$\boxed{\cos\theta_3 = \frac{w_u^2 + w_v^2 - a_2^2 - a_3^2}{2a_2a_3},\qquad \theta_3 = \pm\arccos(\cos\theta_3)}$$

Nếu $|\cos\theta_3| > 1$ thì điểm **ngoài tầm**: khoảng cách vai–cổ tay lớn hơn $a_2 + a_3$ hoặc nhỏ hơn $|a_2 - a_3|$.

```pycon
>>> c3 = (wu * wu + wv * wv - dh.A2 ** 2 - dh.A3 ** 2) / (2 * dh.A2 * dh.A3)
>>> t3 = math.acos(c3)
>>> print('cos(theta3) = %.6f   theta3 = %.4f do' % (c3, math.degrees(t3)))
cos(theta3) = 0.762857   theta3 = 40.2833 do

```

### Bước 5: θ₂ (khai triển cos/sin của tổng)

Thay $c_{23} = c_2c_3 - s_2s_3$ và $s_{23} = s_2c_3 + c_2s_3$:

$$w_u = (a_2 + a_3c_3)\,c_2 - (a_3s_3)\,s_2,\qquad w_v = (a_2 + a_3c_3)\,s_2 + (a_3s_3)\,c_2$$

Đặt $k_1 = a_2 + a_3c_3$, $k_2 = a_3s_3$ và $\delta = \operatorname{atan2}(k_2, k_1)$. Khi đó $w_u = k\cos(\theta_2 + \delta)$, $w_v = k\sin(\theta_2 + \delta)$, nên:

$$\boxed{\theta_2 = \operatorname{atan2}(w_v, w_u) - \operatorname{atan2}(a_3 s_3,\ a_2 + a_3 c_3)}$$

```pycon
>>> t2 = math.atan2(wv, wu) - math.atan2(dh.A3 * math.sin(t3), dh.A2 + dh.A3 * math.cos(t3))
>>> print('atan2(wv,wu) = %.4f   delta = %.4f   theta2 = %.4f do'
...       % (math.degrees(math.atan2(wv, wu)), math.degrees(math.atan2(dh.A3 * math.sin(t3), dh.A2 + dh.A3 * c3)),
...          math.degrees(t2)))
atan2(wv,wu) = -18.8342   delta = 22.9682   theta2 = -41.8024 do

```

### Bước 6: θ₄ từ phương trình (4)

$$\boxed{\theta_4 = \varphi - \theta_2 - \theta_3}$$

```pycon
>>> t4 = phi - t2 - t3
>>> print('theta4 = %.4f do' % math.degrees(t4))
theta4 = 152.5191 do

```

### Bước 7: đổi sang góc khớp gửi đi, rồi kiểm lại

$q_i = \theta_i - \theta_{lệch,i}$. Thay 4 góc vào FK, đầu bút phải về đúng $p$:

```pycon
>>> q = np.array([t1, t2, t3, t4]) - dh._TH0[:4]
>>> print('q =', np.round(np.degrees(q), 3), '  q2+q3+q4 = %.3f' % math.degrees(q[1:].sum()))
q = [ 3.587 47.994 40.487 62.519]   q2+q3+q4 = 151.000
>>> print('FK(q) = (%.6f, %.6f, %.6f)' % tuple(np.round(dh.diem_cuoi(q), 6) + 0.0),
...       ' lech < 1e-9 mm:', bool(np.linalg.norm(dh.diem_cuoi(q) - [x, y, z]) < 1e-9))
FK(q) = (224.987000, 32.570000, 0.000000)  lech < 1e-9 mm: True
>>> print(np.allclose(dh.dong_hoc_nguoc([x, y, z]), q))     # ham trong code ra dung cung ket qua
True

```

Hàm `dong_hoc_nguoc(p, phi)` trong `dong_hoc_nguoc.py` làm đúng 7 bước trên. Comment `(1)`..`(7)` trong hàm ứng với từng bước.

## 7. Hệ có mấy nghiệm, chọn nghiệm nào, khi nào không có nghiệm

Hai chỗ có dấu ± sinh ra **4 nghiệm**:
- $\rho' = \pm\rho$: với về phía trước, hoặc vặn đế 180° rồi với ra sau lưng;
- $\theta_3 = \pm\arccos$: khuỷu gập kiểu này hoặc kiểu ngược lại.

Với điểm ví dụ:

```pycon
>>> for dau_rho in (1, -1):
...     for dau_3 in (1, -1):
...         r = dau_rho * rho
...         a = math.atan2(y, x) - math.atan2(dh.E, r)
...         wu_ = (r - dh.A1) - (rx * math.cos(phi) - ry * math.sin(phi))
...         c = (wu_ ** 2 + wv ** 2 - dh.A2 ** 2 - dh.A3 ** 2) / (2 * dh.A2 * dh.A3)
...         if abs(c) > 1:
...             print('%+d rho, %+d theta3: cos(theta3) = %.3f > 1 -> khong co nghiem' % (dau_rho, dau_3, c))
...             continue
...         b3 = dau_3 * math.acos(c)
...         b2 = math.atan2(wv, wu_) - math.atan2(dh.A3 * math.sin(b3), dh.A2 + dh.A3 * math.cos(b3))
...         qq = np.array([a, b2, b3, phi - b2 - b3]) - dh._TH0[:4]
...         print('%+d rho, %+d theta3: q =' % (dau_rho, dau_3), np.round(np.degrees(qq), 3),
...               ' trong +-88 do:', bool(np.all(np.abs(qq) <= dh.GIOI_HAN)))
+1 rho, +1 theta3: q = [ 3.587 47.994 40.487 62.519]  trong +-88 do: True
+1 rho, -1 theta3: q = [ 3.587 93.931 -40.08  97.149]  trong +-88 do: False
-1 rho, +1 theta3: cos(theta3) = 4.570 > 1 -> khong co nghiem
-1 rho, -1 theta3: cos(theta3) = 4.570 > 1 -> khong co nghiem

```

Code chọn $\rho' = +\rho$ và $\theta_3 > 0$. Với mọi điểm của chữ TDBAO, đây là nghiệm duy nhất nằm trong giới hạn.

`dong_hoc_nguoc` báo `ValueError`, ghi rõ lý do, trong 3 trường hợp:
- $x^2 + y^2 \le E^2$: điểm sát trục khớp 1 quá, không có ρ;
- $|\cos\theta_3| > 1$: ngoài tầm;
- một góc khớp vượt **±88°**.

Giới hạn thật của khớp (URDF) là ±90°. Code chừa 2° vì node `cong_lenh` kẹp mọi góc vượt ±90°: nếu nghiệm nằm sát 90° thì chỉ cần sai số tính toán là lệnh bị kẹp, và đầu bút lệch khỏi chỗ IK tính. Ngoài ra, khớp chạm đúng giới hạn thì Gazebo/DART dễ kẹt.

## 8. Vì sao φ = 151° và vì sao chữ được xoay

- **Chữ chạy theo +x** (bản cũ: từ 139 tới 281 mm tính từ đế): không có φ cố định nào viết hết được. Gần đế cần φ khoảng 166–179°, xa đế cần φ ≤ 135°; nếu không, có khớp vượt ±90°. Bút thẳng đứng (φ = 180°) không đạt ở bất kỳ điểm nào.
- **Xoay chữ −90° quanh (210, 0)**: chữ chạy theo −y, đầu chữ hướng ra xa đế, khung x 194.5..225.5, y −70.8..70.8 mm. Khi đó mọi điểm cách đế gần như bằng nhau (ρ từ 194 tới 235 mm), nên một φ dùng được cho cả chữ. Dò φ trên cả đường bút:
  - φ ≤ 147.5°: q3 vượt 88°;
  - φ ≥ 152°: góc chữ T (225.0, 70.8) ngoài tầm, vì khuỷu phải duỗi thẳng hơn mức được;
  - **φ = 151°**: mọi góc khớp còn cách ±88° ít nhất 7.9°, và khuỷu chưa thẳng (q3 ≥ 20.2°).

```pycon
>>> Q = np.vstack([l.Q for l in dh.tinh_ca_chu()])
>>> print(len(Q), 'diem;  q min', np.round(np.degrees(Q.min(0)), 1), ' q max', np.round(np.degrees(Q.max(0)), 1))
2588 diem;  q min [-23.8  19.3  20.2  50.6]  q max [13.2 60.5 80.1 70.3]

```

## 9. Tóm tắt (đúng thứ tự code chạy)

| Bước | Công thức | Từ phương trình |
|---|---|---|
| 1 | ρ = √(x² + y² − E²), θ₁ = atan2(y, x) − atan2(E, ρ) | (1), (2) |
| 2 | u = ρ − a₁, v = d₁ − z | (1), (2), (3) |
| 3 | w_u = u − (r_x cos φ − r_y sin φ), w_v = v − (r_x sin φ + r_y cos φ) | (4) |
| 4 | cos θ₃ = (w_u² + w_v² − a₂² − a₃²) / (2a₂a₃), θ₃ = +arccos | (1)(2)(3) bình phương rồi cộng |
| 5 | θ₂ = atan2(w_v, w_u) − atan2(a₃ sin θ₃, a₂ + a₃ cos θ₃) | khai triển cos/sin của tổng |
| 6 | θ₄ = φ − θ₂ − θ₃ | (4) |
| 7 | qᵢ = θᵢ − θ_lệch,i; kiểm \|qᵢ\| ≤ 88° | |

Mọi hằng số ($d_1, a_1, a_2, a_3, E, r_x, r_y$) được code tính thẳng từ bảng DH, không gõ tay. Muốn đổi bảng DH thì chỉ sửa `BANG_DH_DO`.
````
<!-- HET GIAI_IK_TUNG_BUOC.md -->

### README.md

<!-- BAT DAU README.md -->
````markdown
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
| `xem_3d.py` | cửa sổ matplotlib 3D: khung trái là cả cánh tay (que = FK), khung phải phóng vào chữ (xanh = mong muốn, đỏ = Gazebo) |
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
````
<!-- HET README.md -->

### CHAY_2_TERMINAL.md

<!-- BAT DAU CHAY_2_TERMINAL.md -->
````markdown
# Chạy 2 terminal: Gazebo + IK vẽ chữ trên matplotlib

Terminal 1 mở Gazebo có cánh tay canhtay_nhom7. Terminal 2 chạy `dong_hoc_nguoc.py --ve`: tay trong Gazebo viết "TDBAO" từng mảnh, và **sau mỗi lần tay dừng** cửa sổ matplotlib 3D vẽ thêm đúng đoạn vừa đi.

Hai terminal phải có **cùng `ROS_DOMAIN_ID`** (canhtay_nhom7 dùng 2).

## Lần đầu: build gói ROS

Chỉ cần làm một lần, hoặc làm lại khi gói `ros2/canhtay_nhom7` thay đổi:

```bash
cd ~/learnspaces/robot/canhtay_nhom7/ros2
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

## Terminal 1: Gazebo

```bash
cd ~/learnspaces/robot/canhtay_nhom7/ros2
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=2 GZ_PARTITION=canhtay_nhom7_2
ros2 launch canhtay_nhom7 gazebo.launch.py
```

Đợi tới khi log in `Configured and activated arm_controller` và cửa sổ Gazebo hiện cánh tay. Launch tự cho Gazebo chạy (`-r`); nếu ai bấm tạm dừng thì bấm lại nút ▶ ở góc dưới trái.

Nếu Gazebo domain 2 đã được bật sẵn bằng `ket_noi_tu_xa/chay_may_robot.sh` thì bỏ qua terminal này.

## Terminal 2: IK + cửa sổ 3D

```bash
cd ~/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=2
python3 dong_hoc_nguoc.py --ve
```

Khi chạy, chương trình làm theo thứ tự:
1. In tóm tắt: các hằng số IK, 126 lệnh, 2588 điểm IK, góc khớp nhỏ nhất và lớn nhất.
2. Mở cửa sổ 3D.
3. Lệnh 0: đưa tay về trên điểm đầu chữ T (3 s).
4. Lệnh 1..125: mỗi mảnh gửi 1 lệnh, tay đi rồi dừng. Sau đó terminal in 3 dòng (đích, góc khớp, điểm Gazebo + sai số) và cửa sổ vẽ thêm vệt đỏ của mảnh đó.
5. Xong, in dòng `XONG: ...`. Cửa sổ vẫn mở để xoay xem; đóng cửa sổ thì chương trình thoát.

Cả lượt chạy mất khoảng 2.5 phút: tay di chuyển 79 s, phần còn lại là chờ tay dừng và vẽ.

**Chuột trong cửa sổ 3D:** kéo trái để xoay, kéo phải để phóng to/thu nhỏ, kéo giữa để dịch. Trong lúc tay chạy vẫn xoay được.

Muốn chạy lại thì gõ lại lệnh `python3 dong_hoc_nguoc.py --ve`. Tay đang ở cuối chữ cũng được, vì lệnh 0 tự đưa tay về điểm đầu.

Dừng giữa chừng: bấm Ctrl+C ở terminal 2. Tay chạy nốt mảnh đang đi rồi đứng yên.

## Kiểm nhanh khi không thấy gì

Mở thêm một terminal với cùng `source` và `export ROS_DOMAIN_ID=2`, rồi chạy:

```bash
ros2 topic hz /tcp_pose                              # phai ~1000 Hz
ros2 topic info /arm_controller/joint_trajectory     # Subscription count: 1 (node cong_lenh)
```

| Thấy | Nguyên nhân thường gặp |
|---|---|
| `KHONG GUI DUOC: khong ai nghe /arm_controller/joint_trajectory ...` | Gazebo chưa chạy xong, hoặc 2 terminal khác `ROS_DOMAIN_ID` |
| `KHONG GUI DUOC: chua nhan /tcp_pose ...` | Gazebo đang tạm dừng (bấm ▶), hoặc launch với `tcp_pose:=false` |
| `ros2 topic list` chỉ có `/parameter_events`, `/rosout` | còn `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` trong `.bashrc`: chạy `unset RMW_IMPLEMENTATION CYCLONEDDS_URI` rồi `ros2 daemon stop` |
| `DUNG GIUA CHUNG: lenh k: ... tay van chua dung` | Gazebo bị tắt hoặc treo giữa lúc chạy |
| Cửa sổ 3D không xoay được, có cảnh báo `Unable to import Axes3D` | máy có 2 bản matplotlib; `xem_3d.py` đã tự xử lý (hàm `nap_3d`). Vẫn lỗi thì chạy `python3 -c "import xem_3d"` để xem thông báo |
````
<!-- HET CHAY_2_TERMINAL.md -->

### SHA256 (đã tính trên bản chạy thử 09/10/2026)

<!-- BAT DAU SHA256 -->
```text
27500a5f9063055c39f0bec71bb3cf2da6de5542a79687b0dc387dbc6261a659  tao_toa_do_tdbao.py
d97f4a4d31efaf5f1d45226b7d761862c547c0324e47b37aa44a7c10bce06c54  toa_do_tdbao.py
642f1147828d5e1730a5f3596bb3143cc7ff5bba21943d3167067016bdb544a5  dong_hoc_nguoc.py
7cb26cbedd791e6992e715ca5f95d9baeac0823821733f559d704f4ad98d4b3a  test_dong_hoc_nguoc.py
47d63082a1a7936cc9ae49500c01b3b62773978cc134c2468d7525c9829dd091  xem_3d.py
4ce919ffdfe4d28c50d5591fc4753dabe0c0473a986c2e25a56174792de904d1  test_xem_3d.py
b72f29cd3f8f4a108ee984f41b370589f680bd75964cd12c353ad247abef7346  test_giai_ik.py
90c205844e4a264572d27c28450d4143e1ec87056eb20834a1f50e35de315ebe  GIAI_IK_TUNG_BUOC.md
8b500163a842ba6b14af4587045706d2a582f0618649a8fd06415630ccccc2b7  README.md
e2864bc54fb24a8012e3563f6665afde53a7b79b48ada63b36364a26566136b4  CHAY_2_TERMINAL.md
```
<!-- HET SHA256 -->
