# Nét chữ TDBAO đi đúng phương trình đường cong (Bézier) của font, gửi kèm vận tốc khớp (canhtay_nhom7) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> **Repo này:** user chỉ cho **1 subagent / plan** (memory `mot-subagent-cho-moi-plan`), chạy tuần tự Task 1→5. Subagent trả báo cáo bằng text (harness chặn subagent ghi file báo cáo). Sau đó controller tự chạy lại test và xem ảnh độc lập.
> **Thực thi SAU plan `2026-10-06-xem-sai-so-matplotlib.md`** (xong 06/10/2026, 62 test, chưa commit). Plan này viết trên đúng trạng thái file sau plan đó; bước 0 của Task 1 kiểm md5.
> File plan đã nằm sẵn ở `docs/superpowers/plans/` (khi commit phải `git add -f`).

**Goal:** `python3 dong_hoc_nguoc.py` (và `--ve`) cho tay viết "TDBAO" **theo đúng phương trình đường cong của font Arial**:
1. Giữ nguyên 96 mảnh Bézier của viền chữ (34 đoạn thẳng, 62 cong bậc 2) thay vì băm thành điểm 1 mm.
2. Đặt **nút** ngay trên phương trình: cách nhau tối đa 5 mm, chèn thêm nút ở chỗ cần, **luôn có nút đúng tại 30 đỉnh góc nhọn** (vận tốc 0 ở đó).
3. Gửi mỗi nút kèm **vận tốc khớp** → `joint_trajectory_controller` nối bằng **spline bậc 3** thay vì nối thẳng trong không gian khớp. Spline lệch phương trình ≤ 0.005 mm (đã kiểm từng đoạn).
4. Terminal in bảng mảnh (phương trình) + bảng nút (toạ độ, góc khớp, vận tốc khớp). Cửa sổ `--ve` vẽ đường xanh **từ phương trình**, chấm các nút, bấm vào nét thì hiện thêm **phương trình mảnh** (P₀, P₁, P₂, s) và vận tốc khớp ω.
5. **Bỏ hẳn cách cũ** (băm 1 mm, chỉ gửi góc khớp).

**Architecture:**
- `dong_hoc_nguoc.py`:
  - BUOC 3 mới: `bezier`, `dao_ham_bezier`, `bang_do_dai`, `lay_mau_vien`, `manh_chu` (phương trình viền chữ lấy thẳng từ font), `net_chu` (lấy mẫu từ phương trình), `cho_gay` / `dinh_goc_nhon` (góc nhọn), `class Manh` (1 mảnh 3D + tốc độ + dừng/chạy ở 2 đầu), `duong_but` (125 mảnh nối tiếp: hạ bút, viền, nhấc bút, đi trên cao).
  - BUOC 4 mới: `chieu_len_doan`, `hermite_khop` (đúng spline bậc 3 của controller), `lech_noi_suy` (FK của spline so với phương trình), `van_toc_khop` (đạo hàm số của chính nghiệm IK dọc đường cong), `class QuyDao` (nút, góc, vận tốc, mảnh, `nhan()`, `mau_day()`), `lap_quy_dao` (chia nút thích nghi), `in_manh`, `in_bang(qd)`.
  - `tao_lenh(Q, t, Qd)` thêm `velocities`; `main` dùng `QuyDao`.
  - Xoá: `lay_mau_vong`, `duong_di`, `quy_dao_khop`, `nhan_diem`, `BUOC_VIET`, `BUOC_DI`.
- `xem_sai_so.py`: `XemSaiSo(qd)` / `chay(qd)`; đường xanh = `qd.mau_day(0.25)` (≤ 0.25 mm, lấy từ phương trình); sai số đo tới đường cong (không tới dây cung 2 nút); bấm → đoạn, mảnh, tham số s, phương trình; bố cục mới cho ô chữ 10 dòng. `_chieu` dùng chung `dh.chieu_len_doan`.
- `kiem_gazebo_tdbao.py`: viền chữ lấy từ phương trình; thêm tiêu chí **(e) đỉnh góc nhọn** (≤ 0.10 mm); `--tu-file NPY` chấm lại mẫu đã lưu không cần ROS.

**Tech Stack:** Python 3.12, numpy, scipy, matplotlib 3.10 (TextPath.iter_bezier, Agg/QtAgg + PyQt5), ROS 2 Jazzy rclpy (`trajectory_msgs/JointTrajectory` có `velocities`, `geometry_msgs/PointStamped`), `joint_trajectory_controller` Jazzy (positions + velocities → spline bậc 3), pytest, Gazebo Harmonic headless để kiểm.

**Spec:** yêu cầu của user ngày 06/10/2026 trong phiên này (nguyên văn ở mục Context) + 2 câu trả lời đã chốt (mục Đã chốt). Không có file spec riêng.

---

## Context

User hỏi (06/10/2026):
- "ngoài ra t muốn các nét đường cong là phương trình đường cong chứ không phải băm nhỏ ra di chuyển phương trình đường thẳng trong động học ngược, m có thể làm được không?"
- "chẳng hạn như trong 5 chữ "TDBAO" có các đường cong ở vài chữ, thì liệu có thể làm bằng phương trình đường cong thay vì băm nhỏ ra nhiều điểm dùng phương trình đường thẳng có được không"
- "có cách nào để biến nhiều điểm đường thẳng rời rạc đó thành phương trình đường cong không?" → chọn **cách 1: giữ phương trình gốc của font** → "viết plan riêng cho cách 1 luôn đi".

Cách hiện tại (sau plan matplotlib):
1. `net_chu()` tính điểm trên Bézier (~0.2 mm) rồi **bỏ phương trình**.
2. `lay_mau_vong()` lấy lại đều 1 mm bằng nội suy tuyến tính → **cắt góc nhọn tới 0.363 mm** (điểm 1 mm không rơi đúng đỉnh).
3. `duong_di()` nối các điểm bằng đường thẳng (1163 điểm); `quy_dao_khop()` giải IK từng điểm.
4. `tao_lenh()` chỉ gửi `positions` → controller nối **thẳng trong không gian khớp**, vận tốc khớp nhảy ở mỗi điểm (~15 lần/s).

Số đo dùng làm mốc (06/10/2026, scratchpad):
- Viền "TDBAO" từ `TextPath.iter_bezier`: 10 MOVETO, 34 LINETO, 62 CURVE3 (bậc 2), 10 CLOSEPOLY **dài 0** (bỏ). Bậc lớn nhất 2. Mỗi vòng nối tiếp tuyệt đối (khoảng cách 0.0).
- Chỗ nối 2 mảnh: **30 góc nhọn 67.7°…152.8°**, **66 chỗ nối trơn ≤ 0.48°** → ngưỡng 10° tách sạch (1°…60° đều cho 30).
- Spline khớp (Hermite, vận tốc từ đạo hàm IK) so với phương trình, chỉ phần viết: nút cách **đều** 1 / 2 / 3 / 5 / 8 mm → lệch tối đa 0.0037 / 0.0147 / 0.034 / 0.113 / 0.211 mm (lệch lớn ở đoạn sát góc, nơi v = 0). **Thích nghi** (tối đa 5 mm, chia đôi khi lệch > 0.005 mm): **263 đoạn viết, lệch 0.0048 mm**; cả quỹ đạo **404 nút** (cách cũ 1163), lệch 0.0049 mm, kiểm lại dày hơn (41 thời điểm/đoạn) 0.0041 mm; tay viết hết 78.7 s (cách cũ 78 s); tính hết ~2.5 s.
- Gazebo cách cũ (`kiem_chung/tdbao_tcp.npy`, 53331 mẫu): đỉnh góc nhọn cách mẫu z < 1 mm gần nhất **TB 0.155 mm, xa nhất 0.369 mm**; chấm lại bằng tiêu chí mới: (a) 0.248, (b) 0.369, (c) 0.912, (d) 15.00 OK, **(e) 0.369 mm FAIL**.
- `joint_trajectory_controller` Jazzy (`trajectory.hpp`): chỉ positions → tuyến tính; positions + velocities → spline bậc 3; `allow_nonzero_velocity_at_trajectory_end = false` (mặc định) → **điểm cuối phải có vận tốc 0**, không thì từ chối cả lệnh. `cong_lenh.py` nhom7 `deepcopy` lệnh, chỉ kẹp `positions` → `velocities` đi qua nguyên.
- Font DejaVu Sans Mono / DejaVu Sans có đủ ₀ ₁ ₂ ² · ω − → Δ (kiểm `FT2Font.get_char_index`).

## Đã chốt với user (06/10/2026)

- **Cách 1:** giữ phương trình Bézier gốc của font; nút lấy ngay trên phương trình; giữ đỉnh góc; gửi kèm vận tốc để controller nội suy spline bậc 3; cửa sổ vẽ đường cong thật, bấm hiện phương trình mảnh (P₀, P₁, P₂, s).
- **Mật độ nút: "Thích nghi theo dung sai"** — tối đa 5 mm, chèn nút chỗ spline khớp lệch > 0.005 mm.
- **"Bỏ hẳn cách cũ"** — không giữ cờ `--cach-cu`; so sánh với cách cũ bằng số liệu Gazebo đã lưu (`kiem_chung/tdbao_tcp.npy` → sao lưu `*_cach_cu.*`).

## Global Constraints

- **Chỉ sửa trong `canhtay_nhom7/dong_hoc_nguoc/`** (cộng file plan). Plan này **được** sửa `kiem_gazebo_tdbao.py` (plan trước thì không). Không đụng `canhtay_nhom7/ros2/`, `canhtay_kit_v2/`, `ve_2d`.
- Không thêm thư viện mới (numpy, scipy, matplotlib, rclpy đã có).
- **Hằng số** (đầu `dong_hoc_nguoc.py`): `GOC_GAY_DO = 10.0`, `BUOC_NUT_MM = 5.0`, `DUNG_SAI_MM = 0.005`, `BUOC_NUT_MIN_MM = 0.05`; giữ `Z_VIET, Z_NHAC = 0.0, 15.0`, `V_VIET, V_HA, V_DI = 15.0, 15.0, 40.0`, `T_DAU = 3.0`. `xem_sai_so.BUOC_VE_MM = 0.25`. Tiêu chí (e) `<= 0.10` mm.
- **Lệnh gửi đi:** mỗi điểm 6 `positions` + 6 `velocities` (khớp 5, 6 = 0), `time_from_start` tăng ngặt; **điểm cuối vận tốc 0**.
- **Màu / nét:** giữ XANH `#1f6fd1` = mong muốn, ĐỎ `#d62728` = Gazebo; nét liền = chạm mặt, nét đứt = nhấc bút; chấm xanh = nút đưa vào IK.
- **Chữ:** comment / docstring **không dấu** như file sẵn có; chữ trên cửa sổ và README **có dấu**; bảng terminal không dấu.
- **Đoạn j** = phần đường cong từ nút `P[j]` tới `P[j+1]` = "nét A → B", nằm trên mảnh `qd.doan_manh[j]` từ `s = qd.doan_s[j][0]` tới `qd.doan_s[j][1]`; nhãn vòng/pha của đoạn j = nhãn nút j+1 (`QuyDao.nhan()`).
- **Lệnh ROS:** luôn bỏ 3 biến `RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE`; pytest chạy dưới `env -u AMENT_PREFIX_PATH -u PYTHONPATH ... ROS_DOMAIN_ID=97 MPLBACKEND=Agg`.
- **Gazebo thử:** không đụng phiên của user (domain 1, 2) và domain đang có tiến trình khác dùng (kiểm **chỉ** `ROS_DOMAIN_ID` trong `/proc/<pid>/environ` của mọi `ros2|gz sim|python3`; **không** khớp theo `GZ_PARTITION`, vì `ros2-daemon` của chính mình mang partition đó). Domain 81, bận thì domain trống đầu tiên trong 82–89. Partition `kiem_net_cong`. `headless:=true ve_2d:=false`. Chỉ kill đúng PGID mình ghi, rồi `ros2 daemon stop` cho domain/partition đó. RTF < 0.5 thì **DỪNG**, báo user.
- Số test: mốc **62** → Task 1 **66** → Task 2 **73** → Task 3 **79** → Task 4 **80**.
- Chỉ commit khi user đồng ý.

## Review Focus

1. **Controller từ chối lệnh có vận tốc sai** (thiếu khớp, điểm cuối ≠ 0) → tay đứng yên, không báo lỗi gì ở phía gửi. Ghim: `test_tao_lenh_du_6_khop_kem_van_toc` (Task 2), `test_main_ve_tao_cua_so_truoc_khi_gui_roi_chay_va_dong` kiểm 6 velocities trong lệnh gửi (Task 3), và Gazebo thật phải viết xong (Task 5).
2. **Góc nhọn bị cắt** (lý do chính của cách 1): mỗi đỉnh trong 30 đỉnh phải là 1 nút, v = 0. Ghim: `test_lap_quy_dao_dung_dung_dinh_goc_va_van_toc_khop` (Task 2), `test_so_sanh_bat_duoc_cat_goc` (Task 4), tiêu chí (e) trên Gazebo (Task 5).
3. **Spline khớp giữa 2 nút xa nhau (≤ 5 mm) lệch khỏi đường cong / chọc xuống dưới z = 0** lúc hạ bút. `lech_noi_suy` đo khoảng cách 3D (kể cả z) tới phương trình. Ghim: `test_lap_quy_dao_nut_tren_phuong_trinh_va_dung_sai` kiểm lại độc lập dày hơn (Task 2).
4. **Bấm vào khúc cong xa dây cung 2 nút** (~1 mm) phải ra đúng đoạn, đúng điểm trên phương trình, và sai số đo tới đường cong chứ không tới dây cung. Ghim: `test_bam_duong_cong_hien_phuong_trinh_va_s`, `test_sai_so_tinh_toi_duong_cong_khong_toi_day_cung` (Task 3).
5. **Ô chữ dài 10 dòng đè chú giải / ô tick / số trục** (plan trước đã gặp đúng lỗi này với 7 dòng). Ghim: `test_bo_cuc_chu_khong_de_nhau` đo bbox thật (Task 3).

Thêm: điểm ngoài tầm tay vẫn phải báo `KHONG GUI` và không gửi nửa quỹ đạo — `test_lap_quy_dao_ngoai_tam_bao_loi` (Task 2), `test_main_diem_ngoai_tam_khong_gui` (Task 3).

---

## File Structure

```
canhtay_nhom7/dong_hoc_nguoc/
  dong_hoc_nguoc.py          SUA  BUOC 3 phuong trinh + Manh + duong_but; BUOC 4 nut/IK/van toc + QuyDao + in_manh/in_bang;
                                  tao_lenh(Q, t, Qd); main dung QuyDao; XOA cach cu
  xem_sai_so.py              SUA  XemSaiSo(qd) / chay(qd): duong XANH tu phuong trinh, cham nut, bam -> manh + s + omega
  kiem_gazebo_tdbao.py       SUA  vien chu tu phuong trinh, tieu chi (e) goc nhon, --tu-file
  test_dong_hoc_nguoc.py     SUA  50 -> 61 test
  test_xem_sai_so.py         SUA  12 -> 16 test (ghi de ca file o Task 3)
  test_kiem_gazebo_tdbao.py  TAO  3 test
  README.md                  SUA  muc 1, 2, 4, 6, 8 + muc 9 moi
  kiem_chung/                SAO LUU *_cach_cu.* (Task 5) + ket qua moi
```

Lệnh test dùng chung, gọi là **[TESTIK]**. `<DICH>` là một file test, hoặc `.` để chạy cả thư mục:

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg \
  bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest <DICH> -q -p no:cacheprovider 2>&1 | tail -15"
```

---

### Task 1: Phương trình viền chữ — `bezier`, `dao_ham_bezier`, `bang_do_dai`, `lay_mau_vien`, `manh_chu`, `net_chu` lấy từ phương trình, `cho_gay`, `dinh_goc_nhon`

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (import; hằng; khối BUOC 3 từ `#  BUOC 3 - VIEN CHU ARIAL + DUONG BUT` tới hết `net_chu`, dòng 138–168)
- Test: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py` (thêm cuối file)

**Interfaces:**
- Produces:
  - `GOC_GAY_DO = 10.0`;
  - `bezier(C, s) -> (m, d)`, `dao_ham_bezier(C, s) -> (m, d)` (C: (n+1) × d điểm điều khiển, s số hoặc mảng);
  - `bang_do_dai(C, n=4000) -> (s (n+1,), l (n+1,))`;
  - `lay_mau_vien(vong, buoc) -> (k, d)` (vòng = list mảnh; giữ 2 đầu mỗi mảnh; điểm đầu = điểm cuối);
  - `manh_chu(chu, cao, tam, font) -> list[list[np.ndarray (2|3, 2)]]` (10 vòng, 96 mảnh);
  - `net_chu(chu, cao, tam, font, buoc=0.2) -> list[(k, 2)]` (giữ tên + ý nghĩa cũ: viền chữ dạng điểm, vòng kín);
  - `cho_gay(vong, goc_do=GOC_GAY_DO) -> np.ndarray[bool] (len(vong),)` (gay[i] = chỗ nối VÀO mảnh i là góc nhọn);
  - `dinh_goc_nhon(vongs) -> (30, 2)`.
- Cách cũ (`lay_mau_vong`, `duong_di`, `quy_dao_khop`) vẫn còn và vẫn chạy trên `net_chu` mới (đã đo: vẫn 1163 điểm, lệch ≤ 0.00075 mm) — Task 4 mới xoá.

- [ ] **Step 0: Kiểm mốc**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && md5sum dong_hoc_nguoc.py xem_sai_so.py kiem_gazebo_tdbao.py test_dong_hoc_nguoc.py test_xem_sai_so.py
```
Expected (trạng thái sau plan matplotlib, 06/10/2026):
```
5d3115e0c54dba949f64197c5ca99051  dong_hoc_nguoc.py
702aa3730209cddc82720243685469a1  xem_sai_so.py
35a20d355b41a2065f8523d1302f001c  kiem_gazebo_tdbao.py
7c2e0a8f0525f28ac8fc910e1e53acf5  test_dong_hoc_nguoc.py
e27a1fef57dfc5118119475bb1a03e28  test_xem_sai_so.py
```
Khác thì **DỪNG**, báo controller (file đã bị sửa sau khi viết plan; các mốc thay thế bên dưới có thể lệch). Rồi chạy **[TESTIK]** với `.`: `62 passed`.

- [ ] **Step 1: Viết test fail** — thêm vào cuối `test_dong_hoc_nguoc.py`:

```python
# ---- cach 1 (06/10/2026): vien chu = PHUONG TRINH Bezier cua font ----
def test_bezier_va_dao_ham():
    C1 = np.array([[0.0, 0.0], [10.0, 4.0]])                    # doan thang
    assert np.allclose(dh.bezier(C1, [0.0, 0.25, 1.0]), [[0, 0], [2.5, 1.0], [10, 4]])
    C2 = np.array([[0.0, 0.0], [5.0, 10.0], [10.0, 0.0]])       # cong bac 2
    assert np.allclose(dh.bezier(C2, 0.5), [[5.0, 5.0]])        # 1/4 C0 + 1/2 C1 + 1/4 C2
    s, h = np.linspace(0.05, 0.95, 7), 1e-6
    assert np.allclose(dh.dao_ham_bezier(C2, s), (dh.bezier(C2, s + h) - dh.bezier(C2, s - h)) / (2 * h), atol=1e-6)
    assert np.allclose(dh.dao_ham_bezier(C1, [0.0, 1.0]), [[10, 4], [10, 4]])
    sb, l = dh.bang_do_dai(C1)
    assert l[-1] == pytest.approx(np.hypot(10, 4)) and np.all(np.diff(l) > 0) and sb[0] == 0.0 and sb[-1] == 1.0
    _, l = dh.bang_do_dai(C2)                                   # so voi polyline 2 trieu doan
    x = np.linspace(0, 1, 2000001)
    assert l[-1] == pytest.approx(np.sum(np.linalg.norm(np.diff(dh.bezier(C2, x), axis=0), axis=1)), abs=1e-5)


def test_manh_chu_dung_phuong_trinh_font():
    vs = dh.manh_chu()
    assert [len(v) for v in vs] == [8, 12, 10, 14, 9, 10, 8, 5, 11, 9]   # do 06/10/2026 (bo 10 CLOSEPOLY dai 0)
    tat = [C for v in vs for C in v]
    assert sum(len(C) == 2 for C in tat) == 34 and sum(len(C) == 3 for C in tat) == 62   # thang / cong bac 2
    for v in vs:                                                # noi tiep, vong kin: trung diem TUYET DOI
        assert all(np.array_equal(a[-1], b[0]) for a, b in zip(v, v[1:] + v[:1]))
    T = vs[0]
    assert all(len(C) == 2 for C in T) and np.ptp(np.vstack(T)[:, 1]) == pytest.approx(dh.CAO_CHU_MM)


def test_net_chu_lay_tu_phuong_trinh_giu_dinh_goc():
    vs = dh.manh_chu()
    for v, x in zip(vs, dh.net_chu()):
        assert np.linalg.norm(np.diff(x, axis=0), axis=1).max() <= 0.2 + 1e-9
        for C in v:                                             # dau moi manh (ca dinh goc) nam trong net_chu
            assert np.min(np.linalg.norm(x - C[0], axis=1)) < 1e-12
    x = dh.net_chu(buoc=1.0)[1]
    assert np.linalg.norm(np.diff(x, axis=0), axis=1).max() <= 1.0 + 1e-9


def test_goc_nhon_tach_ro_khoi_cho_noi_tron():
    vs = dh.manh_chu()
    # 30 goc 67.7..152.8 do, 66 cho noi tron <= 0.48 do -> nguong 1 / 10 / 60 do cung ra 30
    assert [sum(dh.cho_gay(v, g).sum() for v in vs) for g in (1.0, dh.GOC_GAY_DO, 60.0)] == [30, 30, 30]
    assert dh.cho_gay(vs[0]).all()                              # chu T: 8 canh thang, 8 goc vuong
    assert dh.dinh_goc_nhon(vs).shape == (30, 2)
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: **[TESTIK]** với `.`. Expected: `4 failed, 62 passed` (`AttributeError: module 'dong_hoc_nguoc' has no attribute 'bezier'` / `manh_chu` / `GOC_GAY_DO`; `net_chu(buoc=...)` chưa có).

- [ ] **Step 3: Sửa `dong_hoc_nguoc.py`**

(a) Import: thay `import argparse\nimport os\nimport sys` bằng:
```python
import argparse
import math
import os
import sys
```

(b) Ngay sau dòng `Z_VIET, Z_NHAC = 0.0, 15.0   # mm: but cham mat / nhac but (trang 2D coi > 10 mm la nhac but)`, thêm:
```python
GOC_GAY_DO = 10.0            # cho noi 2 manh lech huong > 10 do = GOC NHON -> tay dung. TDBAO (do 06/10/2026):
                             # 30 goc nhon 67.7..152.8 do, 66 cho noi tron lech <= 0.48 do -> 1..60 do deu tach dung
```

(c) Thay **toàn bộ** đoạn từ dòng `# ===...` ngay trên `#  BUOC 3 - VIEN CHU ARIAL + DUONG BUT (diem mong muon P mm, thoi diem t s)` tới hết hàm `net_chu` (dòng `    return [v + dich for v in vongs]` và 2 dòng trống sau nó; tức là mọi thứ trước `def lay_mau_vong(`) bằng:
```python
# ===========================================================================
#  BUOC 3 - PHUONG TRINH VIEN CHU (manh Bezier) + DUONG BUT
# ===========================================================================
#  Font TrueType (Arial) luu vien chu bang 2 loai MANH, moi manh la 1 duong Bezier voi diem dieu khien C[k]:
#     bac 1 (2 diem)  doan thang      C(s) = (1-s) C0 + s C1
#     bac 2 (3 diem)  cong bac 2      C(s) = (1-s)^2 C0 + 2s(1-s) C1 + s^2 C2           s = 0..1
#  Dao ham (huong + toc do di theo s): C'(s) = Bezier bac n-1 cua n (C[k+1] - C[k]).
#  Code ben duoi giu NGUYEN cac phuong trinh nay toi luc chon nut (BUOC 4): khong lay mau 1 mm roi noi thang.
def bezier(C, s):
    """Diem tren duong Bezier bac n = len(C) - 1 tai tham so s (so hoac mang m gia tri trong 0..1):
        C(s) = sum_k comb(n, k) (1-s)^(n-k) s^k C[k]
    C: (n+1) x d diem dieu khien -> (m x d)."""
    C = np.asarray(C, float)
    n = len(C) - 1
    s = np.atleast_1d(np.asarray(s, float))[:, None]
    return sum(math.comb(n, k) * (1.0 - s) ** (n - k) * s ** k * C[k] for k in range(n + 1))


def dao_ham_bezier(C, s):
    """C'(s) = dC/ds: Bezier bac n-1 voi diem dieu khien n (C[k+1] - C[k]) -> (m x d). Doan thang: hang so."""
    C = np.asarray(C, float)
    return bezier((len(C) - 1) * np.diff(C, axis=0), s)


def bang_do_dai(C, n=4000):
    """Bang tra (s, l): l = do dai cung (mm) tu s = 0 toi s, tinh bang polyline n doan tren chinh phuong trinh
    (manh TDBAO dai <= 31 mm -> sai so do dai < 1e-6 mm). Dung de dat nut cach deu theo do dai."""
    s = np.linspace(0.0, 1.0, n + 1)
    return s, np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(bezier(C, s), axis=0), axis=1))])


def lay_mau_vien(vong, buoc):
    """Diem tren 1 vong vien (list manh) cach nhau <= buoc mm doc tung manh, KE CA 2 dau moi manh (dinh goc
    nhon nam dung tren diem lay mau) -> (n x d), diem dau = diem cuoi (vong kin)."""
    ra = [np.asarray(vong[0], float)[:1]]
    for C in vong:
        s, l = bang_do_dai(C)
        n = max(1, int(np.ceil(l[-1] / buoc)))
        ra.append(bezier(C, np.interp(np.linspace(0.0, l[-1], n + 1)[1:], l, s)))
    return np.vstack(ra)


def manh_chu(chu=CHU, cao=CAO_CHU_MM, tam=TAM_CHU, font=FONT_ARIAL):
    """PHUONG TRINH vien chu `chu` theo font `font`: list vong kin, moi vong = list manh (diem dieu khien,
    2 x 2 = doan thang, 3 x 2 = cong bac 2, mm), noi tiep nhau (cuoi manh i = dau manh i+1, cuoi manh cuoi =
    dau vong). Lay THANG tu font (matplotlib TextPath.iter_bezier): khong lay mau, khong xap xi. Dat len mat
    z = 0: chu hoa cao `cao` mm, tam khung bao = `tam`, chu chay theo +x, dau chu huong +y. Bo manh dai 0
    (font dong vong bang 1 CLOSEPOLY trung diem dau)."""
    if not os.path.isfile(font):
        raise FileNotFoundError('khong thay font Arial %s - cai: sudo apt install ttf-mscorefonts-installer'
                                % font)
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
    vongs = [v for v in vongs if v]
    tat = np.vstack([lay_mau_vien(v, 0.2) for v in vongs])                    # khung bao (giong net_chu)
    dich = np.asarray(tam, float) - (tat.min(0) + tat.max(0)) / 2
    return [[C + dich for C in v] for v in vongs]


def net_chu(chu=CHU, cao=CAO_CHU_MM, tam=TAM_CHU, font=FONT_ARIAL, buoc=0.2):
    """Vien chu dang DIEM (de ve / so sanh): list vong kin (n x 2, mm), lay mau <= buoc mm tren chinh phuong
    trinh tung manh (manh_chu), giu dung dinh goc."""
    return [lay_mau_vien(v, buoc) for v in manh_chu(chu, cao, tam, font)]


def _huong(C, dau):
    """Vecto don vi tiep tuyen o DAU (dau=True) / CUOI manh: Bezier tiep xuc C1 - C0 o dau, C[n] - C[n-1] o cuoi."""
    C = np.asarray(C, float)
    d = C[1] - C[0] if dau else C[-1] - C[-2]
    if np.linalg.norm(d) < 1e-12:                       # diem dieu khien trung -> lay day cung
        d = C[-1] - C[0]
    return d / np.linalg.norm(d)


def cho_gay(vong, goc_do=GOC_GAY_DO):
    """gay[i] = True neu cho noi VAO manh i (cuoi manh i-1 -> dau manh i; i = 0: cuoi vong -> dau vong) lech
    huong > goc_do = GOC NHON: tay phai dung (van toc 0) dung tai dinh do moi khong cat goc."""
    return np.array([math.degrees(math.acos(np.clip(_huong(vong[i - 1], False) @ _huong(C, True), -1.0, 1.0)))
                     > goc_do for i, C in enumerate(vong)])


def dinh_goc_nhon(vongs):
    """Toa do (k x 2 mm) moi dinh goc nhon cua vien chu (TDBAO: 30)."""
    return np.array([C[0] for v in vongs for C, g in zip(v, cho_gay(v)) if g])
```
(`lay_mau_vong`, `duong_di` giữ nguyên ngay sau khối này.)

- [ ] **Step 4: Chạy test, xác nhận pass**

Run: **[TESTIK]** với `.`. Expected: `66 passed`.

- [ ] **Step 5: Cách cũ vẫn chạy trên `net_chu` mới**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH bash -c \
  "source /opt/ros/jazzy/setup.bash && python3 dong_hoc_nguoc.py --chi-tinh" 2>/dev/null | head -1
```
Expected: `chu "TDBAO" Arial, chu hoa cao 30 mm: 10 vong, 1163 diem, tay viet het 78 s`.

- [ ] **Step 6: Commit (chỉ khi user đã đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py
git commit -m "dong_hoc_nguoc: vien chu = phuong trinh Bezier cua font (manh_chu), goc nhon"
```

---

### Task 2: Mảnh 3D, nút thích nghi, IK + vận tốc khớp — `Manh`, `duong_but`, `chieu_len_doan`, `hermite_khop`, `lech_noi_suy`, `van_toc_khop`, `QuyDao`, `lap_quy_dao`; `tao_lenh(Q, t, Qd)`

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (hằng; dời `PHA_*`; chèn sau `dinh_goc_nhon`; chèn trước khối `#  BUOC 4 - IK CHO CA DUONG BUT`; thay `tao_lenh`)
- Test: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py` (thêm cuối file)

**Interfaces:**
- Consumes: Task 1 (`bezier`, `dao_ham_bezier`, `bang_do_dai`, `manh_chu`, `cho_gay`, `dinh_goc_nhon`); `dong_hoc_nguoc`, `diem_cuoi`, `jacobi` có sẵn.
- Produces:
  - hằng `BUOC_NUT_MM = 5.0`, `DUNG_SAI_MM = 0.005`, `BUOC_NUT_MIN_MM = 0.05`; `PHA_DI, PHA_HA, PHA_VIET, PHA_NHAC` dời lên đầu BUOC 3 (giá trị giữ nguyên);
  - `class Manh(C, vong, pha, v, dung_dau, dung_cuoi)`: thuộc tính `C (n+1, 3)`, `vong`, `pha`, `v`, `dung_dau`, `dung_cuoi`, `dai`; phương thức `diem(s)`, `tiep(s)` → (m, 3), `s_tai(l)`, `l_tai(s)`;
  - `duong_but(vongs) -> list[Manh]` (125 mảnh: 9 di, 10 ha, 96 viet, 10 nhac);
  - `chieu_len_doan(X, A, B) -> (d, u, C)` (giống hệt `xem_sai_so._chieu`; Task 3 cho `_chieu` dùng chung hàm này);
  - `hermite_khop(q0, v0, q1, v1, T, tau) -> (m, 4)`;
  - `lech_noi_suy(m, s0, s1, q0, v0, q1, v1, T, n=19) -> float mm`;
  - `van_toc_khop(p, q, huong, v, eps=1e-3) -> (4,) rad/s`;
  - `class QuyDao(P, t, Q, Qd, manh, doan_manh, doan_s, lech_noi_suy=0.0)`: thuộc tính cùng tên; `nhan() -> (vong (N,), pha list N)`; `mau_day(buoc=0.25) -> (X (M, 3), doan (M-1,), s (M-1, 2))`;
  - `lap_quy_dao(manh=None, q_dau=Q_THAM_CHIEU, buoc=BUOC_NUT_MM, dung_sai=DUNG_SAI_MM) -> QuyDao` (ngoài tầm → `ValueError` của `dong_hoc_nguoc`);
  - `tao_lenh(Q, t, Qd=None)`: có `Qd` thì mỗi điểm thêm 6 `velocities`.
- `main` vẫn dùng cách cũ ở task này (Task 3 mới chuyển).

- [ ] **Step 1: Viết test fail** — thêm vào cuối `test_dong_hoc_nguoc.py`:

```python
def test_duong_but_manh_noi_tiep_va_cho_dung():
    vs = dh.manh_chu()
    mb = dh.duong_but(vs)
    assert len(mb) == 125 and [m.pha for m in mb[:3]] == [dh.PHA_HA, dh.PHA_VIET, dh.PHA_VIET]
    so = {p: sum(m.pha == p for m in mb) for p in (dh.PHA_DI, dh.PHA_HA, dh.PHA_VIET, dh.PHA_NHAC)}
    assert so == {dh.PHA_DI: 9, dh.PHA_HA: 10, dh.PHA_VIET: 96, dh.PHA_NHAC: 10}
    for a, b in zip(mb, mb[1:]):                                # noi tiep + 2 ben cho noi cung dung / cung chay
        assert np.array_equal(a.diem(1.0), b.diem(0.0)) and a.dung_cuoi == b.dung_dau
    viet = [m for m in mb if m.pha == dh.PHA_VIET]
    assert all(np.all(m.C[:, 2] == dh.Z_VIET) for m in viet) and all(m.v == dh.V_VIET for m in viet)
    assert sum(m.dung_dau for m in viet) == 32                  # 10 dau vong + 22 goc nhon giua vong
    assert all(m.dung_dau and m.dung_cuoi for m in mb if m.pha != dh.PHA_VIET)
    assert mb[0].diem(0.0)[0].tolist() == [*vs[0][0][0], dh.Z_NHAC]
    assert mb[-1].diem(1.0)[0].tolist() == [*vs[-1][0][0], dh.Z_NHAC]


def test_hermite_khop_giong_spline_bac_3_cua_controller():
    q0, v0 = np.array([0.1, -0.2, 0.3, 0.0]), np.array([0.5, 0.0, -1.0, 2.0])
    q1, v1, T = np.array([0.4, 0.1, 0.2, 0.5]), np.array([0.0, 1.0, 0.3, -0.5]), 0.8
    H = lambda tau: dh.hermite_khop(q0, v0, q1, v1, T, tau)    # noqa: E731
    assert np.allclose(H([0.0, 1.0]), [q0, q1])                 # di qua 2 diem
    h = 1e-7                                                    # dung van toc 2 dau (rad/s)
    assert np.allclose((H(h) - H(0.0)) / (h * T), v0, atol=1e-5)
    assert np.allclose((H(1.0) - H(1.0 - h)) / (h * T), v1, atol=1e-5)
    assert np.allclose(dh.hermite_khop(q0, 0 * v0, q1, 0 * v1, T, 0.5), (q0 + q1) / 2)


@pytest.fixture(scope='module')
def qd():
    return dh.lap_quy_dao()


def test_lap_quy_dao_nut_tren_phuong_trinh_va_dung_sai(qd):
    N = len(qd.P)
    assert len(qd.t) == len(qd.Q) == len(qd.Qd) == N and len(qd.doan_manh) == len(qd.doan_s) == N - 1
    assert 300 < N < 600                                        # do 06/10/2026: 404 (cach cu 1163)
    assert np.all(np.linalg.norm(np.diff(qd.P, axis=0), axis=1) <= dh.BUOC_NUT_MM + 1e-9)
    for j, (k, (s0, s1)) in enumerate(zip(qd.doan_manh, qd.doan_s)):   # 2 dau doan nam DUNG tren manh
        assert np.allclose(qd.manh[k].diem([s0, s1]), qd.P[j:j + 2], atol=1e-12)
    assert np.all(np.diff(qd.doan_manh) >= 0) and set(qd.doan_manh) == set(range(len(qd.manh)))
    assert qd.lech_noi_suy <= dh.DUNG_SAI_MM
    for j in range(0, N - 1, 5):                                # kiem lai doc lap, day hon (41 thoi diem / doan)
        k, (s0, s1) = qd.doan_manh[j], qd.doan_s[j]
        e = dh.lech_noi_suy(qd.manh[k], s0, s1, qd.Q[j], qd.Qd[j], qd.Q[j + 1], qd.Qd[j + 1],
                            qd.t[j + 1] - qd.t[j], n=41)
        assert e <= dh.DUNG_SAI_MM * 1.2


def test_lap_quy_dao_dung_dung_dinh_goc_va_van_toc_khop(qd):
    viet = np.abs(qd.P[:, 2] - dh.Z_VIET) < 1e-12
    for c in dh.dinh_goc_nhon(dh.manh_chu()):                   # moi dinh goc nhon = 1 nut, van toc 0
        i = np.flatnonzero(viet & (np.linalg.norm(qd.P[:, :2] - c, axis=1) < 1e-9))
        assert len(i) >= 1 and np.all(qd.Qd[i] == 0.0)
    assert np.all(qd.Qd[0] == 0.0) and np.all(qd.Qd[-1] == 0.0)
    chay = [j for j in np.flatnonzero(np.any(qd.Qd != 0.0, axis=1)) if qd.doan_s[j - 1][1] < 1.0]
    for j in chay[::7]:                                         # nut giua manh: J(q) q_dot = v * tiep tuyen
        m = qd.manh[qd.doan_manh[j - 1]]
        h = m.tiep(qd.doan_s[j - 1][1])[0]
        assert np.allclose(dh.jacobi(qd.Q[j]) @ qd.Qd[j], m.v * h / np.linalg.norm(h), atol=1e-3)
    assert max(np.linalg.norm(dh.diem_cuoi(q) - p) for q, p in zip(qd.Q, qd.P)) < dh.SAI_SO_MM
    assert np.all(np.abs(qd.Q) <= dh.GIOI_HAN + 1e-9)


def test_lap_quy_dao_ngoai_tam_bao_loi():
    m = dh.Manh([[210.0, 0.0, 15.0], [500.0, 0.0, 15.0]], 1, dh.PHA_DI, dh.V_DI, True, True)
    with pytest.raises(ValueError, match='ngoai tam'):
        dh.lap_quy_dao([m])


def test_quy_dao_nhan_va_mau_day(qd):
    vong, pha = qd.nhan()
    assert len(vong) == len(pha) == len(qd.P) and vong[0] == 1 and pha[0] == dh.PHA_DI
    assert vong.max() == 10 and np.all(np.diff(vong) >= 0)
    so_lan = lambda p: sum(1 for j in range(1, len(pha)) if pha[j] == p and pha[j - 1] != p)   # noqa: E731
    assert so_lan(dh.PHA_HA) == so_lan(dh.PHA_NHAC) == 10
    X, doan, s = qd.mau_day(0.25)
    assert len(doan) == len(s) == len(X) - 1 and np.all(np.diff(doan) >= 0)
    for p in qd.P:                                              # nut nao cung co mat trong duong day
        assert np.min(np.linalg.norm(X - p, axis=1)) < 1e-12
    i = np.flatnonzero(np.isin(doan, [j for j, k in enumerate(qd.doan_manh) if len(qd.manh[k].C) == 3]))
    assert np.linalg.norm(X[i + 1] - X[i], axis=1).max() <= 0.25 + 1e-6
    for d in i[::50]:                                           # 2 dau moi doan day nam DUNG tren phuong trinh
        assert np.allclose(qd.manh[qd.doan_manh[doan[d]]].diem(s[d]), [X[d], X[d + 1]], atol=1e-12)


def test_tao_lenh_du_6_khop_kem_van_toc(qd):
    m = dh.tao_lenh(qd.Q, qd.t, qd.Qd)
    assert m.joint_names == ['joint_%d' % i for i in range(1, 7)]
    assert len(m.points) == len(qd.Q)
    for d, q, w, ti in zip(m.points[::20], qd.Q[::20], qd.Qd[::20], qd.t[::20]):
        assert len(d.positions) == 6 and d.positions[4] == 0.0 and d.positions[5] == 0.0
        assert np.allclose(d.positions[:4], q) and len(d.velocities) == 6 and np.allclose(d.velocities[:4], w)
        assert d.velocities[4] == d.velocities[5] == 0.0
        assert abs(d.time_from_start.sec + d.time_from_start.nanosec * 1e-9 - ti) < 1e-6
    assert list(m.points[-1].velocities) == [0.0] * 6           # controller tu choi van toc cuoi khac 0
    assert len(dh.tao_lenh(qd.Q, qd.t).points[0].velocities) == 0
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: **[TESTIK]** với `.`. Expected: `3 failed, 66 passed, 4 errors` (`duong_but` / `hermite_khop` / `Manh` chưa có; 4 test dùng fixture `qd` error vì `lap_quy_dao` chưa có).

- [ ] **Step 3: Sửa `dong_hoc_nguoc.py`**

(a) Hằng: ngay **trước** dòng `BUOC_VIET = 1.0              # mm giua 2 diem khi but cham mat va khi ha/nhac but`, thêm:
```python
BUOC_NUT_MM = 5.0            # nut cach nhau toi da 5 mm doc moi manh (do dai cung)
DUNG_SAI_MM = 0.005          # spline khop giua 2 nut lech duong cong > 0.005 mm -> chia doi doan do
BUOC_NUT_MIN_MM = 0.05       # doan ngan nhat khi chia doi (chan lap vo han)
# Do 06/10/2026 (TDBAO, chi phan viet): nut cach DEU 1 / 2 / 5 mm -> spline lech toi da 0.004 / 0.015 / 0.11 mm
# (lech lon nam o doan sat goc nhon, noi van toc 0 -> spline cat vao trong); THICH NGHI 5 mm + 0.005 mm ->
# 404 nut ca quy dao, lech 0.0049 mm. Cach cu (1163 diem 1 mm, chi positions) cat goc nhon toi 0.363 mm.
```

(b) Dời `PHA_*`: xoá dòng `PHA_DI, PHA_HA, PHA_VIET, PHA_NHAC = 'di', 'ha', 'viet', 'nhac'   # 4 kieu doan duong_di tao ra` (đang nằm sau `quy_dao_khop`) cùng 2 dòng trống sau nó; rồi chèn ngay **trước** `def bezier(C, s):`:
```python
PHA_DI, PHA_HA, PHA_VIET, PHA_NHAC = 'di', 'ha', 'viet', 'nhac'   # 4 kieu manh cua duong but
```

(c) Ngay **trước** `def lay_mau_vong(` (tức sau `dinh_goc_nhon`), chèn:
```python
class Manh:
    """1 MANH cua duong but = 1 duong Bezier 3D (mm), tay di deu toc do v (mm/s) doc theo no.
      C                    diem dieu khien (n+1) x 3: 2 diem = doan thang, 3 diem = cong bac 2
      vong, pha            vong vien chu (1..) va kieu (PHA_DI / PHA_HA / PHA_VIET / PHA_NHAC)
      dung_dau, dung_cuoi  True = van toc 0 o dau / cuoi manh (goc nhon, ha / nhac but, het vong)
      dai                  do dai cung (mm)
    Toa do theo DO DAI CUNG l (0..dai) <-> tham so s (0..1) qua bang tra -> nut cach deu theo duong that."""

    def __init__(self, C, vong, pha, v, dung_dau, dung_cuoi):
        self.C = np.asarray(C, float)
        self.vong, self.pha, self.v = int(vong), pha, float(v)
        self.dung_dau, self.dung_cuoi = bool(dung_dau), bool(dung_cuoi)
        self._s, self._l = bang_do_dai(self.C)
        self.dai = float(self._l[-1])

    def diem(self, s):
        """C(s) -> (m x 3)."""
        return bezier(self.C, s)

    def tiep(self, s):
        """C'(s) -> (m x 3)."""
        return dao_ham_bezier(self.C, s)

    def s_tai(self, l):
        """Tham so s o do dai cung l (mm)."""
        return np.interp(l, self._l, self._s)

    def l_tai(self, s):
        """Do dai cung (mm) tu dau manh toi s."""
        return np.interp(s, self._s, self._l)


def duong_but(vongs):
    """Duong but = list Manh 3D noi tiep nhau, tu vien chu (manh_chu). Moi vong k:
        [di tren cao z = Z_NHAC tu tren cuoi vong truoc - vong 1 khong co] -> ha but thang dung -> cac manh vien
        (z = Z_VIET) -> nhac but thang dung (ve lai tren diem dau vong).
    Van toc 0 (dung) o: 2 dau moi manh di / ha / nhac, dau va cuoi vong, moi goc nhon (cho_gay). Con lai la cho
    noi tron giua 2 manh vien: tay chay lien, khong dung."""
    ra, tren = [], None
    for k, v in enumerate(vongs, 1):
        gay = cho_gay(v)
        dau, xuong = np.array([*v[0][0], Z_NHAC]), np.array([*v[0][0], Z_VIET])
        if tren is not None:
            ra.append(Manh([tren, dau], k, PHA_DI, V_DI, True, True))
        ra.append(Manh([dau, xuong], k, PHA_HA, V_HA, True, True))
        for i, C in enumerate(v):
            ra.append(Manh(np.column_stack([C, np.full(len(C), Z_VIET)]), k, PHA_VIET, V_VIET,
                           i == 0 or gay[i], i == len(v) - 1 or gay[(i + 1) % len(v)]))
        ra.append(Manh([xuong, dau], k, PHA_NHAC, V_HA, True, True))
        tren = dau
    return ra
```
(cộng 2 dòng trống trước `def lay_mau_vong(`).

(d) Ngay **trước** khối
```python
# ===========================================================================
#  BUOC 4 - IK CHO CA DUONG BUT + IN BANG RA TERMINAL
```
chèn khối BUOC 4 mới (khối cũ ở lại tới Task 4):
```python
# ===========================================================================
#  BUOC 4 - NUT + IK + VAN TOC KHOP, KIEM SPLINE KHOP + IN BANG RA TERMINAL
# ===========================================================================
#  Controller (joint_trajectory_controller) chi nhan DIEM trong khong gian khop. Giua 2 diem co ca positions
#  va velocities no noi SPLINE BAC 3 (Hermite) tung khop: q(tau) di qua q0, q1 voi dung van toc v0, v1.
#  Vi IK phi tuyen, spline khop -> FK khong nam dung tren duong cong -> moi doan giua 2 nut duoc KIEM: lech
#  > DUNG_SAI_MM thi chen nut o giua. Van toc khop tai nut = dao ham cua chinh nghiem IK doc duong cong.
def chieu_len_doan(X, A, B):
    """Chieu MOI diem X (n x k) len MOI doan A[m] -> B[m] (m x k); k = 2 (pixel man hinh) hoac 3 (mm).
    Tra (d, u, C): d (n x m) khoang cach, u (n x m) vi tri chieu tren doan (0 = A, 1 = B, da kep vao
    [0, 1]), C (n x m x k) diem chieu. Doan suy bien A = B (ha/nhac but thang dung nhin tu tren) -> u = 0."""
    X = np.atleast_2d(np.asarray(X, float))
    A, B = np.asarray(A, float), np.asarray(B, float)
    AB = B - A
    L2 = np.einsum('mk,mk->m', AB, AB)                         # binh phuong do dai tung doan
    AX = X[:, None, :] - A[None, :, :]                         # vecto A -> X cho moi cap (diem, doan)
    u = np.einsum('nmk,mk->nm', AX, AB) / np.where(L2 > 0, L2, 1.0)
    u = np.clip(np.where(L2 > 0, u, 0.0), 0.0, 1.0)            # chieu ra ngoai doan -> dau mut gan nhat
    C = A[None, :, :] + u[:, :, None] * AB[None, :, :]
    return np.linalg.norm(X[:, None, :] - C, axis=2), u, C


def hermite_khop(q0, v0, q1, v1, T, tau):
    """Spline bac 3 ma joint_trajectory_controller dung giua 2 diem co positions + velocities: q(tau),
    tau = t / T trong 0..1; q0, q1 (rad), v0, v1 (rad/s), T (s) -> (m x so khop)."""
    tau = np.atleast_1d(np.asarray(tau, float))[:, None]
    return ((2 * tau ** 3 - 3 * tau ** 2 + 1) * q0 + (tau ** 3 - 2 * tau ** 2 + tau) * T * v0
            + (-2 * tau ** 3 + 3 * tau ** 2) * q1 + (tau ** 3 - tau ** 2) * T * v1)


def lech_noi_suy(m, s0, s1, q0, v0, q1, v1, T, n=19):
    """SAI SO NOI SUY (mm) cua 1 doan: tay chay spline khop (hermite_khop) tu nut (q0, v0) toi nut (q1, v1) trong
    T giay thi DIEM CUOI (FK) cach duong cong m.C doan s0..s1 xa nhat bao nhieu. Xet n thoi diem giua, so voi
    polyline 400 diem tren chinh phuong trinh (doan <= 5 mm -> polyline lech duong cong < 1e-5 mm)."""
    X = np.array([diem_cuoi(q) for q in hermite_khop(q0, v0, q1, v1, T, np.linspace(0.0, 1.0, n + 2)[1:-1])])
    day = m.diem(np.linspace(max(0.0, s0 - 0.02), min(1.0, s1 + 0.02), 400))
    return float(chieu_len_doan(X, day[:-1], day[1:])[0].min(axis=1).max())


def van_toc_khop(p, q, huong, v, eps=1e-3):
    """Van toc khop (rad/s) de diem cuoi chay theo `huong` (vecto don vi) voi toc do v (mm/s) MA VAN BAM nghiem
    IK (4 khop / 3 toa do: ca phan xoay trong khong gian null ma IK chon): dao ham so trung tam doc huong
        q_dot = v (IK(p + eps huong) - IK(p - eps huong)) / (2 eps)."""
    return v * (dong_hoc_nguoc(p + eps * huong, q) - dong_hoc_nguoc(p - eps * huong, q)) / (2.0 * eps)


class QuyDao:
    """Ket qua BUOC 4 - moi thu se gui di va de xem lai (N nut, N - 1 doan; doan j = nut j -> nut j+1):
      P (N x 3 mm)      nut = diem MONG MUON dua vao IK, nam DUNG tren phuong trinh manh
      t (N,) s          thoi diem (nut 0 luc T_DAU)
      Q (N x 4) rad     goc khop 1..4 IK;   Qd (N x 4) rad/s  van toc khop gui kem (0 o cho dung)
      manh              list Manh (duong_but);  doan_manh (N-1,) doan j nam tren manh nao
      doan_s (N-1, 2)   tham so s dau / cuoi cua doan j tren manh do
      lech_noi_suy      mm, lon nhat tren moi doan (spline khop vs duong cong)"""

    def __init__(self, P, t, Q, Qd, manh, doan_manh, doan_s, lech_noi_suy=0.0):
        self.P, self.t = np.asarray(P, float), np.asarray(t, float)
        self.Q, self.Qd = np.asarray(Q, float), np.asarray(Qd, float)
        self.manh = list(manh)
        self.doan_manh = np.asarray(doan_manh, int)
        self.doan_s = np.asarray(doan_s, float).reshape(-1, 2)
        self.lech_noi_suy = float(lech_noi_suy)

    def nhan(self):
        """Nhan cua DOAN DI VAO moi nut: vong (N,) int va pha (list N); nut 0 = (1, PHA_DI) - doan tu tu the
        hien tai toi dau quy dao."""
        vong, pha = [1], [PHA_DI]
        for k in self.doan_manh:
            vong.append(self.manh[k].vong)
            pha.append(self.manh[k].pha)
        return np.array(vong), pha

    def mau_day(self, buoc=0.25):
        """Diem DAY doc duong mong muon de VE va tinh SAI SO, lay tu phuong trinh manh cua tung doan: doan thang
        chi 2 dau, doan cong cach <= buoc mm (polyline lech duong cong <= buoc^2 / (8 R) = 0.0023 mm voi ban
        kinh cong nho nhat TDBAO 3.47 mm). Tra (X (M x 3), doan (M-1,) doan j cua polyline X[i] -> X[i+1],
        s (M-1, 2) tham so s 2 dau polyline do tren manh cua doan j). Nut nao cung co mat trong X."""
        X, doan, s_doan = [self.P[:1]], [], []
        for j, (k, (s0, s1)) in enumerate(zip(self.doan_manh, self.doan_s)):
            m = self.manh[k]
            if len(m.C) == 2:
                s = np.array([s0, s1])
            else:
                l0, l1 = m.l_tai([s0, s1])
                s = m.s_tai(np.linspace(l0, l1, max(1, int(np.ceil((l1 - l0) / buoc))) + 1))
                s[0], s[-1] = s0, s1
            X.append(m.diem(s[1:]))
            doan += [j] * (len(s) - 1)
            s_doan += list(zip(s[:-1], s[1:]))
        return np.vstack(X), np.array(doan, int), np.array(s_doan, float).reshape(-1, 2)


def lap_quy_dao(manh=None, q_dau=Q_THAM_CHIEU, buoc=BUOC_NUT_MM, dung_sai=DUNG_SAI_MM):
    """Chon NUT tren tung manh cua duong but + IK + van toc khop -> QuyDao.
    Moi manh: chia deu theo do dai cung, moi doan <= buoc mm; doan nao spline khop (hermite_khop) lech duong
    cong > dung_sai thi chia doi (toi doan ngan nhat BUOC_NUT_MIN_MM). Nut dau = diem dau manh 1, luc T_DAU
    (controller tu noi tu tu the hien tai toi do). Van toc: 0 o cho dung (Manh.dung_*), con lai = van_toc_khop
    theo tiep tuyen (cho noi tron 2 manh: trung binh 2 tiep tuyen). Diem ngoai tam tay -> ValueError."""
    manh = duong_but(manh_chu()) if manh is None else manh
    p = manh[0].diem(0.0)[0]
    P, t, Q, Qd = [p], [T_DAU], [dong_hoc_nguoc(p, q_dau)], [np.zeros(4)]
    doan_manh, doan_s, lech_max = [], [], 0.0
    for k, m in enumerate(manh):
        sau = manh[k + 1] if k + 1 < len(manh) else None
        dung_cuoi = m.dung_cuoi or sau is None or sau.dung_dau
        n = max(1, int(np.ceil(m.dai / buoc)))
        cho = list(np.linspace(0.0, m.dai, n + 1)[1:][::-1])   # do dai cung cac nut sap dat (dinh = gan nhat)
        l0, s0 = 0.0, 0.0
        while cho:
            l1 = cho[-1]
            cuoi = len(cho) == 1                                # nut cuoi manh (l1 = m.dai)
            s1 = 1.0 if cuoi else float(m.s_tai(l1))
            p1 = m.diem(s1)[0]
            q1 = dong_hoc_nguoc(p1, Q[-1])
            if cuoi and dung_cuoi:
                v1 = np.zeros(4)
            else:
                h = m.tiep(s1)[0]
                h = h / np.linalg.norm(h)
                if cuoi:                                        # cho noi tron: trung binh 2 tiep tuyen
                    h2 = sau.tiep(0.0)[0]
                    h = h + h2 / np.linalg.norm(h2)
                    h = h / np.linalg.norm(h)
                v1 = van_toc_khop(p1, q1, h, m.v)
            T = (l1 - l0) / m.v
            e = lech_noi_suy(m, s0, s1, Q[-1], Qd[-1], q1, v1, T)
            if e > dung_sai and l1 - l0 > BUOC_NUT_MIN_MM:
                cho.append((l0 + l1) / 2.0)                     # lech qua: chen nut giua roi thu lai
                continue
            cho.pop()
            P.append(p1)
            t.append(t[-1] + T)
            Q.append(q1)
            Qd.append(v1)
            doan_manh.append(k)
            doan_s.append((s0, s1))
            lech_max = max(lech_max, e)
            l0, s0 = l1, s1
    return QuyDao(P, t, Q, Qd, manh, doan_manh, doan_s, lech_max)
```

(e) Thay toàn bộ hàm `tao_lenh(Q, t)` bằng:
```python
def tao_lenh(Q, t, Qd=None):
    """1 ban tin JointTrajectory: du 6 ten khop, khop 5 = khop 6 = 0, time_from_start = t (s).
    Qd (N x 4 rad/s) -> moi diem them velocities (khop 5, 6 = 0) -> controller noi spline bac 3 giua 2 diem;
    Qd = None -> chi positions -> controller noi thang trong khong gian khop."""
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    m = JointTrajectory()
    m.joint_names = list(KHOP)
    for i, (q, ti) in enumerate(zip(Q, t)):
        d = JointTrajectoryPoint()
        d.positions = [float(x) for x in q] + [0.0, 0.0]
        if Qd is not None:
            d.velocities = [float(x) for x in Qd[i]] + [0.0, 0.0]
        giay = int(ti)
        d.time_from_start = Duration(sec=giay, nanosec=min(int(round((ti - giay) * 1e9)), 999999999))
        m.points.append(d)
    return m
```

- [ ] **Step 4: Chạy test, xác nhận pass**

Run: **[TESTIK]** với `.`. Expected: `73 passed`.

- [ ] **Step 5: Xem số thật**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH python3 -c "
import time, numpy as np, dong_hoc_nguoc as dh
t0 = time.time(); qd = dh.lap_quy_dao()
print('%d nut, %d doan, lech noi suy %.4f mm, viet het %.1f s, tinh %.1f s' % (len(qd.P), len(qd.doan_manh), qd.lech_noi_suy, qd.t[-1], time.time() - t0))
print('nut v = 0:', int(np.sum(np.all(qd.Qd == 0, axis=1))), ' |Qd| max (do/s):', np.degrees(np.abs(qd.Qd)).max(0).round(1))" 2>&1 | grep -v Axes3D
```
Expected (đo 06/10/2026): `404 nut, 403 doan, lech noi suy 0.0049 mm, viet het 78.7 s` (tính ~2–5 s); `nut v = 0: 62`; `|Qd| max` khoảng `[11.6 11.2 6.3 17.7]`.

- [ ] **Step 6: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py
git commit -m "dong_hoc_nguoc: nut thich nghi tren phuong trinh, van toc khop, kiem spline khop <= 0.005 mm"
```

---

### Task 3: Dùng `QuyDao` từ đầu tới cuối — docstring, `in_manh`, `in_bang(qd)`, `main`; cửa sổ vẽ từ phương trình + hiện phương trình khi bấm

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (docstring đầu file; `in_bang`; `main`)
- Modify (ghi đè cả file): `canhtay_nhom7/dong_hoc_nguoc/xem_sai_so.py`
- Test: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py` (thay 2 khối), `canhtay_nhom7/dong_hoc_nguoc/test_xem_sai_so.py` (ghi đè cả file)

**Interfaces:**
- Consumes: `QuyDao`, `lap_quy_dao`, `duong_but`, `manh_chu`, `net_chu`, `dinh_goc_nhon`, `chieu_len_doan`, `Manh`, `tao_lenh(Q, t, Qd)` (Task 1–2).
- Produces:
  - `in_manh(qd, ra=None)` (dòng mảnh bắt đầu bằng `#`), `in_bang(qd, ra=None)` (thêm cột `w1..w4 do/s` + `manh`);
  - `main`: `lap_quy_dao(duong_but(manh_chu()))` (test monkeypatch `dh.lap_quy_dao` bằng `lambda manh: qd`); in 2 dòng đầu, bảng mảnh, bảng nút, dòng `IK (bang DH): ...`, dòng `NUT: 125 manh -> N nut ...`; gửi `tao_lenh(qd.Q, qd.t, qd.Qd)`; `--ve` → `xem_sai_so.XemSaiSo(qd, ros=True)`; `--chi-tinh --ve` → `xem_sai_so.chay(qd, ros=False, luu_anh=...)`;
  - `xem_sai_so`: `XemSaiSo(qd, ros=True)` (thuộc tính mới `qd`, `Qd`, `X`, `doan_X`, `s_X`, `l_nut`, `chu_giai`), `chay(qd, ros=True, luu_anh=None)`, `BUOC_VE_MM`, `KIEU_MANH`, `PHUONG_TRINH`; `_chieu = dh.chieu_len_doan`.
- Bố cục cửa sổ mới (đã đo bbox, `test_bo_cuc_chu_khong_de_nhau`): figure 13 × 9; khung vẽ `[0.05, 0.42, 0.93, 0.51]`; dòng trạng thái `(0.01, 0.345)`; ô chữ `[0.01, 0.01, 0.77, 0.33]` (tới 10 dòng); chú giải góc phải trên `(0.995, 0.34)`; ô tick `[0.80, 0.02, 0.19, 0.12]`. Ba sửa của plan trước được giữ: `GhiTcp.dong()` join luồng spin, font ô chữ `['monospace', 'DejaVu Sans']`, dòng trạng thái nằm dưới số trục.

- [ ] **Step 1: Viết / sửa test**

(a) `test_dong_hoc_nguoc.py`: thay toàn bộ đoạn từ `def test_in_bang_moi_diem_mot_dong(quy_dao):` tới ngay **trước** dòng `# ---- 06/10/2026: --ve / --luu-anh ----` (2 test cũ: `test_in_bang_moi_diem_mot_dong`, `test_main_chi_tinh_in_bang_ra_terminal`) bằng:
```python
def test_in_manh_moi_manh_mot_dong(qd):
    import io
    ra = io.StringIO()
    dh.in_manh(qd, ra)
    dong = ra.getvalue().splitlines()
    assert dong[0].startswith('PHUONG TRINH MANH') and dong[1].split()[:3] == ['#manh', 'vong', 'pha']
    hang = [d for d in dong[2:] if re.match(r'^#\s*\d+\s+\d+\s+(di|ha|viet|nhac)\s+[12]\s', d)]
    assert len(hang) == len(qd.manh) == 125
    assert sum(1 for d in hang if d.split()[4] == '2') == 62    # cot 'bac': cong bac 2
    assert sum(int(d.split()[6]) for d in hang) == len(qd.P) - 1   # cot 'doan' cong lai = so doan
    assert hang[0].split()[1:5] == ['1', '1', 'ha', '1'] and 'P0=(' in hang[0] and 'P2=(' not in hang[0]


def test_in_bang_moi_nut_mot_dong(qd):
    import io
    ra = io.StringIO()
    dh.in_bang(qd, ra)
    dong = ra.getvalue().splitlines()
    hang = [d for d in dong if re.match(r'^\s*\d+\s+\d+\s+(di|ha|viet|nhac)\s', d)]
    assert len(hang) == len(qd.P)
    assert dong[0].split()[:3] == ['i', 'vong', 'pha'] and dong[0].split()[-1] == 'manh'
    assert sum(1 for d in dong if not d.strip()) == 9           # 1 dong trong giua 2 vong, 10 vong
    so = hang[0].replace('|', ' ').split()
    assert so[:3] == ['0', '1', 'di'] and float(so[3]) == pytest.approx(qd.t[0], abs=1e-3) and so[15] == '-'
    assert np.allclose([float(x) for x in so[4:7]], qd.P[0], atol=0.006)
    assert np.allclose([float(x) for x in so[7:11]], np.degrees(qd.Q[0]), atol=0.006)
    j = int(np.argmax(np.abs(qd.Qd).sum(axis=1)))               # 1 nut dang chay: cot van toc (do/s) + manh
    so = hang[j].replace('|', ' ').split()
    assert np.allclose([float(x) for x in so[11:15]], np.degrees(qd.Qd[j]), atol=0.006)
    assert int(so[15]) == qd.doan_manh[j - 1] + 1


def test_main_chi_tinh_in_bang_ra_terminal(qd, monkeypatch, capsys):
    monkeypatch.setattr(dh, 'lap_quy_dao', lambda manh: qd)     # da tinh trong fixture -> test nhanh
    assert dh.main(['--chi-tinh']) == 0
    ra = capsys.readouterr().out
    assert len(re.findall(r'(?m)^\s*\d+\s+\d+\s+(?:di|ha|viet|nhac)\s', ra)) == len(qd.P)
    assert len(re.findall(r'(?m)^#\s*\d+\s', ra)) == 125
    assert '96 manh vien (34 doan thang, 62 cong bac 2), 30 goc nhon' in ra
    assert 'IK (bang DH): lech toi da' in ra and 'NUT: 125 manh -> %d nut' % len(qd.P) in ra


def test_main_diem_ngoai_tam_khong_gui(monkeypatch, capsys):
    def hong(manh):
        raise ValueError('diem (500.0, 0.0, 15.0) mm ngoai tam canhtay_nhom7 (IK lech 162.00 mm)')
    monkeypatch.setattr(dh, 'lap_quy_dao', hong)
    monkeypatch.setattr(dh, 'gui', lambda lenh, cho_s=10.0: pytest.fail('khong duoc gui'))
    assert dh.main([]) == 1
    assert 'KHONG GUI: diem (500.0' in capsys.readouterr().out
```

(b) `test_dong_hoc_nguoc.py`: thay toàn bộ đoạn từ `class _CuaSoGia:` tới hết `test_main_chi_tinh_ve_luu_anh_khong_can_ros` (dòng `    assert f.stat().st_size > 20000`) bằng:
```python
class _CuaSoGia:
    """Thay xem_sai_so.XemSaiSo trong test main: ghi thu tu goi, khong mo cua so, khong ROS."""
    goi = []

    def __init__(self, qd, ros=True):
        _CuaSoGia.goi.append(('tao', ros, len(qd.P)))

    def chay(self, luu_anh=None):
        _CuaSoGia.goi.append(('chay', luu_anh))
        return 0

    def dong(self):
        _CuaSoGia.goi.append(('dong',))


@pytest.fixture
def cua_so_gia(qd, monkeypatch):
    import xem_sai_so
    _CuaSoGia.goi = []
    monkeypatch.setattr(xem_sai_so, 'XemSaiSo', _CuaSoGia)
    monkeypatch.setattr(dh, 'lap_quy_dao', lambda manh: qd)
    return _CuaSoGia.goi


def test_main_ve_khong_ai_nghe_thi_thoat_1_va_dong(cua_so_gia, monkeypatch, capsys):
    monkeypatch.setattr(dh, 'gui', lambda lenh, cho_s=10.0: False)
    assert dh.main(['--ve']) == 1
    assert [g[0] for g in cua_so_gia] == ['tao', 'dong'] and cua_so_gia[0][1] is True
    assert 'KHONG GUI DUOC' in capsys.readouterr().out


def test_main_ve_tao_cua_so_truoc_khi_gui_roi_chay_va_dong(cua_so_gia, monkeypatch):
    def gui_gia(lenh, cho_s=10.0):
        cua_so_gia.append(('gui', len(lenh.points), len(lenh.points[1].velocities)))
        return True
    monkeypatch.setattr(dh, 'gui', gui_gia)
    assert dh.main(['--ve', '--luu-anh', 'x.png']) == 0
    n = cua_so_gia[0][2]
    assert cua_so_gia == [('tao', True, n), ('gui', n, 6), ('chay', 'x.png'), ('dong',)]


def test_main_luu_anh_phai_kem_ve():
    with pytest.raises(SystemExit) as e:
        dh.main(['--luu-anh', 'x.png'])
    assert e.value.code == 2


def test_main_chi_tinh_ve_luu_anh_khong_can_ros(qd, monkeypatch, tmp_path):
    monkeypatch.setattr(dh, 'lap_quy_dao', lambda manh: qd)
    f = tmp_path / 'mong_muon.png'
    assert dh.main(['--chi-tinh', '--ve', '--luu-anh', str(f)]) == 0
    assert f.stat().st_size > 20000
```

(c) Ghi đè **cả file** `test_xem_sai_so.py` bằng (12 test cũ giữ nguyên ý, đổi sang `QuyDao`; thêm 4 test đường cong):
```python
"""xem_sai_so.py: hinh hoc doan thang, ghi mau Gazebo (loc, di toi diem dau / theo quy dao, viet xong),
nghe /tcp_pose that qua DDS, cua so matplotlib (2 mau, duong XANH tu phuong trinh manh, bam chuot -> doan
A->B + goc / van toc khop + phuong trinh manh + sai so toi duong cong)."""
import re
import time

import matplotlib
matplotlib.use('Agg')                                  # test khong can man hinh

import numpy as np
import pytest

import dong_hoc_nguoc as dh
import xem_sai_so as xs


def _duong_thu():
    """Quy dao nho dung kieu duong_but: nhac but (0,0,15) -> ha -> viet toi (10,0,0) -> nhac -> di toi
    (20,0,15) -> ha -> viet toi (20,10,0) -> nhac. 35 diem. Q gia = [i, 2i, 3i, 4i] do (de doc)."""
    P = [[0.0, 0.0, 15.0]]

    def toi(x, y, z, n):
        a = np.array(P[-1])
        for k in range(1, n + 1):
            P.append(list(a + (np.array([x, y, z], float) - a) * k / n))

    toi(0, 0, 0, 3); toi(10, 0, 0, 10); toi(10, 0, 15, 3); toi(20, 0, 15, 2)
    toi(20, 0, 0, 3); toi(20, 10, 0, 10); toi(20, 10, 15, 3)
    P = np.array(P)
    t = np.arange(len(P), dtype=float)
    Q = np.radians(np.column_stack([np.arange(len(P)) * k for k in (1.0, 2.0, 3.0, 4.0)]))
    return P, t, Q


def _qd_thu():
    """_duong_thu thanh QuyDao: moi doan P[j] -> P[j+1] la 1 manh thang (vong / pha theo z nhu duong_but),
    van toc khop gia [10, 20, 30, 40] do/s moi nut."""
    P, t, Q = _duong_thu()
    manh, vong = [], 1
    for a, b in zip(P[:-1], P[1:]):
        pha = (dh.PHA_HA if b[2] < a[2] else dh.PHA_NHAC if b[2] > a[2] else
               dh.PHA_VIET if b[2] == dh.Z_VIET else dh.PHA_DI)
        vong += bool(manh) and manh[-1].pha == dh.PHA_NHAC and pha != dh.PHA_NHAC
        manh.append(dh.Manh([a, b], vong, pha, 1.0, True, True))
    N = len(P)
    return dh.QuyDao(P, t, Q, np.tile(np.radians([10.0, 20.0, 30.0, 40.0]), (N, 1)), manh, np.arange(N - 1),
                     np.tile([0.0, 1.0], (N - 1, 1)))


C_CONG = np.array([[0.0, 0.0, 0.0], [5.0, 10.0, 0.0], [10.0, 0.0, 0.0]])   # parabol, dinh (5, 5); R(s=0.25) = 7.07 mm


def _qd_cong():
    """1 manh CONG bac 2 (C_CONG, dai 14.79 mm) chia 2 doan s = 0 -> 0.5 -> 1: 3 nut (0,0), (5,5), (10,0) -
    day cung 2 nut cach duong cong toi ~1.25 mm, de thay ro duong XANH ve tu phuong trinh chu khong noi nut."""
    m = dh.Manh(C_CONG, 1, dh.PHA_VIET, dh.V_VIET, True, True)
    P = m.diem([0.0, 0.5, 1.0])
    Q = np.radians([[1.0, 2.0, 3.0, 4.0], [2.0, 4.0, 6.0, 8.0], [3.0, 6.0, 9.0, 12.0]])
    Qd = np.radians([[0.0] * 4, [5.0, 6.0, 7.0, 8.0], [0.0] * 4])
    return dh.QuyDao(P, [0.0, 1.0, 2.0], Q, Qd, [m], [0, 0], [(0.0, 0.5), (0.5, 1.0)])


# ---- PHAN 1: hinh hoc ----
def test_chieu_doan_va_doan_suy_bien():
    A = np.array([[0.0, 0.0], [5.0, 5.0]])
    B = np.array([[10.0, 0.0], [5.0, 5.0]])            # doan 2 suy bien A = B (ha but thang dung nhin tu tren)
    d, u, C = xs._chieu(np.array([[3.0, 4.0], [12.0, 0.0], [5.0, 6.0]]), A, B)
    assert np.allclose(d[:, 0], [4.0, 2.0, 6.0]) and np.allclose(u[:, 0], [0.3, 1.0, 0.5])
    assert np.allclose(d[:, 1], [np.hypot(2, 1), np.hypot(7, 5), 1.0]) and np.all(np.isfinite(C))
    assert np.allclose(u[:, 1], 0.0)


def test_doan_gan_nhat_3d_tach_ha_but_khoi_net_viet():
    qd = _qd_thu()
    P, (_, pha) = qd.P, qd.nhan()
    j, _, _, d = xs.doan_gan_nhat([0.0, 0.0, 2.0], P)   # cung xy dau net viet nhung dang ha but
    assert pha[j + 1] == dh.PHA_HA and d == pytest.approx(0.0, abs=1e-9)
    j, _, c, d = xs.doan_gan_nhat([5.0, 0.3, 0.0], P)   # lech 0.3 mm theo y o giua net viet 1
    assert pha[j + 1] == dh.PHA_VIET and d == pytest.approx(0.3) and np.allclose(c, [5.0, 0.0, 0.0])
    X = np.array([[5.0, 0.3, 0.0], [20.0, 5.0, -0.2], [0.0, 0.0, 15.0]])
    assert np.allclose(xs.kc_toi_duong(X, P), [0.3, 0.2, 0.0])
    assert np.allclose(xs.kc_toi_duong(X, P, khoi=1), [0.3, 0.2, 0.0])    # chia khoi khong doi ket qua
    assert xs.kc_toi_duong(np.empty((0, 3)), P).shape == (0,)


def test_tach_cham_net_lien_va_doan_chuyen_tiep():
    X = np.array([[0, 0, 15], [1, 0, 8], [2, 0, 0], [3, 0, 0], [4, 0, 0], [5, 0, 9]], float)
    (xc, _), (xn, _) = xs.tach_cham(X, X[:, 2] < 5)
    assert np.isnan(xc).tolist() == [True, True, False, False, False, True]    # net lien: doan 2-3, 3-4
    assert np.isnan(xn).tolist() == [False, False, False, True, False, False]  # net dut: 0-1, 1-2, 4-5


# ---- PHAN 2: ghi mau ----
def test_ghi_mau_truoc_theo_loc_va_xong():
    P, _, _ = _duong_thu()                               # P[0] = (0,0,15), P[-1] = (20,10,15)
    g = xs.GhiMau(P)
    assert g.them((50.0, 50.0, 50.0), 0.0) and g.them((10.0, 10.0, 30.0), 0.1)   # di tu tu the cu toi
    assert not g.them((10.0, 10.0, 30.01), 0.2)          # cach mau truoc < 0.05 mm: bo
    assert g.them((0.0, 0.0, 16.0), 0.3)                 # cach P[0] 1 mm: van dang TOI P[0] -> 'truoc'
    assert g.them((0.0, 0.0, 15.2), 0.35)                # gan P[0] nhat (0.2 mm) -> van 'truoc'
    assert g.them((0.0, 0.0, 14.0), 0.4)                 # xa P[0] dan = da qua P[0] -> bat dau 'theo'
    assert g.them((0.0, 0.0, 10.0), 0.5)
    d = g.lay()
    assert d['truoc'].shape == (4, 3) and not d['xong']
    assert np.allclose(d['theo'], [[0.0, 0.0, 14.0], [0.0, 0.0, 10.0]])   # ca 2 nam tren P[0] -> P[3]
    assert np.allclose(d['hien_tai'], [0.0, 0.0, 10.0])
    g.them(tuple(P[-1]), 10.0)                           # toi diem cuoi
    assert not g.them(tuple(P[-1] + [0.01, 0.0, 0.0]), 10.5)   # dung yen: mau bi loc nhung van dem gio
    g.them(tuple(P[-1] + [0.5, 0.0, 0.0]), 11.0)
    assert not g.lay()['xong']                           # moi 1 s
    g.them(tuple(P[-1]), 12.1)
    assert g.lay()['xong']                               # gan P[-1] lien >= 2 s


@pytest.fixture
def ros():
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.try_shutdown()


def test_ghi_tcp_nghe_tcp_pose_that_chi_khung_base_link(ros):
    from geometry_msgs.msg import PointStamped
    P, _, _ = _duong_thu()
    g = xs.GhiMau(P)
    tcp = xs.GhiTcp(g)
    phat = ros.create_node('phat_tcp_thu')
    pub = phat.create_publisher(PointStamped, '/tcp_pose', 10)
    try:
        het = time.monotonic() + 5.0
        while pub.get_subscription_count() == 0 and time.monotonic() < het:
            time.sleep(0.05)
        for khung, z in (('khac', 0.5), ('base_link', 0.015), ('base_link', 0.010)):   # met
            m = PointStamped()
            m.header.frame_id = khung
            m.point.z = z
            pub.publish(m)
            time.sleep(0.1)
        het = time.monotonic() + 3.0
        while len(g.lay()['theo']) < 1 and time.monotonic() < het:
            time.sleep(0.05)
        d = g.lay()                                      # 'khac' bo; (0,0,15) = P[0] -> 'truoc'; roi P[0] -> 'theo'
        assert np.allclose(d['truoc'], [[0.0, 0.0, 15.0]]) and np.allclose(d['theo'], [[0.0, 0.0, 10.0]])
    finally:
        tcp.dong()
        phat.destroy_node()


# ---- PHAN 3: cua so (backend Agg) ----
def test_chu_trang_thai_theo_tung_giai_doan():
    rong = np.empty((0, 3))
    d = {'truoc': rong, 'theo': rong, 'hien_tai': None, 'xong': False}
    assert '--chi-tinh' in xs.chu_trang_thai(d, np.empty(0), False)
    assert 'Chưa nhận /tcp_pose' in xs.chu_trang_thai(d, np.empty(0), True)
    d['hien_tai'] = np.zeros(3)
    assert 'tư thế cũ' in xs.chu_trang_thai(d, np.empty(0), True)
    d['theo'] = np.array([[0.0, 0.0, 15.0], [0.0, 0.0, 0.0]])
    s = np.array([0.1, 0.25])
    c = xs.chu_trang_thai(d, s, True)
    assert 'đang viết' in c and '2 mẫu' in c and 'TB 0.175 mm' in c and 'lớn nhất 0.250 mm' in c
    assert 'z < 5 mm: lớn nhất 0.250 mm' in c
    d['xong'] = True
    assert 'ĐÃ VIẾT XONG' in xs.chu_trang_thai(d, s, True)


@pytest.fixture
def xem():
    x = xs.XemSaiSo(_qd_thu(), ros=False)
    x.cap_nhat()
    x.fig.canvas.draw()                                  # chot khung (aspect) truoc khi doi mm -> pixel
    yield x
    x.dong()


def _px(x, xy):
    return x.ax.transData.transform([xy])[0]


def _gazebo_lech(x):
    """Mau Gazebo gia: dung o P[0] ('truoc'), roi chay doc net viet 1 lech +0.3 mm theo y, z = 0.1 mm ('theo')."""
    x.ghi.them((0.0, 0.0, 15.0), 0.0)
    for k, xx in enumerate(np.arange(0.0, 10.01, 0.1)):
        x.ghi.them((xx, 0.3, 0.1), 1.0 + k * 0.01)
    x.cap_nhat()
    x.fig.canvas.draw()


def test_bam_duong_mong_muon_hien_A_B_va_goc_khop(xem):
    chu = xem.chon(*_px(xem, (5.5, 0.0)))               # giua doan diem 8 (x=5) -> 9 (x=6) cua net viet 1
    assert 'Đoạn #9: điểm 8 → 9' in chu and 'vòng 1' in chu and 'viết' in chu
    assert 'A = (   5.000,    0.000,    0.000) mm' in chu and 'B = (   6.000,    0.000,    0.000) mm' in chu
    assert 'q_A = [   8.00,   16.00,   24.00,   32.00] độ' in chu
    assert 'q_B = [   9.00,   18.00,   27.00,   36.00] độ' in chu
    assert 'Δq = [  +1.00,   +2.00,   +3.00,   +4.00] độ' in chu
    assert 'Điểm bấm trên đường mong muốn = (5.500, 0.000, 0.000) mm   (s = 0.500)' in chu
    assert 'ω_A = [  10.00,   20.00,   30.00,   40.00] độ/s' in chu
    assert ('Mảnh #9 (đoạn thẳng, dài 1.00 mm; đoạn này s = 0.000 → 1.000): C(s) = (1 − s)·P₀ + s·P₁\n'
            '  P₀ = (5.000, 0.000, 0.000)   P₁ = (6.000, 0.000, 0.000)') in chu
    assert np.allclose(xem.l_ab.get_xdata(), [5.0, 6.0]) and xem.o_chu.get_text() == chu
    assert xem.chon(*_px(xem, (5.5, 6.0))) == '' and not xem.l_bam.get_xdata()   # bam cho trong: xoa danh dau


def test_bam_mau_gazebo_hien_sai_so_va_doan_gan_nhat(xem):
    _gazebo_lech(xem)
    chu = xem.chon(*_px(xem, (5.0, 0.3)))               # bam dung 1 mau DO
    assert 'Gazebo (mẫu bấm) = (5.000, 0.300, 0.100) mm' in chu
    assert 'điểm gần nhất trên đường mong muốn = (5.000, 0.000, 0.000) mm' in chu
    assert 'sai số = %.3f mm' % np.hypot(0.3, 0.1) in chu and 'dy +0.300' in chu and 'dz +0.100' in chu
    assert 'viết' in chu and 'q_A = [' in chu            # kem doan A -> B XANH gan nhat + goc khop
    assert np.allclose(xem.l_loi.get_ydata(), [0.3, 0.0])     # vecto sai so ve tu mau DO toi duong XANH


def test_an_mau_thi_khong_bam_trung(xem):
    _gazebo_lech(xem)
    xem.nut.set_active(1)                                # bo tick "Gazebo (do)"
    assert not xem.l_g_viet.get_visible() and xem.l_m_viet.get_visible()
    chu = xem.chon(*_px(xem, (5.5, 0.0)))
    assert 'Gazebo' not in chu and 'Đoạn #9' in chu
    xem.nut.set_active(0)                                # bo tick ca "Mong muon (xanh)"
    assert xem.chon(*_px(xem, (5.5, 0.0))) == ''


def test_bam_chuot_that_qua_su_kien_matplotlib(xem):
    from matplotlib.backend_bases import MouseEvent
    px, py = _px(xem, (5.5, 0.0))
    xem.fig.canvas.callbacks.process('button_press_event',
                                     MouseEvent('button_press_event', xem.fig.canvas, px, py, button=3))
    assert xem.o_chu.get_text() == xs.HUONG_DAN          # chuot phai: bo qua
    xem.fig.canvas.callbacks.process('button_press_event',
                                     MouseEvent('button_press_event', xem.fig.canvas, px, py, button=1))
    assert 'Đoạn #9' in xem.o_chu.get_text()


def test_cap_nhat_chi_tinh_sai_so_cho_mau_moi(xem, monkeypatch):
    goi, that = [], xs.kc_toi_duong
    monkeypatch.setattr(xs, 'kc_toi_duong', lambda X, P: goi.append(len(X)) or that(X, P))
    xem.ghi.them((0.0, 0.0, 15.0), 0.0)                  # dung o P[0] -> 'truoc'; mau sau roi P[0] -> 'theo'
    for xx in np.arange(0.0, 5.01, 0.5):
        xem.ghi.them((xx, 0.0, 0.0), 1.0)
    xem.cap_nhat()
    for xx in np.arange(5.5, 10.01, 0.5):
        xem.ghi.them((xx, 0.0, 0.0), 2.0)
    xem.cap_nhat()
    xem.cap_nhat()                                       # khong co mau moi -> khong tinh lai
    assert goi == [11, 10] and len(xem.sai_so) == 21 and xem.sai_so.max() < 1e-9
    assert np.count_nonzero(~np.isnan(xem.l_g_viet.get_xdata())) == 21   # 21 mau z < 5 mm tren net DO


def test_chay_chi_tinh_luu_anh(tmp_path):
    f = tmp_path / 'mong_muon.png'
    assert xs.chay(_qd_thu(), ros=False, luu_anh=str(f)) == 0
    assert f.stat().st_size > 10000


# ---- duong cong (cach 1): XANH ve tu phuong trinh, bam -> phuong trinh manh + s ----
@pytest.fixture
def xem_cong():
    x = xs.XemSaiSo(_qd_cong(), ros=False)
    x.cap_nhat()
    x.fig.canvas.draw()
    yield x
    x.dong()


def test_duong_xanh_ve_tu_phuong_trinh_va_cham_nut(xem_cong):
    x, y = xem_cong.l_m_viet.get_xdata(), xem_cong.l_m_viet.get_ydata()
    assert np.count_nonzero(~np.isnan(x)) > 50                  # day (<= 0.25 mm), khong phai 3 nut
    assert np.max(y) == pytest.approx(5.0, abs=1e-3)            # qua dinh parabol (5, 5)
    D = np.column_stack([x, y, np.zeros(len(x))])
    assert dh.chieu_len_doan(dh.bezier(C_CONG, [0.25]), D[:-1], D[1:])[0].min() < 0.003   # sat C(0.25)
    assert np.allclose(xem_cong.l_nut.get_xdata(), [0.0, 5.0, 10.0])   # cham xanh = 3 nut


def test_bam_duong_cong_hien_phuong_trinh_va_s(xem_cong):
    c = dh.bezier(C_CONG, [0.25])[0]                            # (2.5, 3.75, 0): cach day cung 2 nut ~0.88 mm
    chu = xem_cong.chon(*_px(xem_cong, c[:2]))
    assert 'Đoạn #1: điểm 0 → 1 · vòng 1 · viết' in chu
    assert ('Mảnh #1 (cong bậc 2, dài 14.79 mm; đoạn này s = 0.000 → 0.500): '
            'C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂') in chu
    assert 'P₀ = (0.000, 0.000, 0.000)   P₁ = (5.000, 10.000, 0.000)   P₂ = (10.000, 0.000, 0.000)' in chu
    assert 'ω_A = [   0.00,    0.00,    0.00,    0.00] độ/s   ω_B = [   5.00,    6.00,    7.00,    8.00] độ/s' in chu
    m = re.search(r'Điểm bấm trên đường mong muốn = \(([-\d.]+), ([-\d.]+), ([-\d.]+)\) mm   \(s = ([\d.]+)\)', chu)
    assert np.allclose([float(v) for v in m.groups()[:3]], c, atol=0.01) and float(m.group(4)) == pytest.approx(0.25, abs=0.002)
    vx, vy = xem_cong.l_ab.get_xdata(), xem_cong.l_ab.get_ydata()   # vet A -> B chay THEO duong cong
    assert len(vx) > 20 and np.max(vy) == pytest.approx(5.0, abs=1e-3) and (vx[0], vx[-1]) == (0.0, 5.0)


def test_sai_so_tinh_toi_duong_cong_khong_toi_day_cung(xem_cong):
    n = np.array([-1.0, 1.0, 0.0]) / np.sqrt(2.0)               # phap tuyen tai s = 0.25 (tiep tuyen (1, 1))
    g = dh.bezier(C_CONG, [0.25])[0] + 0.2 * n                  # mau Gazebo lech 0.2 mm khoi duong cong
    xem_cong.ghi.them((0.0, 0.0, 0.0), 0.0)                     # o P[0] ('truoc'), roi roi P[0] ('theo')
    xem_cong.ghi.them(tuple(g), 1.0)
    xem_cong.cap_nhat()
    assert xem_cong.sai_so[-1] == pytest.approx(0.2, abs=0.003)     # day cung 2 nut thi ~1.08 mm
    xem_cong.fig.canvas.draw()
    chu = xem_cong.chon(*_px(xem_cong, g[:2]))
    assert 'sai số = 0.200 mm' in chu and 'Mảnh #1 (cong bậc 2' in chu
    assert np.allclose(xem_cong.l_loi.get_xdata()[1:], [2.5], atol=0.01)   # vecto sai so cham DUNG C(0.25)


def test_bo_cuc_chu_khong_de_nhau(xem_cong):
    xem_cong.ghi.them((0.0, 0.0, 0.0), 0.0)
    xem_cong.ghi.them((2.4, 3.9, 0.1), 1.0)
    xem_cong.cap_nhat()
    xem_cong.fig.canvas.draw()
    chu = xem_cong.chon(*_px(xem_cong, (2.4, 3.9)))             # o chu dai nhat: doan + manh + Gazebo = 10 dong
    assert chu.count('\n') == 9
    f = xem_cong.fig
    f.canvas.draw()
    r = f.canvas.get_renderer()
    o, tt, cg = xem_cong.o_chu.get_window_extent(r), xem_cong.chu_tt.get_window_extent(r), xem_cong.chu_giai.get_window_extent(r)
    nut, truc = xem_cong.ax_nut.get_window_extent(r), xem_cong.ax.get_tightbbox(r)
    assert not o.overlaps(cg) and not o.overlaps(nut) and not cg.overlaps(nut)
    assert o.y0 >= 0 and o.y1 <= tt.y0 + 2 and tt.y1 < truc.y0      # o chu < dong trang thai < so truc
    assert o.x1 <= f.bbox.x1 and cg.y1 < truc.y0
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: **[TESTIK]** với `.`. Expected: `7 failed, 63 passed, 9 errors` (`in_manh` chưa có; `in_bang` / `main` / `XemSaiSo` / `chay` vẫn kiểu cũ; fixture `xem`, `xem_cong` error).

- [ ] **Step 3: Sửa `dong_hoc_nguoc.py`**

(a) Thay docstring đầu file (từ `"""` dòng 1 tới `"""` đóng, trước `import argparse`) bằng:
```python
"""
Dong hoc nguoc canhtay_nhom7 + viet chu "TDBAO" (font Arial) len mat phang z = 0, di DUNG theo phuong trinh
duong cong cua font (Bezier) - khong bam vien chu thanh doan thang 1 mm.

Chay (cung ROS_DOMAIN_ID voi canhtay_nhom7 - mac dinh 2):
    unset RMW_IMPLEMENTATION CYCLONEDDS_URI
    source /opt/ros/jazzy/setup.bash          # hoac humble
    export ROS_DOMAIN_ID=2
    python3 dong_hoc_nguoc.py                 # tinh -> in bang manh + bang nut -> gui 1 quy dao -> thoat (~79 s)
    python3 dong_hoc_nguoc.py --ve            # nhu tren + mo cua so matplotlib (xem_sai_so.py): XANH = duong cong
                                              #   mong muon + nut dua vao IK, DO = /tcp_pose Gazebo; bam net ->
                                              #   doan A->B, goc + van toc khop, phuong trinh manh
    python3 dong_hoc_nguoc.py --chi-tinh      # chi tinh + in bang, khong gui
    python3 dong_hoc_nguoc.py --chi-tinh --ve # chi xem duong mong muon + goc khop (khong can Gazebo)

Cac buoc (moi buoc la 1 khoi "BUOC n" ben duoi):
  1. BANG DH -> dong hoc thuan (FK) + Jacobi.
  2. DONG HOC NGUOC 1 diem: least_squares tren khop 1..4 (khop 5 = khop 6 = 0 nhu quy uoc gui lenh).
  3. PHUONG TRINH vien chu "TDBAO" font Arial: 96 manh Bezier lay thang tu font (34 doan thang, 62 cong bac 2),
     chu hoa cao 30 mm, tam khung (210, 0) mm, chu chay theo +x, dau chu huong +y -> nhin tu tren (x phai,
     y len) doc xuoi. Duong but = cac manh 3D noi tiep: ha but -> cac manh vien (z = 0) -> nhac but -> di tren
     cao (z = 15) sang vong sau. Cho noi 2 manh lech huong > GOC_GAY_DO = goc nhon: tay DUNG (van toc 0).
  4. NUT tren tung manh (cach <= BUOC_NUT_MM, chen them o cho can) + IK + VAN TOC KHOP tai moi nut, sao cho
     spline khop ma controller noi giua 2 nut lech duong cong <= DUNG_SAI_MM. In bang manh + bang nut.
  5. Gui CA quy dao trong 1 ban tin JointTrajectory: moi diem co positions + velocities + time_from_start ->
     joint_trajectory_controller noi spline bac 3 (chi co positions thi no noi THANG trong khong gian khop).
     Ai gui lenh khac giua chung se de len quy dao nay.
Don vi: mm, rad (bang DH ghi do cho de doc). Goc gui di = goc URDF = goc trong bang DH.
"""
```

(b) Thay toàn bộ hàm `in_bang(P, t, Q, ra=None)` (tới ngay trước khối `#  BUOC 5 - GUI QUY DAO QUA ROS 2`) bằng:
```python
def in_manh(qd, ra=None):
    """In MOI MANH (phuong trinh) cua duong but: so thu tu, vong, pha, bac (1 = thang, 2 = cong), do dai cung,
    so doan nut chia, dung (D) / chay lien (-) o 2 dau, diem dieu khien. Dong bat dau bang '#'."""
    ra = ra or sys.stdout
    print('PHUONG TRINH MANH (s = 0..1): bac 1  C(s) = (1-s) P0 + s P1   |   '
          'bac 2  C(s) = (1-s)^2 P0 + 2s(1-s) P1 + s^2 P2', file=ra)
    print('#%4s %4s %-4s %3s %8s %4s %-4s | %s' % ('manh', 'vong', 'pha', 'bac', 'dai mm', 'doan', 'dung',
                                                  'diem dieu khien (mm)'), file=ra)
    so_doan = np.bincount(qd.doan_manh, minlength=len(qd.manh))
    for k, m in enumerate(qd.manh):
        print('#%4d %4d %-4s %3d %8.2f %4d %-4s | %s'
              % (k + 1, m.vong, m.pha, len(m.C) - 1, m.dai, so_doan[k],
                 ('D' if m.dung_dau else '-') + '>' + ('D' if m.dung_cuoi else '-'),
                 '  '.join('P%d=(%7.2f, %7.2f, %6.2f)' % (i, c[0], c[1], c[2]) for i, c in enumerate(m.C))),
              file=ra)


def in_bang(qd, ra=None):
    """In MOI NUT quy dao: chi so, vong, pha, thoi diem, toa do MONG MUON (mm, nam dung tren phuong trinh manh)
    dua vao IK, goc khop 1..4 IK tinh ra (do) va van toc khop gui kem (do/s; khop 5 = khop 6 = 0 nen khong in),
    manh chua doan di VAO nut. Giua 2 vong co 1 dong trong cho de doc."""
    ra = ra or sys.stdout
    vong, pha = qd.nhan()
    print('%6s %4s %-4s %8s | %8s %8s %8s | %8s %8s %8s %8s | %8s %8s %8s %8s | %4s'
          % ('i', 'vong', 'pha', 't (s)', 'x mm', 'y mm', 'z mm', 'q1 do', 'q2 do', 'q3 do', 'q4 do',
             'w1 do/s', 'w2 do/s', 'w3 do/s', 'w4 do/s', 'manh'), file=ra)
    for i, (p, ti, q, w) in enumerate(zip(qd.P, qd.t, np.degrees(qd.Q), np.degrees(qd.Qd))):
        if i and vong[i] != vong[i - 1]:
            print(file=ra)
        print('%6d %4d %-4s %8.3f | %8.2f %8.2f %8.2f | %8.2f %8.2f %8.2f %8.2f | %8.2f %8.2f %8.2f %8.2f | %4s'
              % (i, vong[i], pha[i], ti, p[0], p[1], p[2], q[0], q[1], q[2], q[3], w[0], w[1], w[2], w[3],
                 qd.doan_manh[i - 1] + 1 if i else '-'), file=ra)
```

(c) Thay toàn bộ hàm `main(argv=None)` (tới ngay trước `if __name__ == '__main__':`) bằng:
```python
def main(argv=None):
    ap = argparse.ArgumentParser(description='IK canhtay_nhom7: viet "%s" (Arial) len mat z = 0' % CHU)
    ap.add_argument('--chi-tinh', action='store_true', help='chi tinh IK + in bang, khong gui')
    ap.add_argument('--ve', action='store_true',
                    help='mo cua so matplotlib: XANH = duong cong mong muon + nut dua vao IK, DO = /tcp_pose Gazebo')
    ap.add_argument('--luu-anh', metavar='PNG',
                    help='cung --ve: khong mo cua so - ghi toi khi tay viet xong roi luu anh PNG')
    a = ap.parse_args(argv)
    if a.luu_anh and not a.ve:
        ap.error('--luu-anh chi dung cung --ve')
    if a.luu_anh:
        import matplotlib
        matplotlib.use('Agg')                   # luu anh: khong can man hinh
    # BUOC 3: phuong trinh vien chu -> duong but (cac manh MONG MUON)
    vongs = manh_chu()
    tat = np.vstack(net_chu())
    so_manh = [len(C) for v in vongs for C in v]
    print('chu "%s" Arial, chu hoa cao %.0f mm: %d vong, %d manh vien (%d doan thang, %d cong bac 2), %d goc nhon'
          % (CHU, CAO_CHU_MM, len(vongs), len(so_manh), so_manh.count(2), so_manh.count(3),
             len(dinh_goc_nhon(vongs))))
    print('khung chu (z = 0): x %.1f..%.1f mm, y %.1f..%.1f mm'
          % (tat[:, 0].min(), tat[:, 0].max(), tat[:, 1].min(), tat[:, 1].max()))
    # BUOC 4: nut + IK + van toc khop, roi in bang manh + bang nut
    try:
        qd = lap_quy_dao(duong_but(vongs))
    except ValueError as e:
        print('KHONG GUI: %s' % e)
        return 1
    in_manh(qd)
    in_bang(qd)
    lech = max(np.linalg.norm(diem_cuoi(q) - p) for q, p in zip(qd.Q, qd.P))
    print('IK (bang DH): lech toi da %.1e mm; goc khop 1..4 (do) tu %s den %s'
          % (lech, np.round(np.degrees(qd.Q.min(0)), 1), np.round(np.degrees(qd.Q.max(0)), 1)))
    print('NUT: %d manh -> %d nut (cach <= %.0f mm, chen them khi spline khop lech > %.3f mm); spline khop lech '
          'duong cong toi da %.4f mm; tay viet het %.0f s'
          % (len(qd.manh), len(qd.P), BUOC_NUT_MM, DUNG_SAI_MM, qd.lech_noi_suy, qd.t[-1]))
    if a.chi_tinh:
        if a.ve:                            # chi xem duong mong muon + goc khop, khong ROS
            import xem_sai_so
            return xem_sai_so.chay(qd, ros=False, luu_anh=a.luu_anh)
        return 0
    # BUOC 5: gui quy dao (--ve: mo nghe /tcp_pose TRUOC khi gui de khong sot mau dau)
    xem = None
    if a.ve:
        import xem_sai_so
        xem = xem_sai_so.XemSaiSo(qd, ros=True)
    try:
        if not gui(tao_lenh(qd.Q, qd.t, qd.Qd)):
            print('KHONG GUI DUOC: khong thay canhtay_nhom7 nghe /arm_controller/joint_trajectory '
                  '(ROS_DOMAIN_ID = %s - nhom7 la 2; Gazebo da chay?)' % os.environ.get('ROS_DOMAIN_ID', '0'))
            return 1
        print('DA GUI %d diem (kem van toc). canhtay_nhom7 dang viet "%s", xong sau ~%.0f s.'
              % (len(qd.Q), CHU, qd.t[-1]))
        if xem is None:
            return 0
        print('Mo cua so so sanh: XANH = mong muon (dua vao IK), DO = Gazebo /tcp_pose. Bam vao net de xem.')
        return xem.chay(luu_anh=a.luu_anh)
    finally:
        if xem is not None:
            xem.dong()
```

- [ ] **Step 4: Ghi đè cả file `xem_sai_so.py`** bằng:

```python
"""
xem_sai_so.py - cua so matplotlib so sanh 2 duong cua canhtay_nhom7, nhin tu tren xuong (x phai, y len, mm):
  XANH = DUONG MONG MUON: duong cong ve tu PHUONG TRINH tung manh (dong_hoc_nguoc.QuyDao.mau_day) + cham
         xanh = cac NUT P[i] (mm) dua vao dong hoc nguoc
  DO   = DUONG THUC TE  : diem cuoi tay tren Gazebo, doc tu topic /tcp_pose
Net lien = but cham mat (viet), net dut = nhac but. Bam chuot trai vao 1 net -> hien toa do, doan A -> B cua
quy dao (2 nut), goc + van toc khop IK tai A, B, goc xoay A -> B va PHUONG TRINH manh chua doan do; bam vao
net DO thi hien them sai so toi duong XANH.

Khong chay file nay truc tiep - goi qua dong_hoc_nguoc.py:
    python3 dong_hoc_nguoc.py --ve                  # tinh IK, in bang, gui quy dao, mo cua so nay
    python3 dong_hoc_nguoc.py --chi-tinh --ve       # chi xem duong mong muon + goc khop (khong Gazebo)
    python3 dong_hoc_nguoc.py --ve --luu-anh a.png  # khong mo cua so: ghi toi khi viet xong roi luu anh

LUONG DU LIEU
    dong_hoc_nguoc.py : QuyDao = manh (phuong trinh) + nut P (N x 3 mm) --IK--> Q, Qd (N x 4 rad, rad/s)
                        --JointTrajectory (positions + velocities)--> arm_controller (Gazebo)
    Gazebo            : /tcp_pose (PointStamped, met, ~1000 Hz) --> GhiTcp (luong ROS nen) --> GhiMau
    Cua so            : hen gio 250 ms --> XemSaiSo.cap_nhat(): doc GhiMau, tinh sai so mau moi, ve lai DO
    Chuot             : XemSaiSo.chon() --> diem gan nhat tren duong XANH day --> doan j, manh, tham so s
                        --> o chu thong tin + in ra terminal

CAC PHAN TRONG FILE
    PHAN 1  hinh hoc thuan (chi numpy): chieu diem len doan thang, doan gan nhat, sai so, tach net lien/dut
    PHAN 2  ghi mau Gazebo: GhiMau (loc mau, "di toi diem dau" / "theo quy dao", viet xong), GhiTcp (ROS)
    PHAN 3  cua so: XemSaiSo (ve, cap nhat, bam chuot, o tick an/hien) va chay()
QUY UOC: doan j = phan duong cong tu nut P[j] toi nut P[j+1] = "net A -> B" voi A = P[j], B = P[j+1], nam tren
manh qd.doan_manh[j] tu s = qd.doan_s[j][0] toi qd.doan_s[j][1]; goc / van toc khop IK tai A, B la Q[j], Q[j+1] /
Qd[j], Qd[j+1] (khop 1..4; khop 5 = khop 6 = 0). Nhan vong/pha cua doan j = nhan cua nut j+1 (QuyDao.nhan).
"""
import threading
import time

import numpy as np

import dong_hoc_nguoc as dh

XANH = '#1f6fd1'        # duong MONG MUON: toa do dua vao dong hoc nguoc
DO = '#d62728'          # duong THUC TE: /tcp_pose cua Gazebo
NHAC_Z_MM = 5.0         # mau Gazebo z >= 5 mm coi la nhac but (nhu kiem_gazebo_tdbao.py)
BUOC_MAU_MM = 0.05      # mau Gazebo cach mau ghi truoc < 0.05 mm thi bo (/tcp_pose ~1000 Hz, tay dung yen)
BAT_DAU_MM = 2.0        # tay da toi cach P[0] <= 2 mm roi bat dau roi xa P[0] -> tu day moi "theo quy dao"
XONG_MM, XONG_S = 1.0, 2.0      # da theo quy dao + dung cach P[-1] <= 1 mm lien 2 s = viet xong
CHAM_PX = 8.0           # bam cach duong <= 8 pixel moi tinh la bam trung duong
BUOC_VE_MM = 0.25       # duong XANH day: doan cong lay diem <= 0.25 mm tu phuong trinh (lech duong cong <= 0.0023 mm)
KIEU_MANH = {2: 'đoạn thẳng', 3: 'cong bậc 2'}                      # so diem dieu khien -> ten
PHUONG_TRINH = {2: 'C(s) = (1 − s)·P₀ + s·P₁', 3: 'C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂'}
CHU_PHA = {dh.PHA_DI: 'đi trên cao', dh.PHA_HA: 'hạ bút', dh.PHA_VIET: 'viết', dh.PHA_NHAC: 'nhấc bút'}
HUONG_DAN = ('Bấm chuột trái vào một nét (xanh hoặc đỏ) để xem toạ độ, đoạn A → B, góc khớp IK và phương '
             'trình mảnh.\n'
             'Thanh công cụ: kính lúp = phóng to vùng chọn, mũi tên 4 chiều = kéo, ngôi nhà = về khung đầu.\n'
             'Ô tick bên trái: ẩn/hiện từng màu (nét đang ẩn thì không bấm trúng).')


# ===========================================================================
#  PHAN 1 - HINH HOC THUAN (chi numpy, khong ROS / matplotlib -> test de)
# ===========================================================================
_chieu = dh.chieu_len_doan  # chieu diem len doan thang - CUNG 1 ham voi dong_hoc_nguoc.lech_noi_suy


def doan_gan_nhat(x, P):
    """Doan j (P[j] -> P[j+1]) gan diem x nhat. x co k = 2 hoac 3 thanh phan -> dung k cot dau cua P.
    Tra (j, u, c, d): u vi tri tren doan (0 = A, 1 = B), c diem gan nhat tren doan, d khoang cach."""
    x = np.asarray(x, float)
    P = np.asarray(P, float)[:, :len(x)]
    d, u, C = _chieu(x, P[:-1], P[1:])
    j = int(np.argmin(d[0]))
    return j, float(u[0, j]), C[0, j], float(d[0, j])


def kc_toi_duong(X, P, khoi=256):
    """SAI SO: khoang cach 3D tu moi mau X (n x 3 mm) toi duong mong muon (polyline P, N x 3 mm).
    Tinh tung khoi `khoi` mau -> bo nho chi ~khoi x N x 3 so du X rat dai."""
    X, P = np.asarray(X, float).reshape(-1, 3), np.asarray(P, float)
    ra = [_chieu(X[i:i + khoi], P[:-1], P[1:])[0].min(axis=1) for i in range(0, len(X), khoi)]
    return np.concatenate(ra) if ra else np.empty(0)


def tach_cham(X, cham):
    """Tach polyline X (n x 3) thanh 2 duong de ve, moi duong la (x, y) co NaN o cho bi ngat:
      net_cham: chi noi 2 diem lien tiep CUNG cham (cham[i] True)            -> ve net lien
      net_khac: cac doan con lai, ke ca doan chuyen tiep cham <-> khong cham  -> ve net dut
    NaN lam matplotlib ngat duong nhung van la 1 Line2D: ve nhanh va net dut chay lien mach."""
    X = np.asarray(X, float).reshape(-1, 3)
    cham = np.asarray(cham, bool)
    ngoai = ~cham
    khac = ngoai.copy()
    khac[1:] |= ngoai[:-1]                                     # diem ngay SAU 1 diem khong cham
    khac[:-1] |= ngoai[1:]                                     # diem ngay TRUOC 1 diem khong cham
    return ((np.where(cham, X[:, 0], np.nan), np.where(cham, X[:, 1], np.nan)),
            (np.where(khac, X[:, 0], np.nan), np.where(khac, X[:, 1], np.nan)))


# ===========================================================================
#  PHAN 2 - GHI MAU GAZEBO
# ===========================================================================
class GhiMau:
    """Kho mau /tcp_pose (mm). Luong ROS goi them(), luong cua so goi lay() -> moi truy cap qua _khoa.
    Chia 2 giai doan:
      'truoc' : tay dang di tu tu the cu TOI diem dau quy dao P[0] -> KHONG tinh sai so (ve xam cham)
      'theo'  : tay da toi gan P[0] (<= BAT_DAU_MM) va bat dau ROI XA P[0] (da qua diem gan P[0] nhat)
                tro di -> tinh sai so (ve DO). Doi qua diem gan nhat de vai mm cuoi cua doan di toi (khong
                nam tren duong mong muon) khong lot vao sai so.
    xong = True khi da 'theo' va dau tay dung cach P[-1] <= XONG_MM lien XONG_S giay."""

    def __init__(self, P):
        P = np.asarray(P, float)
        self.dau, self.cuoi = P[0], P[-1]
        self._khoa = threading.Lock()
        self.truoc, self.theo = [], []          # list mau [x, y, z] mm
        self.hien_tai = None                    # mau moi nhat (ke ca mau bi loc) - vong tron tren cua so
        self.xong = False
        self._da_theo = False
        self._gan_dau_nhat = np.inf             # khoang cach nho nhat toi P[0] tu dau toi gio (mm)
        self._mau_cuoi = None                   # mau ghi gan nhat (de loc mau trung)
        self._gan_cuoi_tu = None                # luc bat dau dung gan P[-1]

    def them(self, p, bay_gio):
        """1 mau p = (x, y, z) mm luc bay_gio (giay, dong ho tang dan). Tra True neu mau duoc ghi."""
        p = np.asarray(p, float)
        with self._khoa:
            self.hien_tai = p
            if not self._da_theo:                              # cho tay toi P[0] roi bat dau roi P[0]
                kc = np.linalg.norm(p - self.dau)
                if self._gan_dau_nhat <= BAT_DAU_MM and kc > self._gan_dau_nhat + 0.01:
                    self._da_theo, self._mau_cuoi = True, None # da qua diem gan P[0] nhat: mau nay luon ghi
                self._gan_dau_nhat = min(self._gan_dau_nhat, kc)
            if self._da_theo:                                  # dem gio dung o diem cuoi (ke ca mau bi loc)
                if np.linalg.norm(p - self.cuoi) <= XONG_MM:
                    if self._gan_cuoi_tu is None:
                        self._gan_cuoi_tu = bay_gio
                    self.xong = self.xong or bay_gio - self._gan_cuoi_tu >= XONG_S
                else:
                    self._gan_cuoi_tu = None
            if self._mau_cuoi is not None and np.linalg.norm(p - self._mau_cuoi) < BUOC_MAU_MM:
                return False                                   # tay gan nhu dung yen: bo
            (self.theo if self._da_theo else self.truoc).append(p)
            self._mau_cuoi = p
            return True

    def lay(self):
        """Ban sao an toan cho luong cua so."""
        with self._khoa:
            return {'truoc': np.array(self.truoc, float).reshape(-1, 3),
                    'theo': np.array(self.theo, float).reshape(-1, 3),
                    'hien_tai': None if self.hien_tai is None else self.hien_tai.copy(),
                    'xong': self.xong}


class GhiTcp:
    """Nghe /tcp_pose (geometry_msgs/PointStamped, met, frame base_link) o 1 luong nen -> GhiMau (mm).
    Ban tin frame khac bo. rclpy chua init thi tu init, va dong() tu shutdown."""

    def __init__(self, ghi):
        import rclpy
        from geometry_msgs.msg import PointStamped
        from rclpy.executors import SingleThreadedExecutor
        self.ghi = ghi
        self._tu_init = not rclpy.ok()
        if self._tu_init:
            rclpy.init()
        self.node = rclpy.create_node('xem_sai_so')
        self.node.create_subscription(PointStamped, '/tcp_pose', self._nhan, 1000)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self.node)
        self._luong = threading.Thread(target=self._ex.spin, daemon=True)
        self._luong.start()

    def _nhan(self, m):
        if m.header.frame_id == 'base_link':
            self.ghi.them((m.point.x * 1000.0, m.point.y * 1000.0, m.point.z * 1000.0), time.monotonic())

    def dong(self):
        import rclpy
        self._ex.shutdown()
        # Executor.shutdown() cua rclpy Jazzy tra ve NGAY (khong doi viec dang chay) trong khi luong spin con
        # o trong code C++ (cho ban tin / chay callback, /tcp_pose ~1000 Hz). Luong do con song luc Python
        # thoat -> bi pthread_exit giua code C++ -> 'terminate called without an active exception', ma thoat
        # 134 (06/10/2026: 1/6 lan). Doi luong thoat (do duoc < 1 ms) truoc khi huy node.
        self._luong.join(timeout=5.0)
        self.node.destroy_node()
        if self._tu_init:
            rclpy.try_shutdown()


# ===========================================================================
#  PHAN 3 - CUA SO MATPLOTLIB
# ===========================================================================
def _goc(q, dau=False):
    """Mang goc (do) -> chu '[   8.00,   16.00, ...]'; dau=True luon co dau +/- (dung cho goc xoay)."""
    return '[' + ', '.join(('%+7.2f' if dau else '%7.2f') % v for v in q) + ']'


def chu_trang_thai(d, sai_so, co_ros):
    """Dong trang thai tren cua so: d = GhiMau.lay(), sai_so (mm) = sai so cua cac mau d['theo']."""
    if not co_ros:
        return 'Chỉ đường mong muốn (--chi-tinh): không nối Gazebo, không có đường đỏ.'
    if d['hien_tai'] is None:
        return 'Chưa nhận /tcp_pose — Gazebo canhtay_nhom7 đã chạy chưa? Cùng ROS_DOMAIN_ID chưa?'
    if not len(d['theo']):
        return 'Tay đang đi từ tư thế cũ tới điểm đầu quỹ đạo (đoạn này không tính sai số)…'
    chu = '%s · %d mẫu Gazebo · sai số tới đường mong muốn: TB %.3f mm, lớn nhất %.3f mm' % (
        'ĐÃ VIẾT XONG' if d['xong'] else 'đang viết', len(sai_so), sai_so.mean(), sai_so.max())
    cham = d['theo'][:, 2] < NHAC_Z_MM
    if cham.any():
        chu += ' (lúc z < 5 mm: lớn nhất %.3f mm)' % sai_so[cham].max()
    return chu


class XemSaiSo:
    """Cua so so sanh. qd = dong_hoc_nguoc.QuyDao: manh (phuong trinh), nut P (N x 3 mm) dua vao IK, t (N, s),
    goc Q (N x 4 rad) va van toc Qd (N x 4 rad/s) khop IK. ros=True: nghe /tcp_pose NGAY khi tao (tao TRUOC
    khi gui quy dao de khong sot mau dau); ros=False: chi ve duong mong muon."""

    def __init__(self, qd, ros=True):
        import matplotlib.pyplot as plt
        from matplotlib.widgets import CheckButtons
        self.qd = qd
        self.P, self.t, self.Q, self.Qd = qd.P, qd.t, qd.Q, qd.Qd
        self.vong, self.pha = qd.nhan()                     # nhan cua doan di VAO moi nut
        self.X, self.doan_X, self.s_X = qd.mau_day(BUOC_VE_MM)   # duong XANH day, lay tu phuong trinh manh
        self.ghi = GhiMau(self.P)
        self.co_ros = bool(ros)
        self.tcp = GhiTcp(self.ghi) if ros else None
        self.sai_so = np.empty(0)                           # sai so (mm) tung mau 'theo', cung thu tu
        self._da_tinh = 0                                   # so mau 'theo' da tinh sai so
        self._hen = None                                    # hen gio cap nhat (chi khi co ROS)

        # ---- bo cuc: tren = mat z = 0 nhin tu tren; duoi trai = o chu (toi 10 dong); duoi phai = chu giai + o tick ----
        self.fig = plt.figure(figsize=(13, 9))
        if getattr(self.fig.canvas, 'manager', None) is not None:
            self.fig.canvas.manager.set_window_title('xem sai so - canhtay_nhom7')
        # khung ve tu y = 0.42: so truc + chu 'x (mm)' chiem ~0.05 ben duoi -> khong de len dong trang thai
        ax = self.ax = self.fig.add_axes([0.05, 0.42, 0.93, 0.51])
        self.ax_chu = self.fig.add_axes([0.01, 0.01, 0.77, 0.33])
        self.ax_chu.axis('off')
        self.chu_tt = self.fig.text(0.01, 0.345, '', fontsize=9, color='0.2')   # ngay tren o chu (dinh 0.34)
        # o chu: font dong deu cho cot so thang hang. DejaVu Sans Mono (monospace mac dinh) THIEU mot so chu
        # Viet co dau (a/e/o co mu kem dau sac/huyen/hoi/nga, vd U+1EBF U+1EC3 U+1ED1 -> hien o vuong) ->
        # matplotlib lay chu thieu tu DejaVu Sans (cung kieu net, rong ~0.61 em so voi 0.60 em -> cot so van
        # thang; di kem matplotlib nen may nao cung co).
        self.o_chu = self.ax_chu.text(0.0, 1.0, HUONG_DAN, va='top', ha='left',
                                      family=['monospace', 'DejaVu Sans'],
                                      fontsize=9, transform=self.ax_chu.transAxes)

        # ---- duong XANH (mong muon): ve 1 lan TU PHUONG TRINH (self.X day); net lien = but cham mat (z = Z_VIET),
        #      net dut = nhac but; cham xanh = nut dua vao IK (controller noi spline bac 3 giua 2 nut) ----
        (xv, yv), (xn, yn) = tach_cham(self.X, np.abs(self.X[:, 2] - dh.Z_VIET) <= 1e-9)
        self.l_m_viet, = ax.plot(xv, yv, color=XANH, lw=2.6, zorder=2, label='Mong muốn – viết (phương trình)')
        self.l_m_nhac, = ax.plot(xn, yn, color=XANH, lw=1.0, ls='--', alpha=0.6, zorder=2,
                                 label='Mong muốn – nhấc bút')
        self.l_nut, = ax.plot(self.P[:, 0], self.P[:, 1], 'o', color=XANH, ms=2.5, zorder=3,
                              label='Nút đưa vào IK (%d)' % len(self.P))
        # ---- duong DO (Gazebo): rong luc dau, cap_nhat() do du lieu vao; mong hon XANH va nam tren ----
        self.l_g_truoc, = ax.plot([], [], color='0.6', lw=0.8, ls=':', zorder=3,
                                  label='Gazebo – tới điểm đầu (không tính)')
        self.l_g_viet, = ax.plot([], [], color=DO, lw=1.0, zorder=4, label='Gazebo – z < 5 mm')
        self.l_g_nhac, = ax.plot([], [], color=DO, lw=0.6, ls='--', alpha=0.7, zorder=4,
                                 label='Gazebo – nhấc bút (z ≥ 5 mm)')
        self.l_hien_tai, = ax.plot([], [], 'o', mfc='none', mec=DO, ms=10, mew=1.5, zorder=5,
                                   label='đầu tay hiện tại')
        # ---- danh dau lan bam: vet doan A -> B, cham + chu A/B, dau x cho bam, vecto sai so (den) ----
        self.l_ab, = ax.plot([], [], color=XANH, lw=8, alpha=0.3, solid_capstyle='round', zorder=1)
        self.l_diem_ab, = ax.plot([], [], 'o', color=XANH, ms=6, zorder=6)
        self.chu_a = ax.annotate('A', (0, 0), xytext=(5, 5), textcoords='offset points', color=XANH,
                                 fontweight='bold', visible=False, zorder=7)
        self.chu_b = ax.annotate('B', (0, 0), xytext=(5, 5), textcoords='offset points', color=XANH,
                                 fontweight='bold', visible=False, zorder=7)
        self.l_bam, = ax.plot([], [], 'x', color='k', ms=10, mew=2, zorder=8)
        self.l_loi, = ax.plot([], [], color='k', lw=1.2, zorder=8)

        # ---- khung: vua ca duong mong muon + le 8 mm; thanh cong cu matplotlib de phong to / keo ----
        lo, hi = self.X[:, :2].min(axis=0) - 8.0, self.X[:, :2].max(axis=0) + 8.0
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect('equal', adjustable='datalim')
        ax.grid(True, alpha=0.3)
        ax.set_xlabel('x (mm)')
        ax.set_ylabel('y (mm)')
        ax.set_title('canhtay_nhom7 nhìn từ trên xuống — XANH: đường cong mong muốn (phương trình) + nút đưa vào '
                     'động học ngược · ĐỎ: toạ độ thực tế Gazebo /tcp_pose', fontsize=10)
        self.chu_giai = self.fig.legend(handles=[self.l_m_viet, self.l_m_nhac, self.l_nut, self.l_g_viet,
                                                 self.l_g_nhac, self.l_g_truoc, self.l_hien_tai],
                                        loc='upper right', bbox_to_anchor=(0.995, 0.34), fontsize=8)
        # ---- o tick an/hien tung mau (duoi chu giai) + bat su kien chuot ----
        self.ax_nut = self.fig.add_axes([0.80, 0.02, 0.19, 0.12])
        self.nut = CheckButtons(self.ax_nut, ['Mong muốn (xanh)', 'Gazebo (đỏ)'], [True, True])
        self.nut.on_clicked(self._bat_tat)
        self.fig.canvas.mpl_connect('button_press_event', self._bam)

    # ---------------- cap nhat duong DO (hen gio 250 ms goi) ----------------
    def cap_nhat(self):
        """Do mau Gazebo vao duong DO, tinh sai so cho phan MOI (khong tinh lai mau cu), dong trang thai."""
        d = self.ghi.lay()
        G = d['theo']
        if len(G) > self._da_tinh:
            self.sai_so = np.concatenate([self.sai_so, kc_toi_duong(G[self._da_tinh:], self.X)])
            self._da_tinh = len(G)
        (xv, yv), (xn, yn) = tach_cham(G, G[:, 2] < NHAC_Z_MM)
        self.l_g_viet.set_data(xv, yv)
        self.l_g_nhac.set_data(xn, yn)
        self.l_g_truoc.set_data(d['truoc'][:, 0], d['truoc'][:, 1])
        h = d['hien_tai']
        self.l_hien_tai.set_data(([h[0]], [h[1]]) if h is not None else ([], []))
        self.chu_tt.set_text(chu_trang_thai(d, self.sai_so, self.co_ros))
        self.fig.canvas.draw_idle()

    # ---------------- bam chuot ----------------
    def _bam(self, ev):
        """Chuot trai trong khung ve, khi thanh cong cu KHONG o che do phong to/keo -> chon()."""
        if ev.inaxes is not self.ax or ev.button != 1:
            return
        tb = getattr(self.fig.canvas, 'toolbar', None)
        if tb is not None and getattr(tb, 'mode', ''):
            return
        self.chon(ev.x, ev.y)

    def chon(self, px, py):
        """Bam tai (px, py) = toa do PIXEL tren canvas (nhu MouseEvent.x/.y). Uu tien mau DO (Gazebo) gan
        nhat trong CHAM_PX px; khong co thi doan XANH gan nhat. Duong dang an khong bam trung.
        Tra chu thong tin vua hien ('' = khong trung duong nao, xoa danh dau)."""
        mau = self.ghi.lay()['theo']
        if self.l_g_viet.get_visible() and len(mau):
            G = self.ax.transData.transform(mau[:, :2])            # mm -> pixel
            dg = np.hypot(G[:, 0] - px, G[:, 1] - py)
            k = int(np.argmin(dg))
            if dg[k] <= CHAM_PX:
                return self._chon_gazebo(mau[k])
        if self.l_m_viet.get_visible():
            i, u, _, d = doan_gan_nhat([px, py], self.ax.transData.transform(self.X[:, :2]))
            if d <= CHAM_PX:
                return self._chon_mong_muon(i, u)
        self._xoa_danh_dau()
        return ''

    def _tren_duong(self, i, u):
        """Doan polyline day X[i] -> X[i+1], vi tri u (0..1) tren no -> (doan j, tham so s, diem C(s) DUNG tren
        phuong trinh manh cua doan j)."""
        j = int(self.doan_X[i])
        s = float(self.s_X[i, 0] + u * (self.s_X[i, 1] - self.s_X[i, 0]))
        return j, s, self.qd.manh[self.qd.doan_manh[j]].diem(s)[0]

    def _chon_mong_muon(self, i, u):
        j, s, c = self._tren_duong(i, u)                              # diem bam tren duong cong cua doan A -> B
        self._danh_dau(j, c, None)
        return self._hien(self._chu_doan(j) +
                          '\nĐiểm bấm trên đường mong muốn = (%.3f, %.3f, %.3f) mm   (s = %.3f)' % (*c, s))

    def _chon_gazebo(self, g):
        i, u, _, _ = doan_gan_nhat(g, self.X)                         # 3D: cho duong XANH gan mau DO nhat
        j, s, c = self._tren_duong(i, u)
        e = g - c
        self._danh_dau(j, g, c)
        return self._hien(self._chu_doan(j) +
                          '\nGazebo (mẫu bấm) = (%.3f, %.3f, %.3f) mm' % tuple(g) +
                          '\n  điểm gần nhất trên đường mong muốn = (%.3f, %.3f, %.3f) mm   (s = %.3f)' % (*c, s) +
                          '\n  sai số = %.3f mm  (dx %+.3f, dy %+.3f, dz %+.3f mm)'
                          % (np.linalg.norm(e), e[0], e[1], e[2]))

    def _chu_doan(self, j):
        """Thong tin doan j = net A -> B: toa do A, B (mm), goc khop IK tai A, B, goc xoay A -> B (do), van toc khop
        gui kem tai A, B (do/s) va PHUONG TRINH manh chua doan (diem dieu khien, s dau / cuoi cua doan)."""
        A, B = self.P[j], self.P[j + 1]
        qa, qb = np.degrees(self.Q[j]), np.degrees(self.Q[j + 1])
        k = int(self.qd.doan_manh[j])
        m, (s0, s1) = self.qd.manh[k], self.qd.doan_s[j]
        return ('Đoạn #%d: điểm %d → %d · vòng %d · %s · t = %.2f → %.2f s\n'
                '  A = (%8.3f, %8.3f, %8.3f) mm   q_A = %s độ\n'
                '  B = (%8.3f, %8.3f, %8.3f) mm   q_B = %s độ\n'
                '  góc khớp xoay A → B: Δq = %s độ   (khớp 1..4; khớp 5 = khớp 6 = 0)\n'
                '  vận tốc khớp gửi kèm: ω_A = %s độ/s   ω_B = %s độ/s\n'
                'Mảnh #%d (%s, dài %.2f mm; đoạn này s = %.3f → %.3f): %s\n  %s'
                % (j + 1, j, j + 1, self.vong[j + 1], CHU_PHA[self.pha[j + 1]], self.t[j], self.t[j + 1],
                   A[0], A[1], A[2], _goc(qa), B[0], B[1], B[2], _goc(qb), _goc(qb - qa, dau=True),
                   _goc(np.degrees(self.Qd[j])), _goc(np.degrees(self.Qd[j + 1])),
                   k + 1, KIEU_MANH[len(m.C)], m.dai, s0, s1, PHUONG_TRINH[len(m.C)],
                   '   '.join('P%s = (%.3f, %.3f, %.3f)' % ('₀₁₂'[i], c[0], c[1], c[2]) for i, c in enumerate(m.C))))

    def _danh_dau(self, j, bam, loi):
        """Vet day doan A -> B (theo duong cong), cham + chu A/B, dau x o cho bam; loi (diem tren duong XANH) ->
        vecto sai so."""
        A, B = self.P[j], self.P[j + 1]
        i = np.flatnonzero(self.doan_X == j)                          # cac doan polyline day cua doan j
        self.l_ab.set_data(self.X[i[0]:i[-1] + 2, 0], self.X[i[0]:i[-1] + 2, 1])
        self.l_diem_ab.set_data([A[0], B[0]], [A[1], B[1]])
        for chu, p in ((self.chu_a, A), (self.chu_b, B)):
            chu.xy = (p[0], p[1])
            chu.set_visible(True)
        self.l_bam.set_data([bam[0]], [bam[1]])
        if loi is None:
            self.l_loi.set_data([], [])
        else:
            self.l_loi.set_data([bam[0], loi[0]], [bam[1], loi[1]])

    def _xoa_danh_dau(self):
        for l in (self.l_ab, self.l_diem_ab, self.l_bam, self.l_loi):
            l.set_data([], [])
        self.chu_a.set_visible(False)
        self.chu_b.set_visible(False)
        self.o_chu.set_text(HUONG_DAN)
        self.fig.canvas.draw_idle()

    def _hien(self, chu):
        """Hien chu thong tin o duoi cua so + in ra terminal (de chep lai)."""
        self.o_chu.set_text(chu)
        print(chu + '\n', flush=True)
        self.fig.canvas.draw_idle()
        return chu

    def _bat_tat(self, _nhan=None):
        """O tick: an/hien tung mau. Duong dang an thi chon() bo qua."""
        mm, gz = self.nut.get_status()
        for l in (self.l_m_viet, self.l_m_nhac, self.l_nut):
            l.set_visible(mm)
        for l in (self.l_g_viet, self.l_g_nhac, self.l_g_truoc, self.l_hien_tai):
            l.set_visible(gz)
        self.fig.canvas.draw_idle()

    # ---------------- chay / dong ----------------
    def chay(self, luu_anh=None, het_gio=600.0):
        """Mo cua so, chan toi khi user dong -> 0. luu_anh='a.png': KHONG mo cua so - co ROS thi cho toi khi
        tay viet xong (toi da het_gio s), luu anh, in dong trang thai; tra 0 neu xong (hoac khong ROS), 1 neu het gio."""
        import matplotlib.pyplot as plt
        if self.co_ros:
            self._hen = self.fig.canvas.new_timer(interval=250)
            self._hen.add_callback(self.cap_nhat)
            self._hen.start()
        self.cap_nhat()
        if luu_anh is None:
            plt.show()
            return 0
        if self.co_ros:
            het = time.monotonic() + het_gio
            while not self.ghi.xong and time.monotonic() < het:
                time.sleep(0.25)
            self.cap_nhat()
        self.fig.savefig(luu_anh, dpi=150)
        print(self.chu_tt.get_text(), flush=True)
        return 0 if (not self.co_ros or self.ghi.xong) else 1

    def dong(self):
        """Tat hen gio, dung nghe ROS, dong cua so. Goi nhieu lan khong sao."""
        import matplotlib.pyplot as plt
        if self._hen is not None:
            self._hen.stop()
            self._hen = None
        if self.tcp is not None:
            self.tcp.dong()
            self.tcp = None
        plt.close(self.fig)


def chay(qd, ros=True, luu_anh=None):
    """Tao cua so -> chay -> dong. Dung cho --chi-tinh --ve (khong can tao truoc khi gui quy dao)."""
    xem = XemSaiSo(qd, ros=ros)
    try:
        return xem.chay(luu_anh)
    finally:
        xem.dong()
```

So với bản sau plan matplotlib, khác ở: docstring (XANH = phương trình + nút, luồng dữ liệu, quy ước đoạn j); hằng `BUOC_VE_MM`, `KIEU_MANH`, `PHUONG_TRINH`, câu đầu `HUONG_DAN`; `_chieu = dh.chieu_len_doan`; `XemSaiSo.__init__(qd, ros)` (dùng `qd.nhan()`, `qd.mau_day(BUOC_VE_MM)`, vẽ `l_nut`, khung theo `self.X`, bố cục mới, `self.chu_giai`); `cap_nhat` tính sai số tới `self.X`; `chon` / `_tren_duong` / `_chon_mong_muon` / `_chon_gazebo` (điểm trên phương trình + `s`); `_chu_doan` (thêm ω và mảnh); `_danh_dau` (vệt A → B theo đường cong); `_bat_tat` (ẩn cả `l_nut`); `chay(qd, ...)`. `GhiMau`, `GhiTcp`, `tach_cham`, `doan_gan_nhat`, `kc_toi_duong`, `chu_trang_thai` giữ nguyên.

- [ ] **Step 5: Chạy test, xác nhận pass**

Run: **[TESTIK]** với `.`. Expected: `79 passed`.

- [ ] **Step 6: Xem thật — bảng terminal + ảnh cửa sổ (Agg) + Qt offscreen**

```bash
S=<scratchpad cua phien thuc thi>
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH bash -c \
  "source /opt/ros/jazzy/setup.bash && python3 dong_hoc_nguoc.py --chi-tinh" > $S/bang.txt 2>/dev/null
head -6 $S/bang.txt; grep -c '^#' $S/bang.txt; grep -c -E '^\s*[0-9]+\s+[0-9]+\s+(di|ha|viet|nhac)\s' $S/bang.txt; tail -2 $S/bang.txt
env -u PYTHONPATH MPLBACKEND=Agg python3 -c "
import numpy as np, dong_hoc_nguoc as dh, xem_sai_so as xs
qd = dh.lap_quy_dao(); x = xs.XemSaiSo(qd, ros=False); x.ghi.them(tuple(qd.P[0]), 0.0)
j = [j for j, k in enumerate(qd.doan_manh) if len(qd.manh[k].C) == 3 and qd.manh[k].vong == 9][3]
m, (s0, s1) = qd.manh[qd.doan_manh[j]], qd.doan_s[j]
for s in np.linspace(s0, s1, 40): x.ghi.them(tuple(m.diem(s)[0] + [0.03, 0.0, 0.05]), 1.0)
x.cap_nhat(); c = m.diem((s0 + s1) / 2)[0]
x.ax.set_xlim(c[0] - 4, c[0] + 4); x.ax.set_ylim(c[1] - 3, c[1] + 3); x.fig.canvas.draw()
print(x.chon(*x.ax.transData.transform([x.ghi.lay()['theo'][20][:2]])[0]))
x.fig.savefig('$S/thu_bam_cong.png', dpi=110); x.ax.set_xlim(130, 290); x.ax.set_ylim(-25, 25); x.fig.savefig('$S/thu_toan.png', dpi=110)" 2>&1 | grep -v 'Axes3D\|aspect'
```
Expected:
- `head -6` (đo 06/10/2026):
  ```
  chu "TDBAO" Arial, chu hoa cao 30 mm: 10 vong, 96 manh vien (34 doan thang, 62 cong bac 2), 30 goc nhon
  khung chu (z = 0): x 139.2..280.8 mm, y -15.5..15.5 mm
  PHUONG TRINH MANH (s = 0..1): bac 1  C(s) = (1-s) P0 + s P1   |   bac 2  C(s) = (1-s)^2 P0 + 2s(1-s) P1 + s^2 P2
  #manh vong pha  bac   dai mm doan dung | diem dieu khien (mm)
  #   1    1 ha     1    15.00    6 D>D  | P0=( 149.12,  -15.01,  15.00)  P1=( 149.12,  -15.01,   0.00)
  #   2    1 viet   1    26.46    8 D>D  | P0=( 149.12,  -15.01,   0.00)  P1=( 149.12,   11.45,   0.00)
  ```
- `grep -c '^#'` ra **126** (1 header + 125 mảnh); số dòng bảng nút = số nút = **404**;
- `tail -2`:
  ```
  IK (bang DH): lech toi da 7.1e-07 mm; goc khop 1..4 (do) tu [-12.8  27.5  41.1  32.5] den [-0.6 57.4 59.  87.8]
  NUT: 125 manh -> 404 nut (cach <= 5 mm, chen them khi spline khop lech > 0.005 mm); spline khop lech duong cong toi da 0.0049 mm; tay viet het 79 s
  ```
- chữ khi bấm có `Mảnh #102 (cong bậc 2, dài 12.68 mm; đoạn này s = 0.301 → 0.639): C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂`, dòng `ω_A = [...] độ/s   ω_B = [...] độ/s`, `sai số = 0.058 mm`.

Xem 2 ảnh (Read): `thu_toan.png` — chữ đọc xuôi, chấm nút dày ở sát góc nhọn, thưa ở đoạn thẳng; `thu_bam_cong.png` — vệt xanh mờ A → B **cong theo đường**, ô chữ 10 dòng không đè chú giải (phải trên) và ô tick (phải dưới), dòng trạng thái nằm dưới số trục.

Rồi chạy lại bước Qt offscreen của plan trước, đổi sang `QuyDao`:
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH -u RMW_IMPLEMENTATION \
  -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE MPLBACKEND=QtAgg QT_QPA_PLATFORM=offscreen bash -c \
  "source /opt/ros/jazzy/setup.bash && timeout 60 python3 -c \"
import matplotlib.pyplot as plt, dong_hoc_nguoc as dh, xem_sai_so as xs
x = xs.XemSaiSo(dh.lap_quy_dao(), ros=False)
print(type(x.fig.canvas).__name__, type(x.fig.canvas.toolbar).__name__, repr(str(x.fig.canvas.toolbar.mode)))
h = x.fig.canvas.new_timer(interval=1500); h.add_callback(plt.close, x.fig); h.start()
print('tra ve', x.chay()); x.dong(); print('QT OK')\""
```
Expected: `FigureCanvasQTAgg NavigationToolbar2QT ''`, `tra ve 0`, `QT OK`, không traceback (bỏ qua cảnh báo Axes3D / propagateSizeHints / aspect).

- [ ] **Step 7: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py canhtay_nhom7/dong_hoc_nguoc/xem_sai_so.py \
  canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py canhtay_nhom7/dong_hoc_nguoc/test_xem_sai_so.py
git commit -m "dong_hoc_nguoc + xem_sai_so: gui nut + van toc khop, bang manh, cua so ve tu phuong trinh"
```

---

### Task 4: Bỏ hẳn cách cũ + `kiem_gazebo_tdbao.py` chấm theo phương trình, tiêu chí (e) góc nhọn, `--tu-file`

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (xoá)
- Modify (ghi đè cả file): `canhtay_nhom7/dong_hoc_nguoc/kiem_gazebo_tdbao.py`
- Test: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py` (thay 2 khối), Create `canhtay_nhom7/dong_hoc_nguoc/test_kiem_gazebo_tdbao.py`

**Interfaces:**
- Consumes: `net_chu(buoc=...)`, `manh_chu`, `dinh_goc_nhon`, `duong_but`, `Manh.diem` (Task 1–2).
- Produces: `kiem_gazebo_tdbao.so_sanh(mau) -> {'a','b','c','d','e','e_tb'}`; `kiem_gazebo_tdbao.main(argv=None)` với `--het-gio`, `--tu-file NPY`; tiêu chí (e) `kq['e'] <= 0.10`.
- Removes: `lay_mau_vong`, `duong_di`, `quy_dao_khop`, `nhan_diem`, `BUOC_VIET`, `BUOC_DI`, khối header `#  BUOC 4 - IK CHO CA DUONG BUT + IN BANG RA TERMINAL`; test `test_duong_di_nhac_ha_but_va_van_toc`, `test_quy_dao_khop_dung_tron_trong_gioi_han`, `test_tao_lenh_du_6_khop`, `test_nhan_diem_vong_va_pha`, fixture `quy_dao`.

- [ ] **Step 1: Viết / sửa test**

(a) `test_dong_hoc_nguoc.py`: thay toàn bộ đoạn từ `@pytest.fixture(scope='module')\ndef quy_dao():` tới ngay **trước** `@pytest.fixture\ndef ros():` (fixture `quy_dao` + 4 test cũ dùng nó) bằng:
```python
def test_quy_dao_nhac_ha_but_va_van_toc(qd):
    P, t = qd.P, qd.t
    assert P[0][2] == dh.Z_NHAC and t[0] == dh.T_DAU and P[-1][2] == dh.Z_NHAC
    assert np.all(np.diff(t) > 0)
    assert np.all((P[:, 2] >= dh.Z_VIET - 1e-9) & (P[:, 2] <= dh.Z_NHAC + 1e-9))
    v = np.linalg.norm(np.diff(P, axis=0), axis=1) / np.diff(t)     # day cung / thoi gian <= toc do tren cung
    assert v.max() <= dh.V_DI + 1e-6
    cham = P[:, 2] <= dh.Z_VIET + 1e-9
    assert np.sum(cham[1:] & ~cham[:-1]) == 10                  # ha but dung 10 lan = 10 vong


def test_diem_cham_mat_nam_tren_vien_chu(qd):
    from scipy.spatial import cKDTree
    vien = np.vstack(dh.net_chu(buoc=0.1))
    d, _ = cKDTree(vien).query(qd.P[qd.P[:, 2] <= 1e-9, :2])
    assert d.max() < 0.06


def test_quy_dao_khop_tron_trong_gioi_han(qd):
    buoc = np.abs(np.diff(qd.Q, axis=0))
    assert buoc.max() < 0.15                                    # khong nhay nghiem (nut cach <= 5 mm)
    assert (buoc / np.diff(qd.t)[:, None]).max() < 1.0          # rad/s; URDF cho 2
    assert np.abs(qd.Qd).max() < 1.0
```

(b) `test_dong_hoc_nguoc.py`: thay toàn bộ đoạn từ `def test_gui_toi_nguoi_nghe_nhan_du_diem(ros, quy_dao):` tới ngay **trước** `def test_in_manh_moi_manh_mot_dong(qd):` (test gửi thật cũ + dòng `# ---- 06/10/2026: nhan tung diem + in bang ra terminal ----` + `test_nhan_diem_vong_va_pha`) bằng:
```python
def test_gui_toi_nguoi_nghe_nhan_du_diem(ros, qd):
    from rclpy.executors import SingleThreadedExecutor
    from trajectory_msgs.msg import JointTrajectory
    nhan = []
    nghe = ros.create_node('nghe_thu')
    nghe.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory', nhan.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(nghe)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        assert dh.gui(dh.tao_lenh(qd.Q, qd.t, qd.Qd), cho_s=5.0) is True
        het = time.monotonic() + 5.0
        while not nhan and time.monotonic() < het:
            time.sleep(0.05)
        assert len(nhan) == 1 and len(nhan[0].points) == len(qd.Q) and len(nhan[0].points[5].velocities) == 6
    finally:
        ex.shutdown()
        nghe.destroy_node()


# ---- in bang manh + bang nut ra terminal ----
```

(c) Dòng 1 docstring của `test_dong_hoc_nguoc.py`: `vien chu Arial` → `vien chu Arial = phuong trinh`.

(d) Tạo `test_kiem_gazebo_tdbao.py`:
```python
"""kiem_gazebo_tdbao.py: cham mau /tcp_pose so voi PHUONG TRINH vien chu, ke ca (e) cat goc nhon - khong can Gazebo."""
import numpy as np
import pytest

import dong_hoc_nguoc as dh
import kiem_gazebo_tdbao as kg


def _mau_dung_vien():
    """Mau 'hoan hao': diem tren vien chu cach 0.05 mm (ca dinh goc), z = 0, them 1 mau nhac but z = 15."""
    vien = np.vstack(dh.net_chu(buoc=0.05))
    return np.vstack([np.column_stack([vien, np.zeros(len(vien))]), [[*vien[0], 15.0]]])


def test_so_sanh_mau_dung_vien_chu():
    kq = kg.so_sanh(_mau_dung_vien())
    assert kq['a'] < 0.11 and kq['b'] < 0.03 and kq['c'] == 1.0 and kq['d'] == 15.0   # a: vien lay mau 0.2 mm
    assert kq['e'] < 1e-9 and kq['e_tb'] < 1e-9


def test_so_sanh_bat_duoc_cat_goc():
    mau = _mau_dung_vien()
    dinh = dh.dinh_goc_nhon(dh.manh_chu())
    xa_goc = np.min(np.linalg.norm(mau[:, None, :2] - dinh[None], axis=2), axis=1) > 0.3
    kq = kg.so_sanh(mau[xa_goc | (mau[:, 2] > 1.0)])            # bo mau trong 0.3 mm quanh moi dinh goc
    assert 0.3 < kq['e'] < 0.36 and 0.3 < kq['e_tb'] < 0.36


def test_main_tu_file_khong_can_ros_va_khong_ghi_de(tmp_path, monkeypatch, capsys):
    f = tmp_path / 'mau.npy'
    np.save(f, _mau_dung_vien())
    monkeypatch.setattr(kg, 'ghi', lambda het_gio: pytest.fail('--tu-file khong duoc nghe ROS'))
    monkeypatch.setattr(kg, 've_anh', lambda mau, duong: pytest.fail('--tu-file khong duoc ve de anh'))
    monkeypatch.setattr(kg.np, 'save', lambda *a, **k: pytest.fail('--tu-file khong duoc ghi de npy'))
    assert kg.main(['--tu-file', str(f)]) == 0
    ra = capsys.readouterr().out
    assert '(e) dinh goc nhon xa mau nhat     0.000 mm' in ra and 'KET QUA: DAT' in ra
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: **[TESTIK]** với `.`. Expected: `3 failed, 77 passed` (3 test của `test_kiem_gazebo_tdbao.py`: `KeyError: 'e'`, `--tu-file` chưa có).

- [ ] **Step 3: Xoá cách cũ trong `dong_hoc_nguoc.py`**

- Xoá 2 dòng hằng `BUOC_VIET = 1.0 ...` và `BUOC_DI = 2.0 ...`.
- Xoá 2 hàm `lay_mau_vong` và `duong_di` (từ `def lay_mau_vong(` tới ngay trước khối `#  BUOC 4 - NUT + IK + VAN TOC KHOP`).
- Xoá khối cũ từ dòng `# ===...` ngay trên `#  BUOC 4 - IK CHO CA DUONG BUT + IN BANG RA TERMINAL` tới ngay trước `def in_manh(` (header cũ, `quy_dao_khop`, `nhan_diem`).

Sau đó thứ tự trong file: … BUOC 3 (`PHA_*` … `duong_but`) → BUOC 4 (`chieu_len_doan` … `lap_quy_dao`, `in_manh`, `in_bang`) → BUOC 5 (`tao_lenh`, `gui`) → `main`.

- [ ] **Step 4: Ghi đè cả file `kiem_gazebo_tdbao.py`** bằng:

```python
"""
Kiem dong_hoc_nguoc.py tren Gazebo THAT: ghi /tcp_pose trong luc canhtay_nhom7 viet "TDBAO", so voi vien
chu Arial. Chay script nay TRUOC dong_hoc_nguoc.py, cung ROS_DOMAIN_ID:
    python3 kiem_gazebo_tdbao.py &         # doi tay viet xong (toi da --het-gio giay)
    python3 dong_hoc_nguoc.py
    python3 kiem_gazebo_tdbao.py --tu-file kiem_chung/tdbao_tcp.npy   # cham lai mau da luu, khong can ROS
Chi xet mau tu luc but cham mat lan dau (bo doan tay di tu tu the cu toi chu). Vien chu = phuong trinh font
(dong_hoc_nguoc.manh_chu) lay mau dung tren tung manh. Tieu chi (DAT = exit 0):
  (a) moi mau z < 5 mm cach vien chu <= 1.5 mm          (khong ve lung tung ngoai net)
  (b) moi diem vien chu (lay mau 1 mm, ke ca dinh goc) co mau z < 3 mm cach <= 1.5 mm   (khong bo sot net)
  (c) >= 90% mau z < 5 mm co |z| <= 1 mm                 (viet dung mat z = 0)
  (d) z lon nhat trong [13, 18] mm                       (nhac but ~15 mm)
  (e) moi dinh goc nhon (30) co mau z < 1 mm cach <= 0.10 mm   (khong cat goc; cach cu 1 mm: 0.369 mm)
Luu kiem_chung/tdbao_gazebo.png (net Gazebo de len vien Arial) va kiem_chung/tdbao_tcp.npy (--tu-file: khong luu).
"""
import argparse
import os
import sys
import time

import numpy as np

import dong_hoc_nguoc as dh

KIEM_CHUNG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'kiem_chung')


def ghi(het_gio):
    """Mau /tcp_pose (mm) tu luc chay toi khi tay dung yen 2 s o diem cuoi quy dao (sau khi da viet)."""
    import rclpy
    from geometry_msgs.msg import PointStamped
    dich = dh.duong_but(dh.manh_chu())[-1].diem(1.0)[0]   # nhac but tren cuoi vong O trong
    mau = []

    def nhan(m):
        if m.header.frame_id == 'base_link':
            mau.append((m.point.x * 1000.0, m.point.y * 1000.0, m.point.z * 1000.0))

    rclpy.init()
    node = rclpy.create_node('kiem_gazebo_tdbao')
    node.create_subscription(PointStamped, '/tcp_pose', nhan, 1000)
    bat_dau, da_viet, dung_tu = time.monotonic(), False, None
    try:
        while time.monotonic() - bat_dau < het_gio:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not mau:
                continue
            p = np.array(mau[-1])
            da_viet = da_viet or p[2] < 1.0
            if da_viet and np.linalg.norm(p - dich) < 1.0:
                dung_tu = dung_tu or time.monotonic()
                if time.monotonic() - dung_tu > 2.0:
                    return np.array(mau), True
            else:
                dung_tu = None
        return np.array(mau).reshape(-1, 3), False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def so_sanh(mau):
    from scipy.spatial import cKDTree
    vien = np.vstack(dh.net_chu(buoc=0.2))
    can = np.vstack(dh.net_chu(buoc=1.0))
    dinh = dh.dinh_goc_nhon(dh.manh_chu())
    thap, sat, cham = mau[mau[:, 2] < 5.0], mau[mau[:, 2] < 3.0], mau[mau[:, 2] < 1.0]
    goc = cKDTree(cham[:, :2]).query(dinh)[0] if len(cham) else np.full(len(dinh), np.inf)
    return {'a': cKDTree(vien).query(thap[:, :2])[0].max() if len(thap) else np.inf,
            'b': cKDTree(sat[:, :2]).query(can)[0].max() if len(sat) else np.inf,
            'c': float(np.mean(np.abs(thap[:, 2]) <= 1.0)) if len(thap) else 0.0,
            'd': float(mau[:, 2].max()),
            'e': float(goc.max()), 'e_tb': float(goc.mean())}


def ve_anh(mau, duong):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(11, 3.6), dpi=150)
    for v in dh.net_chu():
        ax.plot(v[:, 0], v[:, 1], color='0.8', lw=4, zorder=1)
    cao, thap = mau[mau[:, 2] >= 5.0], mau[mau[:, 2] < 5.0]
    ax.plot(cao[:, 0], cao[:, 1], '.', ms=0.4, color='0.55', zorder=2)
    sc = ax.scatter(thap[:, 0], thap[:, 1], c=thap[:, 2], s=0.4, cmap='coolwarm', vmin=-2, vmax=2, zorder=3)
    fig.colorbar(sc, ax=ax, label='z (mm)')
    ax.set_xlim(125, 295)
    ax.set_ylim(-30, 30)
    ax.set_aspect('equal')
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('y (mm)')
    ax.set_title('canhtay_nhom7 viet "TDBAO" tren Gazebo: xam day = vien Arial, mau = /tcp_pose z < 5 mm')
    fig.savefig(duong, bbox_inches='tight')
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description='kiem dong_hoc_nguoc.py tren Gazebo that')
    ap.add_argument('--het-gio', type=float, default=600.0)
    ap.add_argument('--tu-file', metavar='NPY', help='cham lai mau /tcp_pose da luu (mm, n x 3), khong can ROS')
    a = ap.parse_args(argv)
    if a.tu_file:
        mau, xong = np.load(a.tu_file).reshape(-1, 3), True
        print('doc %d mau tu %s' % (len(mau), a.tu_file))
    else:
        mau, xong = ghi(a.het_gio)
        print('ghi %d mau /tcp_pose; %s' % (len(mau), 'tay da viet xong' if xong else 'HET GIO truoc khi viet xong'))
    dau = np.flatnonzero(mau[:, 2] < 1.0) if len(mau) else []
    if len(dau) == 0:
        print('KET QUA: HONG - khong thay but cham mat lan nao')
        return 1
    mau = mau[dau[0]:]
    kq = so_sanh(mau)
    dat = {'xong': xong, 'a': kq['a'] <= 1.5, 'b': kq['b'] <= 1.5, 'c': kq['c'] >= 0.9,
           'd': 13.0 <= kq['d'] <= 18.0, 'e': kq['e'] <= 0.10}
    print('(a) mau gan mat xa vien chu nhat %.3f mm (<= 1.5)  %s' % (kq['a'], 'OK' if dat['a'] else 'FAIL'))
    print('(b) diem vien chu xa mau nhat     %.3f mm (<= 1.5)  %s' % (kq['b'], 'OK' if dat['b'] else 'FAIL'))
    print('(c) ti le |z| <= 1 mm khi viet    %.3f    (>= 0.9)  %s' % (kq['c'], 'OK' if dat['c'] else 'FAIL'))
    print('(d) z lon nhat sau khi bat dau    %.2f mm ([13,18]) %s' % (kq['d'], 'OK' if dat['d'] else 'FAIL'))
    print('(e) dinh goc nhon xa mau nhat     %.3f mm (<= 0.10, TB %.3f)  %s'
          % (kq['e'], kq['e_tb'], 'OK' if dat['e'] else 'FAIL'))
    if not a.tu_file:
        os.makedirs(KIEM_CHUNG, exist_ok=True)
        np.save(os.path.join(KIEM_CHUNG, 'tdbao_tcp.npy'), mau)
        ve_anh(mau, os.path.join(KIEM_CHUNG, 'tdbao_gazebo.png'))
    print('KET QUA: %s' % ('DAT' if all(dat.values()) else 'HONG'))
    return 0 if all(dat.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
```

So với bản cũ: docstring (viền từ phương trình, (e), `--tu-file`); `ghi()` lấy điểm cuối từ `duong_but(manh_chu())[-1]`; `so_sanh` dùng `net_chu(buoc=0.2 / 1.0)` và thêm `e`, `e_tb`; `main(argv=None)` thêm `--tu-file` (không nghe ROS, không ghi đè `kiem_chung/`), in dòng (e), `dat['e']`.

- [ ] **Step 5: Chạy test + quét tên cũ**

Run: **[TESTIK]** với `.`. Expected: `80 passed`.
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && grep -n "lay_mau_vong\|duong_di\|quy_dao_khop\|nhan_diem\|BUOC_VIET\|BUOC_DI\b" *.py
```
Expected: không còn dòng nào.

- [ ] **Step 6: Chấm lại dữ liệu Gazebo cách cũ bằng tiêu chí mới (không cần ROS)**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH python3 kiem_gazebo_tdbao.py \
  --tu-file kiem_chung/tdbao_tcp.npy 2>&1 | grep -v Axes3D; echo "EXIT ${PIPESTATUS[0]}"
```
Expected (đo 06/10/2026): `doc 53331 mau`, (a) 0.248 OK, (b) 0.369 OK, (c) 0.912 OK, (d) 15.00 OK, **`(e) dinh goc nhon xa mau nhat     0.369 mm (<= 0.10, TB 0.155)  FAIL`**, `KET QUA: HONG`, `EXIT 1`. md5 của `kiem_chung/tdbao_tcp.npy` và `tdbao_gazebo.png` không đổi (lệnh `--tu-file` không ghi gì).

- [ ] **Step 7: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py canhtay_nhom7/dong_hoc_nguoc/kiem_gazebo_tdbao.py \
  canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py canhtay_nhom7/dong_hoc_nguoc/test_kiem_gazebo_tdbao.py
git commit -m "dong_hoc_nguoc: bo cach bam 1 mm; kiem_gazebo_tdbao cham theo phuong trinh + (e) goc nhon"
```

---

### Task 5: Gazebo thật (headless, domain riêng) + README + kiểm lại toàn bộ

**Files:**
- Sao lưu (Step 0) trong `canhtay_nhom7/dong_hoc_nguoc/kiem_chung/`: `tdbao_tcp.npy`, `tdbao_gazebo.png`, `kiem.log`, `xem_sai_so.log`, `xem_sai_so_gazebo.png`, `xem_sai_so_bam.png`, `xem_sai_so_bam.txt` → cùng tên thêm `_cach_cu` trước đuôi (vd `tdbao_tcp_cach_cu.npy`).
- Create/ghi mới: `kiem_chung/kiem.log`, `tdbao_tcp.npy`, `tdbao_gazebo.png`, `xem_sai_so.log`, `xem_sai_so_gazebo.png`, `xem_sai_so_bam.png`, `xem_sai_so_bam.txt`, `kiem_cach_cu_cham_lai.log`.
- Modify: `canhtay_nhom7/dong_hoc_nguoc/README.md`.
- Scratch (không commit): `$S/bam_cong.py`.

- [ ] **Step 0: Sao lưu bằng chứng cách cũ + chấm lại**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc/kiem_chung && for f in tdbao_tcp.npy tdbao_gazebo.png kiem.log \
  xem_sai_so.log xem_sai_so_gazebo.png xem_sai_so_bam.png xem_sai_so_bam.txt; do cp -n "$f" "${f%.*}_cach_cu.${f##*.}"; done; ls
cd .. && env -u PYTHONPATH python3 kiem_gazebo_tdbao.py --tu-file kiem_chung/tdbao_tcp_cach_cu.npy > kiem_chung/kiem_cach_cu_cham_lai.log 2>&1; \
  echo "EXIT $?" >> kiem_chung/kiem_cach_cu_cham_lai.log; grep -v Axes3D kiem_chung/kiem_cach_cu_cham_lai.log
```
Expected: 7 file `*_cach_cu.*`; log chấm lại giống Task 4 Step 6 (`(e) ... 0.369 mm ... FAIL`, `EXIT 1`).

- [ ] **Step 1: Chọn domain trống + bật Gazebo headless**

```bash
S=<scratchpad cua phien thuc thi>
for D in 81 82 83 84 85 86 87 88 89; do
  ban=0
  for p in $(pgrep -f "ros2|gz sim|python3"); do
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$D" && ban=1
  done
  [ $ban = 0 ] && break
  D=""
done; echo "DOMAIN ${D:-KHONG CO - DUNG}"; uptime
cd /home/ncd/learnspaces/robot && env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
  -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=$D GZ_PARTITION=kiem_net_cong \
  setsid bash -c "echo \$\$ > $S/gz.pgid; source /opt/ros/jazzy/setup.bash && \
  source canhtay_nhom7/ros2/install/setup.bash && exec ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true ve_2d:=false" \
  > $S/gz.log 2>&1 < /dev/null &
```
Không có domain trống thì **DỪNG**, báo user. Chờ có người nghe lệnh + `/tcp_pose`, rồi đo RTF (chờ bằng `until`, không `sleep` trơn):
```bash
env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE \
  ROS_DOMAIN_ID=$D GZ_PARTITION=kiem_net_cong bash -c "source /opt/ros/jazzy/setup.bash && \
  timeout 180 bash -c 'until ros2 topic info /arm_controller/joint_trajectory 2>/dev/null | grep -q \"Subscription count: [1-9]\"; do sleep 2; done' && \
  timeout 60 ros2 topic echo --once /tcp_pose > /dev/null && \
  timeout 30 gz topic -e -t /world/ban_ve/stats -n 20 | awk '/real_time_factor/ {s+=\$2; n++} END {printf \"RTF %.2f\n\", (n ? s/n : 0)}'"
```
Expected: `RTF x.xx`. RTF < 0.5: tắt PGID (Step 4), **DỪNG**, báo user cùng `uptime`.

- [ ] **Step 2: Lần 1 — `kiem_gazebo_tdbao.py` + đúng lệnh user sẽ chạy (`--ve --luu-anh`)**

Chạy nền (`run_in_background`), chờ bằng `timeout 900 bash -c "until grep -q '^EXIT' kiem_chung/xem_sai_so.log && grep -q '^EXIT' kiem_chung/kiem.log; do sleep 5; done"`:
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=$D bash -c \
  "source /opt/ros/jazzy/setup.bash || exit 9; rm -f kiem_chung/kiem.log kiem_chung/xem_sai_so.log; \
   (timeout 900 python3 kiem_gazebo_tdbao.py > kiem_chung/kiem.log 2>&1; echo \"EXIT \$?\" >> kiem_chung/kiem.log) & \
   sleep 3; timeout 900 python3 dong_hoc_nguoc.py --ve --luu-anh kiem_chung/xem_sai_so_gazebo.png > kiem_chung/xem_sai_so.log 2>&1; \
   echo \"EXIT \$?\" >> kiem_chung/xem_sai_so.log; wait"
```
Expected:
- `kiem_chung/kiem.log`: (a) ≤ 1.5 OK, (b) ≤ 1.5 OK, (c) ≥ 0.9 OK, (d) [13, 18] OK, **(e) ≤ 0.10 mm OK** (cách cũ 0.369), `KET QUA: DAT`, `EXIT 0`.
- `kiem_chung/xem_sai_so.log`: 125 dòng mảnh `#  …`, số dòng bảng nút = số nút (404), dòng `NUT: 125 manh -> 404 nut ...`, `DA GUI 404 diem (kem van toc)`, dòng trạng thái `ĐÃ VIẾT XONG · … (lúc z < 5 mm: lớn nhất … mm)` với số **< 1.0 mm**, `EXIT 0`.

(e) hoặc (c) FAIL, hoặc tay không viết (log `kiem` HET GIO): dùng superpowers:systematic-debugging — đọc số trước (log `$S/gz.log` có dòng controller từ chối lệnh không? `ros2 topic echo /arm_controller/_lenh_da_loc --once --field points[0].velocities` có 6 số không?), sửa đúng gốc; **không nới ngưỡng**.

Xem ảnh `kiem_chung/xem_sai_so_gazebo.png` (Read): "TDBAO" đọc xuôi; đường xanh từ phương trình + chấm nút; đỏ chồng khít; nét đứt khi nhấc bút; xám chấm từ tư thế spawn. Xem `kiem_chung/tdbao_gazebo.png`.

- [ ] **Step 3: Lần 2 — bấm thật vào 1 khúc cong của chữ O (tay bắt đầu từ cuối lần 1)**

Tạo `$S/bam_cong.py`:
```python
"""Lan 2 tren Gazebo: gui lai quy dao (tay dang o cuoi lan 1 -> co doan 'di tu tu the cu'), cho viet xong, phong to
quanh giua doan CONG thu 4 cua vong 9 (chu O ngoai), bam vao mau DO gan diem giua doan nhat, luu anh + chu thong tin."""
import sys

import matplotlib
matplotlib.use('Agg')
import numpy as np

import dong_hoc_nguoc as dh
import xem_sai_so as xs

qd = dh.lap_quy_dao()
x = xs.XemSaiSo(qd, ros=True)
try:
    assert dh.gui(dh.tao_lenh(qd.Q, qd.t, qd.Qd)), 'khong gui duoc'
    print('viet xong' if x.chay(luu_anh=sys.argv[1] + '.toan.png') == 0 else 'HET GIO', flush=True)
    d = x.ghi.lay()
    print('mau truoc (di tu tu the cu) = %d, theo = %d' % (len(d['truoc']), len(d['theo'])), flush=True)
    j = [j for j, k in enumerate(qd.doan_manh) if len(qd.manh[k].C) == 3 and qd.manh[k].vong == 9][3]
    m, (s0, s1) = qd.manh[qd.doan_manh[j]], qd.doan_s[j]
    c = m.diem((s0 + s1) / 2.0)[0]
    x.ax.set_xlim(c[0] - 4.0, c[0] + 4.0)
    x.ax.set_ylim(c[1] - 3.0, c[1] + 3.0)
    x.fig.canvas.draw()
    g = d['theo'][np.argmin(np.linalg.norm(d['theo'] - c, axis=1))]
    chu = x.chon(*x.ax.transData.transform([g[:2]])[0])
    open(sys.argv[2], 'w').write(chu + '\n')
    x.fig.savefig(sys.argv[1], dpi=150)
finally:
    x.dong()
```
Chạy nền, timeout ~15 phút (`PYTHONPATH=$PWD` vì script nằm ở scratchpad):
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=$D bash -c \
  "source /opt/ros/jazzy/setup.bash || exit 9; export PYTHONPATH=\$PWD:\$PYTHONPATH; \
   timeout 900 python3 $S/bam_cong.py kiem_chung/xem_sai_so_bam.png kiem_chung/xem_sai_so_bam.txt" \
  > $S/bam_cong.log 2>&1; echo "EXIT $?" >> $S/bam_cong.log
```
Expected: `viet xong`; `mau truoc (di tu tu the cu) = … > 0`; `EXIT 0`; `xem_sai_so_bam.txt` có `Đoạn #`, `vòng 9`, `viết`, `q_A = [`, `ω_A = [`, `Mảnh #`, `cong bậc 2`, `C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂`, `P₂ = (`, `Gazebo (mẫu bấm) = (`, `(s = 0.`, `sai số = 0.`. Xem ảnh `xem_sai_so_bam.png`: vệt xanh mờ A → B cong theo chữ O, dấu × ở mẫu đỏ, ô chữ = nội dung `.txt`, không chữ nào đè nhau. Xoá `kiem_chung/xem_sai_so_bam.png.toan.png`.

- [ ] **Step 4: Tắt Gazebo thử + daemon**

```bash
kill -INT -- -$(cat $S/gz.pgid); sleep 6; kill -KILL -- -$(cat $S/gz.pgid) 2>/dev/null; sleep 1
pgrep -g $(cat $S/gz.pgid) || echo "SACH"
env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE \
  ROS_DOMAIN_ID=$D GZ_PARTITION=kiem_net_cong bash -c "source /opt/ros/jazzy/setup.bash && ros2 daemon stop"
pgrep -af "ros2 launch|gz sim|ros2-daemon" | cut -c1-120
```
Expected: `SACH`; không còn tiến trình nào mang `GZ_PARTITION=kiem_net_cong`.

- [ ] **Step 5: README.md** (tiếng Việt có dấu, chỉ ghi số đo thật)

- **Mục 1:** 4 bước mới — (1) lấy **phương trình** viền chữ (96 mảnh Bézier: 34 thẳng, 62 cong bậc 2, viết công thức bậc 1 và bậc 2); (2) đường bút 125 mảnh, dừng ở 30 góc nhọn; (3) nút thích nghi (≤ 5 mm, chèn khi lệch > 0.005 mm) + IK + vận tốc khớp, in bảng mảnh + bảng nút; (4) gửi positions + velocities → controller nối spline bậc 3. Bảng file: `test_dong_hoc_nguoc.py` **61**, `test_xem_sai_so.py` **16**, thêm hàng `test_kiem_gazebo_tdbao.py` **3**; `kiem_chung/` liệt kê file mới + 7 file `*_cach_cu.*` + `kiem_cach_cu_cham_lai.log`.
- **Mục 2:** thay 6 dòng bảng cũ bằng 3 dòng đầu bảng mảnh + 6 dòng đầu bảng nút **lấy từ `kiem_chung/xem_sai_so.log` mới**; giải thích cột mới (`bac`, `doan`, `dung` `D>D` / `->-`, `P0..P2`; `w1..w4 do/s` = vận tốc khớp gửi kèm, `manh`); khối "Kết quả `--chi-tinh`" in lại từ log mới (2 dòng đầu, `...`, 2 dòng cuối `IK ...` + `NUT ...`); lệnh test ghi **80 test**.
- **Mục 3:** câu "bước khớp lớn nhất khoảng 0.015 rad" → "giữa 2 nút (cách ≤ 5 mm) góc khớp đổi tối đa 0.033 rad (đo 06/10/2026), không nhảy nghiệm"; thêm 1 câu: vận tốc khớp tại mỗi nút lấy bằng đạo hàm số của chính nghiệm IK (mục 9).
- **Mục 4 (hằng):** thêm hàng `GOC_GAY_DO 10.0`, `BUOC_NUT_MM 5.0`, `DUNG_SAI_MM 0.005`.
- **Mục 6:** thêm tiêu chí (e); thêm cột **"Lần 3: phương trình + vận tốc (bản hiện tại)"** với số từ `kiem_chung/kiem.log` mới (RTF, số nút / thời gian, số mẫu, (a)–(e), kết luận); thêm hàng (e) cho lần 2 = **0.369 mm FAIL** (chấm lại, `kiem_cach_cu_cham_lai.log`); lệnh kiểm tay thêm `--tu-file`.
- **Mục 8:** đường xanh vẽ từ phương trình + chấm nút; bấm hiện thêm ω và phương trình mảnh, `s`; bảng kết quả Gazebo thay bằng số lần 1 / lần 2 mới; chép `xem_sai_so_bam.txt` mới; nhúng 2 ảnh mới; ghi ảnh cách cũ còn ở `*_cach_cu.png`.
- **Mục 9 mới "Đi theo phương trình đường cong (cách 1, 06/10/2026)":** vì sao (cách cũ cắt góc 0.363 mm, controller nối thẳng trong không gian khớp); phương trình Bézier; chọn nút thích nghi + bảng số đo cách đều 1/2/3/5/8 mm (0.0037/0.0147/0.034/0.113/0.211 mm) so với thích nghi (404 nút, 0.0049 mm); vận tốc khớp = đạo hàm số của nghiệm IK (`van_toc_khop`), 0 ở góc nhọn và đầu/cuối; controller Jazzy nối spline bậc 3 khi có velocities, điểm cuối phải v = 0; bảng so sánh Gazebo cách cũ / cách mới: (e) TB và lớn nhất, (a), (c), số nút, thời gian.

- [ ] **Step 6: Chạy lại toàn bộ (bằng chứng cuối)**

- **[TESTIK]** với `.`: `80 passed`.
- `git -C /home/ncd/learnspaces/robot status --short canhtay_nhom7/ | grep -v dong_hoc_nguoc`: giống trước khi bắt đầu.
- `pgrep -af "ros2 launch|gz sim"`: không còn phiên thử.

- [ ] **Step 7: Bàn giao (không tự làm)**

- User tự chạy trên phiên domain 2 có màn hình: `python3 dong_hoc_nguoc.py --ve`, bấm thử vào khúc cong chữ O / B / D và vào 1 đỉnh góc chữ T.
- Hỏi user có commit không (gộp cả `dong_hoc_nguoc/` chưa commit của 2 plan trước); plan cần `git add -f`.

---

## Verification (tóm tắt end-to-end)

1. **Unit (80 test):** 61 `test_dong_hoc_nguoc` (Bézier + đạo hàm + độ dài cung, 96 mảnh font, `net_chu` giữ đỉnh góc, 30 góc nhọn, 125 mảnh đường bút, spline Hermite đúng controller, nút trên phương trình + dung sai kiểm độc lập, đỉnh góc v = 0, `J·q̇ = v·tiếp tuyến`, ngoài tầm báo lỗi, lệnh 6 velocities + điểm cuối 0, bảng mảnh / bảng nút, `main` cả 3 chế độ) + 16 `test_xem_sai_so` (12 cũ trên `QuyDao` + đường xanh từ phương trình, bấm khúc cong ra phương trình + s, sai số tới đường cong, bố cục không đè) + 3 `test_kiem_gazebo_tdbao` (mẫu đúng viền, bắt được cắt góc, `--tu-file` không ROS / không ghi đè).
2. **Dữ liệu cũ chấm lại:** (e) = 0.369 mm FAIL — chứng minh tiêu chí mới bắt được lỗi cách cũ.
3. **Gazebo thật** (headless, domain riêng, RTF ≥ 0.5): `kiem_gazebo_tdbao` ĐẠT cả (a)–(e) với (e) ≤ 0.10 mm; `--ve --luu-anh` viết xong, sai số lúc z < 5 mm < 1 mm; bấm thật vào khúc cong chữ O ra đủ phương trình + ω + sai số.
4. **User tự kiểm:** `--ve` trên domain 2 có màn hình.
