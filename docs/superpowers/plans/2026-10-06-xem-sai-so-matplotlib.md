# Cửa sổ matplotlib so sánh đường mong muốn (IK) với đường Gazebo, bấm nét xem toạ độ + góc khớp (canhtay_nhom7) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> **Repo này:** user chỉ cho **1 subagent / plan** (memory `mot-subagent-cho-moi-plan`), chạy tuần tự Task 1→5. Subagent trả báo cáo bằng text (harness chặn subagent ghi file báo cáo). Sau đó controller tự chạy lại test và xem ảnh độc lập.
> **Bước đầu tiên khi thực thi:** chép file này sang `docs/superpowers/plans/2026-10-06-xem-sai-so-matplotlib.md` (khi commit phải `git add -f`).

**Goal:** `python3 dong_hoc_nguoc.py --ve` làm 4 việc:
1. Tính IK cho cả đường bút.
2. In ra terminal **từng điểm**: toạ độ mong muốn và góc khớp tính ra.
3. Gửi quỹ đạo vào Gazebo.
4. Mở cửa sổ matplotlib, vẽ **trực tiếp** 2 màu: XANH là toạ độ mong muốn đưa vào IK, ĐỎ là toạ độ thực tế `/tcp_pose` của Gazebo.

Bấm chuột vào một nét thì cửa sổ hiện:
- toạ độ chỗ bấm;
- đoạn A → B của quỹ đạo, góc khớp IK tại A và B, và góc xoay A → B;
- nếu bấm vào nét đỏ: thêm sai số tới đường mong muốn.

**Architecture:**
- Thêm 2 hàm vào `dong_hoc_nguoc.py`: `nhan_diem` (vòng, pha của từng điểm) và `in_bang` (in bảng ra terminal).
- Thêm cờ `--ve` và `--luu-anh` vào `main`.
- File mới `xem_sai_so.py` gồm 3 phần:
  - PHẦN 1: hình học numpy thuần — chiếu điểm lên đoạn thẳng, tìm đoạn gần nhất, tính sai số, tách nét.
  - PHẦN 2: ghi mẫu Gazebo. `GhiMau` lọc mẫu và chia giai đoạn. `GhiTcp` nghe `/tcp_pose` bằng rclpy ở luồng nền.
  - PHẦN 3: `XemSaiSo` — cửa sổ matplotlib. Hẹn giờ 250 ms cập nhật đường đỏ; bấm chuột thì chọn nét; có ô tick ẩn/hiện từng màu.
- Không đụng gói ROS, trang web `ve_2d`, hay `kiem_gazebo_tdbao.py`.

**Tech Stack:** Python 3.12, numpy, scipy (đã dùng sẵn), matplotlib 3.10 (backend QtAgg khi có màn hình, Agg cho test và `--luu-anh`), ROS 2 Jazzy rclpy (`geometry_msgs/PointStamped`, `trajectory_msgs/JointTrajectory`), pytest, Gazebo Harmonic headless để kiểm.

**Spec:** Yêu cầu của user ngày 06/10/2026 trong phiên này, cộng 3 câu trả lời đã chốt bên dưới. Không có file spec riêng.

---

## Context

- `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (chưa commit, xong 06/10, Gazebo ĐẠT) làm các bước sau:
  - lấy viền chữ "TDBAO" (Arial) và tạo đường bút `P`: 1163 điểm, đơn vị mm, kèm thời điểm `t`;
  - tính IK từng điểm, ra `Q` (1163 × 4, rad);
  - gửi một `JointTrajectory` rồi thoát.

  Hiện file chỉ in 3 dòng tóm tắt. User muốn **thấy từng toạ độ sẽ đi tới và góc khớp tính ra** ngay trong terminal.
- Trang web `ve_2d` (cổng 8002) chỉ vẽ đường thực tế, không có đường mong muốn, nên không nhìn ra sai số. User muốn:
  - một cửa sổ matplotlib **chỉ cho mình user**, không cần lượt hay xoá cho nhiều người;
  - đặt 2 màu cạnh nhau: mong muốn và thực tế;
  - bấm vào nét A → B thì thấy toạ độ và góc khớp dùng để đi từ A tới B.
- Sẵn có để dùng lại:
  - từ `dong_hoc_nguoc.py`: `net_chu()`, `duong_di()`, `quy_dao_khop()`, `tao_lenh()`, `gui()`. Hàm `gui()` tự `rclpy.init` chỉ khi rclpy chưa init, nên dùng chung được với node của cửa sổ;
  - các hằng `Z_VIET = 0`, `Z_NHAC = 15`;
  - từ `kiem_gazebo_tdbao.py`: cách nghe `/tcp_pose` (lọc `frame_id == 'base_link'`, m → mm) và ngưỡng z < 5 mm cho "lúc chạm mặt".
- Bảng sai số đo lần trước, để so: mẫu gần mặt cách viền Arial tối đa 0.259 mm; lúc viết |z| ≤ 0.17 mm.

## Đã chốt với user (06/10/2026)

- **Một lệnh:** `python3 dong_hoc_nguoc.py --ve` tính IK, in bảng, gửi quỹ đạo, mở cửa sổ. Thêm `--chi-tinh --ve`: chỉ xem đường mong muốn và góc khớp, không cần Gazebo.
- **Vẽ trực tiếp:**
  - Đường xanh có sẵn từ đầu. Đường đỏ hiện dần, cập nhật 4 lần/giây.
  - Bấm chuột được cả lúc tay đang viết. Viết xong cửa sổ vẫn mở để soi.
- **Bấm vào nét** hiện:
  - toạ độ;
  - đoạn A → B gần nhất, kèm A, B (mm), `q_A`, `q_B` và `Δq` (độ, khớp 1..4);
  - nếu bấm nét đỏ: điểm gần nhất trên đường xanh và sai số (mm, kèm dx, dy, dz).

  Không đọc `/joint_states`.
- **Terminal:** in **mọi điểm**, mỗi điểm một dòng gồm `i, vong, pha, t, x, y, z, q1..q4 (độ)`. Giữa 2 vòng có một dòng trống.
- Code chú thích rõ từng phần (khối `BUOC n` / `PHAN n`), để dễ theo dõi.

## Ngoài phạm vi: nét cong theo phương trình (user chốt 06/10, làm ở plan RIÊNG sau)

User hỏi: các nét cong có thể đi theo phương trình đường cong, thay vì băm nhỏ thành đoạn thẳng, được không. Đã chốt để **plan sau** làm. Plan này **không** đổi cách tạo đường bút hay cách gửi lệnh. Số đo đã có (06/10/2026), giữ lại cho plan sau:

- Viền Arial "TDBAO" (matplotlib `TextPath.iter_bezier`) gồm 10 MOVETO, **34 LINETO (đoạn thẳng)**, **62 CURVE3 (Bézier bậc 2: B(s) = (1−s)²P₀ + 2s(1−s)P₁ + s²P₂)**, 10 CLOSE. Bán kính cong nhỏ nhất 3.47 mm, trung vị 8.6 mm.
- `lay_mau_vong` lấy mẫu đều 1 mm dọc viền (đã đa giác hoá ở 0.2 mm), nên lệch so với đường viền thật:
  - **lớn nhất 0.36 mm, ở góc nhọn**, do điểm 1 mm không rơi đúng đỉnh góc nên cắt góc;
  - **trung bình 0.006 mm**;
  - trên đường cong khoảng ≤ 0.04 mm.
- **Controller:** `joint_trajectory_controller` (Jazzy, `trajectory.hpp`) **nội suy tuyến tính trong không gian khớp** khi điểm chỉ có `positions`. Nếu có thêm `velocities` thì dùng **spline bậc 3**. Mặc định `allow_nonzero_velocity_at_trajectory_end = false`, nên điểm cuối phải có vận tốc 0.
- **`cong_lenh.py` (nhom7):** `deepcopy` lệnh và chỉ kẹp `positions`, nên `velocities` đi qua nguyên vẹn.
- **Hướng làm:** lấy điểm trên đúng phương trình từng mảnh, giữ đỉnh góc. Gửi kèm vận tốc q̇ = J⁺·ṗ từ đạo hàm B′(s), cộng thành phần không gian null lấy từ chuỗi nghiệm IK. Đặt v = 0 tại góc và ở điểm cuối. Cửa sổ `xem_sai_so` vẽ đường cong thật, và khi bấm hiện phương trình mảnh (P₀, P₁, P₂, s).

## Global Constraints

- **Chỉ sửa trong `canhtay_nhom7/dong_hoc_nguoc/`** (cộng bản chép plan). Không đụng `canhtay_nhom7/ros2/`, trang `ve_2d`, `canhtay_kit_v2/`, `kiem_gazebo_tdbao.py`.
- `python3 dong_hoc_nguoc.py` không có `--ve` giữ nguyên hành vi gửi (chỉ thêm phần in bảng). 43 test cũ vẫn pass.
- Không thêm thư viện mới. Chỉ dùng numpy, scipy, matplotlib, rclpy (đều đã có).
- **Màu:** XANH `#1f6fd1` là mong muốn (đưa vào IK); ĐỎ `#d62728` là Gazebo. Nét liền là bút chạm mặt; nét đứt là nhấc bút.
  - Đường xanh "chạm mặt" là điểm có z = `Z_VIET`.
  - Đường đỏ "chạm mặt" là mẫu có z < 5 mm.
- **Chữ:**
  - Comment và docstring **không dấu**, theo kiểu file sẵn có.
  - Chữ trên cửa sổ matplotlib và README: tiếng Việt **có dấu**.
  - Bảng terminal của `dong_hoc_nguoc.py` không dấu, như các dòng in cũ.
  - Thông tin khi bấm chuột in ra terminal y hệt chữ trên cửa sổ.
- **Đoạn j** là đoạn thẳng `P[j] → P[j+1]` = "nét A → B" (A = `P[j]`, B = `P[j+1]`). Góc khớp tại A, B là `Q[j]`, `Q[j+1]`. Nhãn vòng/pha của đoạn j là nhãn của điểm `j+1` (`nhan_diem` gán nhãn theo **đoạn đi vào** điểm đó).
- **Hằng số:** `NHAC_Z_MM = 5.0`, `BUOC_MAU_MM = 0.05`, `BAT_DAU_MM = 2.0`, `XONG_MM = 1.0`, `XONG_S = 2.0`, `CHAM_PX = 8.0`, hẹn giờ 250 ms.
- **Lệnh ROS:**
  - Luôn bỏ 3 biến `RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE`.
  - Chạy pytest dưới `env -u AMENT_PREFIX_PATH -u PYTHONPATH ... ROS_DOMAIN_ID=97 MPLBACKEND=Agg`.
- **Gazebo thử:**
  - **Không đụng** phiên của user (domain 1, 2) và domain đang có phiên Claude khác dùng: kiểm `ROS_DOMAIN_ID` trong `/proc/<pid>/environ` của mọi tiến trình `ros2|gz sim|python3`.
  - Domain mặc định 81, bận thì lấy domain trống đầu tiên trong 82–89. Partition `kiem_xem_sai_so`.
  - Chạy `headless:=true ve_2d:=false`, và chỉ kill đúng PGID mình ghi.
  - RTF < 0.5 thì **DỪNG**, báo user, không kết luận.
- Chỉ commit khi user đồng ý.

## Review Focus

1. **Lúc bắt đầu, tay đang ở tư thế khác:** đoạn tay đi từ tư thế cũ tới điểm đầu không được tính vào sai số, **kể cả vài mm cuối ngay trước P[0]**. Đoạn này không nằm trên đường mong muốn, nên nếu lọt vào thì "sai số lớn nhất" sẽ thành khoảng 2 mm dù tay bám rất sát. Vì vậy chỉ bắt đầu tính khi tay đã qua điểm gần P[0] nhất. Đoạn này vẽ xám chấm. Ghim bằng `test_ghi_mau_truoc_theo_loc_va_xong` (Task 2), và lần chạy Gazebo thứ 2 bắt đầu từ cuối lần 1 (Task 5).
2. **Đỏ và xanh chồng khít ở mức zoom thường (sai số dưới 0.3 mm):** bấm vào chỗ chồng vẫn ra đủ thông tin. Ưu tiên mẫu đỏ, kèm luôn đoạn A → B xanh gần nhất. Tắt được từng màu, và nét bị ẩn thì không bấm trúng. Ghim bằng `test_bam_mau_gazebo_hien_sai_so_va_doan_gan_nhat`, `test_an_mau_thi_khong_bam_trung` (Task 3).
3. **Đoạn hạ/nhấc bút thẳng đứng suy biến trên mặt 2D** (A = B theo xy): không chia cho 0, vẫn chọn đúng đoạn. Ghim bằng `test_chieu_doan_va_doan_suy_bien`, `test_doan_gan_nhat_3d_tach_ha_but_khoi_net_viet` (Task 2).
4. **`/tcp_pose` khoảng 1000 Hz suốt 80–140 s:** RAM/CPU không phình. Bỏ mẫu cách mẫu trước dưới 0.05 mm, và sai số chỉ tính cho mẫu mới. Ghim bằng `test_ghi_mau_truoc_theo_loc_va_xong` (Task 2), `test_cap_nhat_chi_tinh_sai_so_cho_mau_moi` (Task 3).
5. **`--ve` mà Gazebo chưa chạy hoặc sai domain:** in `KHONG GUI DUOC`, thoát 1, đóng ROS/cửa sổ, không treo. Ghim bằng `test_main_ve_khong_ai_nghe_thi_thoat_1_va_dong` (Task 4).

---

## File Structure

```
canhtay_nhom7/dong_hoc_nguoc/
  dong_hoc_nguoc.py        SUA  docstring + khoi BUOC 1..5; nhan_diem(), in_bang(); main: in bang, --ve, --luu-anh
  xem_sai_so.py            TAO  PHAN 1 hinh hoc, PHAN 2 GhiMau/GhiTcp, PHAN 3 XemSaiSo + chay()
  test_dong_hoc_nguoc.py   SUA  +7 test (nhan_diem, in_bang, main)          43 -> 50
  test_xem_sai_so.py       TAO  12 test (hinh hoc, ghi mau, DDS that, cua so Agg)
  README.md                SUA  cach chay --ve, bang terminal, doc cua so, ket qua Gazebo
  kiem_chung/              TAO them xem_sai_so.log, xem_sai_so_gazebo.png, xem_sai_so_bam.png, xem_sai_so_bam.txt
```

Lệnh test dùng chung, gọi là **[TESTIK]**. `<DICH>` là một file test, hoặc `.` để chạy cả thư mục:

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg \
  bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest <DICH> -q -p no:cacheprovider 2>&1 | tail -15"
```

---

### Task 1: `dong_hoc_nguoc.py` — khối chú thích, `nhan_diem`, `in_bang`, in bảng trong `main`

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py`:
  - docstring dòng 1–19;
  - chèn các khối `BUOC n`;
  - hàm mới đặt sau `quy_dao_khop` (dòng 201–208);
  - `main` (dòng 253–279).
- Test: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py` (thêm cuối file)

**Interfaces:**
- Produces:
  - hằng `PHA_DI, PHA_HA, PHA_VIET, PHA_NHAC = 'di', 'ha', 'viet', 'nhac'`;
  - `nhan_diem(P) -> (vong: np.ndarray[int] (N,), pha: list[str] (N,))`;
  - `in_bang(P, t, Q, ra=None)` (ghi ra `ra` hoặc stdout).
- `main` in bảng sau khi tính IK, trước dòng tóm tắt `IK (bang DH): ...`.

- [ ] **Step 0: Ghi mốc test**

Run: **[TESTIK]** với `<DICH>` = `test_dong_hoc_nguoc.py`. Expected: `43 passed`. Ghi lại dòng cuối.

- [ ] **Step 1: Viết test fail** — thêm vào cuối `test_dong_hoc_nguoc.py`:

```python
# ---- 06/10/2026: nhan tung diem + in bang ra terminal ----
def test_nhan_diem_vong_va_pha(quy_dao):
    P, _, _ = quy_dao
    vong, pha = dh.nhan_diem(P)
    assert len(vong) == len(pha) == len(P) and pha[0] == dh.PHA_DI and vong[0] == 1
    assert vong.max() == len(dh.net_chu()) == 10 and np.all(np.diff(vong) >= 0)
    for j in range(1, len(P)):
        if pha[j] == dh.PHA_VIET:                               # doan viet: ca 2 dau tren mat
            assert P[j - 1][2] == dh.Z_VIET == P[j][2]
    so_lan_ha = sum(1 for j in range(1, len(P)) if pha[j] == dh.PHA_HA and pha[j - 1] != dh.PHA_HA)
    so_lan_nhac = sum(1 for j in range(1, len(P)) if pha[j] == dh.PHA_NHAC and pha[j - 1] != dh.PHA_NHAC)
    assert so_lan_ha == so_lan_nhac == 10


def test_in_bang_moi_diem_mot_dong(quy_dao):
    import io
    P, t, Q = quy_dao
    ra = io.StringIO()
    dh.in_bang(P, t, Q, ra)
    dong = ra.getvalue().splitlines()
    hang = [d for d in dong if re.match(r'^\s*\d+\s+\d+\s+(di|ha|viet|nhac)\s', d)]
    assert len(hang) == len(P)
    assert dong[0].split()[:3] == ['i', 'vong', 'pha']
    assert sum(1 for d in dong if not d.strip()) == 9            # 1 dong trong giua 2 vong, 10 vong
    so = hang[0].replace('|', ' ').split()
    assert so[:3] == ['0', '1', 'di'] and float(so[3]) == pytest.approx(t[0], abs=1e-3)
    assert np.allclose([float(x) for x in so[4:7]], P[0], atol=0.006)
    assert np.allclose([float(x) for x in so[7:11]], np.degrees(Q[0]), atol=0.006)


def test_main_chi_tinh_in_bang_ra_terminal(quy_dao, monkeypatch, capsys):
    P, _, Q = quy_dao
    monkeypatch.setattr(dh, 'quy_dao_khop', lambda P_: Q)      # IK da tinh trong fixture -> test nhanh
    assert dh.main(['--chi-tinh']) == 0
    ra = capsys.readouterr().out
    assert len(re.findall(r'(?m)^\s*\d+\s+\d+\s+(?:di|ha|viet|nhac)\s', ra)) == len(P)
    assert 'IK (bang DH): lech toi da' in ra
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: **[TESTIK]** với `<DICH>` = `test_dong_hoc_nguoc.py`. Expected: 3 failed (`AttributeError: module 'dong_hoc_nguoc' has no attribute 'nhan_diem'` / `in_bang`; test main không thấy dòng bảng), 43 passed.

- [ ] **Step 3: Sửa `dong_hoc_nguoc.py`**

(a) Thay docstring đầu file (dòng 1–19) bằng:

```python
"""
Dong hoc nguoc canhtay_nhom7 + viet chu "TDBAO" (font Arial) len mat phang z = 0.

Chay (cung ROS_DOMAIN_ID voi canhtay_nhom7 - mac dinh 2):
    unset RMW_IMPLEMENTATION CYCLONEDDS_URI
    source /opt/ros/jazzy/setup.bash          # hoac humble
    export ROS_DOMAIN_ID=2
    python3 dong_hoc_nguoc.py                 # tinh IK -> in bang -> gui 1 quy dao -> thoat (tay tu viet ~1 phut)
    python3 dong_hoc_nguoc.py --ve            # nhu tren + mo cua so matplotlib (xem_sai_so.py): XANH = toa do
                                              #   mong muon dua vao IK, DO = /tcp_pose Gazebo; bam net -> A->B + goc khop
    python3 dong_hoc_nguoc.py --chi-tinh      # chi tinh IK + in bang, khong gui
    python3 dong_hoc_nguoc.py --chi-tinh --ve # chi xem duong mong muon + goc khop (khong can Gazebo)

Cac buoc (moi buoc la 1 khoi "BUOC n" ben duoi):
  1. BANG DH -> dong hoc thuan (FK) + Jacobi.
  2. DONG HOC NGUOC 1 diem: least_squares tren khop 1..4 (khop 5 = khop 6 = 0 nhu quy uoc gui lenh).
  3. Vien chu "TDBAO" font Arial (matplotlib TextPath, lay mau dung tren tung doan Bezier): cao chu hoa
     30 mm, tam khung (210, 0) mm, chu chay theo +x, dau chu huong +y -> nhin tu tren (x phai, y len) doc
     xuoi. Duong but: nhac but (z = 15) toi dau vien -> ha but (z = 0) -> di het vien -> nhac but -> vien sau.
  4. IK cho tung diem duong but, roi IN RA TERMINAL moi diem: toa do mong muon + goc khop tinh ra (in_bang).
  5. Gui CA quy dao trong 1 ban tin JointTrajectory (moi diem co time_from_start) roi thoat; controller tu
     chay het. Ai gui lenh khac giua chung se de len quy dao nay.
Don vi: mm, rad (bang DH ghi do cho de doc). Goc gui di = goc URDF = goc trong bang DH.
"""
```

(b) Chèn các khối chú thích. **Chỉ thêm comment, không đổi logic.**

Ngay trước `def _A_dh(i, q):`:
```python
# ===========================================================================
#  BUOC 1 - DONG HOC THUAN (FK) + JACOBI theo BANG DH
# ===========================================================================
```
Ngay trước `def dong_hoc_nguoc(p, q_dau, q_tham_chieu=Q_THAM_CHIEU):`:
```python
# ===========================================================================
#  BUOC 2 - DONG HOC NGUOC (IK) cho 1 diem
# ===========================================================================
```
Ngay trước `def net_chu(chu=CHU, cao=CAO_CHU_MM, tam=TAM_CHU, font=FONT_ARIAL):`:
```python
# ===========================================================================
#  BUOC 3 - VIEN CHU ARIAL + DUONG BUT (diem mong muon P mm, thoi diem t s)
# ===========================================================================
```
Ngay trước `def quy_dao_khop(P, q_dau=Q_THAM_CHIEU):`:
```python
# ===========================================================================
#  BUOC 4 - IK CHO CA DUONG BUT + IN BANG RA TERMINAL
# ===========================================================================
```
Ngay trước `def tao_lenh(Q, t):`:
```python
# ===========================================================================
#  BUOC 5 - GUI QUY DAO QUA ROS 2
# ===========================================================================
```
Ngay trước `def main(argv=None):`:
```python
# ===========================================================================
#  CHUONG TRINH CHINH
# ===========================================================================
```

(c) Ngay sau hàm `quy_dao_khop` (sau dòng `return Q`, trước khối BUOC 5), thêm:

```python
PHA_DI, PHA_HA, PHA_VIET, PHA_NHAC = 'di', 'ha', 'viet', 'nhac'   # 4 kieu doan duong_di tao ra


def nhan_diem(P):
    """Nhan cua DOAN DI VAO moi diem (doan i-1 -> i; diem 0 = doan tu tu the hien tai toi dau quy dao):
      pha[i]  'di' tren cao giua 2 vong | 'ha' ha but | 'viet' but cham mat | 'nhac' nhac but
      vong[i] so thu tu vong vien chu (1..); doan 'di' sang vong k da tinh la vong k.
    Suy tu z cua P (duong_di chi tao 4 kieu doan nay) -> khong doi gia tri tra ve cua duong_di."""
    P = np.asarray(P, float)
    pha = [PHA_DI]
    for a, b in zip(P[:-1], P[1:]):
        dz = b[2] - a[2]
        if dz < -1e-9:
            pha.append(PHA_HA)
        elif dz > 1e-9:
            pha.append(PHA_NHAC)
        elif abs(b[2] - Z_VIET) <= 1e-9:
            pha.append(PHA_VIET)
        else:
            pha.append(PHA_DI)
    vong = np.ones(len(P), int)
    for i in range(1, len(P)):              # het 1 lan nhac but ma lai sang doan khac = sang vong moi
        vong[i] = vong[i - 1] + (pha[i - 1] == PHA_NHAC and pha[i] != PHA_NHAC)
    return vong, pha


def in_bang(P, t, Q, ra=None):
    """In MOI diem quy dao: chi so, vong, pha, thoi diem, toa do MONG MUON (mm) dua vao IK va goc khop
    1..4 IK tinh ra (do; khop 5 = khop 6 = 0 nen khong in). Giua 2 vong co 1 dong trong cho de doc."""
    ra = ra or sys.stdout
    vong, pha = nhan_diem(P)
    print('%6s %4s %-4s %8s | %8s %8s %8s | %8s %8s %8s %8s'
          % ('i', 'vong', 'pha', 't (s)', 'x mm', 'y mm', 'z mm', 'q1 do', 'q2 do', 'q3 do', 'q4 do'), file=ra)
    for i, (p, ti, q) in enumerate(zip(P, t, np.degrees(Q))):
        if i and vong[i] != vong[i - 1]:
            print(file=ra)
        print('%6d %4d %-4s %8.3f | %8.2f %8.2f %8.2f | %8.2f %8.2f %8.2f %8.2f'
              % (i, vong[i], pha[i], ti, p[0], p[1], p[2], q[0], q[1], q[2], q[3]), file=ra)
```

(d) Trong `main`, ngay sau khối `try: Q = quy_dao_khop(P) ... return 1` và **trước** dòng `lech = max(...)`, thêm:

```python
    in_bang(P, t, Q)                        # BUOC 4: moi diem se di toi + goc khop tinh ra
```

- [ ] **Step 4: Chạy test, xác nhận pass**

Run: **[TESTIK]** với `<DICH>` = `test_dong_hoc_nguoc.py`. Expected: `46 passed`.

- [ ] **Step 5: Xem bảng thật**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH bash -c \
  "source /opt/ros/jazzy/setup.bash && python3 dong_hoc_nguoc.py --chi-tinh" > /tmp/bang.txt; head -4 /tmp/bang.txt; \
  grep -c -E '^\s*[0-9]+\s+[0-9]+\s+(di|ha|viet|nhac)\s' /tmp/bang.txt; tail -3 /tmp/bang.txt
```
(Ở bước thực thi, thay `/tmp/bang.txt` bằng file trong scratchpad của phiên.)

Expected:
- dòng 1 là `chu "TDBAO" Arial ...`, dòng 2 là `khung chu ...`;
- dòng 3 là header `i vong pha t (s) | x mm ...`;
- dòng 4 bắt đầu `     0    1 di      3.000 |`;
- đếm được `1163` dòng bảng;
- dòng cuối là `IK (bang DH): lech toi da 7.1e-07 mm; ...`, giống README.

- [ ] **Step 6: Commit (chỉ khi user đã đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py
git commit -m "dong_hoc_nguoc: in tung diem + goc khop ra terminal, chu thich BUOC 1..5"
```

---

### Task 2: `xem_sai_so.py` PHẦN 1–2 — hình học, `GhiMau`, `GhiTcp` + test

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/xem_sai_so.py`. Task này viết docstring, các hằng, PHẦN 1 và PHẦN 2; Task 3 viết thêm PHẦN 3.
- Create: `canhtay_nhom7/dong_hoc_nguoc/test_xem_sai_so.py`

**Interfaces:**
- Consumes: `dh.nhan_diem`, `dh.PHA_*`, `dh.Z_VIET` (Task 1).
- Produces:
  - **Hằng số:** `XANH`, `DO`, `NHAC_Z_MM`, `BUOC_MAU_MM`, `BAT_DAU_MM`, `XONG_MM`, `XONG_S`, `CHAM_PX`, `CHU_PHA` (dict pha → chữ có dấu), `HUONG_DAN` (str).
  - **Hàm hình học:**
    - `_chieu(X, A, B) -> (d, u, C)`;
    - `doan_gan_nhat(x, P) -> (j: int, u: float, c: np.ndarray, d: float)`;
    - `kc_toi_duong(X, P, khoi=256) -> np.ndarray (n,)`;
    - `tach_cham(X, cham) -> ((x, y), (x, y))`.
  - **`class GhiMau(P)`:**
    - `.them(p_mm, bay_gio_s) -> bool`;
    - `.lay() -> {'truoc': (n,3), 'theo': (m,3), 'hien_tai': (3,) | None, 'xong': bool}`;
    - thuộc tính `.xong`.
  - **`class GhiTcp(ghi)`:** `.node`, `.dong()`.

- [ ] **Step 1: Viết test fail** — tạo `test_xem_sai_so.py`:

```python
"""xem_sai_so.py: hinh hoc doan thang, ghi mau Gazebo (loc, di toi diem dau / theo quy dao, viet xong),
nghe /tcp_pose that qua DDS, cua so matplotlib (2 mau, bam chuot -> doan A->B + goc khop + sai so)."""
import time

import matplotlib
matplotlib.use('Agg')                                  # test khong can man hinh

import numpy as np
import pytest

import dong_hoc_nguoc as dh
import xem_sai_so as xs


def _duong_thu():
    """Quy dao nho dung kieu duong_di: nhac but (0,0,15) -> ha -> viet toi (10,0,0) -> nhac -> di toi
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


# ---- PHAN 1: hinh hoc ----
def test_chieu_doan_va_doan_suy_bien():
    A = np.array([[0.0, 0.0], [5.0, 5.0]])
    B = np.array([[10.0, 0.0], [5.0, 5.0]])            # doan 2 suy bien A = B (ha but thang dung nhin tu tren)
    d, u, C = xs._chieu(np.array([[3.0, 4.0], [12.0, 0.0], [5.0, 6.0]]), A, B)
    assert np.allclose(d[:, 0], [4.0, 2.0, 6.0]) and np.allclose(u[:, 0], [0.3, 1.0, 0.5])
    assert np.allclose(d[:, 1], [np.hypot(2, 1), np.hypot(7, 5), 1.0]) and np.all(np.isfinite(C))
    assert np.allclose(u[:, 1], 0.0)


def test_doan_gan_nhat_3d_tach_ha_but_khoi_net_viet():
    P, _, _ = _duong_thu()
    _, pha = dh.nhan_diem(P)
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
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: **[TESTIK]** với `<DICH>` = `test_xem_sai_so.py`. Expected: lỗi thu thập `ModuleNotFoundError: No module named 'xem_sai_so'`.

- [ ] **Step 3: Viết `xem_sai_so.py` (docstring + hằng + PHẦN 1 + PHẦN 2)**

```python
"""
xem_sai_so.py - cua so matplotlib so sanh 2 duong cua canhtay_nhom7, nhin tu tren xuong (x phai, y len, mm):
  XANH = DUONG MONG MUON: cac diem P[i] (mm) ma dong_hoc_nguoc.py dua vao dong hoc nguoc
  DO   = DUONG THUC TE  : diem cuoi tay tren Gazebo, doc tu topic /tcp_pose
Net lien = but cham mat (viet), net dut = nhac but. Bam chuot trai vao 1 net -> hien toa do, doan A -> B cua
quy dao, goc khop IK tai A, B va goc xoay A -> B; bam vao net DO thi hien them sai so toi duong XANH.

Khong chay file nay truc tiep - goi qua dong_hoc_nguoc.py:
    python3 dong_hoc_nguoc.py --ve                  # tinh IK, in bang, gui quy dao, mo cua so nay
    python3 dong_hoc_nguoc.py --chi-tinh --ve       # chi xem duong mong muon + goc khop (khong Gazebo)
    python3 dong_hoc_nguoc.py --ve --luu-anh a.png  # khong mo cua so: ghi toi khi viet xong roi luu anh

LUONG DU LIEU
    dong_hoc_nguoc.py : P (N x 3 mm) --IK--> Q (N x 4 rad) --JointTrajectory--> arm_controller (Gazebo)
    Gazebo            : /tcp_pose (PointStamped, met, ~1000 Hz) --> GhiTcp (luong ROS nen) --> GhiMau
    Cua so            : hen gio 250 ms --> XemSaiSo.cap_nhat(): doc GhiMau, tinh sai so mau moi, ve lai DO
    Chuot             : XemSaiSo.chon() --> doan gan nhat --> o chu thong tin + in ra terminal

CAC PHAN TRONG FILE
    PHAN 1  hinh hoc thuan (chi numpy): chieu diem len doan thang, doan gan nhat, sai so, tach net lien/dut
    PHAN 2  ghi mau Gazebo: GhiMau (loc mau, "di toi diem dau" / "theo quy dao", viet xong), GhiTcp (ROS)
    PHAN 3  cua so: XemSaiSo (ve, cap nhat, bam chuot, o tick an/hien) va chay()
QUY UOC: doan j la doan thang P[j] -> P[j+1] = "net A -> B" voi A = P[j], B = P[j+1]; goc khop IK tai A, B
la Q[j], Q[j+1] (khop 1..4; khop 5 = khop 6 = 0). Nhan vong/pha cua doan j = nhan cua diem j+1 (nhan_diem).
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
CHU_PHA = {dh.PHA_DI: 'đi trên cao', dh.PHA_HA: 'hạ bút', dh.PHA_VIET: 'viết', dh.PHA_NHAC: 'nhấc bút'}
HUONG_DAN = ('Bấm chuột trái vào một nét (xanh hoặc đỏ) để xem toạ độ, đoạn A → B và góc khớp IK.\n'
             'Thanh công cụ: kính lúp = phóng to vùng chọn, mũi tên 4 chiều = kéo, ngôi nhà = về khung đầu.\n'
             'Ô tick bên trái: ẩn/hiện từng màu (nét đang ẩn thì không bấm trúng).')


# ===========================================================================
#  PHAN 1 - HINH HOC THUAN (chi numpy, khong ROS / matplotlib -> test de)
# ===========================================================================
def _chieu(X, A, B):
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
        threading.Thread(target=self._ex.spin, daemon=True).start()

    def _nhan(self, m):
        if m.header.frame_id == 'base_link':
            self.ghi.them((m.point.x * 1000.0, m.point.y * 1000.0, m.point.z * 1000.0), time.monotonic())

    def dong(self):
        import rclpy
        self._ex.shutdown()
        self.node.destroy_node()
        if self._tu_init:
            rclpy.try_shutdown()
```

- [ ] **Step 4: Chạy test, xác nhận pass**

Run: **[TESTIK]** với `<DICH>` = `test_xem_sai_so.py`. Expected: `5 passed`.

- [ ] **Step 5: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/xem_sai_so.py canhtay_nhom7/dong_hoc_nguoc/test_xem_sai_so.py
git commit -m "xem_sai_so: hinh hoc doan thang + ghi mau /tcp_pose (loc, theo quy dao, viet xong)"
```

---

### Task 3: `xem_sai_so.py` PHẦN 3 — cửa sổ `XemSaiSo`, bấm chuột, ô tick, `chay()` + test

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/xem_sai_so.py` (thêm PHẦN 3 vào cuối file)
- Test: `canhtay_nhom7/dong_hoc_nguoc/test_xem_sai_so.py` (thêm cuối file)

**Interfaces:**
- Consumes: PHẦN 1–2 (Task 2); `dh.nhan_diem`, `dh.Z_VIET` (Task 1).
- Produces:
  - **Hàm module:**
    - `_goc(q, dau=False) -> str`;
    - `chu_trang_thai(d, sai_so, co_ros) -> str`;
    - `chay(P, t, Q, ros=True, luu_anh=None) -> int`.
  - **`class XemSaiSo(P, t, Q, ros=True)`:**
    - thuộc tính: `.fig`, `.ax`, `.ghi` (GhiMau), `.tcp` (GhiTcp | None), `.co_ros`, `.sai_so`, `.nut` (CheckButtons), `.o_chu` (Text), `.chu_tt` (Text);
    - các đường: `.l_m_viet`, `.l_m_nhac`, `.l_g_viet`, `.l_g_nhac`, `.l_g_truoc`, `.l_hien_tai`, `.l_ab`, `.l_bam`, `.l_loi`;
    - phương thức: `.cap_nhat()`, `.chon(px, py) -> str`, `.chay(luu_anh=None, het_gio=600.0) -> int`, `.dong()`.

- [ ] **Step 1: Viết test fail** — thêm vào cuối `test_xem_sai_so.py`:

```python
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
    P, t, Q = _duong_thu()
    x = xs.XemSaiSo(P, t, Q, ros=False)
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
    assert 'Điểm bấm trên đường mong muốn = (5.500, 0.000, 0.000) mm' in chu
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
    P, t, Q = _duong_thu()
    f = tmp_path / 'mong_muon.png'
    assert xs.chay(P, t, Q, ros=False, luu_anh=str(f)) == 0
    assert f.stat().st_size > 10000
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: **[TESTIK]** với `<DICH>` = `test_xem_sai_so.py`. Expected: 7 test mới đều failed hoặc error, vì fixture `xem` lỗi (`AttributeError: module 'xem_sai_so' has no attribute 'chu_trang_thai'` / `XemSaiSo` / `chay`). 5 test cũ passed.

- [ ] **Step 3: Thêm PHẦN 3 vào cuối `xem_sai_so.py`**

```python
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
    """Cua so so sanh. P (N x 3 mm) = diem mong muon dua vao IK, t (N, s) = thoi diem, Q (N x 4 rad) =
    goc khop IK cua tung diem - ca 3 lay tu dong_hoc_nguoc.py. ros=True: nghe /tcp_pose NGAY khi tao
    (tao TRUOC khi gui quy dao de khong sot mau dau); ros=False: chi ve duong mong muon."""

    def __init__(self, P, t, Q, ros=True):
        import matplotlib.pyplot as plt
        from matplotlib.widgets import CheckButtons
        self.P, self.t, self.Q = np.asarray(P, float), np.asarray(t, float), np.asarray(Q, float)
        self.vong, self.pha = dh.nhan_diem(self.P)          # nhan cua doan di VAO moi diem
        self.ghi = GhiMau(self.P)
        self.co_ros = bool(ros)
        self.tcp = GhiTcp(self.ghi) if ros else None
        self.sai_so = np.empty(0)                           # sai so (mm) tung mau 'theo', cung thu tu
        self._da_tinh = 0                                   # so mau 'theo' da tinh sai so
        self._hen = None                                    # hen gio cap nhat (chi khi co ROS)

        # ---- bo cuc: tren = mat z = 0 nhin tu tren; duoi trai = o tick; duoi giua = o chu; duoi phai = chu giai ----
        self.fig = plt.figure(figsize=(13, 7.5))
        if getattr(self.fig.canvas, 'manager', None) is not None:
            self.fig.canvas.manager.set_window_title('xem sai so - canhtay_nhom7')
        ax = self.ax = self.fig.add_axes([0.05, 0.36, 0.93, 0.56])
        self.ax_chu = self.fig.add_axes([0.20, 0.01, 0.56, 0.29])
        self.ax_chu.axis('off')
        self.chu_tt = self.fig.text(0.05, 0.325, '', fontsize=9, color='0.2')
        self.o_chu = self.ax_chu.text(0.0, 1.0, HUONG_DAN, va='top', ha='left', family='monospace',
                                      fontsize=9, transform=self.ax_chu.transAxes)

        # ---- duong XANH (mong muon): ve 1 lan; net lien = but cham mat (z = Z_VIET), net dut = nhac but ----
        (xv, yv), (xn, yn) = tach_cham(self.P, np.abs(self.P[:, 2] - dh.Z_VIET) <= 1e-9)
        self.l_m_viet, = ax.plot(xv, yv, color=XANH, lw=2.6, zorder=2, label='Mong muốn (đưa vào IK) – viết')
        self.l_m_nhac, = ax.plot(xn, yn, color=XANH, lw=1.0, ls='--', alpha=0.6, zorder=2,
                                 label='Mong muốn – nhấc bút')
        # ---- duong DO (Gazebo): rong luc dau, cap_nhat() do du lieu vao; mong hon XANH va nam tren ----
        self.l_g_truoc, = ax.plot([], [], color='0.6', lw=0.8, ls=':', zorder=3,
                                  label='Gazebo – đi từ tư thế cũ tới điểm đầu (không tính)')
        self.l_g_viet, = ax.plot([], [], color=DO, lw=1.0, zorder=4, label='Gazebo /tcp_pose – z < 5 mm')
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
        lo, hi = self.P[:, :2].min(axis=0) - 8.0, self.P[:, :2].max(axis=0) + 8.0
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect('equal', adjustable='datalim')
        ax.grid(True, alpha=0.3)
        ax.set_xlabel('x (mm)')
        ax.set_ylabel('y (mm)')
        ax.set_title('canhtay_nhom7 nhìn từ trên xuống — XANH: toạ độ mong muốn đưa vào động học ngược · '
                     'ĐỎ: toạ độ thực tế Gazebo /tcp_pose', fontsize=10)
        self.fig.legend(handles=[self.l_m_viet, self.l_m_nhac, self.l_g_viet, self.l_g_nhac,
                                 self.l_g_truoc, self.l_hien_tai],
                        loc='lower right', bbox_to_anchor=(0.995, 0.01), fontsize=8)
        # ---- o tick an/hien tung mau + bat su kien chuot ----
        self.ax_nut = self.fig.add_axes([0.01, 0.05, 0.17, 0.12])
        self.nut = CheckButtons(self.ax_nut, ['Mong muốn (xanh)', 'Gazebo (đỏ)'], [True, True])
        self.nut.on_clicked(self._bat_tat)
        self.fig.canvas.mpl_connect('button_press_event', self._bam)

    # ---------------- cap nhat duong DO (hen gio 250 ms goi) ----------------
    def cap_nhat(self):
        """Do mau Gazebo vao duong DO, tinh sai so cho phan MOI (khong tinh lai mau cu), dong trang thai."""
        d = self.ghi.lay()
        G = d['theo']
        if len(G) > self._da_tinh:
            self.sai_so = np.concatenate([self.sai_so, kc_toi_duong(G[self._da_tinh:], self.P)])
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
            j, u, _, d = doan_gan_nhat([px, py], self.ax.transData.transform(self.P[:, :2]))
            if d <= CHAM_PX:
                return self._chon_mong_muon(j, u)
        self._xoa_danh_dau()
        return ''

    def _chon_mong_muon(self, j, u):
        c = self.P[j] + u * (self.P[j + 1] - self.P[j])              # diem bam tren doan A -> B (z noi suy)
        self._danh_dau(j, c, None)
        return self._hien(self._chu_doan(j) +
                          '\nĐiểm bấm trên đường mong muốn = (%.3f, %.3f, %.3f) mm' % tuple(c))

    def _chon_gazebo(self, g):
        j, _, c, d = doan_gan_nhat(g, self.P)                         # 3D: doan XANH gan mau DO nhat
        e = g - c
        self._danh_dau(j, g, c)
        return self._hien(self._chu_doan(j) +
                          '\nGazebo (mẫu bấm) = (%.3f, %.3f, %.3f) mm' % tuple(g) +
                          '\n  điểm gần nhất trên đường mong muốn = (%.3f, %.3f, %.3f) mm' % tuple(c) +
                          '\n  sai số = %.3f mm  (dx %+.3f, dy %+.3f, dz %+.3f mm)' % (d, e[0], e[1], e[2]))

    def _chu_doan(self, j):
        """Thong tin doan j = net A -> B: toa do A, B (mm), goc khop IK tai A, B va goc xoay A -> B (do)."""
        A, B = self.P[j], self.P[j + 1]
        qa, qb = np.degrees(self.Q[j]), np.degrees(self.Q[j + 1])
        return ('Đoạn #%d: điểm %d → %d · vòng %d · %s · t = %.2f → %.2f s\n'
                '  A = (%8.3f, %8.3f, %8.3f) mm   q_A = %s độ\n'
                '  B = (%8.3f, %8.3f, %8.3f) mm   q_B = %s độ\n'
                '  góc khớp xoay A → B: Δq = %s độ   (khớp 1..4; khớp 5 = khớp 6 = 0)'
                % (j + 1, j, j + 1, self.vong[j + 1], CHU_PHA[self.pha[j + 1]], self.t[j], self.t[j + 1],
                   A[0], A[1], A[2], _goc(qa), B[0], B[1], B[2], _goc(qb), _goc(qb - qa, dau=True)))

    def _danh_dau(self, j, bam, loi):
        """Vet day doan A -> B, cham + chu A/B, dau x o cho bam; loi (diem tren duong XANH) -> vecto sai so."""
        A, B = self.P[j], self.P[j + 1]
        self.l_ab.set_data([A[0], B[0]], [A[1], B[1]])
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
        for l in (self.l_m_viet, self.l_m_nhac):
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


def chay(P, t, Q, ros=True, luu_anh=None):
    """Tao cua so -> chay -> dong. Dung cho --chi-tinh --ve (khong can tao truoc khi gui quy dao)."""
    xem = XemSaiSo(P, t, Q, ros=ros)
    try:
        return xem.chay(luu_anh)
    finally:
        xem.dong()
```

- [ ] **Step 4: Chạy test, xác nhận pass**

Run: **[TESTIK]** với `<DICH>` = `test_xem_sai_so.py`. Expected: `12 passed`.

- [ ] **Step 5: Thử backend Qt thật (offscreen, không cần nhìn)**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH -u RMW_IMPLEMENTATION \
  -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE MPLBACKEND=QtAgg QT_QPA_PLATFORM=offscreen bash -c \
  "source /opt/ros/jazzy/setup.bash && timeout 60 python3 -c \"
import matplotlib.pyplot as plt, numpy as np, dong_hoc_nguoc as dh, xem_sai_so as xs
P, t = dh.duong_di(dh.net_chu()); Q = np.zeros((len(P), 4))
x = xs.XemSaiSo(P, t, Q, ros=False)
print(type(x.fig.canvas).__name__, type(x.fig.canvas.toolbar).__name__, repr(str(x.fig.canvas.toolbar.mode)))
h = x.fig.canvas.new_timer(interval=1500); h.add_callback(plt.close, x.fig); h.start()
print('tra ve', x.chay()); x.dong(); print('QT OK')\""
```
Expected: `FigureCanvasQTAgg NavigationToolbar2QT ''`, `tra ve 0`, `QT OK`, không có traceback. Bỏ qua cảnh báo `Unable to import Axes3D`, do máy có 2 bản matplotlib.

- [ ] **Step 6: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/xem_sai_so.py canhtay_nhom7/dong_hoc_nguoc/test_xem_sai_so.py
git commit -m "xem_sai_so: cua so matplotlib 2 mau, bam net -> doan A->B + goc khop + sai so"
```

---

### Task 4: `main` — cờ `--ve` / `--luu-anh`, tạo cửa sổ TRƯỚC khi gửi + test

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (`main`)
- Test: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py` (thêm cuối file)

**Interfaces:**
- Consumes:
  - `xem_sai_so.XemSaiSo(P, t, Q, ros=True)` với `.chay(luu_anh=...)` và `.dong()`;
  - `xem_sai_so.chay(P, t, Q, ros=False, luu_anh=...)` (Task 3);
  - `in_bang` (Task 1).
- Produces CLI:
  - `--ve`;
  - `--luu-anh PNG` (bắt buộc đi kèm `--ve`, nếu không thì argparse lỗi, exit 2).

  Mã thoát:
  - `0`: `--ve` chạy xong. Có cửa sổ thì là lúc user đóng cửa sổ; có `--luu-anh` thì là lúc tay đã viết xong.
  - `1`: không gửi được, hoặc `--luu-anh` hết giờ mà tay chưa viết xong.

- [ ] **Step 1: Viết test fail** — thêm vào cuối `test_dong_hoc_nguoc.py`:

```python
# ---- 06/10/2026: --ve / --luu-anh ----
class _CuaSoGia:
    """Thay xem_sai_so.XemSaiSo trong test main: ghi thu tu goi, khong mo cua so, khong ROS."""
    goi = []

    def __init__(self, P, t, Q, ros=True):
        _CuaSoGia.goi.append(('tao', ros, len(P)))

    def chay(self, luu_anh=None):
        _CuaSoGia.goi.append(('chay', luu_anh))
        return 0

    def dong(self):
        _CuaSoGia.goi.append(('dong',))


@pytest.fixture
def cua_so_gia(quy_dao, monkeypatch):
    import xem_sai_so
    _CuaSoGia.goi = []
    monkeypatch.setattr(xem_sai_so, 'XemSaiSo', _CuaSoGia)
    monkeypatch.setattr(dh, 'quy_dao_khop', lambda P_: quy_dao[2])
    return _CuaSoGia.goi


def test_main_ve_khong_ai_nghe_thi_thoat_1_va_dong(cua_so_gia, monkeypatch, capsys):
    monkeypatch.setattr(dh, 'gui', lambda lenh, cho_s=10.0: False)
    assert dh.main(['--ve']) == 1
    assert [g[0] for g in cua_so_gia] == ['tao', 'dong'] and cua_so_gia[0][1] is True
    assert 'KHONG GUI DUOC' in capsys.readouterr().out


def test_main_ve_tao_cua_so_truoc_khi_gui_roi_chay_va_dong(cua_so_gia, monkeypatch):
    monkeypatch.setattr(dh, 'gui', lambda lenh, cho_s=10.0: cua_so_gia.append(('gui', len(lenh.points))) or True)
    assert dh.main(['--ve', '--luu-anh', 'x.png']) == 0
    n = cua_so_gia[0][2]
    assert cua_so_gia == [('tao', True, n), ('gui', n), ('chay', 'x.png'), ('dong',)]


def test_main_luu_anh_phai_kem_ve():
    with pytest.raises(SystemExit) as e:
        dh.main(['--luu-anh', 'x.png'])
    assert e.value.code == 2


def test_main_chi_tinh_ve_luu_anh_khong_can_ros(quy_dao, monkeypatch, tmp_path):
    monkeypatch.setattr(dh, 'quy_dao_khop', lambda P_: quy_dao[2])
    f = tmp_path / 'mong_muon.png'
    assert dh.main(['--chi-tinh', '--ve', '--luu-anh', str(f)]) == 0
    assert f.stat().st_size > 20000
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: **[TESTIK]** với `<DICH>` = `test_dong_hoc_nguoc.py`. Expected: 3 failed (`error: unrecognized arguments: --ve`, gây `SystemExit: 2`), 47 passed. `test_main_luu_anh_phai_kem_ve` pass sẵn vì cờ chưa có cũng exit 2; sau Step 3 nó vẫn phải pass vì đúng lý do mới.

- [ ] **Step 3: Sửa `main`** — thay toàn bộ hàm `main` bằng:

```python
def main(argv=None):
    ap = argparse.ArgumentParser(description='IK canhtay_nhom7: viet "%s" (Arial) len mat z = 0' % CHU)
    ap.add_argument('--chi-tinh', action='store_true', help='chi tinh IK + in bang, khong gui')
    ap.add_argument('--ve', action='store_true',
                    help='mo cua so matplotlib: XANH = toa do mong muon dua vao IK, DO = /tcp_pose Gazebo')
    ap.add_argument('--luu-anh', metavar='PNG',
                    help='cung --ve: khong mo cua so - ghi toi khi tay viet xong roi luu anh PNG')
    a = ap.parse_args(argv)
    if a.luu_anh and not a.ve:
        ap.error('--luu-anh chi dung cung --ve')
    if a.luu_anh:
        import matplotlib
        matplotlib.use('Agg')                   # luu anh: khong can man hinh
    # BUOC 3: vien chu -> duong but (toa do MONG MUON)
    vongs = net_chu()
    P, t = duong_di(vongs)
    tat = np.vstack(vongs)
    print('chu "%s" Arial, chu hoa cao %.0f mm: %d vong, %d diem, tay viet het %.0f s'
          % (CHU, CAO_CHU_MM, len(vongs), len(P), t[-1]))
    print('khung chu (z = 0): x %.1f..%.1f mm, y %.1f..%.1f mm'
          % (tat[:, 0].min(), tat[:, 0].max(), tat[:, 1].min(), tat[:, 1].max()))
    # BUOC 4: IK tung diem + in bang
    try:
        Q = quy_dao_khop(P)
    except ValueError as e:
        print('KHONG GUI: %s' % e)
        return 1
    in_bang(P, t, Q)                        # BUOC 4: moi diem se di toi + goc khop tinh ra
    lech = max(np.linalg.norm(diem_cuoi(q) - p) for q, p in zip(Q, P))
    print('IK (bang DH): lech toi da %.1e mm; goc khop 1..4 (do) tu %s den %s'
          % (lech, np.round(np.degrees(Q.min(0)), 1), np.round(np.degrees(Q.max(0)), 1)))
    if a.chi_tinh:
        if a.ve:                            # chi xem duong mong muon + goc khop, khong ROS
            import xem_sai_so
            return xem_sai_so.chay(P, t, Q, ros=False, luu_anh=a.luu_anh)
        return 0
    # BUOC 5: gui quy dao (--ve: mo nghe /tcp_pose TRUOC khi gui de khong sot mau dau)
    xem = None
    if a.ve:
        import xem_sai_so
        xem = xem_sai_so.XemSaiSo(P, t, Q, ros=True)
    try:
        if not gui(tao_lenh(Q, t)):
            print('KHONG GUI DUOC: khong thay canhtay_nhom7 nghe /arm_controller/joint_trajectory '
                  '(ROS_DOMAIN_ID = %s - nhom7 la 2; Gazebo da chay?)' % os.environ.get('ROS_DOMAIN_ID', '0'))
            return 1
        print('DA GUI %d diem. canhtay_nhom7 dang viet "%s", xong sau ~%.0f s.' % (len(Q), CHU, t[-1]))
        if xem is None:
            return 0
        print('Mo cua so so sanh: XANH = mong muon (dua vao IK), DO = Gazebo /tcp_pose. Bam vao net de xem.')
        return xem.chay(luu_anh=a.luu_anh)
    finally:
        if xem is not None:
            xem.dong()
```

- [ ] **Step 4: Chạy test, xác nhận pass**

Run: **[TESTIK]** với `<DICH>` = `.`. Expected: `62 passed` (50 + 12).

- [ ] **Step 5: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py
git commit -m "dong_hoc_nguoc: --ve mo cua so so sanh mong muon / Gazebo, --luu-anh"
```

---

### Task 5: Gazebo thật (headless, domain riêng) + README + chạy lại toàn bộ

**Files:**
- Create:
  - `canhtay_nhom7/dong_hoc_nguoc/kiem_chung/xem_sai_so.log`
  - `canhtay_nhom7/dong_hoc_nguoc/kiem_chung/xem_sai_so_gazebo.png`
  - `canhtay_nhom7/dong_hoc_nguoc/kiem_chung/xem_sai_so_bam.png`
  - `canhtay_nhom7/dong_hoc_nguoc/kiem_chung/xem_sai_so_bam.txt`
- Modify: `canhtay_nhom7/dong_hoc_nguoc/README.md`
- Scratch (không commit): `$S/bam_that.py`. `$S` = scratchpad của phiên thực thi.

- [ ] **Step 1: Chọn domain trống + bật Gazebo headless**

```bash
S=<scratchpad cua phien thuc thi>
for D in 81 82 83 84 85 86 87 88 89; do
  ban=0
  for p in $(pgrep -f "ros2|gz sim|python3"); do       # python3: ca script ROS cua phien khac (vd kiem_gazebo_tdbao)
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qxE "ROS_DOMAIN_ID=$D|GZ_PARTITION=kiem_xem_sai_so" && ban=1
  done
  [ $ban = 0 ] && break
done; echo "DOMAIN $D"; uptime
cd /home/ncd/learnspaces/robot && env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
  -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=$D GZ_PARTITION=kiem_xem_sai_so \
  setsid bash -c "echo \$\$ > $S/gz.pgid; source /opt/ros/jazzy/setup.bash && \
  source canhtay_nhom7/ros2/install/setup.bash && exec ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true ve_2d:=false" \
  > $S/gz.log 2>&1 < /dev/null &
```
Chờ `/tcp_pose` có dữ liệu và cổng lệnh có người nghe, rồi đo RTF. Chờ bằng `until`, không dùng `sleep` trơn:
```bash
env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE \
  ROS_DOMAIN_ID=$D GZ_PARTITION=kiem_xem_sai_so bash -c "source /opt/ros/jazzy/setup.bash && \
  timeout 180 bash -c 'until ros2 topic info /arm_controller/joint_trajectory 2>/dev/null | grep -q \"Subscription count: [1-9]\"; do sleep 2; done' && \
  timeout 60 ros2 topic echo --once /tcp_pose > /dev/null && \
  timeout 30 gz topic -e -t /world/ban_ve/stats -n 20 | awk '/real_time_factor/ {s+=\$2; n++} END {printf \"RTF %.2f\n\", (n ? s/n : 0)}'"
```
Expected: in ra `RTF x.xx`. Nếu RTF < 0.5: tắt PGID (Step 4), **DỪNG**, báo user cùng `uptime`, không kết luận.

- [ ] **Step 2: Lần 1 — đúng lệnh user sẽ chạy (`--ve --luu-anh`)**

Chạy nền bằng `run_in_background`, timeout khoảng 15 phút:
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=$D bash -c \
  "source /opt/ros/jazzy/setup.bash && timeout 900 python3 dong_hoc_nguoc.py --ve --luu-anh kiem_chung/xem_sai_so_gazebo.png" \
  > kiem_chung/xem_sai_so.log 2>&1; echo "EXIT $?" >> kiem_chung/xem_sai_so.log
```
Expected:
- `xem_sai_so.log` có 1163 dòng bảng (đếm bằng regex giống Task 1 Step 5), dòng `IK (bang DH): lech toi da 7.1e-07 mm`, dòng `DA GUI 1163 diem`;
- dòng trạng thái cuối bắt đầu `ĐÃ VIẾT XONG · … mẫu Gazebo · sai số tới đường mong muốn: TB … mm, lớn nhất … mm (lúc z < 5 mm: lớn nhất … mm)`, rồi `EXIT 0`;
- số "lúc z < 5 mm: lớn nhất" **< 1.0 mm**. Lần kiểm trước đo cách viền tối đa 0.259 mm.

Nếu lớn hơn: dùng superpowers:systematic-debugging, đọc số trước khi sửa. Không nới ngưỡng.

Xem ảnh `kiem_chung/xem_sai_so_gazebo.png` (đọc bằng Read):
- chữ "TDBAO" đọc xuôi;
- nét xanh dày và nét đỏ mảnh nằm chồng khít;
- đoạn nhấc bút xanh và đỏ là nét đứt;
- đoạn xám chấm từ tư thế spawn tới điểm đầu.

- [ ] **Step 3: Lần 2 — bấm thật trên dữ liệu Gazebo (tay bắt đầu từ cuối lần 1)**

Tạo `$S/bam_that.py`:
```python
"""Lan 2 tren Gazebo: gui lai quy dao (tay dang o cuoi lan 1 -> co doan 'di tu tu the cu'), cho viet xong,
bam vao 1 mau DO giua net viet thu 600 sau khi phong to quanh do, luu anh + chu thong tin."""
import sys

import matplotlib
matplotlib.use('Agg')
import numpy as np

import dong_hoc_nguoc as dh
import xem_sai_so as xs

P, t = dh.duong_di(dh.net_chu())
Q = dh.quy_dao_khop(P)
x = xs.XemSaiSo(P, t, Q, ros=True)
try:
    assert dh.gui(dh.tao_lenh(Q, t)), 'khong gui duoc'
    print('viet xong' if x.chay(luu_anh=sys.argv[1] + '.toan.png') == 0 else 'HET GIO', flush=True)
    d = x.ghi.lay()
    print('mau truoc (di tu tu the cu) = %d, theo = %d' % (len(d['truoc']), len(d['theo'])), flush=True)
    i = np.flatnonzero(np.abs(P[:, 2] - dh.Z_VIET) < 1e-9)[600]
    x.ax.set_xlim(P[i, 0] - 3.0, P[i, 0] + 3.0)
    x.ax.set_ylim(P[i, 1] - 2.0, P[i, 1] + 2.0)
    x.fig.canvas.draw()
    g = d['theo'][np.argmin(np.linalg.norm(d['theo'] - P[i], axis=1))]
    chu = x.chon(*x.ax.transData.transform([g[:2]])[0])
    open(sys.argv[2], 'w').write(chu + '\n')
    x.fig.savefig(sys.argv[1], dpi=150)
finally:
    x.dong()
```
Chạy nền, timeout khoảng 15 phút:
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=$D bash -c \
  "source /opt/ros/jazzy/setup.bash && timeout 900 python3 $S/bam_that.py kiem_chung/xem_sai_so_bam.png kiem_chung/xem_sai_so_bam.txt" \
  > $S/bam_that.log 2>&1; echo "EXIT $?" >> $S/bam_that.log
```
Expected:
- `viet xong`;
- `mau truoc … > 0`. Tay đi từ cuối lần 1 về điểm đầu, và đoạn này không tính sai số (Review Focus 1);
- `xem_sai_so_bam.txt` bắt đầu `Đoạn #` và có `vòng`, `viết`, `q_A = [`, `q_B = [`, `Δq = [`, `Gazebo (mẫu bấm) = (`, `sai số = 0.`.

Xem ảnh `xem_sai_so_bam.png`:
- khung khoảng 6 × 4 mm;
- vệt xanh mờ đánh dấu đoạn A → B, có chữ A, B;
- dấu x đen ở mẫu đỏ, và vectơ sai số đen ngắn nối tới đường xanh;
- ô chữ phía dưới hiện đúng nội dung file `.txt`.

Xoá `kiem_chung/xem_sai_so_bam.png.toan.png` (ảnh phụ, không cần giữ).

- [ ] **Step 4: Tắt Gazebo thử**

```bash
kill -INT -- -$(cat $S/gz.pgid); sleep 6; kill -KILL -- -$(cat $S/gz.pgid) 2>/dev/null; sleep 1
pgrep -g $(cat $S/gz.pgid) || echo "SACH"; pgrep -af "ros2 launch|gz sim" | cut -c1-120
```
Expected: `SACH`. Chỉ còn các phiên của user (domain 1, 2) và của phiên khác (nếu có), không còn partition `kiem_xem_sai_so`.

- [ ] **Step 5: README.md**

- Mục 1, bảng file:
  - thêm hàng `xem_sai_so.py` (cửa sổ matplotlib so sánh mong muốn / Gazebo, bấm nét);
  - thêm hàng `test_xem_sai_so.py` (12 test);
  - `test_dong_hoc_nguoc.py` đổi 43 → **50** test;
  - `kiem_chung/` thêm 4 file mới.
- Mục 2 (Cách chạy): thêm 2 dòng `python3 dong_hoc_nguoc.py --ve` và `--chi-tinh --ve`. Thêm 6 dòng đầu của bảng terminal thật, lấy từ `kiem_chung/xem_sai_so.log`, và giải thích cột (`pha`: đi/hạ/viết/nhấc; góc là độ, khớp 1..4).
- Mục mới **"8. Xem sai số trên matplotlib (`--ve`)"**:
  - **Màu:** XANH là toạ độ mong muốn đưa vào IK, ĐỎ là `/tcp_pose` Gazebo. Nét liền là chạm mặt, nét đứt là nhấc bút. Xám chấm là đoạn đi từ tư thế cũ, không tính sai số.
  - **Cách bấm:** bấm chuột trái vào nét. Nét đỏ được ưu tiên, kèm đoạn A → B xanh gần nhất. Nội dung hiện ra gồm A, B, `q_A`, `q_B`, `Δq` và sai số dx/dy/dz. Cùng nội dung đó in ra terminal.
  - **Thanh công cụ** để phóng to hoặc kéo; **ô tick** để ẩn/hiện từng màu.
  - **Dòng trạng thái** ghi số mẫu, sai số TB và lớn nhất.
  - **Kết quả Gazebo thật:** ghi số thật từ Step 1–3 — domain, RTF, số mẫu, sai số TB/lớn nhất, "lúc z < 5 mm".
  - Nhúng 2 ảnh `kiem_chung/xem_sai_so_gazebo.png`, `kiem_chung/xem_sai_so_bam.png`, và chép nội dung `xem_sai_so_bam.txt` vào khối code.
- Lệnh chạy test trong README: thêm `MPLBACKEND=Agg`, chạy cả thư mục (`python3 -m pytest -q -p no:cacheprovider`).

Tài liệu chỉ ghi số đo thật.

- [ ] **Step 6: Chạy lại toàn bộ (bằng chứng cuối)**

- **[TESTIK]** với `<DICH>` = `.`: `62 passed`.
- `git -C /home/ncd/learnspaces/robot status --short canhtay_nhom7/ | grep -v dong_hoc_nguoc`: không có thay đổi mới ngoài `dong_hoc_nguoc/`, so với trước khi bắt đầu.
- `pgrep -af "ros2 launch|gz sim"`: không còn phiên thử.

- [ ] **Step 7: Bàn giao cho user (không tự làm)**

- User tự chạy trên phiên domain 2 của mình (màn hình `:1`):
  ```bash
  cd ~/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc
  unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
  source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=2
  python3 dong_hoc_nguoc.py --ve
  ```
  Cửa sổ mở ra. Đường đỏ hiện dần trong khoảng 80 s. Bấm thử vài nét.
- Hỏi user có commit không. Nếu có, commit theo từng task. Thư mục `dong_hoc_nguoc/` hiện **chưa commit**, kể cả phần IK của plan trước, nên hỏi gộp luôn. Plan cần `git add -f`.

---

## Verification (tóm tắt end-to-end)

1. **Unit (62 test):** 43 test cũ, cộng 7 test `dong_hoc_nguoc` (nhãn vòng/pha, bảng terminal, `main` `--chi-tinh` / `--ve` / `--luu-anh`), cộng 12 test `xem_sai_so`. 12 test này ghim:
   - chiếu điểm lên đoạn suy biến, đoạn gần nhất 3D, tách nét liền/đứt;
   - lọc mẫu, giai đoạn "đi tới điểm đầu" và "viết xong";
   - DDS thật;
   - bấm nét xanh: ra A, B, `q_A`, `q_B`, `Δq`;
   - bấm nét đỏ: ra sai số; ẩn màu; sự kiện chuột thật; sai số tính tăng dần; lưu ảnh.
2. **Qt offscreen:** cửa sổ QtAgg tạo được, thanh công cụ có `mode`, đóng sạch.
3. **Gazebo thật** (headless, domain riêng, RTF ≥ 0.5):
   - `--ve --luu-anh` in 1163 dòng bảng, gửi được, `ĐÃ VIẾT XONG`, sai số lúc z < 5 mm dưới 1 mm, `EXIT 0`;
   - lần 2 có đoạn "đi từ tư thế cũ", và bấm thật ra đủ thông tin.
4. **User tự kiểm:** chạy `--ve` trên domain 2 có màn hình, rồi bấm thử.
