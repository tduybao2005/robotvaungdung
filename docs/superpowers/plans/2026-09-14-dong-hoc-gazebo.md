# Động học thuận / ngược giải tích + mô phỏng trên Gazebo Sim — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
>
> **Khi bắt đầu thực thi:** copy file plan này vào `docs/superpowers/plans/2026-09-14-dong-hoc-gazebo.md` (đúng quy ước repo) rồi làm việc trên bản đó.

**Goal:** Xây **thuật toán động học ngược giải tích tự viết** (nghiệm đóng, thuần numpy, suy hoàn toàn từ bảng DH hiện có) thay cho IK số của thư viện, rồi dùng nó **mô phỏng động học thuận + ngược trên Gazebo Sim** với 3 quỹ đạo kiểm chứng (số 6, đường thẳng, đường tròn) có **đo sai số bám** bằng số.

**Architecture:** Giữ nguyên `DH_ROWS` trong `canhtay/dong_hoc_v2.py` làm **nguồn sự thật duy nhất**. Thêm module `dong_hoc_nguoc.py` rút bài toán về **2R phẳng** — mọi hằng số (`S_Z`, `S_J3`, `L1`, `L2`, `PHI0`) đều **tính từ `DH_ROWS`**, không chép tay. Module `quy_dao.py` giữ phần quỹ đạo Descartes + nội suy khớp thuần numpy. Phía ROS: `ik_node` (1 điểm), `ve_hinh` (cả quỹ đạo + đo sai số), `fk_node` (giữ nguyên vai trò) chạy trên Gazebo qua `arm_controller`.

**Tech Stack:** ROS 2 Jazzy, Gazebo Sim 8 Harmonic (`ros_gz_sim`), `gz_ros2_control`, `joint_trajectory_controller`, **numpy (duy nhất)** — bỏ hẳn `roboticstoolbox` và `spatialmath` khỏi gói. Repo `/home/ncd/learnspaces/robot`, nhánh `canhtay-v2`.

**Spec:** Yêu cầu người dùng: *"dựa vào thiết kế cánh tay trên ros2 mà bắt đầu xây dựng thuật toán để mô phỏng động học thuận và động học ngược trên gazebo sim"*, cùng 4 quyết định đã chốt:
1. IK: **chỉ giải tích, bỏ hẳn numeric** (`ikine_LM` / `roboticstoolbox`).
2. **"bảng DH phải dựa vào bảng DH hiện có"** → `DH_ROWS` không đổi một chữ; thuật toán suy ra từ nó.
3. **Không làm Jacobian / động học vi phân** — chỉ động học vị trí.
4. Quỹ đạo kiểm chứng: **số 6 + đường thẳng + đường tròn**.

**Giả định đã nêu rõ (người dùng chưa chốt trực tiếp, nếu sai thì sửa Task 4–5):** phần Gazebo làm tới mức **vòng kín có đo sai số** — node gửi quỹ đạo rồi tự ghi `/joint_states`, tính FK, in thống kê max/RMS. **Không** làm test Gazebo headless tự động (`launch_testing`) vì chi phí lớn; kiểm chứng Gazebo là quy trình chạy tay có số liệu ghi vào README.

---

## Context

### Vì sao làm việc này

Hiện `ik_node`, `draw_six` và `quy_dao_so_6.tao_kich_ban` đều gọi `giai_dong_hoc_nguoc()` → `roboticstoolbox.ikine_LM` (Levenberg–Marquardt, lặp số). Hệ quả:

- **Không phải "thuật toán" của đồ án** — chỉ là lời gọi thư viện, không giải thích được trong báo cáo.
- **Có thể thất bại**: `sol.success = False` sinh `RuntimeError` giữa quỹ đạo (đã xảy ra thật khi đổi `d10` ở v4 — hỏng tại điểm 19).
- **Chậm**: đo được **9.4 ms cho 3 điểm** (≈3.1 ms/điểm) so với **0.027 ms/điểm** của nghiệm đóng → **~347×**.
- **Ràng buộc môi trường**: `roboticstoolbox` xung đột `matplotlib` của apt nên README bắt buộc chạy node bằng `canhtay/venv/bin/python -m canhtay_arm.xxx` thay vì `ros2 run` — rất phiền khi demo.

Bỏ hẳn thư viện số ⇒ gói chỉ còn phụ thuộc **numpy**, `ros2 run canhtay_arm ...` chạy được bằng python hệ thống.

### Cơ sở toán học (đã kiểm chứng bằng code, không phải suy luận suông)

Bảng DH (Modified DH / Craig, `T = Rx(α)·Tx(a)·Rz(θ)·Tz(d)`) **giữ nguyên**:

| i | α | a | d | θ | |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 0.2 | q1 | KHỚP 1 |
| 2 | 0 | 0 | 0.0155 | 0 | cố định |
| 3 | 0 | 0 | 0 | 90° | cố định |
| 4 | 90° | 0 | 0 | q2 | KHỚP 2 — **khoá = 0** |
| 5 | 0 | −0.2 | 0 | q3 | KHỚP 3 |
| 6 | 0 | −0.2 | 0 | q4 | KHỚP 4 |
| 7 | 0 | 0 | 0 | −90° | cố định |
| 8 | 0 | +0.025 | 0 | 0 | cố định |
| 9 | 90° | 0 | 0 | q5 | KHỚP 5 |
| 10 | 0 | 0 | 0.14175 | 0 | tool0 = tâm má kẹp |

**Ba nhận xét rút bài toán về nghiệm đóng** (mỗi cái đã kiểm bằng số):

1. **Hàng 1 chỉ xoay mặt phẳng.** `q1` quay quanh Z thế giới ⇒ toàn bộ cánh tay nằm trong mặt phẳng đứng chứa trục Z, quay theo `q1`. *Kiểm chứng: với 3 bộ góc ngẫu nhiên, độ lệch của mọi khớp khỏi mặt phẳng = **2.5e-17 m**.*
2. **Chuỗi còn lại là phẳng.** Hàng 5–8 đều có `α = 0` ⇒ `q3`, `q4` quay quanh **cùng một trục** (pháp tuyến mặt phẳng). Vì `q2` khoá, đoạn J2→J3 **cố định** (Modified DH: `Tx(a)` đi **trước** `Rz(θ)`, nên `q3` quay đoạn **J3→J4**, không phải J2→J3 — đây là chỗ rất dễ nhầm).
3. **`q5` không ảnh hưởng vị trí.** Trục z của hàng 9 nằm **trong** mặt phẳng (`z9 = −y8`) ⇒ `Tz(d10)` không phụ thuộc `q5`. Vì vậy IK **chỉ ràng buộc vị trí**, `q5` là bậc tự do tự do (dùng để xoay dụng cụ quanh trục của nó).

**Toạ độ mặt phẳng.** Đặt `u = (sin q1, −cos q1, 0)` (hướng "tiến" của tay; tại `q1 = 0` là −Y), `s = p·u`, `h = pz − S_Z`. Khi ấy:

- J3 cố định tại `(S_J3, 0)`;
- đoạn J3→J4 dài `L1`, nằm ở góc `−q3`;
- đoạn cứng J4→tool0 dài `L2`, nằm ở góc `−(q3 + q4) + PHI0`.

⇒ **đúng bài toán 2R kinh điển** với gốc dời tới J3.

**Hằng số suy từ `DH_ROWS`** (kiểm bằng code, khớp tới 1e-16):

| hằng số | công thức từ `DH_ROWS` | giá trị |
|---|---|---|
| `S_Z` | `DH_ROWS[0][2] + DH_ROWS[1][2]` (d1 + d2) | 0.2155 |
| `S_J3` | `-DH_ROWS[4][1]` (−a5) | 0.2 |
| `L1` | `-DH_ROWS[5][1]` (−a6) | 0.2 |
| `L2` | `hypot(DH_ROWS[9][2], DH_ROWS[7][1])` = `hypot(d10, a8)` | 0.143937704 |
| `PHI0` | `atan2(-DH_ROWS[7][1], DH_ROWS[9][2])` = `atan2(−a8, d10)` | −10.0022° |
| `R_MIN, R_MAX` | `|L1 − L2|`, `L1 + L2` | 0.056062, 0.343938 |

**Công thức nghiệm** (4 nhánh = 2 mặt phẳng `q1`, `q1 ± π` × 2 khuỷu):

```
q1   = atan2(px, -py)  [+ π cho nhánh sau]
ws   = p·u - S_J3 ;  wh = pz - S_Z
cosδ = (ws² + wh² - L1² - L2²) / (2·L1·L2)          # |cosδ| > 1 -> ngoài tầm với
δ    = ±acos(cosδ)
α    = atan2(wh, ws) - atan2(L2·sinδ, L1 + L2·cosδ)
q3   = -α ;  q4 = PHI0 - δ                           # rồi chuẩn hoá về (-π, π]
```

**Đã kiểm chứng:** 5000 điểm ngẫu nhiên sinh từ FK → 11008 nghiệm → `max |FK(IK(p)) − p| = 3.3e-16 m`.

### Vùng làm việc & lựa chọn nhánh (đo thật, trong `GIOI_HAN`)

Trên mặt bàn dọc −Y: khuỷu **"trên"** với tới `r = 0.368…0.468`, khuỷu **"dưới"** `r = 0.313…0.468`. Trên quỹ đạo số 6, nhánh "trên" **hỏng 16/55 điểm** (vượt giới hạn khớp), nhánh "dưới" đủ cả 55. ⇒ thuật toán **bắt buộc** phải liệt kê mọi nghiệm, lọc `GIOI_HAN`, rồi chọn nghiệm **gần tư thế hiện tại nhất** — không được cứng nhắc một nhánh.

### Ba quỹ đạo kiểm chứng (đã chạy thử IK giải tích cho từng điểm, ở `z = 0.008`)

| hình | số điểm | sai số FK(IK) | bước góc lớn nhất | nghiệm hợp lệ / điểm |
|---|---|---|---|---|
| số 6 `tâm (0, −0.39) 0.12×0.12` | 55 | 1.67e-16 m | 7.74° | 1…2 |
| đường thẳng `x −0.09…0.09, y = −0.36` | 40 | 1.67e-16 m | 0.73° | 1 |
| đường tròn `tâm (0, −0.39), r = 0.06` | 60 | 1.67e-16 m | 2.77° | 1…2 |

Điểm ngoài vùng (`(0,−0.60,0)`, `(0,−0.10,0)`, `(0,−0.39,0.30)`) đều trả **0 nghiệm** đúng như mong đợi.

**`z = 0.008` (không phải 0):** `tool0` giờ là **tâm má kẹp**, má kẹp cao 14 mm nên mép dưới thấp hơn `tool0` 7 mm. Vẽ ở `z = 0` sẽ cho má kẹp **đâm 7 mm vào mặt bàn** trong Gazebo → sinh lực va chạm làm hỏng phép đo sai số bám. Nâng mặt phẳng vẽ lên 8 mm là đủ hở.

### Hiện trạng gói ROS

- **Đã có và chạy được:** `gz_ros2_control` (đã cài, `libgz_ros2_control-system.so`), Gazebo Sim 8.15, world `worlds/ban_ve.sdf` (mặt bàn z = 0), `gazebo.launch.py` (spawn + 3 controller), `config/controllers.yaml`, `display.launch.py` + `rviz/canhtay.rviz`, `fk_node` (FK numpy ↔ TF, `/tool_pose`, `/tool_trace`). Đã chạy Gazebo **200 lần** (`~/.gz/sim/log`).
- **Cần sửa:** `ik_node`, `draw_six`, `quy_dao_so_6.py`, `dong_hoc_v2.py` (bỏ 2 hàm dùng thư viện số), `fk_node` (bỏ `spatialmath.r2q`).
- **Rủi ro đã phát hiện:** `gz_ros2_control` điều khiển khớp vị trí bằng **P-control ra vận tốc**, tham số `position_proportional_gain` **mặc định 0.1** — quá nhỏ, tay sẽ bám rất trễ. Xử lý ở Task 5.

### Môi trường / lệnh

- ROS: `source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && ../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -v`
- Động học thuần: `cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
- Sau Task 2, `python3 -m pytest` (python hệ thống) cũng phải chạy được vì gói chỉ còn cần numpy.

---

## Global Constraints

- **`DH_ROWS` trong `canhtay/dong_hoc_v2.py` KHÔNG được sửa.** Mọi hằng số hình học của thuật toán IK phải **tính từ `DH_ROWS`** tại thời điểm import — cấm chép tay số (`0.2155`, `0.143937…`) vào code; chỉ được viết trong **comment** để người đọc đối chiếu.
- 3 file dùng chung phải **byte-identical** giữa `canhtay/` và `ros2_ws/src/canhtay_arm/canhtay_arm/`, trừ đúng dòng `import` (thư mục `canhtay/` import phẳng, gói ROS import `canhtay_arm.`): `dong_hoc_v2.py` (giống hệt, kể cả import), `dong_hoc_nguoc.py`, `quy_dao.py`, `quy_dao_so_6.py`. Kiểm bằng `diff` như README mô tả.
- **Không import `roboticstoolbox` hay `spatialmath`** ở bất kỳ file nào trong `ros2_ws/src/canhtay_arm/` và `canhtay/dong_hoc_v2.py`, `canhtay/quy_dao*.py`, `canhtay/kiem_tra_v2.py` (các file `canhtay/my_robot_*.py` cũ là bài tập rời, **không đụng tới**).
- Không đổi tên/thứ tự 10 joint DH; không sửa URDF, CAD, world SDF, `canhtay.ros2_control.xacro`.
- Tên hàm/biến và comment code: **tiếng Việt không dấu**; file `.md`: có dấu.
- Commit từng task, message **không dấu**; **không** `git add -A`; **không** đụng file untracked đang có (`*.jpg`, `Pasted image*.png`, `canhtay/a.md`, `rviz_truoc_sau.png`, `docs/` ngoài file plan).
- Mọi test phải xanh trước mỗi commit (trừ chỗ plan ghi rõ là đỏ tạm thời).

---

## File Structure

```
canhtay/dong_hoc_v2.py                                 # SỬA: bỏ build_robot + giai_dong_hoc_nguoc + 2 import thư viện;
                                                       #      thêm quat_tu_ma_tran(). DH_ROWS GIỮ NGUYÊN.
canhtay/dong_hoc_nguoc.py                              # MỚI: thuật toán IK giải tích (2R phẳng), thuần numpy
canhtay/quy_dao.py                                     # MỚI: noi_suy, noi_suy_khop (quintic), duong_thang, duong_tron, tao_kich_ban
canhtay/quy_dao_so_6.py                                # SỬA: chỉ còn diem_so_6(), dùng quy_dao.py
canhtay/kiem_tra_v2.py                                 # SỬA: bỏ test dùng rtb, thêm test IK giải tích + quaternion
ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py     # copy
ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_nguoc.py  # copy
ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao.py         # copy
ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao_so_6.py    # copy
ros2_ws/src/canhtay_arm/canhtay_arm/fk_node.py         # SỬA: bỏ spatialmath, dùng quat_tu_ma_tran
ros2_ws/src/canhtay_arm/canhtay_arm/ik_node.py         # SỬA: dùng IK giải tích, log lý do khi vô nghiệm
ros2_ws/src/canhtay_arm/canhtay_arm/ve_hinh.py         # MỚI (thay draw_six.py): 3 quỹ đạo + đo sai số bám
ros2_ws/src/canhtay_arm/canhtay_arm/draw_six.py        # XOÁ
ros2_ws/src/canhtay_arm/test/test_dong_hoc_nguoc.py    # MỚI: test thuật toán IK
ros2_ws/src/canhtay_arm/test/test_dong_hoc_v2.py       # SỬA: bỏ test dùng rtb, thêm test quaternion
ros2_ws/src/canhtay_arm/setup.py                       # SỬA: entry point draw_six -> ve_hinh
ros2_ws/src/canhtay_arm/config/controllers.yaml        # SỬA: position_proportional_gain
ros2_ws/src/canhtay_arm/launch/gazebo.launch.py        # SỬA: thêm arg rviz:=true (use_sim_time)
ros2_ws/src/canhtay_arm/README.md                      # SỬA: mục thuật toán, lệnh chạy mới, số liệu đo
```

---

## Task 1: Thuật toán IK giải tích (`dong_hoc_nguoc.py`)

**Files:**
- Create: `canhtay/dong_hoc_nguoc.py`
- Create: `ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_nguoc.py` (copy, đổi dòng import)
- Test: `ros2_ws/src/canhtay_arm/test/test_dong_hoc_nguoc.py` (mới)

**Interfaces:**
- Consumes: `DH_ROWS`, `GIOI_HAN`, `fk` từ `dong_hoc_v2.py` (không sửa file đó ở task này).
- Produces: `S_Z, S_J3, L1, L2, PHI0, R_MIN, R_MAX` (float); `chuan(goc)`, `goc_trong_han(q5)->bool`, `voi_toi(p)->bool`, `ly_do_khong_voi(p)->str`, `ik_tat_ca(p, q5=0.0)->list[np.ndarray(5)]`, `ik(p, q_hien_tai=None, q5=None)->np.ndarray(5)`, `giai_quy_dao(duong, q_bat_dau=None)->np.ndarray(N,5)`.

- [ ] **Step 1: Viết test trước (phải fail vì chưa có module)**

Tạo `ros2_ws/src/canhtay_arm/test/test_dong_hoc_nguoc.py`:

```python
"""Test thuat toan dong hoc nguoc giai tich."""
import numpy as np
import pytest

from canhtay_arm.dong_hoc_v2 import DH_ROWS, GIOI_HAN, fk, joint_frames
from canhtay_arm import dong_hoc_nguoc as dhn


def test_hang_so_suy_tu_bang_dh():
    """Hang so rut gon phai bang dung gia tri do TRUC TIEP tu FK - neu bang DH doi thi test nay bat duoc."""
    p0 = fk(np.zeros(5))[:3, 3]                 # tool0 tai home
    fr = joint_frames(np.zeros(5))              # J1, J2, J3, J4, J5, tool0
    j3, j4 = fr[2][:3, 3], fr[3][:3, 3]
    # tai home mat phang la x = 0, huong tien u = -Y, do cao goc = S_Z
    assert abs(dhn.S_Z - fr[1][2, 3]) < 1e-12           # vai J2
    assert abs(dhn.S_J3 - (-j3[1])) < 1e-12             # J3 cach truc 0.2 doc -Y
    assert abs(dhn.L1 - np.linalg.norm(j4 - j3)) < 1e-12
    assert abs(dhn.L2 - np.linalg.norm(p0 - j4)) < 1e-12
    assert abs(dhn.PHI0 - np.arctan2(p0[2] - j4[2], -(p0[1] - j4[1]))) < 1e-12
    # khong duoc chep tay so: hang so phai doi theo DH_ROWS
    assert abs(dhn.L2 - np.hypot(DH_ROWS[9][2], DH_ROWS[7][1])) < 1e-15


def test_fk_cua_ik_tra_ve_dung_diem():
    """Vong lap FK(IK(p)) == p tren 2000 diem sinh tu FK."""
    rng = np.random.default_rng(1)
    sai_max, so_nghiem = 0.0, 0
    for _ in range(2000):
        q = np.array([rng.uniform(*GIOI_HAN[0]), 0.0, rng.uniform(*GIOI_HAN[2]),
                      rng.uniform(*GIOI_HAN[3]), 0.0])
        p = fk(q)[:3, 3]
        ds = dhn.ik_tat_ca(p)
        assert ds, f'diem sinh tu FK phai co it nhat 1 nghiem: {p}'
        so_nghiem += len(ds)
        for s in ds:
            sai_max = max(sai_max, np.abs(fk(s)[:3, 3] - p).max())
    assert sai_max < 1e-9, sai_max
    assert so_nghiem >= 2000


def test_moi_nghiem_nam_trong_gioi_han():
    rng = np.random.default_rng(2)
    for _ in range(500):
        p = np.array([rng.uniform(-0.2, 0.2), rng.uniform(-0.5, -0.25), rng.uniform(0.0, 0.15)])
        for q in dhn.ik_tat_ca(p):
            assert q[1] == 0.0
            for j in range(5):
                lo, hi = GIOI_HAN[j]
                assert lo - 1e-9 <= q[j] <= hi + 1e-9, (j, q[j], lo, hi)


def test_q5_khong_doi_vi_tri():
    p = np.array([0.0, -0.39, 0.008])
    a = dhn.ik(p, q5=0.0)
    b = dhn.ik(p, q5=1.2)
    assert abs(b[4] - 1.2) < 1e-12
    assert np.allclose(fk(a)[:3, 3], fk(b)[:3, 3], atol=1e-12)


def test_diem_ngoai_vung_tra_ve_rong():
    for p in ([0.0, -0.60, 0.0], [0.0, -0.10, 0.0], [0.0, -0.39, 0.30]):
        assert dhn.ik_tat_ca(np.array(p)) == []
        assert not dhn.voi_toi(np.array(p))
        with pytest.raises(RuntimeError):
            dhn.ik(np.array(p))
    assert 'xa qua tam voi' in dhn.ly_do_khong_voi(np.array([0.0, -0.60, 0.0]))


def test_chon_nhanh_lien_tuc_tren_quy_dao():
    """Quy dao phai lien tuc: khong duoc nhay nhanh khuyu giua chung."""
    duong = np.array([[0.06 * np.sin(a), -0.39 + 0.06 * np.cos(a), 0.008]
                      for a in np.linspace(0, 2 * np.pi, 60)])
    Q = dhn.giai_quy_dao(duong)
    assert Q.shape == (60, 5)
    assert np.abs(np.diff(Q, axis=0)).max() < np.radians(10)
    assert max(np.abs(fk(q)[:3, 3] - p).max() for q, p in zip(Q, duong)) < 1e-9


def test_giai_quy_dao_bao_loi_kem_chi_so_diem():
    duong = np.array([[0.0, -0.39, 0.008], [0.0, -0.60, 0.008]])
    with pytest.raises(RuntimeError, match=r'diem 1'):
        dhn.giai_quy_dao(duong)
```

- [ ] **Step 2: Chạy để chắc chắn fail**

Run:
```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test/test_dong_hoc_nguoc.py -v
```
Expected: collection error `ModuleNotFoundError: No module named 'canhtay_arm.dong_hoc_nguoc'`.

- [ ] **Step 3: Viết `canhtay/dong_hoc_nguoc.py`**

```python
"""
Dong hoc NGUOC GIAI TICH (nghiem dong) cho canh tay 6 khop v2 - khop 2 khoa cung = 0.

MOI hang so o day SUY RA TU DH_ROWS cua dong_hoc_v2.py. Bang DH van la nguon su that duy
nhat; file nay khong chep tay bat ky kich thuoc nao (so trong comment chi de doi chieu).

VI SAO CO NGHIEM DONG
  1. Hang 1 (q1) quay quanh Z the gioi -> chi XOAY MAT PHANG chua ca canh tay.
  2. Hang 4 (q2) KHOA = 0; cac hang 5..8 deu co alpha = 0 nen q3, q4 quay quanh CUNG mot
     truc (phap tuyen mat phang) -> chuoi con lai la chuoi PHANG.
     Luu y Modified DH: Tx(a) di TRUOC Rz(theta), nen q3 quay doan J3->J4 (KHONG phai
     J2->J3); doan J2->J3 do q2 chi phoi, ma q2 khoa -> J3 dung yen trong mat phang.
  3. Truc z cua hang 9 (q5) nam TRONG mat phang do (z9 = -y8) nen Tz(d10) khong phu thuoc
     q5 -> vi tri tool0 doc lap voi q5. IK vi vay chi rang buoc VI TRI, q5 tu do.

  => Trong mat phang: J3 co dinh tai (S_J3, 0); doan J3->J4 dai L1 o goc -q3; doan cung
     J4->tool0 dai L2 lech goc PHI0 o goc -(q3+q4)+PHI0  ==> BAI TOAN 2R KINH DIEN.

QUY UOC MAT PHANG
  u = (sin q1, -cos q1, 0)  : huong "tien" cua tay (tai q1 = 0 la -Y)
  s = p . u                 : toa do doc theo tay
  h = pz - S_Z              : do cao so voi vai
  Goc trong mat phang NGUOC dau voi goc khop (kiem chung bang FK).

CONG THUC
  q1   = atan2(px, -py)           [+ pi cho nhanh "sau"]
  ws   = s - S_J3 ;  wh = h
  cosd = (ws^2 + wh^2 - L1^2 - L2^2) / (2 L1 L2)      |cosd| > 1 -> ngoai tam voi
  d    = +-acos(cosd)                                  2 nhanh khuyu
  a    = atan2(wh, ws) - atan2(L2 sin d, L1 + L2 cos d)
  q3   = -a ;  q4 = PHI0 - d                           (chuan hoa ve (-pi, pi])

Toi da 4 nghiem = 2 mat phang x 2 khuyu. Da do: tren mat ban, khuyu "duoi" voi toi
r = 0.313..0.468 m, khuyu "tren" chi 0.368..0.468 -> PHAI liet ke het roi loc GIOI_HAN,
khong duoc cung nhac mot nhanh.
"""
import numpy as np

from dong_hoc_v2 import DH_ROWS, GIOI_HAN

# --- hang so rut gon, SUY TU BANG DH (so trong comment chi de doi chieu) ---
S_Z = DH_ROWS[0][2] + DH_ROWS[1][2]          # 0.2155  - cao vai J2 (d1 + d2)
S_J3 = -DH_ROWS[4][1]                        # 0.2     - J3 cach truc quay (q2 khoa nen co dinh)
L1 = -DH_ROWS[5][1]                          # 0.2     - J3 -> J4
_A8, _D10 = DH_ROWS[7][1], DH_ROWS[9][2]     # 0.025, 0.14175
L2 = float(np.hypot(_D10, _A8))              # 0.143938 - J4 -> tool0 (doan cung)
PHI0 = float(np.arctan2(-_A8, _D10))         # -10.0022 do - goc lech cua doan cung
R_MIN, R_MAX = abs(L1 - L2), L1 + L2         # 0.056062 .. 0.343938 quanh J3


def chuan(goc):
    """Dua goc ve khoang (-pi, pi]."""
    return (np.asarray(goc, dtype=float) + np.pi) % (2 * np.pi) - np.pi


def goc_trong_han(q5):
    """q5 = 5 goc J1..J5 (rad) - co nam trong GIOI_HAN khong (khop 2 phai = 0)."""
    return all(GIOI_HAN[j][0] - 1e-9 <= q5[j] <= GIOI_HAN[j][1] + 1e-9 for j in range(5))


def _mat_phang(p, lui):
    """Tra (q1, ws, wh): goc khop 1 va toa do tool0 so voi J3 trong mat phang."""
    q1 = float(chuan(np.arctan2(p[0], -p[1]) + lui))
    u = np.array([np.sin(q1), -np.cos(q1), 0.0])
    return q1, float(p @ u) - S_J3, float(p[2]) - S_Z


def ik_tat_ca(p, q5=0.0):
    """
    TAT CA nghiem giai tich (toi da 4) dua tool0 toi p = (x, y, z), da loc GIOI_HAN.
    q5 khong anh huong vi tri nen duoc giu nguyen theo tham so.
    """
    p = np.asarray(p, dtype=float)
    nghiem = []
    for lui in (0.0, np.pi):
        q1, ws, wh = _mat_phang(p, lui)
        cos_d = (ws * ws + wh * wh - L1 * L1 - L2 * L2) / (2 * L1 * L2)
        if abs(cos_d) > 1.0:
            continue                                   # ngoai vanh voi toi cua 2R
        for chieu in (1.0, -1.0):
            d = chieu * float(np.arccos(np.clip(cos_d, -1.0, 1.0)))
            a = np.arctan2(wh, ws) - np.arctan2(L2 * np.sin(d), L1 + L2 * np.cos(d))
            q = np.array([q1, 0.0, float(chuan(-a)), float(chuan(PHI0 - d)), float(q5)])
            if goc_trong_han(q):
                nghiem.append(q)
    return nghiem


def voi_toi(p):
    """Co nghiem hop le nao khong."""
    return bool(ik_tat_ca(p))


def ly_do_khong_voi(p):
    """Mo ta vi sao p khong giai duoc - de node in log co ich cho nguoi dung."""
    p = np.asarray(p, dtype=float)
    _, ws, wh = _mat_phang(p, 0.0)
    r = float(np.hypot(ws, wh))
    if r > R_MAX:
        return f'xa qua tam voi (can {r:.3f} m <= {R_MAX:.3f} m tinh tu J3)'
    if r < R_MIN:
        return f'gan qua tam voi (can {r:.3f} m >= {R_MIN:.3f} m tinh tu J3)'
    return 'moi nghiem hinh hoc deu vuot GIOI_HAN khop'


def ik(p, q_hien_tai=None, q5=None):
    """
    MOT nghiem: gan tu the hien tai nhat (tong |delta goc| nho nhat) -> quy dao lien tuc,
    khong nhay nhanh khuyu giua chung. Nem RuntimeError neu vo nghiem.
    """
    q0 = np.zeros(5) if q_hien_tai is None else np.asarray(q_hien_tai, dtype=float)
    ds = ik_tat_ca(p, q0[4] if q5 is None else q5)
    if not ds:
        raise RuntimeError(f'diem {np.round(np.asarray(p, dtype=float), 4)} vo nghiem: {ly_do_khong_voi(p)}')
    return min(ds, key=lambda q: float(np.abs(chuan(q - q0)).sum()))


def giai_quy_dao(duong, q_bat_dau=None):
    """Giai IK cho ca duong (N,3) -> (N,5); moi buoc chon nghiem gan buoc truoc."""
    q = np.zeros(5) if q_bat_dau is None else np.asarray(q_bat_dau, dtype=float).copy()
    ds = []
    for i, p in enumerate(duong):
        try:
            q = ik(p, q)
        except RuntimeError as loi:
            raise RuntimeError(f'Khong giai duoc dong hoc nguoc tai diem {i}: {loi}') from None
        ds.append(q.copy())
    return np.array(ds)
```

- [ ] **Step 4: Copy sang gói ROS (chỉ đổi dòng import)**

```bash
cd /home/ncd/learnspaces/robot
cp canhtay/dong_hoc_nguoc.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_nguoc.py
sed -i 's/^from dong_hoc_v2 import/from canhtay_arm.dong_hoc_v2 import/' \
    ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_nguoc.py
diff canhtay/dong_hoc_nguoc.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_nguoc.py   # chi lech 1 dong import
```

- [ ] **Step 5: Chạy test — phải xanh**

Run:
```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test/test_dong_hoc_nguoc.py -v
```
Expected: **7 test PASS**.

- [ ] **Step 6: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add canhtay/dong_hoc_nguoc.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_nguoc.py \
        ros2_ws/src/canhtay_arm/test/test_dong_hoc_nguoc.py
git commit -m "Them thuat toan dong hoc nguoc giai tich (2R phang, hang so suy tu bang DH)"
```

---

## Task 2: Bỏ hẳn thư viện số — quỹ đạo thuần numpy

**Files:**
- Modify: `canhtay/dong_hoc_v2.py` (+ copy sang gói ROS)
- Create: `canhtay/quy_dao.py` (+ copy)
- Modify: `canhtay/quy_dao_so_6.py` (+ copy)
- Modify: `canhtay/kiem_tra_v2.py`, `ros2_ws/src/canhtay_arm/test/test_dong_hoc_v2.py`

**Interfaces:**
- Consumes: `dong_hoc_nguoc.giai_quy_dao` (Task 1).
- Produces: `dong_hoc_v2.quat_tu_ma_tran(R) -> np.ndarray([w,x,y,z])`; `quy_dao.Z_VE = 0.008`, `quy_dao.noi_suy(P, buoc)`, `quy_dao.noi_suy_khop(q0, q1, n)`, `quy_dao.duong_thang(...)`, `quy_dao.duong_tron(...)`, `quy_dao.tao_kich_ban(duong_ve, n_chuyen=40) -> (ds_q, ha_but, duong_ve)`; `quy_dao_so_6.diem_so_6(tam, w, h, z)`.
- **Xoá:** `dong_hoc_v2.build_robot`, `dong_hoc_v2.giai_dong_hoc_nguoc`, `quy_dao_so_6.noi_suy`, `quy_dao_so_6.tao_kich_ban`.

- [ ] **Step 1: Viết test trước**

Trong `ros2_ws/src/canhtay_arm/test/test_dong_hoc_v2.py`: **xoá** `test_numpy_fk_khop_rtb`, sửa import và `test_kich_ban_so_6_trong_gioi_han`, thêm test quaternion:

```python
import os
import subprocess
import xml.etree.ElementTree as ET_xml

import numpy as np
from ament_index_python.packages import get_package_share_directory

from canhtay_arm.dong_hoc_v2 import fk, joint_frames, GIOI_HAN, quat_tu_ma_tran
from canhtay_arm import quy_dao as qd
from canhtay_arm.quy_dao_so_6 import diem_so_6
```

```python
def test_quat_tu_ma_tran():
    """Quaternion tu viet (thay spatialmath.r2q): dung chuan hoa va dung ma tran quay."""
    rng = np.random.default_rng(3)
    for _ in range(200):
        R = fk(rng.uniform(-np.pi, np.pi, 5))[:3, :3]
        w, x, y, z = quat_tu_ma_tran(R)
        assert abs(w * w + x * x + y * y + z * z - 1.0) < 1e-12
        R2 = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                       [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                       [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        assert np.allclose(R2, R, atol=1e-12)


def test_noi_suy_khop_la_quintic_dung_dau_cuoi():
    q0, q1 = np.zeros(5), np.array([0.3, 0.0, 0.5, -0.4, 0.2])
    Q = qd.noi_suy_khop(q0, q1, 40)
    assert Q.shape == (40, 5)
    assert np.allclose(Q[0], q0) and np.allclose(Q[-1], q1)
    # van toc hai dau bang 0 (dac trung quintic)
    assert np.abs(Q[1] - Q[0]).max() < np.abs(Q[20] - Q[19]).max()
    assert np.abs(Q[-1] - Q[-2]).max() < np.abs(Q[20] - Q[19]).max()


def test_ba_quy_dao_giai_duoc_va_trong_gioi_han():
    for ten, duong in (('so_6', qd.noi_suy(diem_so_6())),
                       ('thang', qd.duong_thang()),
                       ('tron', qd.duong_tron())):
        ds_q, ha_but, duong_ve = qd.tao_kich_ban(duong, n_chuyen=5)
        assert np.allclose(ds_q[:, 1], 0), ten
        vet = np.array([fk(q)[:3, 3] for q, h in zip(ds_q, ha_but) if h])
        assert np.abs(vet - duong_ve).max() < 1e-9, ten
        for j in range(5):
            lo, hi = GIOI_HAN[j]
            assert ds_q[:, j].min() >= lo - 1e-6 and ds_q[:, j].max() <= hi + 1e-6, (ten, j)
```

Trong `canhtay/kiem_tra_v2.py`: xoá `from spatialmath import SE3`, xoá `build_robot`/`giai_dong_hoc_nguoc` khỏi import, xoá `test_numpy_fk_khop_voi_roboticstoolbox`, và thay 2 test dùng `robot` bằng:

```python
def test_ik_giai_tich_vong_lap():
    from dong_hoc_nguoc import ik_tat_ca, ik
    rng = np.random.default_rng(1)
    for _ in range(1000):
        q = np.array([rng.uniform(*GIOI_HAN[0]), 0.0, rng.uniform(*GIOI_HAN[2]),
                      rng.uniform(*GIOI_HAN[3]), 0.0])
        p = fk(q)[:3, 3]
        ds = ik_tat_ca(p)
        assert ds, p
        for s in ds:
            assert np.abs(fk(s)[:3, 3] - p).max() < 1e-9


def test_kich_ban_ba_quy_dao():
    import quy_dao as qd
    from quy_dao_so_6 import diem_so_6
    for duong in (qd.noi_suy(diem_so_6()), qd.duong_thang(), qd.duong_tron()):
        ds_q, ha_but, duong_ve = qd.tao_kich_ban(duong, n_chuyen=10)
        assert ds_q.shape[1] == 5 and len(ds_q) == len(ha_but)
        assert np.allclose(ds_q[:, 1], 0)
        vet = np.array([fk(q)[:3, 3] for q, h in zip(ds_q, ha_but) if h])
        assert np.abs(vet - duong_ve).max() < 1e-9
        for j in range(5):
            lo, hi = GIOI_HAN[j]
            assert ds_q[:, j].min() >= lo - 1e-6 and ds_q[:, j].max() <= hi + 1e-6
```

- [ ] **Step 2: Chạy để chắc chắn fail**

Run:
```bash
cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py
```
Expected: `ModuleNotFoundError: No module named 'quy_dao'` (hoặc `ImportError: cannot import name 'quat_tu_ma_tran'`).

- [ ] **Step 3: Sửa `canhtay/dong_hoc_v2.py`**

Đổi 2 dòng import đầu file (dòng 23–25) thành **chỉ** `import numpy as np`, xoá trọn hàm `build_robot` và `giai_dong_hoc_nguoc`, rồi thêm vào cuối file:

```python
def quat_tu_ma_tran(R):
    """
    Ma tran quay 3x3 -> quaternion (w, x, y, z). Tu viet de goi nay chi phu thuoc numpy
    (thay spatialmath.base.r2q). Thuat toan Shepperd: chon nhanh co mau so lon nhat
    de tranh chia cho so gan 0.
    """
    R = np.asarray(R, dtype=float)
    vet = R[0, 0] + R[1, 1] + R[2, 2]
    if vet > 0.0:
        s = np.sqrt(vet + 1.0) * 2.0
        q = (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q = ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s)
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q = ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s)
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q = ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s)
    return np.array(q)
```

Sửa docstring đầu file: bỏ câu nói về roboticstoolbox nếu có, thêm dòng
`Dong hoc NGUOC: xem dong_hoc_nguoc.py (nghiem dong giai tich, thuan numpy).`

- [ ] **Step 4: Viết `canhtay/quy_dao.py`**

```python
"""
Quy dao Descartes de kiem chung dong hoc + noi suy khop. Thuan numpy (khong dung thu vien
robot nao). Ba hinh: so 6 (quy_dao_so_6.py), doan thang, duong tron.

Mat phang ve Z_VE = 0.008 m CHU KHONG PHAI 0: tool0 la TAM MA KEP, ma kep cao 14 mm nen
mep duoi thap hon tool0 7 mm. Ve o z = 0 se lam ma kep dam 7 mm vao mat ban trong Gazebo
-> sinh luc va cham lam hong phep do sai so bam.
"""
import numpy as np

from dong_hoc_nguoc import giai_quy_dao

Z_VE = 0.008          # do cao mat phang ve (m) - xem docstring


def noi_suy(P, buoc=0.01):
    """Chen diem giua cac goc de duong ve day dac (moi diem cach nhau ~buoc met)."""
    P = np.asarray(P, dtype=float)
    duong = [P[0]]
    for A, B in zip(P[:-1], P[1:]):
        n = max(int(np.linalg.norm(B - A) / buoc), 1)
        for k in range(1, n + 1):
            duong.append(A + (B - A) * k / n)
    return np.array(duong)


def noi_suy_khop(q0, q1, n):
    """
    Noi suy quintic giua 2 tu the khop (van toc + gia toc hai dau = 0) - thay jtraj cua
    roboticstoolbox. Ham hinh dang s(t) = 10t^3 - 15t^4 + 6t^5.
    """
    q0, q1 = np.asarray(q0, dtype=float), np.asarray(q1, dtype=float)
    t = np.linspace(0.0, 1.0, n).reshape(-1, 1)
    return q0 + (q1 - q0) * (10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5)


def duong_thang(a=(-0.09, -0.36), b=(0.09, -0.36), z=Z_VE, n=40):
    """Doan thang tren mat phang ve: quet ngang truoc mat robot (r = 0.360..0.371 m)."""
    a, b = np.array([a[0], a[1], z]), np.array([b[0], b[1], z])
    return np.array([a + (b - a) * k / (n - 1) for k in range(n)])


def duong_tron(tam=(0.0, -0.39), r=0.06, z=Z_VE, n=60):
    """Duong tron tren mat phang ve (r = 0.330..0.450 m tinh tu truc khop 1)."""
    g = np.linspace(0.0, 2 * np.pi, n)
    return np.array([[tam[0] + r * np.sin(a), tam[1] + r * np.cos(a), z] for a in g])


def tao_kich_ban(duong_ve, n_chuyen=40, q_home=None):
    """
    HOME -> (di chuyen) -> ve het duong -> (di chuyen) -> HOME.
    Tra ve: ds_q (M,5) goc J1..J5, dang_ve (M,) bool, duong_ve (N,3) diem tham chieu.
    """
    duong_ve = np.asarray(duong_ve, dtype=float)
    q_home = np.zeros(5) if q_home is None else np.asarray(q_home, dtype=float)
    q_ve = giai_quy_dao(duong_ve, q_bat_dau=q_home)
    q_xuong = noi_suy_khop(q_home, q_ve[0], n_chuyen)
    q_len = noi_suy_khop(q_ve[-1], q_home, n_chuyen)
    ds_q = np.vstack([q_xuong, q_ve, q_len])
    dang_ve = np.array([False] * n_chuyen + [True] * len(q_ve) + [False] * n_chuyen)
    return ds_q, dang_ve, duong_ve
```

- [ ] **Step 5: Rút gọn `canhtay/quy_dao_so_6.py`**

Thay toàn bộ file bằng:

```python
"""
Quy dao ve so 6 kieu LED 7 doan (net lien: TR -> TL -> ML -> BL -> BR -> MR -> ML)
tren mat phang ve, dat trong tam voi cua canh tay v2 (tay nam ngang doc -Y).
DH v4 (J5 thap hon J4 25 mm, tool0 = tam ma kep cach J5 141.75): trong gioi han khop,
vung voi toi tren mat ban con vanh r = 0.313..0.468 -> hinh 6 0.12 x 0.12, tam (0, -0.39).
Noi suy / kich ban / cac hinh khac: xem quy_dao.py.
"""
import numpy as np

from quy_dao import Z_VE


def diem_so_6(tam=(0.0, -0.39), w=0.12, h=0.12, z=Z_VE):
    """7 diem goc cua so 6. tam = (x, y) tam hinh; w ngang theo X; h cao theo Y."""
    x0, y0 = tam[0] - w / 2, tam[1] - h / 2
    BL = (x0,     y0)
    BR = (x0 + w, y0)
    ML = (x0,     y0 + h / 2)
    MR = (x0 + w, y0 + h / 2)
    TL = (x0,     y0 + h)
    TR = (x0 + w, y0 + h)
    net_ve = [TR, TL, ML, BL, BR, MR, ML]
    return np.array([(x, y, z) for x, y in net_ve])
```

- [ ] **Step 6: Copy 3 file sang gói ROS**

```bash
cd /home/ncd/learnspaces/robot
cp canhtay/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py
for f in quy_dao.py quy_dao_so_6.py; do
  cp "canhtay/$f" "ros2_ws/src/canhtay_arm/canhtay_arm/$f"
  sed -i -E 's/^from (dong_hoc_v2|dong_hoc_nguoc|quy_dao) import/from canhtay_arm.\1 import/' \
      "ros2_ws/src/canhtay_arm/canhtay_arm/$f"
done
diff canhtay/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py   # phai RONG
```

- [ ] **Step 7: Chạy 2 bộ test — phải xanh**

```bash
cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py
source /opt/ros/jazzy/setup.bash && cd ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -v
```
Expected: `TAT CA TEST DAT.` và **toàn bộ pytest PASS** (test_khung.py không đụng tới nên vẫn xanh).
Lưu ý: `test_dong_hoc_v2.py::test_urdf_trung_bang_dh` vẫn phải xanh — đây là **phép kiểm chứng FK độc lập** thay cho test rtb vừa xoá (nó dựng pose từ XML của URDF, không dùng `fk_all`).

- [ ] **Step 8: Chứng minh gói không còn phụ thuộc thư viện số**

```bash
cd /home/ncd/learnspaces/robot
! grep -rn --include=*.py -E "roboticstoolbox|spatialmath" ros2_ws/src/canhtay_arm canhtay/dong_hoc_v2.py \
    canhtay/quy_dao.py canhtay/quy_dao_so_6.py canhtay/dong_hoc_nguoc.py canhtay/kiem_tra_v2.py && echo "SACH"
source /opt/ros/jazzy/setup.bash && cd ros2_ws && source install/setup.bash && \
  python3 -c "from canhtay_arm.dong_hoc_nguoc import ik; import numpy as np; print(np.degrees(ik([0,-0.39,0.008])).round(2))"
```
Expected: in `SACH`, rồi python **hệ thống** (không venv) in được 5 góc.

- [ ] **Step 9: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add canhtay/dong_hoc_v2.py canhtay/quy_dao.py canhtay/quy_dao_so_6.py canhtay/kiem_tra_v2.py \
        ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao.py \
        ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao_so_6.py ros2_ws/src/canhtay_arm/test/test_dong_hoc_v2.py
git commit -m "Bo roboticstoolbox/spatialmath: quy dao + noi suy quintic + quaternion thuan numpy"
```

---

## Task 3: `ik_node` dùng thuật toán giải tích

**Files:**
- Modify: `ros2_ws/src/canhtay_arm/canhtay_arm/ik_node.py`
- Modify: `ros2_ws/src/canhtay_arm/canhtay_arm/fk_node.py`

**Interfaces:**
- Consumes: `dong_hoc_nguoc.ik`, `dong_hoc_nguoc.ik_tat_ca`, `dong_hoc_nguoc.ly_do_khong_voi`, `dong_hoc_v2.quat_tu_ma_tran`.
- Produces: `ik_node.tao_trajectory(ds_q5, ds_thoi_gian) -> JointTrajectory` (**giữ nguyên chữ ký**, `ve_hinh.py` ở Task 4 dùng lại).

- [ ] **Step 1: Sửa `fk_node.py` — bỏ spatialmath**

Dòng 14: thay `from spatialmath.base import r2q` bằng:

```python
from canhtay_arm.dong_hoc_v2 import fk, TEN_KHOP, quat_tu_ma_tran
```
(và xoá dòng import `fk, TEN_KHOP` cũ ở dòng 16), rồi dòng 39:

```python
        p, quat = T[:3, 3], quat_tu_ma_tran(T[:3, :3])          # quat = [w, x, y, z]
```

- [ ] **Step 2: Sửa `ik_node.py`**

Thay phần import + thân lớp:

```python
"""
Node dong hoc NGUOC: nhan diem muc tieu (x,y,z) trong base_link tren /target_point,
giai bang THUAT TOAN GIAI TICH (dong_hoc_nguoc.py - nghiem dong, khong lap), chon nghiem
gan tu the hien tai nhat, gui JointTrajectory 1 diem toi /arm_controller/joint_trajectory.
Thu:  ros2 topic pub --once /target_point geometry_msgs/msg/PointStamped "{point: {x: 0.0, y: -0.39, z: 0.008}}"
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_arm.dong_hoc_v2 import TEN_KHOP
from canhtay_arm.dong_hoc_nguoc import ik_tat_ca, ik, ly_do_khong_voi


class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')
        self.declare_parameter('thoi_gian', 2.0)
        self.q5 = np.zeros(5)
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint, 10)
        self.create_subscription(PointStamped, '/target_point', self.cb_target, 10)
        self.get_logger().info('ik_node (giai tich) san sang, cho /target_point ...')

    def cb_joint(self, msg):
        for ten, goc in zip(msg.name, msg.position):
            if ten in TEN_KHOP:
                self.q5[TEN_KHOP.index(ten)] = goc

    def cb_target(self, msg):
        p = np.array([msg.point.x, msg.point.y, msg.point.z])
        ds = ik_tat_ca(p, self.q5[4])
        if not ds:
            self.get_logger().error(f'Muc tieu {np.round(p, 4)} khong giai duoc: {ly_do_khong_voi(p)}')
            return
        q = ik(p, self.q5)
        self.get_logger().info(
            f'muc tieu {np.round(p, 4)} -> {len(ds)} nghiem hop le, chon q (do) = {np.degrees(q).round(1)}')
        self.pub.publish(tao_trajectory([q], [self.get_parameter('thoi_gian').value]))
```

Giữ nguyên `tao_trajectory` và `main` ở cuối file.

- [ ] **Step 3: Build + chạy thử offline (không cần Gazebo)**

```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -v && \
python3 -c "
from canhtay_arm.ik_node import tao_trajectory
from canhtay_arm.dong_hoc_nguoc import ik
print(tao_trajectory([ik([0.0,-0.39,0.008])], [2.0]).joint_names)"
```
Expected: pytest toàn bộ PASS; in `['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']`.

- [ ] **Step 4: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add ros2_ws/src/canhtay_arm/canhtay_arm/ik_node.py ros2_ws/src/canhtay_arm/canhtay_arm/fk_node.py
git commit -m "ik_node dung IK giai tich (bao ro ly do khi vo nghiem); fk_node bo spatialmath"
```

---

## Task 4: Node `ve_hinh` — 3 quỹ đạo + đo sai số bám

**Files:**
- Create: `ros2_ws/src/canhtay_arm/canhtay_arm/ve_hinh.py`
- Delete: `ros2_ws/src/canhtay_arm/canhtay_arm/draw_six.py`
- Modify: `ros2_ws/src/canhtay_arm/setup.py`

**Interfaces:**
- Consumes: `quy_dao` (Task 2), `ik_node.tao_trajectory` (Task 3), `dong_hoc_v2.fk`, `TEN_KHOP`.
- Produces: entry point `ve_hinh`; topic `/quy_dao_tham_chieu` (Marker, cam) ; log bảng thống kê sai số.

**Sai số đo được ở đây là sai số BÁM của mô phỏng** (bộ điều khiển + vật lý Gazebo), **không phải** sai số thuật toán IK — cái đó đã được test chứng minh là ~1e-16 m ở Task 1. Cách đo: so vị trí `tool0` tính bằng FK từ `/joint_states` **thực đo** với vị trí `tool0` của **lệnh** nội suy tuyến tính theo thời gian.

- [ ] **Step 1: Viết `ve_hinh.py`**

```python
"""
Ve mot trong 3 hinh tren mat ban trong Gazebo va DO SAI SO BAM:
  1. giai IK giai tich toan bo quy dao (HOME -> ve -> HOME) - tuc thoi, khong lap
  2. gui MOT JointTrajectory toi arm_controller
  3. vua chay vua ghi /joint_states, sau do tinh FK va so voi lenh -> in max / RMS

Chay:  ros2 run canhtay_arm ve_hinh --ros-args -p use_sim_time:=true -p hinh:=so_6
       hinh = so_6 | thang | tron
"""
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker
from trajectory_msgs.msg import JointTrajectory

from canhtay_arm.dong_hoc_v2 import fk, TEN_KHOP
from canhtay_arm import quy_dao as qd
from canhtay_arm.quy_dao_so_6 import diem_so_6
from canhtay_arm.ik_node import tao_trajectory


def duong_theo_ten(ten, z):
    """Tra ve duong ve (N,3) theo ten hinh."""
    if ten == 'so_6':
        return qd.noi_suy(diem_so_6(z=z))
    if ten == 'thang':
        return qd.duong_thang(z=z)
    if ten == 'tron':
        return qd.duong_tron(z=z)
    raise ValueError(f"hinh phai la so_6 | thang | tron, nhan duoc '{ten}'")


class VeHinh(Node):
    def __init__(self):
        super().__init__('ve_hinh')
        self.declare_parameter('hinh', 'so_6')
        self.declare_parameter('dt', 0.08)
        self.declare_parameter('z', qd.Z_VE)
        self.declare_parameter('n_chuyen', 40)
        self.declare_parameter('do_sai_so', True)
        self.mau = []                     # (t giay, q5) doc tu /joint_states
        self.pub_traj = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.pub_ref = self.create_publisher(Marker, '/quy_dao_tham_chieu', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint, 50)

    def cb_joint(self, msg):
        q = np.zeros(5)
        co = False
        for ten, goc in zip(msg.name, msg.position):
            if ten in TEN_KHOP:
                q[TEN_KHOP.index(ten)] = goc
                co = True
        if co:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.mau.append((t, q))

    def marker(self, duong):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.ns, m.id, m.type, m.action = 'tham_chieu', 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.005
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.55, 0.0, 1.0
        m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in duong]
        return m

    def chay(self):
        ten = self.get_parameter('hinh').value
        dt = self.get_parameter('dt').value
        z = self.get_parameter('z').value
        duong = duong_theo_ten(ten, z)
        ds_q, dang_ve, duong_ve = qd.tao_kich_ban(duong, n_chuyen=self.get_parameter('n_chuyen').value)
        moc = np.array([(i + 1) * dt for i in range(len(ds_q))])
        self.get_logger().info(f"hinh '{ten}': {len(duong_ve)} diem ve, {len(ds_q)} buoc, "
                               f"tong {moc[-1]:.1f} s (IK giai tich, sai so thuat toan ~1e-16 m)")

        rclpy.spin_once(self, timeout_sec=1.0)          # cho publisher ket noi controller
        self.pub_ref.publish(self.marker(duong_ve))
        self.mau.clear()
        t0 = self.gio()
        self.pub_traj.publish(tao_trajectory(ds_q, list(moc)))
        self.get_logger().info('Da gui quy dao, dang chay va ghi /joint_states ...')

        if not self.get_parameter('do_sai_so').value:
            self.cho(moc[-1] + 1.0, t0)
            return
        self.cho(moc[-1] + 1.5, t0)
        self.bao_cao(ds_q, moc, t0, ten)

    def gio(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cho(self, giay, t0):
        while rclpy.ok() and self.gio() - t0 < giay:
            rclpy.spin_once(self, timeout_sec=0.05)

    def bao_cao(self, ds_q, moc, t0, ten):
        """So FK(/joint_states thuc do) voi FK(lenh noi suy theo thoi gian)."""
        mau = [(t - t0, q) for t, q in self.mau if 0.0 <= t - t0 <= moc[-1]]
        if len(mau) < 10:
            self.get_logger().warn(f'Chi ghi duoc {len(mau)} mau /joint_states - '
                                   'Gazebo chua chay? (can -p use_sim_time:=true)')
            return
        sai, lech_khop = [], np.zeros(5)
        for t, q_do in mau:
            q_lenh = np.array([np.interp(t, moc, ds_q[:, j]) for j in range(5)])
            sai.append(np.linalg.norm(fk(q_do)[:3, 3] - fk(q_lenh)[:3, 3]))
            lech_khop = np.maximum(lech_khop, np.abs(q_do - q_lenh))
        sai = np.array(sai)
        self.get_logger().info(
            f"=== SAI SO BAM - hinh '{ten}' ({len(mau)} mau) ===\n"
            f"  vi tri tool0: max = {sai.max() * 1000:7.3f} mm | RMS = "
            f"{np.sqrt((sai ** 2).mean()) * 1000:7.3f} mm\n"
            f"  lech goc khop lon nhat (do): {np.degrees(lech_khop).round(2)}\n"
            f"  (sai so nay la cua BO DIEU KHIEN + vat ly Gazebo; sai so cua thuat toan IK ~1e-16 m)")


def main():
    rclpy.init()
    node = VeHinh()
    try:
        node.chay()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

- [ ] **Step 2: Xoá `draw_six.py` và cập nhật `setup.py`**

```bash
cd /home/ncd/learnspaces/robot && git rm ros2_ws/src/canhtay_arm/canhtay_arm/draw_six.py
```

Trong `setup.py`, thay dòng entry point:

```python
            've_hinh = canhtay_arm.ve_hinh:main',
```
(bỏ dòng `'draw_six = canhtay_arm.draw_six:main',`)

- [ ] **Step 3: Thêm test cho phần thuần tính toán của node**

Thêm vào `ros2_ws/src/canhtay_arm/test/test_dong_hoc_nguoc.py`:

```python
def test_ve_hinh_duong_theo_ten():
    from canhtay_arm.ve_hinh import duong_theo_ten
    from canhtay_arm import quy_dao as qd
    for ten, n in (('so_6', 55), ('thang', 40), ('tron', 60)):
        d = duong_theo_ten(ten, qd.Z_VE)
        assert d.shape == (n, 3), (ten, d.shape)
        assert np.allclose(d[:, 2], qd.Z_VE)
        assert all(dhn.voi_toi(p) for p in d), ten
    with pytest.raises(ValueError):
        duong_theo_ten('hinh_la', qd.Z_VE)
```

- [ ] **Step 4: Build + test**

```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -v && ros2 pkg executables canhtay_arm
```
Expected: toàn bộ PASS; `ros2 pkg executables` liệt kê `fk_node`, `ik_node`, `ve_hinh` (không còn `draw_six`).

- [ ] **Step 5: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add ros2_ws/src/canhtay_arm/canhtay_arm/ve_hinh.py ros2_ws/src/canhtay_arm/setup.py \
        ros2_ws/src/canhtay_arm/test/test_dong_hoc_nguoc.py
git add -u ros2_ws/src/canhtay_arm/canhtay_arm/draw_six.py
git commit -m "Node ve_hinh: 3 quy dao (so 6 / thang / tron) + do sai so bam, thay draw_six"
```

---

## Task 5: Gazebo — chỉnh độ lợi điều khiển vị trí & kiểm chứng thật

**Files:**
- Modify: `ros2_ws/src/canhtay_arm/config/controllers.yaml`
- Modify: `ros2_ws/src/canhtay_arm/launch/gazebo.launch.py`

**Interfaces:**
- Consumes: `ve_hinh` (Task 4).
- Produces: tham số `controller_manager.position_proportional_gain`; launch arg `rviz` (mặc định `false`).

**Bối cảnh:** `gz_ros2_control` không đặt thẳng vị trí khớp — nó chạy **P-control ra vận tốc**: `v = position_proportional_gain × (lệnh − thực)`, tham số khai trên node `controller_manager`, **mặc định 0.1** (rất nhỏ → hằng số thời gian ~10 s → tay bám cực trễ). Task này đo trước, chỉnh sau.

- [ ] **Step 1: Thêm arg `rviz` vào `gazebo.launch.py`**

Thêm import và các dòng sau (giữ nguyên phần còn lại):

```python
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
```

Trong `generate_launch_description`, sau dòng `world_file = ...`:

```python
    rviz_config = os.path.join(pkg, 'rviz', 'canhtay.rviz')
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
                parameters=[{'use_sim_time': True}], output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')))
```

và trong `LaunchDescription([...])` thêm `DeclareLaunchArgument('rviz', default_value='false', description='mo RViz kem Gazebo')` ở đầu danh sách và `rviz` ở cuối.

- [ ] **Step 2: Chạy Gazebo và ĐO độ lợi mặc định (trước khi sửa)**

```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && source install/setup.bash
ros2 launch canhtay_arm gazebo.launch.py
# terminal khac (nho source lai):
ros2 control list_controllers                                  # 3 controller phai la "active"
ros2 param get /controller_manager position_proportional_gain  # ghi lai gia tri mac dinh
ros2 run canhtay_arm ve_hinh --ros-args -p use_sim_time:=true -p hinh:=thang
```
Expected: node in bảng `=== SAI SO BAM - hinh 'thang' ===`. **Ghi lại con số `max` / `RMS`** — nếu độ lợi mặc định là 0.1 thì sai số sẽ rất lớn (hàng chục mm trở lên) và tay nhìn thấy rõ là bò theo sau.

- [ ] **Step 3: Đặt độ lợi trong `controllers.yaml`**

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    # gz_ros2_control dieu khien khop vi tri bang P-control ra van toc:
    #   van toc = position_proportional_gain * (lenh - thuc).  Mac dinh 0.1 -> bam rat tre.
    # Dat 20 -> hang so thoi gian ~0.05 s, du nhanh cho buoc quy dao dt = 0.08 s.
    position_proportional_gain: 20.0
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
```
(giữ nguyên phần còn lại của file)

- [ ] **Step 4: Chạy lại và so sánh**

```bash
# tat Gazebo cu (Ctrl-C), build lai roi chay lai:
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash
ros2 launch canhtay_arm gazebo.launch.py rviz:=true
# terminal khac:
ros2 param get /controller_manager position_proportional_gain    # phai la 20.0
ros2 run canhtay_arm fk_node --ros-args -p use_sim_time:=true &
for h in thang tron so_6; do
  ros2 run canhtay_arm ve_hinh --ros-args -p use_sim_time:=true -p hinh:=$h
done
```
Expected: sai số bám giảm rõ rệt so với Step 2; trong RViz thấy `/tool_trace` (xanh, từ `fk_node`) **trùng** `/quy_dao_tham_chieu` (cam). **Ghi lại 3 cặp số max/RMS** để đưa vào README ở Task 6.

Nếu sai số vẫn lớn (> 5 mm) hoặc tay rung: thử `position_proportional_gain` 10 / 50, hoặc tăng `dt` lên 0.12 s. Chọn giá trị nhỏ nhất cho sai số đạt yêu cầu mà không rung, **ghi lại lý do chọn** trong comment YAML.

- [ ] **Step 5: Kiểm IK 1 điểm và điểm ngoài vùng trên Gazebo**

```bash
ros2 run canhtay_arm ik_node --ros-args -p use_sim_time:=true &
ros2 topic pub --once /target_point geometry_msgs/msg/PointStamped "{point: {x: 0.06, y: -0.42, z: 0.008}}"
ros2 topic pub --once /target_point geometry_msgs/msg/PointStamped "{point: {x: 0.0, y: -0.60, z: 0.0}}"
ros2 run tf2_ros tf2_echo base_link tool0        # so voi diem dat
```
Expected: điểm 1 → log `2 nghiem hop le` (hoặc 1), tay di chuyển tới, `tf2_echo` khớp điểm đặt trong sai số của Step 4; điểm 2 → log `khong giai duoc: xa qua tam voi (can 0.4xx m <= 0.344 m tinh tu J3)`, tay **đứng yên**.

- [ ] **Step 6: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add ros2_ws/src/canhtay_arm/config/controllers.yaml ros2_ws/src/canhtay_arm/launch/gazebo.launch.py
git commit -m "Gazebo: dat position_proportional_gain cho gz_ros2_control, them arg rviz cho gazebo.launch.py"
```

---

## Task 6: README + kiểm tra tổng

**Files:**
- Modify: `ros2_ws/src/canhtay_arm/README.md`
- Test: toàn bộ

- [ ] **Step 1: Viết mục thuật toán vào README**

Chèn **sau** mục "Bảng DH", trước mục "Tên frame / joint":

```markdown
## Thuật toán động học

**Động học thuận (FK)** — `dong_hoc_v2.py`: nhân lần lượt 10 ma trận Modified DH
`T = Rx(α)·Tx(a)·Rz(θ)·Tz(d)`; `fk_all(q)` trả 10 ma trận tích luỹ, `fk(q)` là pose `tool0`.
Đối chiếu độc lập với URDF bằng `test_urdf_trung_bang_dh` (dựng pose từ chính XML của URDF).

**Động học ngược (IK)** — `dong_hoc_nguoc.py`: **nghiệm đóng giải tích**, thuần numpy,
mọi hằng số **suy ra từ `DH_ROWS`** (không chép tay). Ba nhận xét rút bài toán:

1. `q1` quay quanh Z ⇒ chỉ **xoay mặt phẳng** chứa cả cánh tay.
2. `q2` khoá + hàng 5–8 đều `α = 0` ⇒ phần còn lại là **chuỗi phẳng**. (Modified DH đặt
   `Tx(a)` **trước** `Rz(θ)` nên `q3` quay đoạn **J3→J4**, còn J3 đứng yên vì `q2` khoá.)
3. Trục của `q5` nằm **trong** mặt phẳng ⇒ `q5` **không đổi vị trí** `tool0` ⇒ IK chỉ ràng
   buộc vị trí, `q5` tự do (xoay dụng cụ quanh trục của nó).

⇒ Bài toán **2R phẳng** gốc tại J3: `L1 = 0.2` (J3→J4), `L2 = hypot(d10, a8) = 0.143938`
(J4→tool0, lệch góc `PHI0 = −10.0022°`), gốc J3 tại `(0.2, 0)`, vai cao `S_Z = 0.2155`.

```
q1   = atan2(px, −py)                     [+π cho nhánh "sau"]
ws   = p·u − 0.2 ,  wh = pz − 0.2155      u = (sin q1, −cos q1, 0)
cosδ = (ws² + wh² − L1² − L2²) / (2·L1·L2)     |cosδ| > 1 → ngoài tầm với
δ    = ±acos(cosδ)                        2 nhánh khuỷu
α    = atan2(wh, ws) − atan2(L2·sinδ, L1 + L2·cosδ)
q3   = −α ,  q4 = PHI0 − δ
```

Tối đa **4 nghiệm** (2 mặt phẳng × 2 khuỷu); `ik_tat_ca()` lọc `GIOI_HAN`, `ik()` chọn
nghiệm **gần tư thế hiện tại nhất** nên quỹ đạo liên tục. Sai số `FK(IK(p)) − p` đo trên
2000 điểm: **< 1e-9 m** (thực tế ~1e-16). Nhanh hơn `ikine_LM` cũ khoảng **350×** và
**không bao giờ thất bại do hội tụ** — chỉ báo vô nghiệm khi thật sự ngoài vùng.

**Vùng với tới** trên mặt phẳng vẽ (trong `GIOI_HAN`): vành `r = 0.313…0.468 m`
(khuỷu "dưới") / `0.368…0.468 m` (khuỷu "trên"). Vẽ ở `z = 0.008 m` chứ không phải 0 vì
`tool0` là **tâm má kẹp**, mép dưới má kẹp thấp hơn 7 mm — vẽ ở 0 sẽ đâm vào mặt bàn.
```

- [ ] **Step 2: Sửa các mục đã cũ trong README**

- Mục **Cài đặt**: xoá hướng dẫn `pip3 install roboticstoolbox-python spatialmath-python` và toàn bộ đoạn "Nếu python hệ thống bị lỗi import roboticstoolbox… dùng `canhtay/venv/bin/python`". Thay bằng: gói **chỉ cần numpy + rclpy**, chạy thẳng `ros2 run canhtay_arm ...`. Giữ dòng `sudo apt install ros-jazzy-gz-ros2-control` nhưng ghi rõ **đã cài trong máy này**.
- Mục **Chạy / 1. RViz**: sửa `tf2_echo base_link tool0` từ `[0, -0.6, 0.2175]` (số v3 cũ) thành **`[0, -0.54175, 0.1905]`**.
- Mục **Chạy / 5**: đổi `draw_six` → `ve_hinh` với 3 hình:
  ```bash
  ros2 run canhtay_arm ve_hinh --ros-args -p use_sim_time:=true -p hinh:=so_6   # so_6 | thang | tron
  ```
  và ghi **bảng số liệu sai số bám đo được ở Task 5** (3 dòng: hình, max mm, RMS mm, `position_proportional_gain` đã dùng).
- Mục **Chạy / 2. Gazebo**: thêm `ros2 launch canhtay_arm gazebo.launch.py rviz:=true`.
- Mục **Cách chỉnh bảng DH**: cập nhật danh sách file phải copy thành **4 file** (`dong_hoc_v2.py`, `dong_hoc_nguoc.py`, `quy_dao.py`, `quy_dao_so_6.py`) với đúng lệnh `sed` ở Task 1/2.
- Mục **Giả định / ghi chú**: sửa câu "`tool0` vẫn là điểm cách khớp 5 đúng 0.2 m" thành **0.14175 m (tâm má kẹp)**; bỏ câu về bút.

- [ ] **Step 3: Chạy toàn bộ kiểm tra**

```bash
cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py
freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "FAIL|TAT CA"
source /opt/ros/jazzy/setup.bash && cd ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -v && \
python3 -m pytest src/canhtay_arm/test -v         # python HE THONG cung phai chay duoc
```
Expected: `TAT CA TEST DAT.`; CAD `TAT CA TEST DAT.`; pytest **toàn bộ PASS ở cả 2 trình python**.

- [ ] **Step 4: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add ros2_ws/src/canhtay_arm/README.md
git commit -m "README: mo ta thuat toan FK/IK giai tich, lenh ve_hinh, so lieu sai so bam Gazebo"
```

---

## Verification (tổng kết)

| Hạng mục | Lệnh | Kỳ vọng |
|---|---|---|
| Bảng DH không đổi | `git diff main -- canhtay/dong_hoc_v2.py \| grep DH_ROWS -A 12` | không có dòng nào trong `DH_ROWS` bị sửa |
| Hằng số suy từ DH | `pytest …/test_dong_hoc_nguoc.py::test_hang_so_suy_tu_bang_dh` | khớp giá trị đo trực tiếp từ FK tới 1e-12 |
| IK đúng | `pytest …::test_fk_cua_ik_tra_ve_dung_diem` | `FK(IK(p)) = p`, sai số < 1e-9 m trên 2000 điểm |
| IK trong giới hạn | `pytest …::test_moi_nghiem_nam_trong_gioi_han` | mọi nghiệm nằm trong `GIOI_HAN`, `q2 = 0` |
| Chọn nhánh liên tục | `pytest …::test_chon_nhanh_lien_tuc_tren_quy_dao` | bước góc < 10° trên đường tròn 60 điểm |
| Ngoài vùng | `pytest …::test_diem_ngoai_vung_tra_ve_rong` | 0 nghiệm + `RuntimeError` có lý do |
| 3 quỹ đạo | `pytest …/test_dong_hoc_v2.py::test_ba_quy_dao_giai_duoc_va_trong_gioi_han` | cả 3 giải được, sai số < 1e-9 m |
| Không còn thư viện số | `grep -rn "roboticstoolbox\|spatialmath" ros2_ws/src/canhtay_arm` | **không có kết quả** |
| Chạy bằng python hệ thống | `python3 -m pytest src/canhtay_arm/test -v` | toàn bộ PASS (không cần venv) |
| URDF ⇄ DH | `pytest …::test_urdf_trung_bang_dh` | trùng tới 1e-9 — phép kiểm FK độc lập |
| Khung cơ khí | `pytest …/test_khung.py -v` | toàn bộ PASS (không đụng tới) |
| Gazebo chạy | `ros2 launch canhtay_arm gazebo.launch.py` + `ros2 control list_controllers` | 3 controller `active` |
| Bám quỹ đạo | `ros2 run canhtay_arm ve_hinh -p hinh:=thang/tron/so_6` | in bảng sai số; max < 5 mm sau khi chỉnh độ lợi |
| Vết trùng tham chiếu | RViz với `rviz:=true` | `/tool_trace` (xanh) chồng `/quy_dao_tham_chieu` (cam) |
| IK 1 điểm | `ros2 topic pub --once /target_point …` | tay tới đúng điểm; điểm ngoài vùng → log lý do, tay đứng yên |

## Rủi ro đã lường & cách xử lý

1. **`position_proportional_gain` mặc định 0.1 quá nhỏ** → tay bám rất trễ, sai số hàng chục mm. Task 5 đo trước/sau và đặt giá trị (khởi điểm 20.0); nếu rung thì giảm dần, nếu vẫn trễ thì tăng `dt`.
2. **Má kẹp đâm mặt bàn** → dùng `Z_VE = 0.008` cho cả 3 hình. Nếu Gazebo vẫn báo tiếp xúc, tăng lên 0.012 (vẫn nằm gọn trong vùng với tới, đã kiểm ở `z = 0.008`; chênh 4 mm không đổi kết luận).
3. **Nhảy nhánh khuỷu giữa quỹ đạo** → `ik()` chọn nghiệm gần tư thế trước nhất; `test_chon_nhanh_lien_tuc_tren_quy_dao` chốt bước góc < 10°. Nếu một hình mới bị nhảy, siết ngưỡng và cân nhắc thêm điểm nội suy.
4. **Mất phép đối chứng FK của roboticstoolbox** (2 test bị xoá) → bù bằng `test_urdf_trung_bang_dh` (dựng pose từ XML URDF — thật sự độc lập với `fk_all`) và bằng `test_fk_cua_ik_tra_ve_dung_diem` (IK là đường tính hoàn toàn khác FK).
5. **4 file phải đồng bộ 2 nơi** → mỗi task kết thúc bằng `diff`; `dong_hoc_v2.py` phải `diff` **rỗng**, 3 file kia chỉ lệch đúng dòng `import`.
6. **`msg.header.stamp` bằng 0 khi không dùng sim time** → `ve_hinh` cảnh báo `Chi ghi duoc N mau ... can -p use_sim_time:=true` thay vì báo cáo số rác.
7. **Singularity tay duỗi thẳng** (`cosδ = ±1`) → `np.clip` chặn NaN; tại đúng biên chỉ còn 1 nghiệm (δ = 0), `ik_tat_ca` vẫn trả về hợp lệ. Không làm Jacobian nên không có phân tích độ đo kỳ dị — đúng phạm vi đã chốt.
