# Bảng DH kiểu DHViz (Modified DH / Craig) cho động học ngược canhtay_nhom7 — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> **Repo này:** user chỉ cho **1 subagent / plan** (memory `mot-subagent-cho-moi-plan`). Subagent chạy tuần tự Task 1→3 và trả báo cáo bằng text (harness chặn subagent ghi file báo cáo). Sau đó controller tự chạy lại test và xem hình, log Gazebo một cách độc lập.
> Plan nằm ở `docs/superpowers/plans/` (khi commit phải `git add -f`).

**Goal:** Đổi bảng DH trong `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` từ Standard DH sang **Modified DH (Craig)**, đúng quy ước DHViz: gõ thẳng bảng vào DHViz là dựng lại đúng canhtay_nhom7. Làm lại các file giải thích, README và hình 1 theo bảng mới. Kiểm sai số đầy đủ, kể cả chạy lại Gazebo thật.

**Architecture:**
- Bảng mới lấy bằng cách **đổi thẳng** bảng Standard DH cũ:
  - cặp (d, θ) giữ nguyên hàng;
  - cặp (α, a) dời xuống hàng sau;
  - thêm hàng 7 cố định đặt gốc khung 7 ở đầu bút.
- Vì là cùng một cánh tay, IK, nút, vận tốc và bản tin gửi Gazebo giữ nguyên tới mức sai số số học. Plan chứng minh điều đó bằng test và bằng so quỹ đạo trước / sau.
- Toàn văn mọi thay đổi nằm trong plan: các bản vá `diff -u` và toàn văn `GIAI_THICH_DONG_HOC_NGUOC.md`. Tất cả đã áp và chạy thử trên bản sao ngày 08/10/2026: 92 test pass, 2 lệnh doctest in `moi vi du dung`.

**Tech Stack:** Python 3.12, numpy, scipy, matplotlib 3.10 (Agg), pytest, doctest, `patch` (GNU), ROS 2 Jazzy + Gazebo (gz sim) cho Task 3.

**Spec:** `docs/superpowers/specs/2026-10-08-bang-dh-dhviz-nhom7-design.md` (user duyệt 08/10/2026).

---

## Context

User (08/10/2026): "hình như bảng DH hiện tại đang dùng trong động học ngược không phải là bảng DH cánh tay nếu dựng trên DHVIZ, hãy tham khảo các bảng DH trước đây rồi làm lại file động học ngược kèm các file giải thích bằng bảng DH trên DHVIZ giúp t". Sau đó user dặn thêm: "nhớ hãy test lại xem có bị sai số không nhé, hãy test lại đảm bảo".

Đã đo 08/10/2026:
- Gõ 6 hàng Standard DH hiện tại vào DHViz (DHViz luôn dùng Craig) thì ở q = 0 đầu bút ra (159.785, 102.782, 205.013) mm; tay thật ở (33.242, 18.429, 428.230) mm.
- Bảng Craig đổi thẳng: đầu bút lệch bảng cũ 1.3e-13 mm trên 3000 tư thế.
- z của khung i trùng trục khớp i trong URDF và đúng như `goi_gui_ban/gazebo_ros2/topic/GOC_KHOP.md`: lệch ≤ 0.0018°, gốc khung cách trục ≤ 0.0012 mm.

## Global Constraints

- **Chỉ tạo/sửa trong `canhtay_nhom7/dong_hoc_nguoc/`:**
  - sửa `dong_hoc_nguoc.py`, `test_dong_hoc_nguoc.py`, `ve_hinh_giai_thich.py`, `test_giai_thich.py`, `GIAI_THICH_DONG_HOC_NGUOC.md`, `TRUYEN_NHAN_GAZEBO.md`, `README.md`;
  - vẽ lại 4 PNG trong `hinh_giai_thich/`;
  - tạo thư mục mới `kiem_chung/craig_08_10/`.
- **Không sửa** `xem_sai_so.py`, `kiem_gazebo_tdbao.py`, `test_xem_sai_so.py`, `test_kiem_gazebo_tdbao.py`, `test_truyen_nhan_gazebo.py`, bất kỳ file nào đã có trong `kiem_chung/`, gói `canhtay_nhom7/ros2/`, URDF.
- Tạo/sửa file **bằng cách trích khối từ chính file plan này** (lệnh ở Task 1 Step 1). Không gõ lại tay. Sau mỗi lần ghi, md5 phải đúng số ghi trong plan.
- Comment / docstring `.py` không dấu; chữ trong `.md` có dấu (đã có sẵn trong bản vá).
- Số test: mốc **89** → sau Task 1: 5 test của 2 file giải thích đỏ (`5 failed, 87 passed`) → sau Task 2: **92 passed**.
- **Gazebo (Task 3):**
  - chạy headless trên domain trống trong 81–89, `GZ_PARTITION=kiem_craig`;
  - **không đụng** domain 2 (phiên Gazebo của user đang chạy) hay domain của phiên Claude khác;
  - chạy từ **bản sao** `dong_hoc_nguoc/` trong scratchpad, để `kiem_gazebo_tdbao.py` không ghi đè bằng chứng 06/10 mà 2 file giải thích đang dẫn.
- Lệnh không được chứa `rm -f` lồng trong `bash -c` (harness chặn). Lệnh dài thì chạy `run_in_background`, chờ bằng `timeout N bash -c "until ...; do sleep 5; done"`.
- Chỉ commit khi user đồng ý.

## Review Focus

1. **Bảng mới mô tả cánh tay khác bảng cũ** (đổi sai một cột / một hàng). Ghim: `test_bang_craig_cung_canh_tay_voi_bang_chuan_cu` (bảng cũ chép trong test, công thức Standard viết riêng, ≤ 1e-9 mm), `test_bang_dh_khop_urdf_goc` (≤ 0.05 mm, đo 0.017).
2. **Khung không nằm trên trục khớp như DHViz vẽ / ngược chiều trục URDF** (góc gửi đi phải đổi dấu). Ghim: `test_khung_craig_nam_tren_truc_khop_urdf`.
3. **Bảng gõ vào DHViz (m, rad) sai đơn vị / làm tròn quá thô.** Ghim: `test_bang_dhviz_go_vao_ra_dung_diem_cuoi` (công thức Craig viết riêng, ≤ 0.001 mm, dấu hiệu q = 0).
4. **Chỉ số khung lệch khi đổi quy ước** (Jacobi lấy `K[0..3]` thay vì `K[1..4]`, hướng bút z₄ thay vì z₅). Ghim: `test_jacobi_khop_sai_phan`, `test_q0_la_dang_base_kim_chia_len` (z₅), so quỹ đạo Task 1 Step 5.
5. **File giải thích nói sai sau khi code đổi số dòng.** Ghim: `test_giai_thich.py` (≥ 76 liên kết, ≥ 19 trích, ≥ 134 doctest), `test_truyen_nhan_gazebo.py`; Task 1 Step 4 cho thấy 5 test này đỏ khi chỉ sửa code.

---

## File Structure

```
canhtay_nhom7/dong_hoc_nguoc/
  dong_hoc_nguoc.py              SUA  BANG_DH_DO 7 hang Craig, _A_dh, khung_dh (8 khung), diem_cuoi, jacobi, bang_dhviz()
  test_dong_hoc_nguoc.py         SUA  [6] -> [7], z4 -> z5, +3 test (cung canh tay / khung tren truc / bang DHViz)
  ve_hinh_giai_thich.py          SUA  hinh 1: 8 goc khung o0..o7, z5 = huong but
  hinh_giai_thich/*.png          VE LAI
  test_giai_thich.py             SUA  nguong >= 76 lien ket, >= 134 doctest
  GIAI_THICH_DONG_HOC_NGUOC.md   GHI LAI  Phan 1 theo Craig + muc DHViz + vi sao bang cu ra sai; so dong moi
  TRUYEN_NHAN_GAZEBO.md          SUA  so dong tro vao dong_hoc_nguoc.py
  README.md                      SUA  muc 3 bang Craig + bang DHViz + bang kiem; 92 test; (Task 3) 2 cho ket qua Gazebo
  kiem_chung/craig_08_10/        TAO  log + anh Gazebo chay lai voi bang moi
```

**[TESTIK]** (`<DICH>` = 1 file test hoặc `.`):
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg \
  bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest <DICH> -q -p no:cacheprovider 2>&1 | tail -15"
```

`S` = scratchpad của phiên thực thi. `PLAN=/home/ncd/learnspaces/robot/docs/superpowers/plans/2026-10-08-bang-dh-dhviz-nhom7.md`.

---

### Task 1: Code — bảng Craig + test sai số

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py` (bản vá A)
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (bản vá B)
- Scratch: `$S/quy_dao_sdh.npz`, `$S/so_quy_dao.py`, `$S/va/*.diff`

**Interfaces:**
- Produces (Task 2, 3 dùng):
  - `dh.BANG_DH_DO` (7×4: α_{i-1} độ, a_{i-1} mm, d_i mm, θ_i lệch độ);
  - `dh._A_dh(i, q)` (i = 0..6);
  - `dh.khung_dh(q6)` → list 8 ma trận 4×4 (khung 0..7; khung 7 = đầu bút; z₅ = `K[5][:3, 2]` = hướng bút);
  - `dh.diem_cuoi(q4)`, `dh.jacobi(q4)` (khung 1..4);
  - `dh.bang_dhviz()` → mảng 7×4 (rad, m, m, rad), làm tròn 6 chữ số.
- Không đổi: mọi hàm từ `dong_hoc_nguoc()` trở xuống (dòng 146 trở đi = dòng 133 cũ trở đi, +13).

- [ ] **Step 0: Kiểm mốc + lưu quỹ đạo cũ**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && md5sum dong_hoc_nguoc.py test_dong_hoc_nguoc.py ve_hinh_giai_thich.py \
  test_giai_thich.py GIAI_THICH_DONG_HOC_NGUOC.md TRUYEN_NHAN_GAZEBO.md README.md xem_sai_so.py kiem_gazebo_tdbao.py \
  test_truyen_nhan_gazebo.py kiem_chung/kiem.log kiem_chung/tdbao_tcp.npy kiem_chung/xem_sai_so_gazebo.png kiem_chung/xem_sai_so_bam.png
```
Expected (khác thì DỪNG, báo controller):
```
226f5d5760d364cd66a294d9d7e15551  dong_hoc_nguoc.py
4bbc7713fe279a3e0fc1c8fe0fd0c8ed  test_dong_hoc_nguoc.py
81fda17f77d1445cc1b796410ce2ad98  ve_hinh_giai_thich.py
62ef759b9409644dc61f97a77e89c8ac  test_giai_thich.py
14091cb0e07da06b6eed88f35d194fd7  GIAI_THICH_DONG_HOC_NGUOC.md
ff916172166804e3a4d4d745e1e3d03d  TRUYEN_NHAN_GAZEBO.md
525bb49874a4804a30d5fcce2a387dd8  README.md
acdf1a358be7723a52c340f07fc4684d  xem_sai_so.py
06191a48d214f079e674081117409831  kiem_gazebo_tdbao.py
6f2d92e9b286a088da75e34f2edccecd  test_truyen_nhan_gazebo.py
```
Ghi lại 4 md5 của `kiem_chung/` vào báo cáo; Task 3 Step 7 so lại. Rồi chạy [TESTIK] với `.`: `89 passed`. Lưu quỹ đạo tính bằng bảng cũ:
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH python3 -c "
import numpy as np, dong_hoc_nguoc as dh
qd = dh.lap_quy_dao()
np.savez('$S/quy_dao_sdh.npz', P=qd.P, t=qd.t, Q=qd.Q, Qd=qd.Qd, doan_manh=qd.doan_manh, doan_s=qd.doan_s, lech=qd.lech_noi_suy)
print(len(qd.P), round(qd.lech_noi_suy, 4))"
```
Expected: `404 0.0049`.

- [ ] **Step 1: Trích mọi bản vá + file từ plan ra `$S/va/`**

```bash
mkdir -p $S/va && python3 - "$PLAN" "$S/va" <<'EOF'
import re, sys
plan = open(sys.argv[1], encoding='utf-8').read()
khoi = re.findall(r'^````(?:diff|markdown|python) (\S+)\n(.*?)^````$', plan, re.M | re.S)
for ten, than in khoi:
    open('%s/%s' % (sys.argv[2], ten), 'w', encoding='utf-8').write(than)
    print(ten, than.count('\n'), 'dong')
EOF
```
Expected: đúng 9 dòng, theo thứ tự:
- `test_dong_hoc_nguoc.py.diff 100`
- `dong_hoc_nguoc.py.diff 131`
- `so_quy_dao.py 24`
- `ve_hinh_giai_thich.py.diff 65`
- `test_giai_thich.py.diff 20`
- `TRUYEN_NHAN_GAZEBO.md.diff 58`
- `README.md.diff 109`
- `GIAI_THICH_DONG_HOC_NGUOC.md 1160`
- `them_dong_readme.py 24`

Bản vá A (test), viết test trước:

````diff test_dong_hoc_nguoc.py.diff
--- test_dong_hoc_nguoc.py
+++ test_dong_hoc_nguoc.py
@@ -1,5 +1,6 @@
-"""dong_hoc_nguoc.py (canhtay_nhom7): bang DH dung voi URDF, IK dung + trong gioi han, vien chu Arial = phuong trinh
-dung co/vi tri/chieu, quy dao tron, ban tin du 6 khop, gui that qua DDS."""
+"""dong_hoc_nguoc.py (canhtay_nhom7): bang DH kieu DHViz (Craig) dung voi URDF + bang Standard DH cu, IK dung +
+trong gioi han, vien chu Arial = phuong trinh dung co/vi tri/chieu, quy dao tron, ban tin du 6 khop, gui that
+qua DDS."""
 import math
 import os
 import re
@@ -45,13 +46,85 @@
     lech = 0.0
     for _ in range(3000):
         q = rng.uniform(-math.pi / 2, math.pi / 2, 6)
-        lech = max(lech, np.linalg.norm(dh.khung_dh(q)[6][:3, 3] - _fk_urdf(chuoi, q)))
-    assert lech < 0.05, lech                                # do 06/10/2026: 0.017 mm
+        lech = max(lech, np.linalg.norm(dh.khung_dh(q)[7][:3, 3] - _fk_urdf(chuoi, q)))
+    assert lech < 0.05, lech                                # do 06/10 + 08/10/2026: 0.017 mm
 
 
 def test_q0_la_dang_base_kim_chia_len():
     assert np.allclose(dh.diem_cuoi(np.zeros(4)), [33.242, 18.429, 428.230], atol=0.01)
-    assert np.allclose(dh.khung_dh(np.zeros(6))[4][:3, 2], [0.0, 0.0, 1.0], atol=1e-6)   # z4 = huong kim
+    assert np.allclose(dh.khung_dh(np.zeros(6))[5][:3, 2], [0.0, 0.0, 1.0], atol=1e-6)   # z5 = huong kim
+
+
+# Bang Standard DH cu (06/10/2026: theta_lech do, d mm, a mm, alpha do; Rz Tz Tx Rx) - chep nguyen de chung minh
+# bang Craig moi la CUNG canh tay (chi doi cach dat khung), khong phai canh tay khac.
+BANG_CHUAN_CU = np.array([
+    [0.000000, 92.5970, 10.6250, -90.0],
+    [-89.796704, 0.0, 77.7865, 0.0],
+    [-0.203296, 0.0, 101.9860, 0.0],
+    [90.000000, 15.5630, 27.2950, 90.0],
+    [-91.910309, 70.6860, 13.0722, 90.0],
+    [100.490408, 5.0468, 86.6229, 0.0],
+])
+
+
+def _Rx(g):
+    c, s = math.cos(g), math.sin(g)
+    return np.array([[1.0, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])
+
+
+def _Rz(g):
+    c, s = math.cos(g), math.sin(g)
+    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]])
+
+
+def _T(x=0.0, z=0.0):
+    T = np.eye(4)
+    T[0, 3], T[2, 3] = x, z
+    return T
+
+
+def test_bang_craig_cung_canh_tay_voi_bang_chuan_cu():
+    rng = np.random.default_rng(2)
+    lech = 0.0
+    for _ in range(3000):
+        q = rng.uniform(-math.pi / 2, math.pi / 2, 6)
+        T = np.eye(4)
+        for (th, d, a, al), qi in zip(BANG_CHUAN_CU, q):     # Standard: Rz(theta) Tz(d) Tx(a) Rx(alpha)
+            T = T @ _Rz(math.radians(th) + qi) @ _T(z=d) @ _T(x=a) @ _Rx(math.radians(al))
+        lech = max(lech, np.linalg.norm(dh.khung_dh(q)[7][:3, 3] - T[:3, 3]))
+    assert lech < 1e-9, lech                                # do 08/10/2026: 1.3e-13 mm
+
+
+def test_khung_craig_nam_tren_truc_khop_urdf():
+    """Dung la bang Craig nhu DHViz ve: q = 0 -> z cua khung i CUNG CHIEU truc khop i (URDF, GOC_KHOP.md), goc khung
+    i nam tren truc do (moi rpy URDF = 0 nen o q = 0 truc the gioi = <axis>, diem tren truc = tong <origin>)."""
+    K = dh.khung_dh(np.zeros(6))
+    diem = np.zeros(3)
+    for i, (o, a) in enumerate(_urdf_chuoi()[:6], 1):
+        diem = diem + o
+        truc = a / np.linalg.norm(a)
+        z, g = K[i][:3, 2], K[i][:3, 3]
+        assert math.degrees(math.acos(min(1.0, z @ truc))) < 0.003, (i, z, truc)   # do 08/10: <= 0.0018 do
+        w = g - diem
+        assert np.linalg.norm(w - (w @ truc) * truc) < 0.005, i                    # do 08/10: <= 0.0012 mm
+
+
+def test_bang_dhviz_go_vao_ra_dung_diem_cuoi():
+    """Bang dh.bang_dhviz() (met, radian, 6 chu so) di qua cong thuc Craig VIET LAI o day (khong dung dh._A_dh) phai
+    ra dung diem cuoi - tuc go dung bang nay vao DHViz la dung lai canhtay_nhom7."""
+    B = dh.bang_dhviz()
+    assert B.shape == (7, 4)
+    rng = np.random.default_rng(3)
+    lech = 0.0
+    for k in range(3001):
+        q = np.zeros(6) if k == 0 else rng.uniform(-math.pi / 2, math.pi / 2, 6)
+        T = np.eye(4)
+        for (al, a, d, th), qi in zip(B, [*q, 0.0]):           # Craig: Rx(alpha) Tx(a) Rz(theta) Tz(d)
+            T = T @ _Rx(al) @ _T(x=a) @ _Rz(th + qi) @ _T(z=d)
+        if k == 0:
+            assert np.allclose(T[:3, 3], [0.033242, 0.018429, 0.428230], atol=1e-6)   # dau hieu nhap dung (m)
+        lech = max(lech, np.linalg.norm(T[:3, 3] * 1000.0 - dh.khung_dh(q)[7][:3, 3]))
+    assert lech < 0.001, lech                               # do 08/10/2026: 0.00085 mm
 
 
 def test_jacobi_khop_sai_phan():
````

Áp:
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && patch --no-backup-if-mismatch test_dong_hoc_nguoc.py < $S/va/test_dong_hoc_nguoc.py.diff \
  && md5sum test_dong_hoc_nguoc.py
```
Expected: `patching file test_dong_hoc_nguoc.py`, md5 `cee5c80f801f7a2a3b57e15abbdbd5d6`. Nếu `patch` báo hunk FAILED (ví dụ trình soạn thảo đã xoá dấu cách cuối dòng trong plan) thì chạy lại với `patch -l`, rồi md5 vẫn phải đúng.

- [ ] **Step 2: Chạy test, xác nhận fail đúng chỗ**

Run: [TESTIK] với `test_dong_hoc_nguoc.py`. Expected: `5 failed, 59 passed`:
- `test_bang_dh_khop_urdf_goc`: IndexError, vì code cũ chỉ có 7 khung;
- `test_q0_la_dang_base_kim_chia_len`: z₅ của khung cũ không chỉ lên;
- `test_bang_craig_cung_canh_tay_voi_bang_chuan_cu`: IndexError;
- `test_khung_craig_nam_tren_truc_khop_urdf`: AssertionError;
- `test_bang_dhviz_go_vao_ra_dung_diem_cuoi`: AttributeError, vì chưa có `bang_dhviz`.

- [ ] **Step 3: Bản vá B (code)**

````diff dong_hoc_nguoc.py.diff
--- dong_hoc_nguoc.py
+++ dong_hoc_nguoc.py
@@ -14,7 +14,7 @@
     python3 dong_hoc_nguoc.py --chi-tinh --ve # chi xem duong mong muon + goc khop (khong can Gazebo)
 
 Cac buoc (moi buoc la 1 khoi "BUOC n" ben duoi):
-  1. BANG DH -> dong hoc thuan (FK) + Jacobi.
+  1. BANG DH kieu DHViz (Modified DH / Craig) -> dong hoc thuan (FK) + Jacobi.
   2. DONG HOC NGUOC 1 diem: least_squares tren khop 1..4 (khop 5 = khop 6 = 0 nhu quy uoc gui lenh).
   3. PHUONG TRINH vien chu "TDBAO" font Arial: 96 manh Bezier lay thang tu font (34 doan thang, 62 cong bac 2),
      chu hoa cao 30 mm, tam khung (210, 0) mm, chu chay theo +x, dau chu huong +y -> nhin tu tren (x phai,
@@ -36,35 +36,41 @@
 from scipy.optimize import least_squares
 
 # ---------------------------------------------------------------------------
-#  BANG DH CHUAN (Standard DH) cua canhtay_nhom7
+#  BANG DH KIEU DHViz (Modified DH / Craig) cua canhtay_nhom7
 # ---------------------------------------------------------------------------
-#   i-1_T_i = Rz(theta_i) . Tz(d_i) . Tx(a_i) . Rx(alpha_i),    theta_i = q_i + theta_offset_i
+#   i-1_T_i = Rx(alpha_{i-1}) . Tx(a_{i-1}) . Rz(theta_i) . Tz(d_i),    theta_i = q_i + theta_lech_i
+#   DHViz (dr-rodriguez-molina.com/dhviz) dung DUNG quy uoc nay, cot theo DUNG thu tu duoi day.
 #
-#  i | theta_offset (do) |  d (mm)  |  a (mm)  | alpha (do) | khop
-# ---+-------------------+----------+----------+------------+--------------------------------
-#  1 |      0.000000     |  92.5970 |  10.6250 |    -90     | joint_1 (de, quay quanh z)
-#  2 |    -89.796704     |   0      |  77.7865 |      0     | joint_2 (vai)
-#  3 |     -0.203296     |   0      | 101.9860 |      0     | joint_3 (khuyu)
-#  4 |     90.000000     |  15.5630 |  27.2950 |     90     | joint_4 (co tay gat len xuong)
-#  5 |    -91.910309     |  70.6860 |  13.0722 |     90     | joint_5 (xoay kim)  - luon 0
-#  6 |    100.490408     |   5.0468 |  86.6229 |      0     | joint_6 (servo kim) - luon 0
+#  i | alpha(i-1) (do) | a(i-1) (mm) | d(i) (mm) | theta_lech(i) (do) | khop
+# ---+-----------------+-------------+-----------+--------------------+---------------------------------
+#  1 |        0        |    0        |  92.5970  |      0.000000      | joint_1 (de, quay quanh z)
+#  2 |      -90        |   10.6250   |   0       |    -89.796704      | joint_2 (vai)
+#  3 |        0        |   77.7865   |   0       |     -0.203296      | joint_3 (khuyu)
+#  4 |        0        |  101.9860   |  15.5630  |     90.000000      | joint_4 (co tay gat len xuong)
+#  5 |       90        |   27.2950   |  70.6860  |    -91.910309      | joint_5 (xoay kim)  - luon 0
+#  6 |       90        |   13.0722   |   5.0468  |    100.490408      | joint_6 (servo kim) - luon 0
+#  7 |        0        |   86.6229   |   0       |      0             | CO DINH: goc khung 7 = DIEM CUOI
 #
-# Frame 0 = base_link (goc = tam mat duoi de, z len). Goc frame 6 = DIEM CUOI (cho 2 ngon kim cham) ->
-# khong can ma tran dung cu. Truc z frame 4 = truc khop 5 = huong kim (q = 0: chia thang len).
-# Suy tu urdf/canhtay.urdf.xacro (06/10/2026), lam tron truc khop ve huong ly tuong (joint_2 lech 0.002 do,
-# joint_5 lech 0.0014 do - nhieu CAD; khong tron thi d2 = 8662 mm): diem cuoi lech URDF goc <= 0.017 mm.
+# Khung 0 = base_link (goc = tam mat duoi de, z len). Khung i (1..6) nam TREN truc khop i: z_i = truc khop i,
+# cung chieu <axis> URDF (va GOC_KHOP.md) -> goc gui di = goc URDF, khong doi dau. Truc z5 = truc khop 5 = huong
+# kim (q = 0: chia thang len). Hang 7 co dinh (DHViz bat hang cuoi co dinh) dua goc khung 7 toi cho 2 ngon kim
+# cham nhau. Go vao DHViz: bang_dhviz() (met, radian, 6 chu so; 3 chu so nhu DHViz hien -> lech toi 1.7 mm).
+# Doi thang tu bang Standard DH cu (suy tu urdf/canhtay.urdf.xacro 06/10/2026, lam tron truc khop ve huong ly
+# tuong: joint_2 lech 0.002 do, joint_5 lech 0.0014 do - nhieu CAD): (d, theta) giu hang, (alpha, a) doi xuong
+# hang sau -> diem cuoi giong bang cu toi 1e-13 mm, lech URDF goc <= 0.017 mm (08/10/2026).
 BANG_DH_DO = np.array([
-    [0.000000, 92.5970, 10.6250, -90.0],
-    [-89.796704, 0.0, 77.7865, 0.0],
-    [-0.203296, 0.0, 101.9860, 0.0],
-    [90.000000, 15.5630, 27.2950, 90.0],
-    [-91.910309, 70.6860, 13.0722, 90.0],
-    [100.490408, 5.0468, 86.6229, 0.0],
+    [0.0, 0.0, 92.5970, 0.000000],
+    [-90.0, 10.6250, 0.0, -89.796704],
+    [0.0, 77.7865, 0.0, -0.203296],
+    [0.0, 101.9860, 15.5630, 90.000000],
+    [90.0, 27.2950, 70.6860, -91.910309],
+    [90.0, 13.0722, 5.0468, 100.490408],
+    [0.0, 86.6229, 0.0, 0.0],
 ])
-_TH0 = np.radians(BANG_DH_DO[:, 0])
-_D = BANG_DH_DO[:, 1]
-_A = BANG_DH_DO[:, 2]
-_AL = np.radians(BANG_DH_DO[:, 3])
+_AL = np.radians(BANG_DH_DO[:, 0])
+_A = BANG_DH_DO[:, 1]
+_D = BANG_DH_DO[:, 2]
+_TH0 = np.radians(BANG_DH_DO[:, 3])
 
 KHOP = ['joint_%d' % i for i in range(1, 7)]
 GIOI_HAN = np.radians(88.0)                          # URDF +-90 do; chua 2 do de cong_lenh khong kep
@@ -96,35 +102,42 @@
 #  BUOC 1 - DONG HOC THUAN (FK) + JACOBI theo BANG DH
 # ===========================================================================
 def _A_dh(i, q):
-    """Ma tran 1 hang Standard DH: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
+    """Ma tran hang i+1 (Craig, nhu DHViz): Rx(alpha_{i-1}) Tx(a_{i-1}) Rz(theta_i) Tz(d_i), theta_i = _TH0[i] + q."""
     t = _TH0[i] + q
     ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(_AL[i]), np.sin(_AL[i])
-    return np.array([[ct, -st * ca, st * sa, _A[i] * ct],
-                     [st, ct * ca, -ct * sa, _A[i] * st],
-                     [0.0, sa, ca, _D[i]],
+    return np.array([[ct, -st, 0.0, _A[i]],
+                     [st * ca, ct * ca, -sa, -sa * _D[i]],
+                     [st * sa, ct * sa, ca, ca * _D[i]],
                      [0.0, 0.0, 0.0, 1.0]])
 
 
 def khung_dh(q6):
-    """7 khung 4x4 (mm): frame 0 (base) .. frame 6 (diem cuoi)."""
+    """8 khung 4x4 (mm): khung 0 (base_link), khung 1..6 (tren truc khop 1..6), khung 7 (diem cuoi)."""
     T = np.eye(4)
     ds = [T]
-    for i in range(6):
-        T = T @ _A_dh(i, q6[i])
+    for i, q in enumerate([*q6, 0.0]):                  # hang 7 co dinh: q = 0
+        T = T @ _A_dh(i, q)
         ds.append(T)
     return ds
 
 
 def diem_cuoi(q4):
     """Diem cuoi (mm) khi khop 1..4 = q4, khop 5 = khop 6 = 0."""
-    return khung_dh([*q4, 0.0, 0.0])[6][:3, 3]
+    return khung_dh([*q4, 0.0, 0.0])[7][:3, 3]
 
 
 def jacobi(q4):
-    """Jacobi vi tri 3x4 (mm/rad): cot i = z_i x (p - o_i), z_i = truc khop i+1 (khung i)."""
+    """Jacobi vi tri 3x4 (mm/rad): cot i = z_i x (p - o_i), khung i (Craig) nam tren truc khop i, i = 1..4."""
     K = khung_dh([*q4, 0.0, 0.0])
-    p = K[6][:3, 3]
-    return np.column_stack([np.cross(K[i][:3, 2], p - K[i][:3, 3]) for i in range(4)])
+    p = K[7][:3, 3]
+    return np.column_stack([np.cross(K[i][:3, 2], p - K[i][:3, 3]) for i in range(1, 5)])
+
+
+def bang_dhviz():
+    """Bang DH de GO VAO DHViz: 7 hang [alpha(i-1) rad, a(i-1) m, d(i) m, theta(i) rad] (thu tu cot DHViz, q = 0),
+    lam tron 6 chu so -> diem cuoi lech <= 0.001 mm (do 08/10/2026)."""
+    B = BANG_DH_DO
+    return np.column_stack([np.radians(B[:, 0]), B[:, 1] / 1000.0, B[:, 2] / 1000.0, np.radians(B[:, 3])]).round(6)
 
 
 # ===========================================================================
````

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && patch --no-backup-if-mismatch dong_hoc_nguoc.py < $S/va/dong_hoc_nguoc.py.diff \
  && md5sum dong_hoc_nguoc.py && wc -l dong_hoc_nguoc.py && grep -n "^def dong_hoc_nguoc\|^def lap_quy_dao\|^def tao_lenh\|^def gui\|^def bang_dhviz" dong_hoc_nguoc.py
```
Expected:
- md5 `72b660ddf0a3a902e70bc380e86b99a4`, 606 dòng;
- `136:def bang_dhviz`, `146:def dong_hoc_nguoc`, `408:def lap_quy_dao`, `494:def tao_lenh`, `513:def gui`.

- [ ] **Step 4: Chạy test**

- [TESTIK] với `test_dong_hoc_nguoc.py test_xem_sai_so.py test_kiem_gazebo_tdbao.py`: `83 passed`.
- [TESTIK] với `.`: `5 failed, 87 passed`. Năm test đỏ là `test_giai_thich.py` (liên kết, trích, doctest 7 failed / 115) và `test_truyen_nhan_gazebo.py` (liên kết, trích). Đúng như mong đợi: 2 file giải thích còn trỏ số dòng cũ, Task 2 sửa.

- [ ] **Step 5: So quỹ đạo trước / sau (kiểm sai số #6 của spec)**

Script (đã trích ở Step 1):

````python so_quy_dao.py
"""So quy dao tinh bang bang Craig moi voi quy dao bang Standard DH cu (luu o Task 1 Step 0). Nguong: spec muc 5 #6."""
import sys

import numpy as np

import dong_hoc_nguoc as dh

o = np.load(sys.argv[1])
qd = dh.lap_quy_dao()
assert len(qd.P) == len(o['P']) == 404 and np.array_equal(qd.doan_manh, o['doan_manh'])
d = {k: float(np.abs(getattr(qd, k) - o[k]).max()) for k in ('P', 't', 'doan_s', 'Q', 'Qd')}
fk = max(float(np.linalg.norm(dh.diem_cuoi(a) - dh.diem_cuoi(b))) for a, b in zip(qd.Q, o['Q']))
tau = np.linspace(0.0, 1.0, 21)
sp = 0.0
for j in range(len(qd.t) - 1):
    T = qd.t[j + 1] - qd.t[j]
    A = dh.hermite_khop(qd.Q[j], qd.Qd[j], qd.Q[j + 1], qd.Qd[j + 1], T, tau)
    B = dh.hermite_khop(o['Q'][j], o['Qd'][j], o['Q'][j + 1], o['Qd'][j + 1], T, tau)
    sp = max(sp, max(float(np.linalg.norm(dh.diem_cuoi(a) - dh.diem_cuoi(b))) for a, b in zip(A, B)))
print('nut %d, lech_noi_suy %.4f (cu %.4f)' % (len(qd.P), qd.lech_noi_suy, float(o['lech'])))
print('  '.join('%s %.2e' % kv for kv in d.items()) + '  FK nut %.2e mm  spline %.2e mm' % (fk, sp))
assert d['P'] <= 1e-9 and d['t'] <= 1e-9 and d['doan_s'] <= 1e-9 and d['Q'] <= 1e-8 and d['Qd'] <= 1e-4
assert fk <= 1e-9 and sp <= 1e-5 and abs(qd.lech_noi_suy - float(o['lech'])) < 1e-9
print('QUY DAO GIONG: DAT')
````

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH PYTHONPATH=$PWD python3 $S/va/so_quy_dao.py $S/quy_dao_sdh.npz
```
Expected (đo 08/10/2026):
```
nut 404, lech_noi_suy 0.0049 (cu 0.0049)
P 0.00e+00  t 0.00e+00  doan_s 0.00e+00  Q 4.60e-09  Qd 6.09e-05  FK nut 1.55e-12 mm  spline 1.28e-06 mm
QUY DAO GIONG: DAT
```
Số mũ có thể khác chút do máy, nhưng phải qua mọi `assert`. Q và Qd lệch vì thứ tự nhân ma trận khác nên FK lệch cỡ 1e-13 mm, rồi IK dừng ở nghiệm khác trong dung sai của chính nó (spec mục 5, đoạn "Sửa ngưỡng"). `AssertionError` → DỪNG, báo controller.

- [ ] **Step 6: Commit (chỉ khi user đồng ý)** — gộp với Task 2.

---

### Task 2: Tài liệu + hình 1

**Files:**
- Modify: `ve_hinh_giai_thich.py`, `test_giai_thich.py`, `TRUYEN_NHAN_GAZEBO.md`, `README.md` (bản vá C–F)
- Ghi lại: `GIAI_THICH_DONG_HOC_NGUOC.md` (toàn văn G)
- Vẽ lại: `hinh_giai_thich/h1..h4*.png`

**Interfaces:**
- Consumes: Task 1 (`khung_dh` 8 khung, `bang_dhviz`, số dòng mới).

- [ ] **Step 1: Áp 4 bản vá**

Bản vá C (`ve_hinh_giai_thich.py`, hình 1 vẽ 8 gốc khung, mũi tên z₅):

````diff ve_hinh_giai_thich.py.diff
--- ve_hinh_giai_thich.py
+++ ve_hinh_giai_thich.py
@@ -1,7 +1,7 @@
 """
 ve_hinh_giai_thich.py - ve 4 hinh cho GIAI_THICH_DONG_HOC_NGUOC.md tu DUNG du lieu cua dong_hoc_nguoc.py
 (khong so nao go tay; doi code roi chay lai thi hinh doi theo):
-  h1_tu_the_tay.png      tu the tay tai nut 340 theo bang DH (goc khung o0..o6): nhin ngang + nhin tu tren
+  h1_tu_the_tay.png      tu the tay tai nut 340 theo bang DH Craig (goc 8 khung o0..o7): nhin ngang + nhin tu tren
   h2_duong_but_nut.png   duong but TDBAO lay tu phuong trinh + nut dua vao IK + goc nhon
   h3_manh_102.png        manh chua doan vi du (nut 339 -> 340, chu O): P0 P1 P2, nut, tiep tuyen, day cung
   h4_van_toc_khop.png    van toc khop 1..4 luc viet vong 9: spline bac 3 (gui kem velocities) vs noi thang
@@ -29,15 +29,17 @@
 
 
 def ve_h1(qd, ra):
-    """Hinh 1: tu the tay tai nut NUT_VD - goc 7 khung DH (o0..o6 = khung_dh) noi lai; truc z4 = huong but."""
+    """Hinh 1: tu the tay tai nut NUT_VD - goc 8 khung DH Craig (o0..o7 = khung_dh) noi lai; truc z5 = huong but."""
     q = qd.Q[NUT_VD]
     K = dh.khung_dh([*q, 0.0, 0.0])
     O = np.array([T[:3, 3] for T in K])
-    z4 = K[4][:3, 2]
-    u = O[6, :2] / np.linalg.norm(O[6, :2])                  # huong ngang tu truc khop 1 toi dau but
+    z5 = K[5][:3, 2]
+    u = O[7, :2] / np.linalg.norm(O[7, :2])                  # huong ngang tu truc khop 1 toi dau but
     r = O[:, :2] @ u                                          # nhin ngang: toa do doc huong u
-    ten = ['o₀ = base (trục khớp 1)', 'o₁ (trục khớp 2)', 'o₂ (trục khớp 3)', 'o₃ (trục khớp 4)',
-           'o₄ (trục khớp 5)', 'o₅ (trục khớp 6)', 'o₆ = đầu bút']
+    ten = ['o₀ = gốc base_link', 'o₁ (trên trục khớp 1)', 'o₂ (trục khớp 2)', 'o₃ (trục khớp 3)',
+           'o₄ (trục khớp 4)', 'o₅ (trục khớp 5)', 'o₆ (trục khớp 6)', 'o₇ = đầu bút']
+    lech = [(-9, 4, 'right'), (-9, 4, 'right'), (8, -13, 'left'), (8, 6, 'left'), (8, 6, 'left'),
+            (-10, -6, 'right'), (9, 5, 'left'), (9, 5, 'left')]  # (dx, dy) diem anh + canh chu: o5/o6 sat nhau
     fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 5.8), gridspec_kw={'width_ratios': [1.25, 1]})
     a1.axhspan(-20, 0, color='0.93', zorder=0)
     a1.axhline(0, color='0.6', lw=1, zorder=1)
@@ -45,15 +47,15 @@
     a1.plot(r, O[:, 2], '-', color='0.25', lw=2.5, zorder=2)
     a1.plot(r[:-1], O[:-1, 2], 'o', mfc='white', mec='0.25', ms=8, mew=1.5, zorder=3)
     a1.plot(r[-1], O[-1, 2], 'o', color=XANH, ms=9, zorder=4)
-    for i in range(7):
-        a1.annotate(ten[i], (r[i], O[i, 2]), xytext=(12, -4) if i == 4 else (9, 5), textcoords='offset points',
+    for i in range(8):
+        a1.annotate(ten[i], (r[i], O[i, 2]), xytext=lech[i][:2], textcoords='offset points', ha=lech[i][2],
                     fontsize=8.5)
-    a1.annotate('', (r[4] + 50 * (z4[:2] @ u), O[4, 2] + 50 * z4[2]), (r[4], O[4, 2]),
+    a1.annotate('', (r[5] + 50 * (z5[:2] @ u), O[5, 2] + 50 * z5[2]), (r[5], O[5, 2]),
                 arrowprops=dict(arrowstyle='->', color=CAM, lw=1.8))
-    a1.text(r[4] - 6, O[4, 2] - 40, 'z₄ = hướng bút\nnghiêng %.1f° so với\nphương thẳng đứng'
-            % np.degrees(np.arccos(-z4[2])), color=CAM, fontsize=9, ha='right')
+    a1.text(r[5] - 14, O[5, 2] - 20, 'z₅ = hướng bút\nnghiêng %.1f° so với\nphương thẳng đứng'
+            % np.degrees(np.arccos(-z5[2])), color=CAM, fontsize=9, ha='right', va='top')
     a1.set_aspect('equal')
-    a1.set_xlim(-20, 310)
+    a1.set_xlim(-95, 335)
     a1.set_ylim(-20, 175)
     a1.set_xlabel('khoảng cách ngang từ trục khớp 1 (mm)')
     a1.set_ylabel('z (mm)')
@@ -72,7 +74,7 @@
     a2.grid(True, alpha=0.3)
     a2.set_title('Nhìn từ trên xuống (xám: viền chữ)', fontsize=10)
     fig.suptitle('Hình 1 – Tư thế tay tại nút %d: q = [%.2f, %.2f, %.2f, %.2f]° (khớp 5 = khớp 6 = 0), '
-                 'đầu bút (%.2f, %.2f, %.2f) mm' % (NUT_VD, *np.degrees(q), *O[6]))
+                 'đầu bút (%.2f, %.2f, %.2f) mm' % (NUT_VD, *np.degrees(q), *O[7]))
     fig.tight_layout()
     fig.savefig(ra, dpi=150)
     plt.close(fig)
````

Bản vá D (`test_giai_thich.py`, ngưỡng theo số đếm mới: 76 liên kết, 134 ví dụ):

````diff test_giai_thich.py.diff
--- test_giai_thich.py
+++ test_giai_thich.py
@@ -30,7 +30,7 @@
 
 def test_lien_ket_tro_dung_dong_code():
     lk = LIEN_KET.findall(_doc())
-    assert len(lk) >= 74
+    assert len(lk) >= 76
     for ten, tep, so in lk:
         dong = _dong(tep)
         assert ten.split('.')[-1] in dong[int(so) - 1], '[%s](%s#L%s) -> %r' % (ten, tep, so, dong[int(so) - 1])
@@ -45,7 +45,7 @@
 
 def test_vi_du_trong_file_chay_ra_dung_so():
     kq = doctest.testfile(MD, module_relative=False, optionflags=doctest.NORMALIZE_WHITESPACE, encoding='utf-8')
-    assert kq.failed == 0 and kq.attempted >= 115
+    assert kq.failed == 0 and kq.attempted >= 134
 
 
 def test_latex_khong_vo_va_hinh_co_that():
````

Bản vá E (`TRUYEN_NHAN_GAZEBO.md`, chỉ số dòng: dòng ≥ 128 cũ +13, hằng số +6):

````diff TRUYEN_NHAN_GAZEBO.md.diff
--- TRUYEN_NHAN_GAZEBO.md
+++ TRUYEN_NHAN_GAZEBO.md
@@ -7,8 +7,8 @@
 - **Đọc về:** vị trí đầu bút do **chính Gazebo đo** (plugin PosePublisher, mỗi bước mô phỏng 1 ms), đi qua cầu nối `ros_gz_bridge` và node `tcp_gazebo` thành topic `/tcp_pose` (mét, khung `base_link`). `xem_sai_so.py` nghe topic này ở một luồng nền, đổi sang mm, lọc bớt, rồi cứ 250 ms vẽ lại đường đỏ.
 
 **Cách đọc và cách kiểm file này** (giống file giải thích IK):
-- Liên kết như [`tao_lenh()`](dong_hoc_nguoc.py#L481) mở đúng dòng code.
-- Khối có tiêu đề kiểu `dong_hoc_nguoc.py#L481-L497` là **trích nguyên văn** các dòng đó (đường dẫn tính từ thư mục `dong_hoc_nguoc/`).
+- Liên kết như [`tao_lenh()`](dong_hoc_nguoc.py#L494) mở đúng dòng code.
+- Khối có tiêu đề kiểu `dong_hoc_nguoc.py#L494-L510` là **trích nguyên văn** các dòng đó (đường dẫn tính từ thư mục `dong_hoc_nguoc/`).
 - Khối có dòng `>>>` là lệnh Python thật kèm kết quả; các khối chạy nối tiếp như **một** phiên Python. Không cần Gazebo chạy: các ví dụ dựng bản tin thật rồi đưa thẳng vào đúng hàm mà node trong Gazebo dùng.
 - `test_truyen_nhan_gazebo.py` kiểm cả ba. Tự chạy lại mọi ví dụ (khoảng 20 s):
 
@@ -71,9 +71,9 @@
 
 ### 2.1 Từ `QuyDao` thành một bản tin
 
-[`lap_quy_dao()`](dong_hoc_nguoc.py#L395) trả về [`QuyDao`](dong_hoc_nguoc.py#L349) gồm nút `P` (mm), thời điểm `t` (s), góc khớp `Q` (rad) và vận tốc khớp `Qd` (rad/s). [`tao_lenh()`](dong_hoc_nguoc.py#L481) chỉ lấy **`Q`, `t`, `Qd`**:
+[`lap_quy_dao()`](dong_hoc_nguoc.py#L408) trả về [`QuyDao`](dong_hoc_nguoc.py#L362) gồm nút `P` (mm), thời điểm `t` (s), góc khớp `Q` (rad) và vận tốc khớp `Qd` (rad/s). [`tao_lenh()`](dong_hoc_nguoc.py#L494) chỉ lấy **`Q`, `t`, `Qd`**:
 
-```python dong_hoc_nguoc.py#L481-L497
+```python dong_hoc_nguoc.py#L494-L510
 def tao_lenh(Q, t, Qd=None):
     """1 ban tin JointTrajectory: du 6 ten khop, khop 5 = khop 6 = 0, time_from_start = t (s).
     Qd (N x 4 rad/s) -> moi diem them velocities (khop 5, 6 = 0) -> controller noi spline bac 3 giua 2 diem;
@@ -93,7 +93,7 @@
     return m
 ```
 
-- `joint_names` = [`KHOP`](dong_hoc_nguoc.py#L69): đủ 6 tên (controller từ chối lệnh thiếu tên).
+- `joint_names` = [`KHOP`](dong_hoc_nguoc.py#L75): đủ 6 tên (controller từ chối lệnh thiếu tên).
 - Mỗi điểm: 4 góc của IK + `0.0, 0.0` cho khớp 5, 6; tương tự với vận tốc.
 - `time_from_start`: thời điểm tính từ lúc controller bắt đầu chạy quỹ đạo, tách thành giây + nano giây.
 - `header.stamp` để 0: `joint_trajectory_controller` hiểu là "bắt đầu ngay khi nhận".
@@ -173,9 +173,9 @@
 
 ### 3.1 Hàm `gui()`
 
-[`gui()`](dong_hoc_nguoc.py#L500):
+[`gui()`](dong_hoc_nguoc.py#L513):
 
-```python dong_hoc_nguoc.py#L500-L524
+```python dong_hoc_nguoc.py#L513-L537
 def gui(lenh, cho_s=10.0):
     """Gui `lenh` vao /arm_controller/joint_trajectory: doi toi khi canhtay_nhom7 (node cong_lenh) dang
     nghe, gui 1 lan, doi DDS bao da nhan (ban tin lon, chuong trinh thoat ngay sau do). Khong ai nghe
@@ -213,9 +213,9 @@
 
 ### 3.2 Thứ tự trong `main`: mở tai nghe trước rồi mới gửi
 
-[`main()`](dong_hoc_nguoc.py#L530), phần BUOC 5:
+[`main()`](dong_hoc_nguoc.py#L543), phần BUOC 5:
 
-```python dong_hoc_nguoc.py#L571-L589
+```python dong_hoc_nguoc.py#L584-L602
     # BUOC 5: gui quy dao (--ve: mo nghe /tcp_pose TRUOC khi gui de khong sot mau dau)
     xem = None
     if a.ve:
````

Bản vá F (`README.md`, mục 3 viết lại; mục 1 nhắc bảng kiểu DHViz; 92 test):

````diff README.md.diff
--- README.md
+++ README.md
@@ -2,7 +2,7 @@
 
 ## 1. File làm gì
 
-`dong_hoc_nguoc.py` là một file Python chạy độc lập, không nằm trong gói ROS. Trong file có **bảng DH của canhtay_nhom7**. Bút đi **đúng theo phương trình đường cong của font** (Bézier), không băm viền chữ thành các đoạn thẳng 1 mm (mục 9). File làm 4 bước:
+`dong_hoc_nguoc.py` là một file Python chạy độc lập, không nằm trong gói ROS. Trong file có **bảng DH kiểu DHViz (Modified DH / Craig) của canhtay_nhom7** (mục 3). Bút đi **đúng theo phương trình đường cong của font** (Bézier), không băm viền chữ thành các đoạn thẳng 1 mm (mục 9). File làm 4 bước:
 
 1. **Lấy phương trình viền chữ "TDBAO" font Arial** thẳng từ font (matplotlib `TextPath.iter_bezier`, không lấy mẫu, không xấp xỉ): **96 mảnh Bézier**, gồm **34 đoạn thẳng** và **62 đường cong bậc 2**. Mỗi mảnh có các điểm điều khiển P₀, P₁ (, P₂), tham số s chạy từ 0 tới 1:
    - bậc 1 (đoạn thẳng): `C(s) = (1 − s)·P₀ + s·P₁`;
@@ -15,7 +15,7 @@
 
 Nếu ai gửi lệnh khác vào topic trong lúc tay đang viết, lệnh đó sẽ đè lên quỹ đạo này.
 
-**Muốn hiểu từng phép tính** (bảng DH, FK, Jacobi, IK, phương trình Bézier của font, chọn nút, vận tốc khớp, spline của controller) và **dòng code** làm phép tính đó: đọc [`GIAI_THICH_DONG_HOC_NGUOC.md`](GIAI_THICH_DONG_HOC_NGUOC.md).
+**Muốn hiểu từng phép tính** (bảng DH kiểu DHViz và cách gõ vào DHViz, FK, Jacobi, IK, phương trình Bézier của font, chọn nút, vận tốc khớp, spline của controller) và **dòng code** làm phép tính đó: đọc [`GIAI_THICH_DONG_HOC_NGUOC.md`](GIAI_THICH_DONG_HOC_NGUOC.md).
 
 **Muốn biết gửi gì vào Gazebo, gửi bằng cách nào, và `/tcp_pose` được đọc về rồi vẽ lên matplotlib ra sao** (topic, kiểu bản tin, đơn vị, luồng, từng dòng code): đọc [`TRUYEN_NHAN_GAZEBO.md`](TRUYEN_NHAN_GAZEBO.md).
 
@@ -23,7 +23,7 @@
 
 | File | Nội dung |
 |---|---|
-| `dong_hoc_nguoc.py` | bảng DH, FK, Jacobi, IK, phương trình viền chữ Arial (mảnh Bézier), góc nhọn, đường bút 125 mảnh, nút thích nghi + IK + vận tốc khớp (`QuyDao`), in bảng mảnh + bảng nút, gửi `JointTrajectory` (positions + velocities), `main` (`--chi-tinh`, `--ve`, `--luu-anh`) |
+| `dong_hoc_nguoc.py` | bảng DH kiểu DHViz (Craig) + `bang_dhviz()`, FK, Jacobi, IK, phương trình viền chữ Arial (mảnh Bézier), góc nhọn, đường bút 125 mảnh, nút thích nghi + IK + vận tốc khớp (`QuyDao`), in bảng mảnh + bảng nút, gửi `JointTrajectory` (positions + velocities), `main` (`--chi-tinh`, `--ve`, `--luu-anh`) |
 | `xem_sai_so.py` | cửa sổ matplotlib so sánh đường cong mong muốn (vẽ từ phương trình, chấm = nút đưa vào IK) với đường Gazebo `/tcp_pose`, bấm vào nét để xem toạ độ, góc + vận tốc khớp, phương trình mảnh (mục 8) |
 | `test_dong_hoc_nguoc.py` | 61 test pytest (DH so với URDF, IK, Bézier + đạo hàm + độ dài cung, 96 mảnh font, 30 góc nhọn, 125 mảnh đường bút, spline Hermite giống controller, nút trên phương trình + dung sai, vận tốc khớp, bản tin 6 velocities, gửi thật qua DDS, bảng mảnh / bảng nút, `main` với `--ve` / `--luu-anh`) |
 | `test_xem_sai_so.py` | 16 test pytest (hình học đoạn thẳng, ghi mẫu Gazebo, nghe `/tcp_pose` thật qua DDS, cửa sổ: bấm nét, ẩn màu, sự kiện chuột, lưu ảnh, đường xanh từ phương trình, bấm khúc cong ra phương trình + s, sai số tới đường cong, bố cục chữ không đè nhau) |
@@ -107,7 +107,7 @@
 NUT: 125 manh -> 404 nut (cach <= 5 mm, chen them khi spline khop lech > 0.005 mm); spline khop lech duong cong toi da 0.0049 mm; tay viet het 79 s
 ```
 
-Chạy test (cả thư mục, 89 test; `MPLBACKEND=Agg` để test cửa sổ không cần màn hình):
+Chạy test (cả thư mục, 92 test; `MPLBACKEND=Agg` để test cửa sổ không cần màn hình):
 
 ```bash
 env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
@@ -115,23 +115,56 @@
     bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest -q -p no:cacheprovider"
 ```
 
-## 3. Bảng DH chuẩn (Standard DH) của canhtay_nhom7
+## 3. Bảng DH kiểu DHViz (Modified DH / Craig) của canhtay_nhom7
 
-Mỗi hàng: `i-1_T_i = Rz(θ_i) · Tz(d_i) · Tx(a_i) · Rx(α_i)`, với `θ_i = q_i + θ_offset_i`.
+Mỗi hàng: `i-1_T_i = Rx(α_{i-1}) · Tx(a_{i-1}) · Rz(θ_i) · Tz(d_i)`, với `θ_i = q_i + θ_lệch_i`. Đây là quy ước của web [DHViz](https://dr-rodriguez-molina.com/dhviz/) và của các bảng DH cũ trong repo (`canhtay/KIEN_THUC_DH.md`). Cột ghi theo đúng thứ tự của DHViz.
 
-| i | θ_offset (độ) | d (mm) | a (mm) | α (độ) | khớp |
+| i | α_{i-1} (độ) | a_{i-1} (mm) | d_i (mm) | θ_i lệch (độ) | khớp |
 |---|---|---|---|---|---|
-| 1 | 0.000000 | 92.5970 | 10.6250 | −90 | joint_1 (đế, quay quanh z) |
-| 2 | −89.796704 | 0 | 77.7865 | 0 | joint_2 (vai) |
-| 3 | −0.203296 | 0 | 101.9860 | 0 | joint_3 (khuỷu) |
-| 4 | 90.000000 | 15.5630 | 27.2950 | 90 | joint_4 (cổ tay gật lên xuống) |
-| 5 | −91.910309 | 70.6860 | 13.0722 | 90 | joint_5 (xoay kìm), luôn 0 |
-| 6 | 100.490408 | 5.0468 | 86.6229 | 0 | joint_6 (servo kìm), luôn 0 |
-
-- Frame 0 là `base_link` (gốc ở tâm mặt dưới đế, z hướng lên).
-- **Gốc frame 6 chính là điểm cuối** (chỗ hai ngón kìm chạm nhau), nên không cần thêm ma trận dụng cụ. Trục z của frame 4 là trục khớp 5, tức hướng kìm; ở q = 0 kìm chĩa thẳng lên. Điểm cuối ở q = 0 là (33.242, 18.429, 428.230) mm.
-- Bảng suy từ `ros2/canhtay_nhom7/urdf/canhtay.urdf.xacro`, có làm tròn trục khớp về hướng lý tưởng: trục joint_2 lệch 0.002° và joint_5 lệch 0.0014°, là nhiễu CAD. Nếu không làm tròn thì d₂ ra 8662 mm. Sau khi làm tròn, trên 3000 tư thế ngẫu nhiên trong ±90°, điểm cuối theo bảng DH **lệch URDF gốc tối đa 0.017 mm** (test `test_bang_dh_khop_urdf_goc`).
-- Góc gửi đi là góc URDF, cùng chiều dương với bảng DH, không đổi dấu.
+| 1 | 0 | 0 | 92.5970 | 0.000000 | joint_1 (đế, quay quanh z) |
+| 2 | −90 | 10.6250 | 0 | −89.796704 | joint_2 (vai) |
+| 3 | 0 | 77.7865 | 0 | −0.203296 | joint_3 (khuỷu) |
+| 4 | 0 | 101.9860 | 15.5630 | 90.000000 | joint_4 (cổ tay gật lên xuống) |
+| 5 | 90 | 27.2950 | 70.6860 | −91.910309 | joint_5 (xoay kìm), luôn 0 |
+| 6 | 90 | 13.0722 | 5.0468 | 100.490408 | joint_6 (servo kìm), luôn 0 |
+| 7 | 0 | 86.6229 | 0 | 0 | cố định: gốc khung 7 = điểm cuối |
+
+- Khung 0 là `base_link` (gốc ở tâm mặt dưới đế, z hướng lên).
+- **Khung i (1..6) nằm trên trục khớp i:** trục z của nó chính là trục khớp i, cùng chiều `<axis>` trong URDF và đúng như `goi_gui_ban/gazebo_ros2/topic/GOC_KHOP.md`. Ở q = 0: z₁ và z₅ chỉ lên, z₂ = z₃ = z₄ = +y, z₆ ≈ −x. Vì vậy góc gửi đi là góc URDF, không đổi dấu.
+- Trục z₅ là trục khớp 5, tức hướng kìm; ở q = 0 kìm chĩa thẳng lên.
+- **Hàng 7 cố định** đưa gốc khung 7 tới điểm cuối (chỗ hai ngón kìm chạm nhau), nên không cần thêm ma trận dụng cụ. Điểm cuối ở q = 0 là (33.242, 18.429, 428.230) mm.
+
+**Gõ vào DHViz** (mét, radian; in bằng `python3 -c "import dong_hoc_nguoc as d; print(d.bang_dhviz())"`):
+
+| hàng | α_{i-1} (rad) | a_{i-1} (m) | d_i (m) | θ_i (rad) | loại |
+|---|---|---|---|---|---|
+| 1 | 0.000000 | 0.000000 | 0.092597 | 0.000000 | R |
+| 2 | −1.570796 | 0.010625 | 0.000000 | −1.567248 | R |
+| 3 | 0.000000 | 0.077787 | 0.000000 | −0.003548 | R |
+| 4 | 0.000000 | 0.101986 | 0.015563 | 1.570796 | R |
+| 5 | 1.570796 | 0.027295 | 0.070686 | −1.604138 | R |
+| 6 | 1.570796 | 0.013072 | 0.005047 | 1.753888 | R |
+| 7 | 0.000000 | 0.086623 | 0.000000 | 0.000000 | cố định (hàng cuối) |
+
+- Gõ **đủ 6 chữ số**: đầu bút lệch dưới 0.001 mm. Gõ 3 chữ số như ô nhập DHViz hiện ra thì lệch tới 1.7 mm (đo 08/10/2026).
+- Nhập đúng thì ở q = 0 đầu bút ở khoảng (0.033, 0.018, 0.428) m.
+
+**Bảng này lấy từ đâu.**
+- Trước 08/10/2026, file dùng bảng **Standard DH** (`Rz(θ_i) · Tz(d_i) · Tx(a_i) · Rx(α_i)`). Bảng đó suy từ `ros2/canhtay_nhom7/urdf/canhtay.urdf.xacro`, có làm tròn trục khớp về hướng lý tưởng: trục joint_2 lệch 0.002° và joint_5 lệch 0.0014°, là nhiễu CAD. Nếu không làm tròn thì d₂ ra 8662 mm.
+- Gõ nguyên bảng cũ vào DHViz thì ra cánh tay khác: ở q = 0 đầu bút ở (159.8, 102.8, 205.0) mm.
+- Bảng trên **đổi thẳng** từ bảng cũ (`canhtay/KIEN_THUC_DH.md` mục 6): cặp (d, θ) giữ hàng, cặp (α, a) dời xuống hàng sau, cặp (α, a) của hàng 6 cũ thành hàng 7 cố định. Hai bảng là **cùng một cánh tay**.
+
+Các phép kiểm (đo 08/10/2026):
+
+| Kiểm | Kết quả | Test |
+|---|---|---|
+| Điểm cuối bảng mới so với bảng Standard DH cũ, 3000 tư thế ±90° | lệch 1.3e-13 mm | `test_bang_craig_cung_canh_tay_voi_bang_chuan_cu` |
+| Điểm cuối so với URDF gốc, 3000 tư thế | lệch tối đa 0.017 mm | `test_bang_dh_khop_urdf_goc` |
+| z khung i so với trục khớp i của URDF ở q = 0 | lệch ≤ 0.0018°, gốc khung cách trục ≤ 0.0012 mm | `test_khung_craig_nam_tren_truc_khop_urdf` |
+| Bảng DHViz 6 chữ số qua công thức Craig viết riêng, 3000 tư thế | lệch tối đa 0.00085 mm | `test_bang_dhviz_go_vao_ra_dung_diem_cuoi` |
+| Quỹ đạo TDBAO tính lại so với bảng cũ | 404 nút; toạ độ nút lệch 1.6e-12 mm; đường spline lệch 1.3e-6 mm | so một lần lúc đổi bảng |
+
+Cách đổi bảng và từng phép tính có trong `GIAI_THICH_DONG_HOC_NGUOC.md` mục 1.2.
 
 IK dùng `scipy.optimize.least_squares` cho khớp 1–4, giới hạn ±88° (URDF cho ±90°; chừa 2° để node `cong_lenh` không kẹp làm méo chữ). Có 4 khớp cho 3 tọa độ nên có vô số nghiệm. IK chọn nghiệm gần tư thế tham chiếu `[0, 45, 45, 45]°`, với trọng số rất nhỏ (`LAM = 0.01`) nên vị trí vẫn đúng tuyệt đối. Mỗi nút xuất phát từ nghiệm của nút trước, nhờ vậy quỹ đạo trơn: giữa 2 nút (cách ≤ 5 mm) góc khớp đổi tối đa 0.033 rad (đo 06/10/2026), không nhảy nghiệm. Vận tốc khớp tại mỗi nút lấy bằng đạo hàm số của chính nghiệm IK dọc đường cong (mục 9). IK lệch quá 0.01 mm thì coi là không tới được và báo lỗi.
 
````

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && for f in ve_hinh_giai_thich.py test_giai_thich.py TRUYEN_NHAN_GAZEBO.md README.md; do \
  patch --no-backup-if-mismatch $f < $S/va/$f.diff || echo "LOI $f"; done; \
  md5sum ve_hinh_giai_thich.py test_giai_thich.py TRUYEN_NHAN_GAZEBO.md README.md
```
Expected:
```
0850b6c36cf2e16afc16eb0d287af213  ve_hinh_giai_thich.py
6d11f03a38ad07300c2476c90738fc4f  test_giai_thich.py
66c41359270cdf69643cb5c99918d06e  TRUYEN_NHAN_GAZEBO.md
e5a66bab76726e98d8cdef5ad7631ea7  README.md
```

- [ ] **Step 2: Ghi lại `GIAI_THICH_DONG_HOC_NGUOC.md` (toàn văn G)**

````markdown GIAI_THICH_DONG_HOC_NGUOC.md
# Động học ngược canhtay_nhom7 và cách tay viết chữ "TDBAO" — giải thích chi tiết, gắn với code

File này giải thích **từng phép tính** mà [`dong_hoc_nguoc.py`](dong_hoc_nguoc.py) làm để cánh tay canhtay_nhom7 viết chữ "TDBAO" lên mặt bàn, và chỉ ra **dòng code** làm phép tính đó. Thứ tự:

1. **Phần 1 — Động học ngược (IK):** bảng DH kiểu DHViz (Modified DH / Craig) và cách gõ nó vào DHViz, động học thuận, Jacobi, IK giải bằng bình phương tối thiểu, bậc tự do thừa.
2. **Phần 2 — Toạ độ chữ "TDBAO" lấy từ đâu:** từ file font Arial ra 96 mảnh phương trình Bézier, rồi thành đường bút 3D.
3. **Phần 3 — Từ toạ độ ra góc khớp đi theo đường cong:** chọn nút trên phương trình, IK từng nút, vận tốc khớp, spline bậc 3 của controller, kiểm sai số.
4. **Phần 4 — Gửi sang Gazebo:** bản tin `JointTrajectory`, node `cong_lenh`, `joint_trajectory_controller`.
5. **Phần 5 — Bảng tóm tắt:** một nút đi hết cả chuỗi.

Một ví dụ chạy xuyên suốt: **nút 340**, nằm trên mảnh #102 (viền ngoài chữ O).

**Cách đọc và cách kiểm file này.**
- Liên kết như [`dong_hoc_nguoc()`](dong_hoc_nguoc.py#L146) mở đúng dòng code (GitHub và VS Code đều hiểu `#L146`).
- Khối code có tiêu đề kiểu `dong_hoc_nguoc.py#L146-L160` là **trích nguyên văn** các dòng đó.
- Khối có dòng `>>>` là lệnh Python thật kèm kết quả in ra; các khối chạy nối tiếp nhau như **một** phiên Python, nên biến tạo ở khối trước dùng được ở khối sau.
- `test_giai_thich.py` kiểm cả ba thứ: liên kết trỏ đúng dòng, trích code giống hệt file, mọi ví dụ `>>>` ra đúng số ghi ở đây. Đổi code mà quên sửa file này thì test đỏ.

Tự chạy lại mọi ví dụ (khoảng 20 s, phần lớn là tính cả quỹ đạo):

```bash
cd ~/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc
source /opt/ros/jazzy/setup.bash
python3 -m doctest -o NORMALIZE_WHITESPACE GIAI_THICH_DONG_HOC_NGUOC.md && echo "moi vi du dung"
```

## 0. Bức tranh tổng

```
file font Arial.ttf
   │  manh_chu()        viền chữ lấy thẳng từ font: 96 mảnh Bézier 2D (mm)                Phần 2.1–2.3
   ▼
duong_but()             thêm z, hạ/nhấc bút, đi trên cao: 125 mảnh 3D                     Phần 2.5
   │
   ▼
lap_quy_dao()           chọn 404 nút trên phương trình; tại mỗi nút:                       Phần 3
   │   ├─ dong_hoc_nguoc()  toạ độ p  ->  góc khớp q            (IK, Phần 1)
   │   ├─ van_toc_khop()    hướng đi  ->  vận tốc khớp q̇
   │   └─ lech_noi_suy()    kiểm spline khớp giữa 2 nút còn bám đường cong ≤ 0.005 mm
   ▼
tao_lenh() + gui()      1 bản tin JointTrajectory: 404 điểm (q, q̇, t)                     Phần 4
   ▼
cong_lenh  ->  arm_controller (spline bậc 3, 100 Hz)  ->  Gazebo  ->  /tcp_pose (đo lại)
```

| Bước | Hàm | Dòng |
|---|---|---|
| Bảng DH kiểu DHViz (Craig), ma trận 1 hàng | [`BANG_DH_DO`](dong_hoc_nguoc.py#L61), [`_A_dh()`](dong_hoc_nguoc.py#L104), [`bang_dhviz()`](dong_hoc_nguoc.py#L136) | 61–73, 104–111, 136–140 |
| Động học thuận, Jacobi | [`khung_dh()`](dong_hoc_nguoc.py#L114), [`diem_cuoi()`](dong_hoc_nguoc.py#L124), [`jacobi()`](dong_hoc_nguoc.py#L129) | 114–133 |
| Động học ngược 1 điểm | [`dong_hoc_nguoc()`](dong_hoc_nguoc.py#L146) | 146–160 |
| Phương trình Bézier | [`bezier()`](dong_hoc_nguoc.py#L174), [`dao_ham_bezier()`](dong_hoc_nguoc.py#L184), [`bang_do_dai()`](dong_hoc_nguoc.py#L190) | 174–194 |
| Viền chữ từ font | [`manh_chu()`](dong_hoc_nguoc.py#L208) | 208–233 |
| Góc nhọn | [`cho_gay()`](dong_hoc_nguoc.py#L251), [`dinh_goc_nhon()`](dong_hoc_nguoc.py#L258) | 242–260 |
| Đường bút 3D | [`Manh`](dong_hoc_nguoc.py#L263), [`duong_but()`](dong_hoc_nguoc.py#L295) | 263–313 |
| Spline của controller, kiểm lệch | [`hermite_khop()`](dong_hoc_nguoc.py#L338), [`lech_noi_suy()`](dong_hoc_nguoc.py#L346) | 338–352 |
| Vận tốc khớp | [`van_toc_khop()`](dong_hoc_nguoc.py#L355) | 355–359 |
| Chọn nút + IK + vận tốc | [`lap_quy_dao()`](dong_hoc_nguoc.py#L408) | 408–454 |
| Bản tin, gửi | [`tao_lenh()`](dong_hoc_nguoc.py#L494), [`gui()`](dong_hoc_nguoc.py#L513) | 494–537 |

Đơn vị trong code: **mm** cho độ dài, **rad** cho góc, **s** cho thời gian (bảng DH ghi độ cho dễ đọc; bảng in ra terminal ghi độ).

---

## 1. Động học ngược: kiến thức và code

### 1.1 Bài toán

Tay có 6 khớp quay `joint_1..joint_6`. Quy ước gửi lệnh của nhóm: khớp 5 (xoay kìm) và khớp 6 (servo kìm) **luôn bằng 0**. Vậy chỉ còn 4 biến

$$
q = (q_1, q_2, q_3, q_4) \quad (\text{rad}).
$$

- **Động học thuận (FK):** biết $q$, tính toạ độ đầu bút $p = f(q) \in \mathbb{R}^3$ (mm, trong khung `base_link`: gốc ở tâm mặt dưới đế, $z$ hướng lên). Luôn có đúng một đáp án.
- **Động học ngược (IK):** biết điểm $p$ muốn tới, tìm $q$ sao cho $f(q) = p$.

IK khó hơn FK vì ba lẽ:
1. $f$ phi tuyến (toàn tích của sin, cos), không đảo ngược trực tiếp được;
2. có **4 ẩn cho 3 phương trình**, nên nếu tới được thì có **vô số nghiệm** (một họ nghiệm 1 chiều) và phải có tiêu chí chọn;
3. mỗi khớp bị giới hạn góc.

Code giải IK bằng **tối ưu số** (mục 1.5), không bằng công thức đóng.

### 1.2 Bảng DH kiểu DHViz (Craig) và ma trận của một hàng

Code dùng quy ước **Denavit–Hartenberg cải biên** (Modified DH, còn gọi là **quy ước Craig**). Đây đúng là quy ước của web [DHViz](https://dr-rodriguez-molina.com/dhviz/) và của các bảng DH cũ trong repo (`canhtay/KIEN_THUC_DH.md`, `canhtay_moi/ros2/canhtay_kit/canhtay_kit/bang_dh.py`). Khung $i$ gắn **trên trục khớp $i$**: trục $z_i$ chính là trục quay của khớp $i$. Mỗi hàng $i$ có 4 tham số:

| Tham số | Nghĩa hình học |
|---|---|
| α(i−1) | góc từ trục z(i−1) sang trục z(i), đo quanh x(i−1) |
| a(i−1) | khoảng cách từ trục z(i−1) tới trục z(i), đo dọc x(i−1) (đường vuông góc chung của hai trục) |
| d(i) | khoảng cách từ x(i−1) tới x(i), đo dọc z(i) |
| θ(i) | góc từ x(i−1) sang x(i), đo quanh z(i); khớp quay: θ(i) = q(i) + góc lệch |

Đi từ khung $i-1$ sang khung $i$ bằng 4 phép biến đổi cơ bản, **hai phép theo trục $x$ trước, hai phép theo trục $z$ sau**:

$$
{}^{i-1}T_i = R_x(\alpha_{i-1})\,T_x(a_{i-1})\,R_z(\theta_i)\,T_z(d_i), \qquad \theta_i = q_i + \theta_i^{\text{lệch}}.
$$

Nhân 4 ma trận thuần nhất 4×4 ra:

$$
{}^{i-1}T_i =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i & 0 & a_{i-1} \\
\sin\theta_i\cos\alpha_{i-1} & \cos\theta_i\cos\alpha_{i-1} & -\sin\alpha_{i-1} & -d_i\sin\alpha_{i-1} \\
\sin\theta_i\sin\alpha_{i-1} & \cos\theta_i\sin\alpha_{i-1} & \cos\alpha_{i-1} & d_i\cos\alpha_{i-1} \\
0 & 0 & 0 & 1
\end{bmatrix}.
$$

Khối 3×3 trên trái là ma trận quay: 3 cột là 3 trục $x_i, y_i, z_i$ nhìn từ khung $i-1$. Cột 3, tức trục khớp $z_i$, chỉ phụ thuộc $\alpha_{i-1}$ chứ không phụ thuộc $\theta_i$, vì quay quanh chính $z_i$ không làm $z_i$ đổi hướng. Cột 4 là gốc khung $i$ nhìn từ khung $i-1$.

Bảng DH của canhtay_nhom7 là [`BANG_DH_DO`](dong_hoc_nguoc.py#L61). Cột theo **đúng thứ tự của DHViz**: α(i−1) (độ), a(i−1) (mm), d(i) (mm), θ(i) lệch (độ). Hàng 7 **cố định** (không có khớp): nó đưa gốc khung 7 tới chỗ hai ngón kìm chạm nhau (đầu bút), nên không cần ma trận dụng cụ riêng. DHViz cũng luôn coi hàng cuối là cố định.

```python dong_hoc_nguoc.py#L61-L73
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
```

Ma trận của một hàng là [`_A_dh()`](dong_hoc_nguoc.py#L104). So từng phần tử với công thức trên: `ct, st` là $\cos\theta_i, \sin\theta_i$; `ca, sa` là $\cos\alpha_{i-1}, \sin\alpha_{i-1}$; dòng 106 cộng góc lệch, `t = _TH0[i] + q`. Chỉ số `i` trong code chạy 0..6, ứng với hàng 1..7 của bảng (hàng 7 gọi với `q = 0`).

```python dong_hoc_nguoc.py#L104-L111
def _A_dh(i, q):
    """Ma tran hang i+1 (Craig, nhu DHViz): Rx(alpha_{i-1}) Tx(a_{i-1}) Rz(theta_i) Tz(d_i), theta_i = _TH0[i] + q."""
    t = _TH0[i] + q
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(_AL[i]), np.sin(_AL[i])
    return np.array([[ct, -st, 0.0, _A[i]],
                     [st * ca, ct * ca, -sa, -sa * _D[i]],
                     [st * sa, ct * sa, ca, ca * _D[i]],
                     [0.0, 0.0, 0.0, 1.0]])
```

Ví dụ hai hàng đầu với $q = 0$:
- **Hàng 1:** $\alpha_0 = 0$, $a_0 = 0$, $\theta_1 = 0$, nên chỉ còn tịnh tiến $d_1$ = 92.597 mm dọc $z_0$. Khung 1 nằm trên trục khớp 1 (trục đứng đi qua gốc `base_link`), cao 92.597 mm.
- **Hàng 2:** $\alpha_1 = -90°$ quay trục $z$ từ thẳng đứng sang nằm ngang (cột 3 thành $(0, 1, 0)$): trục khớp 2 nằm theo $y$. $a_1$ = 10.625 mm là khoảng cách giữa trục khớp 1 và trục khớp 2.

```pycon
>>> import numpy as np
>>> import dong_hoc_nguoc as dh
>>> np.set_printoptions(precision=4, suppress=True)
>>> dh.BANG_DH_DO[0]                   # hàng 1: alpha_0 (độ), a_0 (mm), d_1 (mm), theta_1 lệch (độ)
array([ 0.   ,  0.   , 92.597,  0.   ])
>>> dh._A_dh(0, 0.0).round(4) + 0.0    # + 0.0 để -0.0 in thành 0.0
array([[ 1.   ,  0.   ,  0.   ,  0.   ],
       [ 0.   ,  1.   ,  0.   ,  0.   ],
       [ 0.   ,  0.   ,  1.   , 92.597],
       [ 0.   ,  0.   ,  0.   ,  1.   ]])
>>> dh.BANG_DH_DO[1]                   # hàng 2
array([-90.    ,  10.625 ,   0.    , -89.7967])
>>> dh._A_dh(1, 0.0).round(4) + 0.0
array([[ 0.0035,  1.    ,  0.    , 10.625 ],
       [ 0.    ,  0.    ,  1.    ,  0.    ],
       [ 1.    , -0.0035,  0.    ,  0.    ],
       [ 0.    ,  0.    ,  0.    ,  1.    ]])

```

**Trục z của 6 khung đúng là 6 trục khớp.** Ở $q = 0$, cột 3 của ${}^0T_1 \dots {}^0T_6$ trùng `<axis>` của joint_1..joint_6 trong URDF và đúng như `goi_gui_ban/gazebo_ros2/topic/GOC_KHOP.md` mô tả. Khớp 1 và 5 chỉ lên, khớp 2, 3, 4 nằm ngang theo $+y$, khớp 6 nằm ngang gần như theo $-x$ (dọc thân motor 6). Vì cùng chiều với URDF nên góc gửi đi là góc URDF, không phải đổi dấu:

```pycon
>>> K0 = dh.khung_dh(np.zeros(6))
>>> np.array([T[:3, 2] for T in K0[1:7]]).round(4) + 0.0     # z1..z6 ở q = 0
array([[ 0.    ,  0.    ,  1.    ],
       [ 0.    ,  1.    ,  0.    ],
       [ 0.    ,  1.    ,  0.    ],
       [ 0.    ,  1.    ,  0.    ],
       [ 0.    ,  0.    ,  1.    ],
       [-0.9994,  0.0333,  0.    ]])

```

Test `test_khung_craig_nam_tren_truc_khop_urdf` kiểm điều này với URDF gốc. Mỗi trục $z_i$ lệch `<axis>` tối đa 0.0018°, gốc khung $i$ cách trục khớp $i$ tối đa 0.0012 mm (đo 08/10/2026). Cả hai đều do làm tròn nhiễu CAD, xem README mục 3.

#### Gõ bảng vào DHViz

DHViz nhận $a$, $d$ bằng **mét** và $\alpha$, $\theta$ bằng **radian**. [`bang_dhviz()`](dong_hoc_nguoc.py#L136) đổi đơn vị và làm tròn 6 chữ số thập phân:

```pycon
>>> B = dh.bang_dhviz()                # 7 hàng; cột: alpha(i-1) rad, a(i-1) m, d(i) m, theta(i) rad
>>> for i, (al, a, d, th) in enumerate(B, 1):
...     print('%d | %+.6f | %.6f | %.6f | %+.6f' % (i, al, a, d, th))
1 | +0.000000 | 0.000000 | 0.092597 | +0.000000
2 | -1.570796 | 0.010625 | 0.000000 | -1.567248
3 | +0.000000 | 0.077787 | 0.000000 | -0.003548
4 | +0.000000 | 0.101986 | 0.015563 | +1.570796
5 | +1.570796 | 0.027295 | 0.070686 | -1.604138
6 | +1.570796 | 0.013072 | 0.005047 | +1.753888
7 | +0.000000 | 0.086623 | 0.000000 | +0.000000

```

Cách nhập trên DHViz:
1. Bấm **+ Add link** cho tới khi bảng có 7 hàng.
2. Hàng 1–6 chọn khớp quay **R**; hàng 7 là hàng cuối nên DHViz tự để cố định.
3. Gõ đúng 4 cột theo thứ tự trên, **đủ 6 chữ số**.
4. Ở $q = 0$, đầu bút (gốc khung 7) phải ở khoảng $(0.033,\ 0.018,\ 0.428)$ m: tay dựng đứng, kìm chĩa lên. Tính đủ 6 chữ số thì bảng trên cho $(0.033242,\ 0.018429,\ 0.428231)$ m, còn đầu bút thật ở $z$ = 0.428230 m; chênh 0.0006 mm là do làm tròn.

Kiểm bằng công thức Craig **viết lại riêng** ở đây (không dùng code của `dong_hoc_nguoc.py`), trên 500 tư thế ngẫu nhiên. Gõ ít chữ số hơn thì đầu bút lệch thấy rõ:

```pycon
>>> def fk_bang(B, q6):                # công thức Craig viết lại; B theo đơn vị DHViz (rad, m) -> đầu bút (m)
...     T = np.eye(4)
...     for (al, a, d, th), qi in zip(B, [*q6, 0.0]):
...         ca, sa, ct, st = np.cos(al), np.sin(al), np.cos(th + qi), np.sin(th + qi)
...         T = T @ np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, -sa * d],
...                           [st * sa, ct * sa, ca, ca * d], [0, 0, 0, 1]])
...     return T[:3, 3]
>>> [round(float(x), 6) for x in fk_bang(B, np.zeros(6))]     # q = 0: DHViz phải hiện đúng điểm này (m)
[0.033242, 0.018429, 0.428231]
>>> Q_thu = np.random.default_rng(0).uniform(-np.pi / 2, np.pi / 2, (500, 6))
>>> def lech_khi_go(so_chu_so):        # đầu bút lệch tối đa bao nhiêu (mm) nếu chỉ gõ so_chu_so chữ số thập phân
...     Bg = dh.bang_dhviz().round(so_chu_so)
...     return round(max(float(np.linalg.norm(fk_bang(Bg, q) * 1000 - dh.khung_dh(q)[7][:3, 3])) for q in Q_thu), 4)
>>> lech_khi_go(6), lech_khi_go(4), lech_khi_go(3)
(0.0008, 0.1421, 1.7052)

```

Gõ đủ 6 chữ số thì lệch dưới 0.001 mm. Gõ 3 chữ số (đúng số chữ số ô nhập của DHViz hiện ra) thì lệch tới 1.7 mm. Test `test_bang_dhviz_go_vao_ra_dung_diem_cuoi` kiểm bảng 6 chữ số trên 3000 tư thế.

#### Vì sao bảng Standard DH cũ gõ vào DHViz ra cánh tay khác

Trước ngày 08/10/2026, file này dùng bảng **Standard DH**. Mỗi hàng của bảng đó là $R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)$, tức hai phép theo $z$ trước, hai phép theo $x$ sau, và trục khớp $i$ là $z_{i-1}$ (nằm ở khung trước). Cùng 4 con số nhưng nhân theo thứ tự khác thì ra một cánh tay khác. DHViz luôn nhân theo Craig, nên gõ nguyên bảng cũ vào thì DHViz dựng ra một cánh tay không phải canhtay_nhom7:

```pycon
>>> cu = np.array([                    # bảng Standard DH cũ: theta lệch (độ), d (mm), a (mm), alpha (độ)
...     [0.000000, 92.5970, 10.6250, -90.0],
...     [-89.796704, 0.0, 77.7865, 0.0],
...     [-0.203296, 0.0, 101.9860, 0.0],
...     [90.000000, 15.5630, 27.2950, 90.0],
...     [-91.910309, 70.6860, 13.0722, 90.0],
...     [100.490408, 5.0468, 86.6229, 0.0]])
>>> go_nham = np.column_stack([np.radians(cu[:, 3]), cu[:, 2] / 1000, cu[:, 1] / 1000, np.radians(cu[:, 0])])
>>> (fk_bang(go_nham, np.zeros(6)) * 1000).round(3)    # DHViz dựng ra đầu bút ở đây (mm)
array([159.785, 102.782, 205.013])
>>> dh.diem_cuoi(np.zeros(4)).round(3)                 # đầu bút thật của canhtay_nhom7 (mm)
array([ 33.242,  18.429, 428.23 ])

```

**Đổi bảng cũ sang Craig** (quy tắc ở `canhtay/KIEN_THUC_DH.md` mục 6). Phép tịnh tiến theo $x$ và phép quay quanh $x$ đổi chỗ được cho nhau ($T_x(a)R_x(\alpha) = R_x(\alpha)T_x(a)$), nên tích 6 hàng Standard nhóm lại được thành 7 hàng Craig:

$$
\prod_{i=1}^{6} R_z(\theta_i)T_z(d_i)T_x(a_i)R_x(\alpha_i)
= \underbrace{R_z(\theta_1)T_z(d_1)}_{\text{hàng 1}}\;
\underbrace{R_x(\alpha_1)T_x(a_1)R_z(\theta_2)T_z(d_2)}_{\text{hàng 2}}\cdots
\underbrace{R_x(\alpha_6)T_x(a_6)}_{\text{hàng 7 (cố định)}} .
$$

Nghĩa là:
- cặp $(d, \theta)$ giữ nguyên hàng;
- cặp $(\alpha, a)$ dời xuống hàng sau;
- hàng 1 có $(\alpha_0, a_0) = (0, 0)$;
- cặp $(\alpha_6, a_6)$ của hàng 6 cũ thành hàng 7 cố định.

Hai bảng mô tả **cùng một cánh tay**, chỉ khác chỗ đặt khung trung gian:

```pycon
>>> doi = np.vstack([[0.0, 0.0, cu[0, 1], cu[0, 0]],
...                  np.column_stack([cu[:-1, 3], cu[:-1, 2], cu[1:, 1], cu[1:, 0]]),
...                  [cu[-1, 3], cu[-1, 2], 0.0, 0.0]])
>>> np.array_equal(doi, dh.BANG_DH_DO)                 # ra đúng bảng trong code
True
>>> def fk_chuan(cu, q6):              # công thức Standard DH (Rz Tz Tx Rx) -> đầu bút (mm)
...     T = np.eye(4)
...     for (th, d, a, al), qi in zip(cu, q6):
...         ct, st = np.cos(np.radians(th) + qi), np.sin(np.radians(th) + qi)
...         ca, sa = np.cos(np.radians(al)), np.sin(np.radians(al))
...         T = T @ np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st],
...                           [0, sa, ca, d], [0, 0, 0, 1]])
...     return T[:3, 3]
>>> max(float(np.linalg.norm(fk_chuan(cu, q) - dh.khung_dh(q)[7][:3, 3])) for q in Q_thu) < 1e-9
True

```

Vì cùng một cánh tay nên mọi góc khớp, nút, vận tốc ở Phần 2–5 và kết quả Gazebo ngày 06/10/2026 vẫn đúng. Đổi bảng xong, quỹ đạo tính lại khớp bản cũ: toạ độ nút lệch $10^{-12}$ mm, đường spline lệch $10^{-6}$ mm (đo 08/10/2026). Test `test_bang_craig_cung_canh_tay_voi_bang_chuan_cu` giữ bảng cũ để kiểm mãi.

### 1.3 Động học thuận (FK)

Nhân nối tiếp 7 ma trận:

$$
{}^0T_k = {}^0T_1\,{}^1T_2 \cdots {}^{k-1}T_k \quad (k = 1..7), \qquad f(q) = \text{3 phần tử đầu của cột 4 của } {}^0T_7 .
$$

Khung 1..6 nằm trên trục khớp 1..6; khung 7 có gốc ở đầu bút. [`khung_dh()`](dong_hoc_nguoc.py#L114) trả cả 8 ma trận ${}^0T_0 = I, {}^0T_1, \dots, {}^0T_7$, vì Jacobi cần các khung giữa. [`diem_cuoi()`](dong_hoc_nguoc.py#L124) gán khớp 5 = khớp 6 = 0 rồi lấy cột 4 của khung cuối:

```python dong_hoc_nguoc.py#L114-L126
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
```

Hai tư thế để hình dung: $q = 0$ (tay dựng đứng, kìm chĩa lên) và tư thế tham chiếu $q_{\text{ref}} = (0°, 45°, 45°, 45°)$ ([`Q_THAM_CHIEU`](dong_hoc_nguoc.py#L77)), đầu bút ở gần mặt bàn:

```pycon
>>> dh.diem_cuoi(np.zeros(4)).round(3)
array([ 33.242,  18.429, 428.23 ])
>>> dh.diem_cuoi(dh.Q_THAM_CHIEU).round(3)
array([262.222,  18.429,  21.397])
>>> len(dh.khung_dh(np.zeros(6)))      # 8 khung: 0 (base_link), 1..6 (trên trục khớp), 7 (đầu bút)
8

```

### 1.4 Jacobi vị trí

Jacobi $J(q) = \partial f / \partial q$ là ma trận 3×4 (mm/rad): cột $i$ cho biết đầu bút đi theo hướng nào, nhanh bao nhiêu khi riêng khớp $i$ quay. Với vận tốc: $\dot p = J(q)\,\dot q$.

Với khớp quay có công thức hình học, không phải đạo hàm từng sin, cos. Trong quy ước Craig, khớp $i$ quay quanh trục $z_i$ **của chính khung $i$** (cột 3 của ${}^0T_i$), trục này đi qua gốc $o_i$ (cột 4 của ${}^0T_i$). Quay một góc nhỏ $dq_i$ thì mọi thứ phía sau khớp, kể cả đầu bút $p$, quay tròn quanh trục đó. Theo công thức vận tốc của vật quay $v = \omega \times r$:

$$
dp = \big(z_i \times (p - o_i)\big)\,dq_i
\quad\Longrightarrow\quad
J_{:,i} = z_i \times (p - o_i), \qquad i = 1..4 .
$$

[`jacobi()`](dong_hoc_nguoc.py#L129) viết đúng như vậy; `K[i]` với `i = 1..4` là ${}^0T_1 .. {}^0T_4$, tức các khung nằm trên trục khớp 1..4. Với bảng Standard DH cũ thì trục khớp $i$ là $z$ của khung $i-1$, nên code cũ lấy `K[0..3]`. Đổi quy ước mà quên đổi chỉ số thì Jacobi sai; test `test_jacobi_khop_sai_phan` bắt được lỗi này.

```python dong_hoc_nguoc.py#L129-L133
def jacobi(q4):
    """Jacobi vi tri 3x4 (mm/rad): cot i = z_i x (p - o_i), khung i (Craig) nam tren truc khop i, i = 1..4."""
    K = khung_dh([*q4, 0.0, 0.0])
    p = K[7][:3, 3]
    return np.column_stack([np.cross(K[i][:3, 2], p - K[i][:3, 3]) for i in range(1, 5)])
```

Số cụ thể của Jacobi ở mục 1.6, sau khi đã có góc khớp của nút 340.

### 1.5 Giải IK = bài toán bình phương tối thiểu

Code tìm $q$ bằng cách **cực tiểu một hàm sai số**:

$$
\min_{q \,\in\, [-88°,\ 88°]^4}\ \frac12 \lVert r(q) \rVert^2,
\qquad
r(q) = \begin{bmatrix} f(q) - p \\ \lambda\,(q - q_{\text{ref}}) \end{bmatrix} \in \mathbb{R}^7 .
$$

- 3 phần tử đầu: đầu bút lệch đích bao nhiêu (mm).
- 4 phần tử sau: góc khớp cách tư thế tham chiếu bao nhiêu (rad), nhân trọng số nhỏ $\lambda$ = [`LAM`](dong_hoc_nguoc.py#L78) = 0.01.
- Giới hạn ±88° là [`GIOI_HAN`](dong_hoc_nguoc.py#L76) (URDF cho ±90°; chừa 2° để node `cong_lenh` không phải kẹp).

Code ([`dong_hoc_nguoc()`](dong_hoc_nguoc.py#L146)):

```python dong_hoc_nguoc.py#L146-L160
def dong_hoc_nguoc(p, q_dau, q_tham_chieu=Q_THAM_CHIEU):
    """Goc khop 1..4 (rad) dua diem cuoi (theo BANG DH) toi p (mm); khop 5 = khop 6 = 0.
    4 khop cho 3 toa do -> vo so nghiem: chon nghiem gan q_tham_chieu nhat (trong so LAM rat nho nen
    vi tri van dung tuyet doi), trong gioi han +-GIOI_HAN. Bat dau tu q_dau (nghiem diem truoc) de quy
    dao tron. Khong toi duoc (lech > SAI_SO_MM) -> ValueError."""
    p = np.asarray(p, float)
    q0 = np.clip(np.asarray(q_dau, float), -GIOI_HAN, GIOI_HAN)
    kq = least_squares(lambda q: np.concatenate([diem_cuoi(q) - p, LAM * (q - q_tham_chieu)]), q0,
                       jac=lambda q: np.vstack([jacobi(q), LAM * np.eye(4)]),
                       bounds=(-GIOI_HAN, GIOI_HAN), xtol=1e-10, ftol=1e-10, gtol=1e-10)
    lech = np.linalg.norm(diem_cuoi(kq.x) - p)
    if lech > SAI_SO_MM:
        raise ValueError('diem (%.1f, %.1f, %.1f) mm ngoai tam canhtay_nhom7 (IK lech %.2f mm)'
                         % (p[0], p[1], p[2], lech))
    return kq.x
```

Dòng 153 là $r(q)$. Dòng 154 là ma trận đạo hàm của $r$, đưa thẳng cho `least_squares` (không bắt scipy tự đạo hàm số) nên mỗi bước lặp chính xác và rẻ:

$$
\frac{\partial r}{\partial q} = \begin{bmatrix} J(q) \\ \lambda I_4 \end{bmatrix} \in \mathbb{R}^{7 \times 4}.
$$

**Một bước lặp làm gì.** Quanh $q$ hiện tại, tuyến tính hoá $f(q + \Delta q) \approx f(q) + J\,\Delta q$, rồi chọn $\Delta q$ làm nhỏ nhất $\lVert r \rVert^2$ của bài toán đã tuyến tính hoá. Đặt đạo hàm theo $\Delta q$ bằng 0 được phương trình chuẩn (bước Gauss–Newton):

$$
\big(J^\top J + \lambda^2 I\big)\,\Delta q = -\Big(J^\top \big(f(q) - p\big) + \lambda^2\,(q - q_{\text{ref}})\Big).
$$

`least_squares` có cận (`bounds`) nên dùng phương pháp mặc định `trf` (Trust Region Reflective): giải bài toán tuyến tính đó nhưng giới hạn độ dài bước $\Delta q$ trong một "vùng tin cậy" (bước quá xa thì phép tuyến tính hoá không còn đúng), và khi bước chạm biên ±88° thì "phản xạ" vào trong. Lặp tới khi các ngưỡng `xtol`, `ftol`, `gtol` = $10^{-10}$ thoả.

**$\lambda$ làm hai việc.**
1. **Chọn một nghiệm trong vô số nghiệm.** Mọi $q$ trong họ nghiệm đều làm 3 phần tử đầu bằng 0; phần $\lambda(q - q_{\text{ref}})$ khiến bộ giải chọn nghiệm **gần $q_{\text{ref}}$ nhất**.
2. **Làm hệ giải được.** $J^\top J$ là 4×4 nhưng chỉ hạng 3 (mục 1.6) nên suy biến; cộng $\lambda^2 I$ thì khả nghịch. Đây là ý của phương pháp *damped least squares* (Levenberg–Marquardt).

$\lambda$ nhỏ nên vị trí vẫn gần như đúng tuyệt đối. Tại nghiệm, gradient bằng 0: $J^\top (f - p) = -\lambda^2 (q - q_{\text{ref}})$, nên đầu bút chỉ lệch cỡ $\lambda^2 \lVert q - q_{\text{ref}} \rVert / \sigma_{\min}(J) \approx 10^{-4} \cdot 0.082 / 89 \approx 10^{-7}$ mm ($\sigma_{\min}$ ở mục 1.6). Số đo ở nút 340: dưới $10^{-6}$ mm.

**Điểm xuất phát.** Tham số `q_dau` là nghiệm của nút trước: trong [`lap_quy_dao()`](dong_hoc_nguoc.py#L408), dòng 429 gọi `dong_hoc_nguoc(p1, Q[-1])`. Hai nút liền nhau cách ≤ 5 mm nên nghiệm cũ đã rất gần: ở nút 340, xuất phát từ nghiệm nút 339 thì `least_squares` chỉ tính hàm 8 lần, xuất phát từ $q_{\text{ref}}$ thì 35 lần (đo 07/10/2026), ra cùng một nghiệm. Quan trọng hơn tốc độ: xuất phát gần thì không nhảy sang nhánh nghiệm khác, nên góc khớp đổi liền giữa các nút (giữa 2 nút đổi tối đa 0.033 rad, README mục 3).

**Không tới được.** Dòng 156–159 tính lại $\lVert f(q) - p \rVert$; lớn hơn [`SAI_SO_MM`](dong_hoc_nguoc.py#L79) = 0.01 mm nghĩa là điểm nằm ngoài tầm tay → `ValueError`. `main` bắt lỗi này, in `KHONG GUI` và không gửi gì (không gửi nửa quỹ đạo).

**Ví dụ: IK của nút 340.** Toạ độ nút lấy từ phương trình của mảnh #102 (Phần 2 và 3 giải thích vì sao đúng điểm này):

```pycon
>>> m = dh.duong_but(dh.manh_chu())[101]        # mảnh #102 trên chữ O (Phần 2)
>>> p = m.diem(m.s_tai(2 * m.dai / 3))[0]        # nút 340 nằm ở 2/3 độ dài mảnh (mục 3.3)
>>> p.round(4)
array([253.6975,   7.8182,   0.    ])
>>> q = dh.dong_hoc_nguoc(p, dh.Q_THAM_CHIEU)
>>> np.degrees(q).round(4)                       # góc khớp 1..4 (độ)
array([-2.3986, 48.6429, 46.7753, 44.8589])
>>> float(np.linalg.norm(dh.diem_cuoi(q) - p)) < 1e-6      # FK của nghiệm về đúng p
True
>>> round(float(dh.LAM * np.linalg.norm(q - dh.Q_THAM_CHIEU)), 6)    # phần "gần q_ref" của r(q)
0.000822

```

### 1.6 Thừa một bậc tự do: không gian null

```pycon
>>> J = dh.jacobi(q)
>>> J.round(4)
array([[  -7.8182,  -92.5159, -143.661 , -134.0395],
       [ 253.6975,    3.8754,    6.0178,    5.6147],
       [   0.    , -242.523 , -183.954 ,  -82.4237]])
>>> e = 1e-6
>>> J_so = np.column_stack([(dh.diem_cuoi(q + e * np.eye(4)[i]) - dh.diem_cuoi(q - e * np.eye(4)[i])) / (2 * e)
...                         for i in range(4)])
>>> float(np.abs(J - J_so).max()) < 1e-5         # công thức z x (p - o) khớp đạo hàm số của FK
True
>>> U, sv, Vt = np.linalg.svd(J)
>>> sv.round(2)                                  # 3 giá trị suy biến khác 0: J có hạng 3
array([372.74, 253.51,  88.97])
>>> n = Vt[-1] * np.sign(Vt[-1][1])              # vectơ thứ 4 của Vt: J n = 0
>>> n.round(4) + 0.0, float(np.linalg.norm(J @ n)) < 1e-9
(array([ 0.    ,  0.3862, -0.7499,  0.5371]), True)

```

Đọc kết quả:
- Cột 1 của $J$ là $(-7.8, 253.7, 0)$: quay khớp 1 (đế, trục đứng) chỉ đẩy bút theo phương ngang, vuông góc với cánh tay, mức đẩy bằng khoảng cách ngang từ trục tới bút (≈ 253.8 mm/rad); thành phần $z$ bằng 0 vì quay quanh trục đứng không đổi độ cao.
- $J$ chỉ có 3 giá trị suy biến khác 0 nên có một hướng $n = (0,\ 0.386,\ -0.750,\ 0.537)$ với $J n = 0$: quay đồng thời khớp 2, 3, 4 theo tỉ lệ này thì **đầu bút đứng yên**, chỉ có thân tay gập lại và bút đổi độ nghiêng. Đó là bậc tự do thừa. Trong họ nghiệm này, IK chọn điểm gần $q_{\text{ref}}$ nhất.

Jacobi là đại lượng vật lý (đầu bút đi thế nào khi khớp quay), nên ra **đúng các số như khi dùng bảng Standard DH cũ**. Chỉ gốc các khung trung gian là đổi.

Hướng bút là trục $z_5$ (trục khớp 5, cột 3 của ${}^0T_5$). IK không ràng buộc hướng bút, nên ở nút 340 bút nghiêng 39.7° so với phương thẳng đứng (README mục 5 giải thích vì sao không ép bút đứng thẳng):

```pycon
>>> K = dh.khung_dh([*q, 0.0, 0.0])
>>> np.array([T[:3, 3] for T in K]).round(3)     # gốc 8 khung o0..o7 (mm), o7 = đầu bút
array([[  0.   ,   0.   ,   0.   ],
       [  0.   ,   0.   ,  92.597],
       [ 10.616,  -0.445,  92.597],
       [ 69.133,  -2.896, 143.787],
       [171.226,   8.404, 134.157],
       [195.385,   7.392,  62.346],
       [199.056,  -5.67 ,  65.848],
       [253.698,   7.818,   0.   ]])
>>> K[5][:3, 2].round(4)                         # trục z5 = hướng bút
array([ 0.6385, -0.0267, -0.7691])
>>> round(float(np.degrees(np.arccos(-K[5][2, 2]))), 1)     # góc giữa bút và phương thẳng đứng (độ)
39.7

```

![Hình 1 – tư thế tay tại nút 340](hinh_giai_thich/h1_tu_the_tay.png)

*Hình 1.* Gốc 8 khung DH kiểu Craig (`khung_dh`) nối lại thành "xương" cánh tay tại nút 340. Khung 1..6 nằm trên trục khớp 1..6, khung 7 ở đầu bút. Trái: nhìn ngang; phải: nhìn từ trên xuống, đầu bút nằm trên viền chữ O.

---

## 2. Toạ độ chữ "TDBAO" lấy từ đâu

### 2.1 Từ file font Arial ra các mảnh Bézier

Chữ không vẽ tay, không gõ toạ độ: chương trình lấy thẳng **viền chữ của font Arial**, file [`FONT_ARIAL`](dong_hoc_nguoc.py#L81) = `/usr/share/fonts/truetype/msttcorefonts/Arial.ttf`. Font TrueType lưu mỗi chữ cái bằng các **đường viền kín**; mỗi đường viền là một chuỗi **đoạn thẳng** và **đường cong Bézier bậc 2**.

matplotlib đọc font (qua thư viện FreeType) và trả viền của cả chuỗi "TDBAO" dưới dạng `TextPath`: danh sách đỉnh kèm mã lệnh vẽ. `iter_bezier()` cắt nó thành từng mảnh `(BezierSegment, mã)`:

| Mã | Tên trong matplotlib | Nghĩa | Số lần trong "TDBAO" | Code làm gì |
|---|---|---|---|---|
| 1 | `MOVETO` | bắt đầu một đường viền mới | 10 | mở vòng mới |
| 2 | `LINETO` | đoạn thẳng, 2 điểm điều khiển | 34 | giữ |
| 3 | `CURVE3` | cong bậc 2, 3 điểm điều khiển | 62 | giữ |
| 79 | `CLOSEPOLY` | đóng vòng về điểm đầu | 10 | bỏ (dài 0) |

`CLOSEPOLY` ở đây dài 0 vì đường viền nào của font cũng đã tự quay về đúng điểm đầu. Code ([`manh_chu()`](dong_hoc_nguoc.py#L208)):

```python dong_hoc_nguoc.py#L217-L233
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
```

Kết quả: 10 đường viền ("vòng"): T 1, D 2 (viền ngoài + lỗ trong), B 3, A 2, O 2; tổng 96 mảnh, 34 thẳng, 62 cong:

```pycon
>>> from collections import Counter
>>> from matplotlib.font_manager import FontProperties
>>> from matplotlib.textpath import TextPath
>>> fp = FontProperties(fname=dh.FONT_ARIAL)
>>> cao_T = TextPath((0, 0), 'T', size=1, prop=fp).vertices[:, 1].max()
>>> em = dh.CAO_CHU_MM / cao_T
>>> round(float(cao_T), 8), round(float(em), 4)
(0.71578125, 41.9122)
>>> sorted(Counter(int(c) for _, c in TextPath((0, 0), dh.CHU, size=em, prop=fp).iter_bezier()).items())
[(1, 10), (2, 34), (3, 62), (79, 10)]
>>> vongs = dh.manh_chu()
>>> [len(v) for v in vongs]                      # số mảnh của 10 vòng
[8, 12, 10, 14, 9, 10, 8, 5, 11, 9]
>>> tat = [C for v in vongs for C in v]
>>> len(tat), sum(len(C) == 2 for C in tat), sum(len(C) == 3 for C in tat)
(96, 34, 62)

```

### 2.2 Cỡ chữ, vị trí, hướng

1. **Cỡ chữ (dòng 221).** Với `size=1`, chữ T cao 0.71578125 đơn vị (tỉ lệ chiều cao chữ hoa / cỡ chữ của Arial). Muốn chữ hoa cao [`CAO_CHU_MM`](dong_hoc_nguoc.py#L83) = 30 mm thì cỡ chữ `em` = 30 / 0.71578125 = 41.9122. `TextPath` trả toạ độ theo đúng đơn vị của cỡ chữ, nên toạ độ ra chính là mm.
2. **Vị trí (dòng 231–233).** Lấy điểm dày 0.2 mm trên mọi mảnh để biết khung bao chữ, rồi cộng mọi điểm điều khiển với một vectơ `dich` để tâm khung bao rơi đúng [`TAM_CHU`](dong_hoc_nguoc.py#L84) = (210, 0) mm. Cộng vào điểm điều khiển là đủ: tổng các hệ số trong công thức Bézier (mục 2.3) bằng 1, nên điểm điều khiển dời bao nhiêu thì cả đường cong dời bấy nhiêu.
3. **Hướng.** Font có $x$ sang phải, $y$ lên trên; code giữ nguyên và đặt thẳng vào $x$, $y$ của `base_link`. Chữ chạy theo $+x$, đầu chữ hướng $+y$; nhìn từ trên xuống ($x$ sang phải, $y$ lên trên) chữ đọc xuôi. Chữ nằm trước mặt robot, cách trục khớp 1 từ 139 tới 281 mm.

```pycon
>>> goc_font = TextPath((0, 0), dh.CHU, size=em, prop=fp).vertices[0]    # điểm đầu chữ T trong font
>>> goc_font.round(4), vongs[0][0][0].round(4)                          # trước / sau khi dời
(array([10.8644,  0.    ]), array([149.1233, -15.0131]))
>>> (vongs[0][0][0] - goc_font).round(4)                                 # vectơ dich
array([138.2588, -15.0131])
>>> net = np.vstack(dh.net_chu())                # viền dạng điểm dày 0.2 mm, lấy từ phương trình
>>> net.min(0).round(1), net.max(0).round(1)     # khung chữ trên bàn (mm)
(array([139.2, -15.5]), array([280.8,  15.5]))
>>> ((net.min(0) + net.max(0)) / 2).round(6) + 0.0      # tâm khung = TAM_CHU
array([210.,   0.])

```

![Hình 2 – đường bút và nút](hinh_giai_thich/h2_duong_but_nut.png)

*Hình 2.* Kết quả của Phần 2 và 3 nhìn từ trên xuống: nét viết (xanh) vẽ thẳng từ phương trình các mảnh, đoạn đi trên cao (xám đứt), 404 nút đưa vào IK (chấm), 30 góc nhọn (vòng cam). Nút dày ở sát góc nhọn và đầu vòng, thưa trên đoạn thẳng (mục 3.3).

### 2.3 Phương trình Bézier, đạo hàm, độ dài cung

Mảnh có $n + 1$ điểm điều khiển $C_0, \dots, C_n$ là đường cong

$$
C(s) = \sum_{k=0}^{n} \binom{n}{k} (1 - s)^{n-k} s^k \, C_k, \qquad s \in [0, 1].
$$

- $n = 1$: $C(s) = (1 - s)\,P_0 + s\,P_1$ — đoạn thẳng.
- $n = 2$: $C(s) = (1 - s)^2 P_0 + 2s(1 - s)\,P_1 + s^2 P_2$ — cong bậc 2 (một cung parabol). Đường đi qua $P_0$ ($s = 0$) và $P_2$ ($s = 1$) nhưng **không** đi qua $P_1$; $P_1$ kéo đường cong về phía nó.

Đạo hàm theo $s$ cũng là một đường Bézier, thấp hơn một bậc:

$$
C'(s) = n \sum_{k=0}^{n-1} \binom{n-1}{k} (1 - s)^{n-1-k} s^k \, (C_{k+1} - C_k),
\qquad
n = 2:\ C'(s) = 2(1 - s)(P_1 - P_0) + 2s(P_2 - P_1).
$$

$C'(s)$ chỉ hướng đi (tiếp tuyến) tại $s$; $\hat h = C'(s) / \lVert C'(s) \rVert$ là vectơ đơn vị tiếp tuyến, dùng ở Phần 3. Ở hai đầu, $C'(0) = n(C_1 - C_0)$ và $C'(1) = n(C_n - C_{n-1})$: tiếp tuyến ở đầu mảnh nằm dọc cạnh đầu / cạnh cuối của đa giác điều khiển (dùng ở mục 2.4).

[`bezier()`](dong_hoc_nguoc.py#L174) viết đúng công thức tổng (`math.comb(n, k)` là $\binom{n}{k}$). [`dao_ham_bezier()`](dong_hoc_nguoc.py#L184) gọi lại `bezier` với điểm điều khiển `(len(C) - 1) * np.diff(C, axis=0)`, tức $n(C_{k+1} - C_k)$:

```python dong_hoc_nguoc.py#L174-L187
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
```

**Độ dài cung.** $s$ tăng đều không có nghĩa là bút đi đều: trên mảnh cong, $\lVert C'(s) \rVert$ đổi theo $s$. Muốn đặt nút cách đều **theo quãng đường thật** và tính thời gian bằng quãng đường chia tốc độ, cần độ dài cung

$$
\ell(s) = \int_0^s \lVert C'(u) \rVert \, du .
$$

Tích phân này không có dạng gọn, nên [`bang_do_dai()`](dong_hoc_nguoc.py#L190) lập bảng tra: chia $s$ thành 4000 khoảng, cộng dồn chiều dài các dây cung. Mảnh dài nhất của "TDBAO" ≤ 31 mm, mỗi khoảng ≤ 0.008 mm, sai số độ dài dưới $10^{-6}$ mm. Đổi qua lại giữa $\ell$ và $s$ bằng nội suy tuyến tính trên bảng: [`Manh.s_tai()`](dong_hoc_nguoc.py#L286), [`Manh.l_tai()`](dong_hoc_nguoc.py#L290).

```python dong_hoc_nguoc.py#L190-L194
def bang_do_dai(C, n=4000):
    """Bang tra (s, l): l = do dai cung (mm) tu s = 0 toi s, tinh bang polyline n doan tren chinh phuong trinh
    (manh TDBAO dai <= 31 mm -> sai so do dai < 1e-6 mm). Dung de dat nut cach deu theo do dai."""
    s = np.linspace(0.0, 1.0, n + 1)
    return s, np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(bezier(C, s), axis=0), axis=1))])
```

**Ví dụ: mảnh #102** — mảnh đầu tiên của vòng 9 (viền ngoài chữ O), cong bậc 2, dài 12.6766 mm. Nút 340 nằm ở $\ell$ = 8.4511 mm, tức $s$ = 0.6388. Tính bằng công thức và so với code:

```pycon
>>> mb = dh.duong_but(vongs)
>>> m = mb[101]                                  # mảnh #102 (bảng mảnh đếm từ 1)
>>> m.vong, m.pha, len(m.C) - 1, round(m.dai, 4)
(9, 'viet', 2, 12.6766)
>>> m.C.round(4)                                 # P0, P1, P2 (mm); z = 0 vì là nét viết
array([[252.062 ,  -0.4028,   0.    ],
       [252.062 ,   7.0694,   0.    ],
       [256.0699,  11.2934,   0.    ]])
>>> l1 = np.linspace(0.0, m.dai, 4)[2]
>>> s1 = float(m.s_tai(l1))
>>> round(l1, 4), round(s1, 4)
(8.4511, 0.6388)
>>> P0, P1, P2 = m.C
>>> ((1 - s1) ** 2 * P0 + 2 * s1 * (1 - s1) * P1 + s1 ** 2 * P2).round(4)    # công thức bậc 2
array([253.6975,   7.8182,   0.    ])
>>> np.allclose(m.diem(s1)[0], p)                                             # = p của mục 1.5
True
>>> c1 = m.tiep(s1)[0]
>>> c1.round(4), (2 * (1 - s1) * (P1 - P0) + 2 * s1 * (P2 - P1)).round(4)    # code / công thức C'(s)
(array([ 5.1204, 10.7945,  0.    ]), array([ 5.1204, 10.7945,  0.    ]))
>>> h = c1 / np.linalg.norm(c1)
>>> round(float(np.linalg.norm(c1)), 4), h.round(4)
(11.9473, array([0.4286, 0.9035, 0.    ]))

```

![Hình 3 – mảnh 102](hinh_giai_thich/h3_manh_102.png)

*Hình 3.* Mảnh #102: 3 điểm điều khiển lấy từ font (xám), đường cong $C(s)$ (xanh), 6 nút đặt đúng trên đường cong kèm tham số $s$, tiếp tuyến $\hat h$ tại nút 340, và dây cung nút 339 → 340 (cam) — nếu nối thẳng như cách cũ thì giữa dây cung cách đường cong 0.137 mm.

### 2.4 Góc nhọn

Hai mảnh liền nhau luôn trùng điểm nối (cuối mảnh trước = đầu mảnh sau), nhưng hướng có thể gãy. Góc gãy tính từ tiếp tuyến ở hai đầu (mục 2.3):

$$
\varphi = \arccos\big(\hat t_{\text{cuối}} \cdot \hat t_{\text{đầu}}\big),
\qquad
\hat t_{\text{đầu}} = \frac{C_1 - C_0}{\lVert C_1 - C_0 \rVert} \ \text{(mảnh sau)},
\quad
\hat t_{\text{cuối}} = \frac{C_n - C_{n-1}}{\lVert C_n - C_{n-1} \rVert} \ \text{(mảnh trước)}.
$$

$\varphi$ > [`GOC_GAY_DO`](dong_hoc_nguoc.py#L86) = 10° là **góc nhọn**: tay phải dừng hẳn ở đỉnh (vận tốc 0) mới vẽ được góc sắc. Còn lại là chỗ nối trơn: tay chạy liền qua. Code: [`_huong()`](dong_hoc_nguoc.py#L242), [`cho_gay()`](dong_hoc_nguoc.py#L251), [`dinh_goc_nhon()`](dong_hoc_nguoc.py#L258):

```python dong_hoc_nguoc.py#L242-L255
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
```

`vong[i - 1]` với `i = 0` là `vong[-1]`: mảnh cuối vòng, vì vòng kín. "TDBAO" có 30 góc nhọn từ 67.7° tới 152.8° và 66 chỗ nối trơn lệch không quá 0.48°, nên ngưỡng 10° tách rất rõ:

```pycon
>>> phi = np.array([np.degrees(np.arccos(np.clip(dh._huong(v[i - 1], False) @ dh._huong(C, True), -1, 1)))
...                 for v in vongs for i, C in enumerate(v)])
>>> int((phi > 10).sum()), round(float(phi[phi > 10].min()), 1), round(float(phi[phi > 10].max()), 1)
(30, 67.7, 152.8)
>>> int((phi <= 10).sum()), round(float(phi[phi <= 10].max()), 2)
(66, 0.48)
>>> [int(dh.cho_gay(v).sum()) for v in vongs]   # góc nhọn của từng vòng
[8, 2, 2, 3, 2, 2, 8, 3, 0, 0]
>>> len(dh.dinh_goc_nhon(vongs))
30

```

### 2.5 Đường bút 3D: 125 mảnh

Viền chữ mới là 2D. [`duong_but()`](dong_hoc_nguoc.py#L295) thêm $z$ và nối các vòng thành một đường bút liền. Với mỗi vòng $k$:
1. (từ vòng 2) **đi** trên cao $z$ = [`Z_NHAC`](dong_hoc_nguoc.py#L85) = 15 mm, đoạn thẳng từ trên điểm đầu vòng trước tới trên điểm đầu vòng này, tốc độ `V_DI` = 40 mm/s;
2. **hạ bút** thẳng đứng từ $z = 15$ xuống $z$ = `Z_VIET` = 0, tốc độ `V_HA` = 15 mm/s;
3. **viết**: từng mảnh viền, thêm cột $z = 0$ vào điểm điều khiển (`np.column_stack`), tốc độ [`V_VIET`](dong_hoc_nguoc.py#L94) = 15 mm/s;
4. **nhấc bút** thẳng đứng về $z = 15$.

Mỗi phần là một [`Manh`](dong_hoc_nguoc.py#L263): một đường Bézier 3D (đi / hạ / nhấc là Bézier bậc 1), kèm tốc độ `v` và hai cờ `dung_dau`, `dung_cuoi` (tay dừng ở đầu / cuối mảnh). Cờ dừng bật ở: hai đầu mảnh đi, hạ, nhấc; đầu và cuối mỗi vòng; mọi góc nhọn (`gay[i]` là chỗ nối **vào** mảnh i, `gay[(i + 1) % len(v)]` là chỗ nối **ra** khỏi mảnh i):

```python dong_hoc_nguoc.py#L301-L313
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

Tổng 9 đi + 10 hạ + 96 viết + 10 nhấc = 125 mảnh. Tới đây vẫn là **phương trình**, chưa lấy mẫu điểm nào:

```pycon
>>> len(mb), [sum(x.pha == f for x in mb) for f in (dh.PHA_DI, dh.PHA_HA, dh.PHA_VIET, dh.PHA_NHAC)]
(125, [9, 10, 96, 10])
>>> mb[0].pha, mb[0].C.round(4)                  # mảnh #1: hạ bút xuống điểm đầu chữ T
('ha', array([[149.1233, -15.0131,  15.    ],
       [149.1233, -15.0131,   0.    ]]))
>>> m.dung_dau, m.dung_cuoi                      # mảnh #102: dừng ở đầu (đầu vòng 9), chạy liền ở cuối
(True, False)

```

---

## 3. Từ toạ độ ra góc khớp, đi đúng theo đường cong

### 3.1 Controller nối 2 điểm thế nào

Thứ gửi được cho tay chỉ là danh sách **điểm trong không gian khớp**: tới thời điểm $t_j$ các khớp phải ở góc $q_j$ (và có vận tốc $\dot q_j$, nếu gửi kèm). `joint_trajectory_controller` (JTC) tự nối giữa 2 điểm liền nhau, **từng khớp riêng**, không biết gì về đường cong hay toạ độ đầu bút. Tài liệu trong `trajectory.hpp` của JTC Jazzy (bản 4.42.1 cài trên máy này) ghi:

> If only **positions** are specified, linear interpolation will be used. If **positions** and **velocities** are specified, a cubic spline will be used. [...] If start and end states have different specifications [...], the lowest common specification will be used.

Code gửi cả positions lẫn velocities ở **mọi** điểm (kể cả điểm vận tốc 0), nên mọi đoạn là spline bậc 3. Đa thức bậc 3 qua 2 điểm với vận tốc cho trước ở 2 đầu là duy nhất: đa thức Hermite. Đặt $T = t_1 - t_0$ và $\tau = (t - t_0)/T \in [0, 1]$:

$$
q(\tau) = h_{00}(\tau)\,q_0 + h_{10}(\tau)\,T\dot q_0 + h_{01}(\tau)\,q_1 + h_{11}(\tau)\,T\dot q_1,
$$

$$
h_{00} = 2\tau^3 - 3\tau^2 + 1, \quad h_{10} = \tau^3 - 2\tau^2 + \tau, \quad h_{01} = -2\tau^3 + 3\tau^2, \quad h_{11} = \tau^3 - \tau^2 .
$$

Kiểm: $\tau = 0$ cho $q_0$, $\tau = 1$ cho $q_1$; $\frac{dq}{dt} = \frac{1}{T}\frac{dq}{d\tau}$ bằng $\dot q_0$ tại $\tau = 0$ và $\dot q_1$ tại $\tau = 1$. [`hermite_khop()`](dong_hoc_nguoc.py#L338) viết đúng công thức này, để chương trình **mô phỏng trước** việc controller sẽ làm:

```python dong_hoc_nguoc.py#L338-L343
def hermite_khop(q0, v0, q1, v1, T, tau):
    """Spline bac 3 ma joint_trajectory_controller dung giua 2 diem co positions + velocities: q(tau),
    tau = t / T trong 0..1; q0, q1 (rad), v0, v1 (rad/s), T (s) -> (m x so khop)."""
    tau = np.atleast_1d(np.asarray(tau, float))[:, None]
    return ((2 * tau ** 3 - 3 * tau ** 2 + 1) * q0 + (tau ** 3 - 2 * tau ** 2 + tau) * T * v0
            + (-2 * tau ** 3 + 3 * tau ** 2) * q1 + (tau ** 3 - tau ** 2) * T * v1)
```

Nếu chỉ gửi positions thì $q(\tau) = (1 - \tau)\,q_0 + \tau\,q_1$: mỗi khớp quay đều giữa 2 điểm, vận tốc khớp nhảy bậc ở mỗi điểm (Hình 4).

### 3.2 Spline khớp không tự nằm trên đường cong

FK phi tuyến: các khớp đi theo đa thức thì đầu bút $f(q(\tau))$ **không** nằm đúng trên đường cong mà lệch một chút. Ví dụ đoạn #340 (nút 339 → 340, cùng trên mảnh #102), xét giữa đoạn ($\tau = 0.5$):

```pycon
>>> l0 = np.linspace(0.0, m.dai, 4)[1]           # nút 339 ở 1/3 độ dài mảnh
>>> s0 = float(m.s_tai(l0))
>>> p0 = m.diem(s0)[0]
>>> q0 = dh.dong_hoc_nguoc(p0, dh.Q_THAM_CHIEU)
>>> h0 = m.tiep(s0)[0] / np.linalg.norm(m.tiep(s0)[0])
>>> w0 = dh.van_toc_khop(p0, q0, h0, dh.V_VIET)   # vận tốc khớp tại nút 339 (mục 3.4)
>>> w = dh.van_toc_khop(p, q, h, dh.V_VIET)       # vận tốc khớp tại nút 340
>>> T = (l1 - l0) / dh.V_VIET                     # thời gian đi đoạn này (mục 3.5)
>>> round(l0, 4), round(s0, 4), round(T, 4)
(4.2255, 0.301, 0.2817)
>>> day = m.diem(np.linspace(0.0, 1.0, 200001))   # đường cong thật, điểm cách nhau ~0.00006 mm
>>> def cach_duong(x):
...     return round(float(np.linalg.norm(day - x, axis=1).min()), 5)
>>> x_spline = dh.diem_cuoi(dh.hermite_khop(q0, w0, q, w, T, 0.5)[0])   # spline bậc 3 (có velocities)
>>> x_thang = dh.diem_cuoi((q0 + q) / 2)                                # nối thẳng trong không gian khớp
>>> x_day_cung = (p0 + p) / 2                                           # nối thẳng trong không gian mm
>>> cach_duong(x_spline), cach_duong(x_thang), cach_duong(x_day_cung)
(0.00034, 0.14707, 0.13688)

```

- Spline bậc 3 với vận tốc đúng: giữa đoạn lệch **0.00034 mm**.
- Chỉ gửi positions (nối thẳng trong không gian khớp): lệch 0.147 mm.
- Nối thẳng bằng dây cung: lệch 0.137 mm. Cách cũ (băm viền thành điểm 1 mm, chỉ gửi positions) mắc đúng hai lỗi này, nên phải để điểm dày 1 mm, và vẫn cắt góc nhọn tới 0.363 mm vì điểm 1 mm không rơi đúng đỉnh góc (README mục 9).

Lệch không bằng 0, nên code **kiểm từng đoạn** trước khi nhận nút. [`lech_noi_suy()`](dong_hoc_nguoc.py#L346) lấy 19 thời điểm giữa đoạn ($\tau = 1/20, \dots, 19/20$), tính FK của spline, đo khoảng cách tới đường cong rồi lấy lớn nhất. Đường cong ở đây thay bằng 400 điểm dày trên chính phương trình, khoảng $s_0 - 0.02$ tới $s_1 + 0.02$; khoảng cách từ điểm tới các đoạn nhỏ đó do [`chieu_len_doan()`](dong_hoc_nguoc.py#L323) tính:

```python dong_hoc_nguoc.py#L346-L352
def lech_noi_suy(m, s0, s1, q0, v0, q1, v1, T, n=19):
    """SAI SO NOI SUY (mm) cua 1 doan: tay chay spline khop (hermite_khop) tu nut (q0, v0) toi nut (q1, v1) trong
    T giay thi DIEM CUOI (FK) cach duong cong m.C doan s0..s1 xa nhat bao nhieu. Xet n thoi diem giua, so voi
    polyline 400 diem tren chinh phuong trinh (doan <= 5 mm -> polyline lech duong cong < 1e-5 mm)."""
    X = np.array([diem_cuoi(q) for q in hermite_khop(q0, v0, q1, v1, T, np.linspace(0.0, 1.0, n + 2)[1:-1])])
    day = m.diem(np.linspace(max(0.0, s0 - 0.02), min(1.0, s1 + 0.02), 400))
    return float(chieu_len_doan(X, day[:-1], day[1:])[0].min(axis=1).max())
```

```pycon
>>> round(dh.lech_noi_suy(m, s0, s1, q0, w0, q, w, T), 5)      # đoạn #340: <= 0.005 mm nên nhận
0.00034

```

### 3.3 Chọn nút thích nghi: `lap_quy_dao`

Nút là điểm trên đường cong mà ta gửi đi (kèm $q$, $\dot q$, $t$). Nút càng dày spline càng bám, nhưng bản tin càng dài và tính càng lâu. [`lap_quy_dao()`](dong_hoc_nguoc.py#L408) đi lần lượt 125 mảnh. Với mỗi mảnh:
1. Chia đều theo độ dài cung, mỗi đoạn ≤ [`BUOC_NUT_MM`](dong_hoc_nguoc.py#L88) = 5 mm: số đoạn $n = \lceil \text{dai} / 5 \rceil$, nút ở $\ell = \text{dai} \cdot k / n$. Danh sách `cho` là **ngăn xếp** các độ dài cung đang chờ đặt nút (gần nhất nằm ở đỉnh, `cho[-1]`).
2. Với nút ứng viên ở $\ell_1$: $s_1$ = `m.s_tai(l1)` (nút cuối mảnh lấy đúng $s_1 = 1$); $p_1 = C(s_1)$; $q_1$ = IK($p_1$, xuất phát từ nghiệm nút trước); $\dot q_1 = 0$ nếu tay dừng ở đó, ngược lại $\dot q_1$ = `van_toc_khop` theo tiếp tuyến (mục 3.4); $T = (\ell_1 - \ell_0) / v$.
3. Mô phỏng spline từ nút trước tới nút này (`lech_noi_suy`). Lệch > [`DUNG_SAI_MM`](dong_hoc_nguoc.py#L89) = 0.005 mm (và đoạn còn dài hơn [`BUOC_NUT_MIN_MM`](dong_hoc_nguoc.py#L90) = 0.05 mm) thì **chia đôi**: đẩy điểm giữa $(\ell_0 + \ell_1)/2$ lên ngăn xếp rồi thử lại. Không thì **nhận** nút, lưu $p_1, t, q_1, \dot q_1$ và chuyển sang nút sau.

```python dong_hoc_nguoc.py#L414-L454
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

Vì đoạn nào cũng đã được kiểm, kết quả có bảo đảm: spline khớp mà controller chạy lệch đường cong không quá 0.005 mm trên **toàn** quỹ đạo, kể cả các đoạn hạ / nhấc bút (đo khoảng cách 3D). Kết quả gói trong [`QuyDao`](dong_hoc_nguoc.py#L362): `P` (nút, mm), `t` (s), `Q` (rad), `Qd` (rad/s), `doan_manh` (đoạn $j$ nằm trên mảnh nào), `doan_s` ($s$ hai đầu đoạn $j$).

**Ví dụ 1: mảnh #1, hạ bút 15 mm.** Có một chi tiết dấu phẩy động: bảng độ dài cộng 4000 đoạn ra `dai` = 15.000000000000496, nhỉnh hơn 15, nên $\lceil \text{dai}/5 \rceil = 4$ đoạn 3.75 mm chứ không phải 3 đoạn 5 mm. Chạy lại vòng lặp từng bước (07/10/2026):

| Lần thử | ℓ₀ → ℓ₁ (mm) | T (s) | Lệch (mm) | Kết quả |
|---|---|---|---|---|
| 1 | 0 → 3.75 | 0.25 | 0.00572 | > 0.005: chia đôi |
| 2 | 0 → 1.875 | 0.125 | 0.00143 | nhận: nút 1 (z = 13.125) |
| 3 | 1.875 → 3.75 | 0.125 | ≈ 0 | nhận: nút 2 (z = 11.25) |
| 4 | 3.75 → 7.5 | 0.25 | ≈ 0 | nhận: nút 3 (z = 7.5) |
| 5 | 7.5 → 11.25 | 0.25 | ≈ 0 | nhận: nút 4 (z = 3.75) |
| 6 | 11.25 → 15 | 0.25 | 0.00559 | > 0.005: chia đôi |
| 7 | 11.25 → 13.125 | 0.125 | ≈ 0 | nhận: nút 5 (z = 1.875) |
| 8 | 13.125 → 15 | 0.125 | 0.00140 | nhận: nút 6 (z = 0) |

Lệch dồn ở hai đầu, nơi vận tốc đổi từ 0 lên 15 mm/s (hoặc ngược lại) ngay trong đoạn. Khi đó mỗi khớp tăng tốc theo một đa thức bậc 3 riêng, 4 khớp không còn "đồng bộ" đúng như IK đòi hỏi để đầu bút đi thẳng, nên đầu bút lệch khỏi đường thẳng một chút. Đoạn giữa (vận tốc đều ở cả hai đầu) gần như không lệch. Lần thử 1 và kết quả cuối kiểm được bằng code:

```pycon
>>> qd = dh.lap_quy_dao()                        # cả quỹ đạo: 3–20 s tuỳ máy
>>> m1 = mb[0]
>>> m1.dai > 15.0, int(np.ceil(m1.dai / dh.BUOC_NUT_MM))
(True, 4)
>>> s_b = float(m1.s_tai(3.75))
>>> p_b = m1.diem(s_b)[0]
>>> q_b = dh.dong_hoc_nguoc(p_b, qd.Q[0])
>>> v_b = dh.van_toc_khop(p_b, q_b, m1.tiep(s_b)[0] / np.linalg.norm(m1.tiep(s_b)[0]), dh.V_HA)
>>> round(dh.lech_noi_suy(m1, 0.0, s_b, qd.Q[0], qd.Qd[0], q_b, v_b, 3.75 / dh.V_HA), 5)   # lần thử 1
0.00572
>>> qd.P[0:7, 2].round(3)                        # z của nút 0..6: đúng như bảng
array([15.   , 13.125, 11.25 ,  7.5  ,  3.75 ,  1.875,  0.   ])

```

**Ví dụ 2: mảnh #102.** dai = 12.6766 mm → 3 đoạn đều 4.2255 mm. Đoạn đầu (0 → 4.2255) bắt đầu từ vận tốc 0 (đầu vòng 9) nên lệch quá ngưỡng, bị chia đôi hai lần; hai đoạn sau nhận ngay. Kết quả 5 đoạn; độ dài cung tại các nút:

```pycon
>>> [round(float(m.l_tai(s)), 4) for s in qd.doan_s[qd.doan_manh == 101][:, 1]]
[1.0564, 2.1128, 4.2255, 8.4511, 12.6766]
>>> int(qd.doan_manh[339]) + 1, qd.doan_s[339].round(4)     # đoạn #340 nằm trên mảnh #102, s = 0.301 -> 0.6388
(102, array([0.301 , 0.6388]))

```

Nút 340 ở 8.4511 mm = 2/3 của 12.6766 mm: vị trí chia đều thứ hai, không bị chia thêm. Đó là lý do mục 1.5 viết `m.s_tai(2 * m.dai / 3)`.

### 3.4 Vận tốc khớp tại nút: `van_toc_khop`

Spline cần $\dot q$ tại mỗi nút. Cách hiển nhiên là giải $J \dot q = \dot p$ với $\dot p = v \hat h$ (tốc độ $v$ dọc tiếp tuyến $\hat h$). Nhưng $J$ là 3×4 nên có vô số $\dot q$ thoả (cộng thêm bội bất kỳ của $n$, mục 1.6). Nghiệm có chuẩn nhỏ nhất $J^+ \dot p$ ($J^+$ là giả nghịch đảo) **không** khớp với cách IK chọn nghiệm: khi $p$ dịch, nghiệm IK (gần $q_{\text{ref}}$ nhất) cũng trượt một chút dọc $n$. Dùng $J^+ \dot p$ thì spline giữa 2 nút sẽ đi lệch khỏi họ nghiệm mà IK đã chọn ở hai đầu.

Vì vậy [`van_toc_khop()`](dong_hoc_nguoc.py#L355) lấy đạo hàm **của chính hàm IK** dọc hướng đi, bằng sai phân trung tâm với bước $\varepsilon$ = 0.001 mm (đạo hàm theo quãng đường, nhân tốc độ $v$ thành đạo hàm theo thời gian):

$$
\dot q \approx v \, \frac{\mathrm{IK}(p + \varepsilon \hat h) - \mathrm{IK}(p - \varepsilon \hat h)}{2 \varepsilon} .
$$

```python dong_hoc_nguoc.py#L355-L359
def van_toc_khop(p, q, huong, v, eps=1e-3):
    """Van toc khop (rad/s) de diem cuoi chay theo `huong` (vecto don vi) voi toc do v (mm/s) MA VAN BAM nghiem
    IK (4 khop / 3 toa do: ca phan xoay trong khong gian null ma IK chon): dao ham so trung tam doc huong
        q_dot = v (IK(p + eps huong) - IK(p - eps huong)) / (2 eps)."""
    return v * (dong_hoc_nguoc(p + eps * huong, q) - dong_hoc_nguoc(p - eps * huong, q)) / (2.0 * eps)
```

Ở nút 340:

```pycon
>>> np.degrees(w).round(4)                       # vận tốc khớp gửi kèm (độ/s)
array([ 3.1256,  1.9151, -1.192 , -2.9745])
>>> (J @ w).round(4), (dh.V_VIET * h).round(4)   # J q̇ = v h: đầu bút đi đúng 15 mm/s dọc tiếp tuyến
(array([ 6.4287, 13.5525,  0.    ]), array([ 6.4287, 13.5525,  0.    ]))
>>> w_pinv = np.linalg.pinv(J) @ (dh.V_VIET * h)
>>> np.degrees(w_pinv).round(4)                  # nghiệm chuẩn nhỏ nhất: khác ở khớp 2, 3, 4
array([ 3.1256,  1.9012, -1.1651, -2.9938])
>>> round(float(np.degrees((w - w_pinv) @ n)), 4)   # phần khác nhau nằm dọc n (độ/s)
0.0359

```

Hai vận tốc cùng đưa đầu bút đi đúng $v \hat h$; chúng khác nhau 0.0359 độ/s theo hướng $n$ — đó là tốc độ "gập tay" mà nghiệm IK thực sự có khi bút đi qua nút 340.

Hai trường hợp riêng trong `lap_quy_dao` (dòng 430–439):
- tay **dừng** ở nút (góc nhọn, đầu / cuối vòng, hai đầu đi / hạ / nhấc, nút cuối quỹ đạo): $\dot q = 0$;
- nút ở **chỗ nối trơn** giữa 2 mảnh: hai tiếp tuyến gần trùng (lệch ≤ 0.48°); code lấy trung bình 2 vectơ đơn vị tiếp tuyến rồi chuẩn hoá lại.

Mỗi lần gọi `van_toc_khop` giải thêm 2 IK (tại $p \pm \varepsilon \hat h$, xuất phát từ $q$ của nút).

### 3.5 Thời gian

Nút 0 (đầu mảnh #1, trên cao điểm đầu chữ T) ở $t$ = [`T_DAU`](dong_hoc_nguoc.py#L98) = 3 s: controller tự đi từ tư thế đang đứng tới đó. Sau đó $t_{j+1} = t_j + (\ell_1 - \ell_0) / v$ (dòng 440 và 447): quãng đường trên đường cong chia tốc độ của mảnh. Ở đoạn có đầu dừng, tốc độ thật tăng dần từ 0, nhưng spline vẫn đi hết đoạn đúng trong $T$ (Hình 4).

```pycon
>>> round(float(qd.t[339]), 4), round(float(qd.t[340]), 4), round(float(qd.t[340] - qd.t[339]), 4)
(64.7943, 65.076, 0.2817)

```

### 3.6 Kết quả cả quỹ đạo

```pycon
>>> len(qd.P), len(qd.doan_manh), round(qd.lech_noi_suy, 4), round(float(qd.t[-1]), 1)
(404, 403, 0.0049, 78.7)
>>> np.allclose(qd.P[340], p), np.allclose(qd.Q[340], q), np.allclose(qd.Qd[340], w), np.allclose(qd.Qd[339], w0)
(True, True, True, True)
>>> int(np.sum(np.all(qd.Qd == 0, axis=1)))      # số nút có vận tốc 0
62
>>> goc = dh.dinh_goc_nhon(vongs)
>>> nut_goc = [np.flatnonzero(np.all(np.isclose(qd.P[:, :2], g), axis=1) & (qd.P[:, 2] == 0)) for g in goc]
>>> len(goc), all(len(i) > 0 for i in nut_goc), all(np.all(qd.Qd[i] == 0) for i in nut_goc)
(30, True, True)
>>> np.degrees(np.abs(qd.Qd)).max(0).round(1)    # vận tốc khớp lớn nhất (độ/s); URDF cho tới 2 rad/s = 114.6 độ/s
array([11.6, 11.2,  6.3, 17.7])

```

Đọc: 404 nút (cách cũ băm 1 mm dùng 1163 điểm); spline khớp lệch đường cong tối đa 0.0049 mm; mỗi đỉnh góc nhọn là một nút với vận tốc 0; ví dụ của các mục trên chính là nút 339, 340 của quỹ đạo thật; tay viết hết 78.7 s. So sánh với cách chia nút đều 1 / 2 / 3 / 5 / 8 mm ở README mục 9.

![Hình 4 – vận tốc khớp](hinh_giai_thich/h4_van_toc_khop.png)

*Hình 4.* Vận tốc 4 khớp lúc viết viền ngoài chữ O. Đường màu: spline bậc 3 controller chạy khi có velocities — liền, đi qua đúng vận tốc gửi kèm tại mỗi nút (chấm), về 0 ở đầu và cuối vòng. Bậc thang xám: nếu cùng các nút đó mà chỉ gửi positions — vận tốc nhảy bậc ở mỗi nút.

---

## 4. Gửi sang Gazebo

### 4.1 Bản tin `JointTrajectory`

[`tao_lenh()`](dong_hoc_nguoc.py#L494):

```python dong_hoc_nguoc.py#L494-L510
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

- Đủ 6 tên khớp: controller cấu hình `allow_partial_joints_goal: false`, thiếu tên là từ chối cả lệnh.
- Mỗi điểm 6 positions (rad) + 6 velocities (rad/s); khớp 5, 6 = 0.
- `time_from_start` tách thành giây + nano giây.
- Điểm cuối có vận tốc 0: JTC Jazzy mặc định `allow_nonzero_velocity_at_trajectory_end = false` (`joint_trajectory_controller_parameters.hpp`), nhận quỹ đạo kết thúc với vận tốc khác 0 là từ chối cả lệnh.

```pycon
>>> lenh = dh.tao_lenh(qd.Q, qd.t, qd.Qd)        # cần đã source ROS 2 (trajectory_msgs)
>>> len(lenh.points), lenh.joint_names
(404, ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'])
>>> d = lenh.points[340]
>>> [round(x, 4) for x in d.positions]           # rad
[-0.0419, 0.849, 0.8164, 0.7829, 0.0, 0.0]
>>> [round(x, 4) for x in d.velocities]          # rad/s
[0.0546, 0.0334, -0.0208, -0.0519, 0.0, 0.0]
>>> d.time_from_start.sec, d.time_from_start.nanosec
(65, 75956593)
>>> list(lenh.points[-1].velocities)
[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

```

### 4.2 Gửi một lần rồi thoát

[`gui()`](dong_hoc_nguoc.py#L513) tạo một node ROS 2, publisher tới `/arm_controller/joint_trajectory`, chờ có người nghe (tối đa 10 s), gửi **một lần**, chờ DDS xác nhận đã nhận (`wait_for_all_acked`) rồi thoát. Cả quỹ đạo nằm trong một bản tin nên chương trình không cần chạy theo tay; controller tự chạy hết 78.7 s.

```python dong_hoc_nguoc.py#L525-L533
    try:
        pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        het = time.monotonic() + cho_s
        while pub.get_subscription_count() == 0:
            if time.monotonic() > het:
                return False
            time.sleep(0.1)
        pub.publish(lenh)
        return bool(pub.wait_for_all_acked(Duration(seconds=10.0)))
```

### 4.3 Node `cong_lenh` đứng giữa

`arm_controller` không nghe trực tiếp topic đó: launch đổi tên đầu vào của nó thành topic ẩn `/arm_controller/_lenh_da_loc`:

```python ../ros2/canhtay_nhom7/launch/gazebo.launch.py#L64-L67
    # arm_controller nghe TOPIC_RA (topic an); TOPIC_VAO de cho cong_lenh nhan lenh cua moi nguoi
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller', '--controller-ros-args', '-r %s:=%s' % (TOPIC_VAO, TOPIC_RA)],
               output='screen')
```

Node `cong_lenh` nhận bản tin, sao chép (`deepcopy`), kẹp **positions** từng điểm vào giới hạn URDF rồi chuyển tiếp; **velocities không bị đụng tới** ([`loc_lenh()`](../ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py#L84)):

```python ../ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py#L92-L98
    ra, ghi = copy.deepcopy(msg), []
    for d in ra.points:
        kep = [mo_hinh.kep(t, g) for t, g in zip(ten, d.positions)]
        ghi += ['%s: %.2f do ngoai gioi han -> kep ve %.2f do' % (t, math.degrees(g), math.degrees(k))
                for t, g, k in zip(ten, d.positions, kep) if abs(g - k) > 1e-12]
        d.positions = kep
    return ra, ghi
```

IK đã giữ mọi khớp trong ±88° nên không điểm nào bị kẹp.

### 4.4 `joint_trajectory_controller` → Gazebo

```yaml ../ros2/canhtay_nhom7/config/controllers.yaml#L7-L22
controller_manager:
  ros__parameters:
    update_rate: 100
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    arm_controller:
      type: joint_trajectory_controller/JointTrajectoryController

# Giong canhtay_moi: du 6 khop (bo joint_5/6 thi khop troi), MOI lenh phai neu du 6 ten,
# joint_5/joint_6 luon 0.0. allow_partial_joints_goal=false: lenh thieu ten bi TU CHOI ca lenh.
arm_controller:
  ros__parameters:
    joints: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]
    command_interfaces: [position]
    state_interfaces: [position, velocity]
    allow_partial_joints_goal: false
```

- `update_rate: 100`: cứ 10 ms controller lấy giá trị spline (mục 3.1) tại thời điểm hiện tại, ra góc đặt cho từng khớp.
- `command_interfaces: [position]`: góc đặt gửi xuống `gz_ros2_control`, nó điều khiển vị trí khớp trong Gazebo (bộ P, `position_proportional_gain: 1.0`, dòng 5 cùng file).

Vậy đường đi thật của đầu bút là FK của spline khớp — đúng thứ `lech_noi_suy` đã mô phỏng trước khi gửi.

### 4.5 Đo lại độc lập trên Gazebo

Toạ độ đầu bút thật **không** tính bằng bảng DH: plugin `PosePublisher` của Gazebo phát vị trí link `tcp` (gắn ở chỗ hai ngón kìm chạm nhau, `urdf/canhtay.urdf.xacro`), node `tcp_gazebo` lọc ra và phát `/tcp_pose`. Kết quả đo ngày 06/10/2026 (README mục 6, 8, 9; file trong `kiem_chung/`):
- mẫu bút chạm mặt (z < 5 mm) cách đường cong mong muốn tối đa **0.007 mm**;
- mọi đỉnh góc nhọn có mẫu cách ≤ **0.016 mm** (cách cũ: 0.369 mm);
- một mẫu bấm trong cửa sổ `--ve` (`kiem_chung/xem_sai_so_bam.txt`) rơi đúng vào đoạn #340: Gazebo (252.943, 5.893, −0.002) mm, điểm gần nhất trên đường cong ở $s$ = 0.469, sai số 0.002 mm.

---

## 5. Tóm tắt: nút 340 đi hết cả chuỗi

| Bước | Đại lượng | Giá trị | Code |
|---|---|---|---|
| Font | mảnh #102 = mảnh đầu vòng 9 (viền ngoài chữ O), cong bậc 2 | P₀ = (252.0620, −0.4028), P₁ = (252.0620, 7.0694), P₂ = (256.0699, 11.2934) mm | `manh_chu` |
| Đường bút | thêm z = 0, tốc độ 15 mm/s, dừng ở đầu mảnh | dài 12.6766 mm | `duong_but`, `Manh` |
| Chọn nút | 3 đoạn đều, nút 340 ở 2/3 độ dài | ℓ = 8.4511 mm → s = 0.6388 | `lap_quy_dao`, `Manh.s_tai` |
| Toạ độ | p = C(s) | (253.6975, 7.8182, 0) mm | `bezier` |
| Tiếp tuyến | C′(s) và ĥ | (5.1204, 10.7945, 0); (0.4286, 0.9035, 0) | `dao_ham_bezier` |
| IK | q | (−2.3986, 48.6429, 46.7753, 44.8589) độ; FK lệch dưới 10⁻⁶ mm | `dong_hoc_nguoc` |
| Vận tốc khớp | q̇ | (3.1256, 1.9151, −1.1920, −2.9745) độ/s | `van_toc_khop` |
| Thời điểm | t | 65.076 s (đoạn 339 → 340 dài 0.2817 s) | `lap_quy_dao` |
| Kiểm spline | đoạn 339 → 340 | lệch 0.00034 mm ≤ 0.005 mm | `lech_noi_suy` |
| Bản tin | điểm 340 | positions (−0.0419, 0.8490, 0.8164, 0.7829, 0, 0) rad; velocities (0.0546, 0.0334, −0.0208, −0.0519, 0, 0) rad/s; 65 s + 75 956 593 ns | `tao_lenh` |
| Gazebo | mẫu `/tcp_pose` gần giữa đoạn | cách đường cong 0.002 mm | `xem_sai_so` (README mục 8) |

---

## Phụ lục

**Hằng số dùng trong file này** (đầu `dong_hoc_nguoc.py`; ý nghĩa đầy đủ ở README mục 4):
[`GIOI_HAN`](dong_hoc_nguoc.py#L76) ±88°,
[`Q_THAM_CHIEU`](dong_hoc_nguoc.py#L77) (0, 45, 45, 45)°,
[`LAM`](dong_hoc_nguoc.py#L78) 0.01,
[`SAI_SO_MM`](dong_hoc_nguoc.py#L79) 0.01 mm,
[`CAO_CHU_MM`](dong_hoc_nguoc.py#L83) 30 mm,
[`TAM_CHU`](dong_hoc_nguoc.py#L84) (210, 0) mm,
[`GOC_GAY_DO`](dong_hoc_nguoc.py#L86) 10°,
[`BUOC_NUT_MM`](dong_hoc_nguoc.py#L88) 5 mm,
[`DUNG_SAI_MM`](dong_hoc_nguoc.py#L89) 0.005 mm,
[`BUOC_NUT_MIN_MM`](dong_hoc_nguoc.py#L90) 0.05 mm,
[`V_VIET`](dong_hoc_nguoc.py#L94) 15 mm/s,
[`T_DAU`](dong_hoc_nguoc.py#L98) 3 s.

**Vẽ lại 4 hình** (sau khi đổi code): `python3 ve_hinh_giai_thich.py` (ghi vào `hinh_giai_thich/`).

**Kiểm file này còn đúng với code:**

```bash
env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
    -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg \
    bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest test_giai_thich.py -q -p no:cacheprovider"
```
````

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && cp $S/va/GIAI_THICH_DONG_HOC_NGUOC.md GIAI_THICH_DONG_HOC_NGUOC.md \
  && md5sum GIAI_THICH_DONG_HOC_NGUOC.md && wc -l GIAI_THICH_DONG_HOC_NGUOC.md
```
Expected: md5 `877af5cfc37ebda34dafb6d348d54fbd`, 1160 dòng.

- [ ] **Step 3: Vẽ lại 4 hình, xem hình 1**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH python3 ve_hinh_giai_thich.py 2>&1 | grep -v Axes3D; ls -la hinh_giai_thich/
```
Expected: 4 đường dẫn; kích thước khoảng h1 138 KB, h2 139 544 B, h3 102 881 B, h4 khoảng 168.7 KB. h2 và h3 có đúng số byte này vì dữ liệu không đổi.

Xem `hinh_giai_thich/h1_tu_the_tay.png` bằng Read. Checklist:
- trái có 8 chấm o₀..o₇: o₀ ở gốc; o₁ thẳng trên o₀ ở z ≈ 92.6; o₂ ngay bên phải o₁; o₇ (xanh) chạm z = 0 ở ≈ 254 mm;
- 8 nhãn không đè nhau, không đè đường; o₅ và o₆ (sát nhau) nhãn mỗi bên một phía;
- mũi tên cam từ o₅ chĩa xuống phía đầu bút; chữ "z₅ = hướng bút / nghiêng 39.7°…" nằm bên trái mũi tên, không đè đường;
- tiêu đề đủ, có "đầu bút (253.70, 7.82, 0.00) mm";
- phải: chấm xanh nằm trên viền chữ O.

Sai chỗ nào thì chỉ được chỉnh `lech` / `xytext` / `xlim` trong `ve_h1` (ghi diff vào báo cáo; md5 Step 1 khi đó đổi theo, báo rõ).

- [ ] **Step 4: Chạy lại toàn bộ test + 2 lệnh doctest trực tiếp**

- [TESTIK] với `.`: **`92 passed`**.
- Doctest:
  ```bash
  cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
    -u FASTRTPS_DEFAULT_PROFILES_FILE MPLBACKEND=Agg bash -c "source /opt/ros/jazzy/setup.bash && \
    python3 -m doctest -o NORMALIZE_WHITESPACE GIAI_THICH_DONG_HOC_NGUOC.md && echo 'giai thich: moi vi du dung'; \
    python3 -m doctest -o NORMALIZE_WHITESPACE TRUYEN_NHAN_GAZEBO.md && echo 'truyen nhan: moi vi du dung'" 2>&1 | grep -v 'Axes3D\|Ignoring fixed'
  ```
  Expected: đúng 2 dòng `giai thich: moi vi du dung`, `truyen nhan: moi vi du dung`.
- Doctest lệch ở chữ số cuối do làm tròn thì chép đúng số `Got` vào `.md` và báo cáo. Lệch lớn thì DỪNG, báo controller.

---

### Task 3: Gazebo thật — chạy lại với bảng mới (kiểm sai số #7 của spec)

**Files:**
- Scratch: `$S/gz_craig/` (bản sao `dong_hoc_nguoc/` + symlink `ros2`), `$S/gz.log`, `$S/gz.pgid`
- Create: `canhtay_nhom7/dong_hoc_nguoc/kiem_chung/craig_08_10/` gồm `kiem.log`, `tdbao_gazebo.png`, `tdbao_tcp.npy`, `xem_sai_so.log`, `xem_sai_so_gazebo.png`, `cham_lai_06_10.log`
- Modify: `README.md` (2 chỗ, bằng script G2 đọc số từ log)

- [ ] **Step 0: Chọn domain trống + bản sao để chạy**

```bash
for D in 81 82 83 84 85 86 87 88 89; do
  ban=0
  for p in $(pgrep -f "ros2|gz sim|python3"); do
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$D" && ban=1
  done
  [ $ban = 0 ] && break
  D=""
done; echo "DOMAIN ${D:-KHONG CO - DUNG}"; uptime
G=$S/gz_craig; test -e $G && echo "G DA CO - DUNG" || { mkdir -p $G && cp -a /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc $G/ \
  && ln -sfn /home/ncd/learnspaces/robot/canhtay_nhom7/ros2 $G/ros2 && md5sum $G/dong_hoc_nguoc/dong_hoc_nguoc.py; }
```
Expected:
- `DOMAIN 8x`;
- md5 bản sao `72b660ddf0a3a902e70bc380e86b99a4`.

Không có domain trống, hoặc `G DA CO`: DỪNG, báo controller. Không chọn domain 2 hay bất kỳ domain nào đang có tiến trình.

- [ ] **Step 1: Bật Gazebo headless, đo RTF**

```bash
cd /home/ncd/learnspaces/robot && env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
  -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=$D GZ_PARTITION=kiem_craig \
  setsid bash -c "echo \$\$ > $S/gz.pgid; source /opt/ros/jazzy/setup.bash && \
  source canhtay_nhom7/ros2/install/setup.bash && exec ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true ve_2d:=false" \
  > $S/gz.log 2>&1 < /dev/null &
```
Chờ có node nghe lệnh và có `/tcp_pose`, rồi đo RTF:
```bash
env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE \
  ROS_DOMAIN_ID=$D GZ_PARTITION=kiem_craig bash -c "source /opt/ros/jazzy/setup.bash && \
  timeout 180 bash -c 'until ros2 topic info /arm_controller/joint_trajectory 2>/dev/null | grep -q \"Subscription count: [1-9]\"; do sleep 2; done' && \
  timeout 60 ros2 topic echo --once /tcp_pose > /dev/null && \
  timeout 30 gz topic -e -t /world/ban_ve/stats -n 20 | awk '/real_time_factor/ {s+=\$2; n++} END {printf \"RTF %.2f\n\", (n ? s/n : 0)}'"
```
Expected: `RTF x.xx`. Ghi số vào báo cáo (Step 6 cần). RTF < 0.5: tắt (Step 4), DỪNG, báo controller cùng `uptime`.

- [ ] **Step 2: Chạy `kiem_gazebo_tdbao.py` + `dong_hoc_nguoc.py --ve --luu-anh` trong bản sao**

Chạy nền (`run_in_background`). Chờ bằng `timeout 900 bash -c "until grep -q '^EXIT' $G/dong_hoc_nguoc/kiem_chung/kiem_craig.log && grep -q '^EXIT' $G/dong_hoc_nguoc/kiem_chung/xem_sai_so_craig.log; do sleep 5; done"`:
```bash
cd $G/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
  -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=$D bash -c "source /opt/ros/jazzy/setup.bash || exit 9; \
   (timeout 900 python3 kiem_gazebo_tdbao.py > kiem_chung/kiem_craig.log 2>&1; echo \"EXIT \$?\" >> kiem_chung/kiem_craig.log) & \
   sleep 3; timeout 900 python3 dong_hoc_nguoc.py --ve --luu-anh kiem_chung/xem_sai_so_craig.png > kiem_chung/xem_sai_so_craig.log 2>&1; \
   echo \"EXIT \$?\" >> kiem_chung/xem_sai_so_craig.log; wait"
```
Expected (06/10/2026 với bảng cũ, cùng lệnh, để so):
- `kiem_craig.log`: (a) 0.100 OK, (b) 0.016 OK, (c) 0.922 OK, (d) 15.00 OK, **(e) 0.016 mm (≤ 0.10, TB 0.002) OK**, `KET QUA: DAT`, `EXIT 0`. Số mới phải **ĐẠT cả 5 tiêu chí**; (e) nên cỡ 0.01–0.03 mm.
- `xem_sai_so_craig.log`:
  - `NUT: 125 manh -> 404 nut ... toi da 0.0049 mm`;
  - `DA GUI 404 diem (kem van toc)`;
  - `ĐÃ VIẾT XONG · ... (lúc z < 5 mm: lớn nhất 0.0xx mm)` (06/10: 0.007);
  - `EXIT 0`.

FAIL tiêu chí nào, hoặc HET GIO: dùng superpowers:systematic-debugging. Đọc `$S/gz.log` (controller có từ chối lệnh không?). **Không nới ngưỡng**, không sửa `kiem_gazebo_tdbao.py` / `controllers.yaml`. Báo controller số thật.

- [ ] **Step 3: Chấm lại mẫu Gazebo 06/10 bằng code mới (không cần ROS, không ghi file)**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH python3 kiem_gazebo_tdbao.py --tu-file kiem_chung/tdbao_tcp.npy \
  > $S/cham_lai_06_10.log 2>&1; echo "EXIT $?" >> $S/cham_lai_06_10.log; grep -v Axes3D $S/cham_lai_06_10.log
```
Expected: giống hệt `kiem_chung/kiem.log` từ dòng (a) trở đi: (a) 0.100, (b) 0.016, (c) 0.922, (d) 15.00, (e) 0.016 TB 0.002, `KET QUA: DAT`, `EXIT 0`.

- [ ] **Step 4: Tắt Gazebo thử + daemon**

```bash
kill -INT -- -$(cat $S/gz.pgid); timeout 10 bash -c "while pgrep -g $(cat $S/gz.pgid) > /dev/null; do sleep 1; done"; \
  kill -KILL -- -$(cat $S/gz.pgid) 2>/dev/null; pgrep -g $(cat $S/gz.pgid) || echo "SACH"
env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE \
  ROS_DOMAIN_ID=$D GZ_PARTITION=kiem_craig bash -c "source /opt/ros/jazzy/setup.bash && ros2 daemon stop"
pgrep -af "ros2 launch|gz sim|ros2-daemon" | cut -c1-120
```
Expected:
- `SACH`;
- danh sách còn lại chỉ là tiến trình domain 2 của user (pid launch/gz sim của user, không đụng tới) và của phiên khác. Không còn gì mang `GZ_PARTITION=kiem_craig`.

- [ ] **Step 5: Chép bằng chứng vào repo, xem ảnh**

```bash
K=/home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc/kiem_chung/craig_08_10; mkdir -p $K && \
  cp $G/dong_hoc_nguoc/kiem_chung/kiem_craig.log $K/kiem.log && cp $G/dong_hoc_nguoc/kiem_chung/tdbao_gazebo.png $K/ && \
  cp $G/dong_hoc_nguoc/kiem_chung/tdbao_tcp.npy $K/ && cp $G/dong_hoc_nguoc/kiem_chung/xem_sai_so_craig.log $K/xem_sai_so.log && \
  cp $G/dong_hoc_nguoc/kiem_chung/xem_sai_so_craig.png $K/xem_sai_so_gazebo.png && cp $S/cham_lai_06_10.log $K/ && ls -la $K
```
Expected: 6 file. Xem bằng Read:
- `$K/xem_sai_so_gazebo.png`: "TDBAO" đọc xuôi, đỏ (Gazebo) chồng khít xanh;
- `$K/tdbao_gazebo.png`.

- [ ] **Step 6: README — 2 chỗ, số lấy thẳng từ log (script G2)**

````python them_dong_readme.py
"""Them 2 cho vao README.md sau khi chay Gazebo voi bang Craig: so lay THANG tu log trong kiem_chung/craig_08_10/."""
import re
import sys

rtf = sys.argv[1]
k = open('kiem_chung/craig_08_10/kiem.log', encoding='utf-8').read()
x = open('kiem_chung/craig_08_10/xem_sai_so.log', encoding='utf-8').read()
a = re.search(r'^\(a\) .*? ([\d.]+) mm', k, re.M).group(1)
e, etb = re.search(r'^\(e\) .*? ([\d.]+) mm \(<= 0\.10, TB ([\d.]+)\)', k, re.M).groups()
kq = re.search(r'^KET QUA: (\w+)', k, re.M).group(1)
ve = re.search(r'lúc z < 5 mm: lớn nhất ([\d.]+) mm', x).group(1)
kq = 'ĐẠT' if kq == 'DAT' else kq
s = open('README.md', encoding='utf-8').read()
cu1 = 'và `kiem_cach_cu_cham_lai.log` (mẫu cách cũ chấm lại theo tiêu chí mới) |'
moi1 = cu1[:-2] + ('. Kiểm lại trên Gazebo sau khi đổi bảng DH sang Craig (08/10/2026): thư mục `craig_08_10/` '
                   '(`kiem.log`, `tdbao_gazebo.png`, `tdbao_tcp.npy`, `xem_sai_so.log`, `xem_sai_so_gazebo.png`, '
                   '`cham_lai_06_10.log`) |')
cu2 = '| Quỹ đạo TDBAO tính lại so với bảng cũ | 404 nút; toạ độ nút lệch 1.6e-12 mm; đường spline lệch 1.3e-6 mm | so một lần lúc đổi bảng |\n'
moi2 = cu2 + ('| Gazebo thật chạy lại với bảng mới (headless, RTF %s) | %s: (a) %s mm, (e) góc nhọn %s mm (TB %s), '
              '`--ve` lúc z < 5 mm lớn nhất %s mm (06/10: (e) 0.016, `--ve` 0.007) | `kiem_chung/craig_08_10/` |\n'
              % (rtf, kq, a, e, etb, ve))
assert s.count(cu1) == 1 and s.count(cu2) == 1
open('README.md', 'w', encoding='utf-8').write(s.replace(cu1, moi1).replace(cu2, moi2))
print(moi2.strip())
````

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && python3 $S/va/them_dong_readme.py <RTF Step 1, vd 1.00>
```
Expected: in 1 dòng bảng bắt đầu `| Gazebo thật chạy lại với bảng mới (headless, RTF ...) | ĐẠT: (a) ...`. Chạy thử 08/10/2026 trên log 06/10 thì ra `ĐẠT: (a) 0.100 mm, (e) góc nhọn 0.016 mm (TB 0.002), \`--ve\` lúc z < 5 mm lớn nhất 0.007 mm`.

- [ ] **Step 7: Kiểm lại toàn bộ (bằng chứng cuối)**

- [TESTIK] với `.`: `92 passed`.
- `md5sum xem_sai_so.py kiem_gazebo_tdbao.py test_truyen_nhan_gazebo.py dong_hoc_nguoc.py` + 4 file `kiem_chung/` của Step 0: y hệt Step 0 / Task 1 Step 3.
- `git -C /home/ncd/learnspaces/robot status --short canhtay_nhom7/ | grep -v dong_hoc_nguoc`: giống trước khi bắt đầu.
- `pgrep -af "ros2 launch|gz sim"`: chỉ còn phiên của user (domain 2) / phiên khác.

- [ ] **Step 8: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/ docs/superpowers/specs/2026-10-08-bang-dh-dhviz-nhom7-design.md \
  docs/superpowers/plans/2026-10-08-bang-dh-dhviz-nhom7.md
git commit -m "dong_hoc_nguoc: bang DH kieu DHViz (Modified DH / Craig), giai thich + kiem sai so + Gazebo chay lai"
```

---

## Verification (tóm tắt end-to-end)

1. **[TESTIK] `.`: 92 passed.** Gồm 3 test sai số mới (cùng cánh tay ≤ 1e-9 mm; khung trên trục URDF; bảng DHViz ≤ 0.001 mm), FK vs URDF ≤ 0.05 (đo 0.017), Jacobi vs đạo hàm số, và 9 test giữ 2 file giải thích đúng với code.
2. **So quỹ đạo trước / sau** (Task 1 Step 5): `QUY DAO GIONG: DAT`.
3. **2 lệnh doctest trực tiếp** in `moi vi du dung`.
4. **Gazebo thật** (Task 3): `KET QUA: DAT`, (e) ≤ 0.10 mm, `--ve` sai số lớn nhất; mẫu 06/10 chấm lại bằng code mới vẫn ĐẠT; bằng chứng ở `kiem_chung/craig_08_10/`.
5. **User tự kiểm trên DHViz:** gõ bảng README mục 3 (m, rad, 6 chữ số). Ở q = 0, đầu bút phải ở khoảng (0.033, 0.018, 0.428) m.
