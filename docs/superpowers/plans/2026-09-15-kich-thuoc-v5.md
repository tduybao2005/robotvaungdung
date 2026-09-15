# Chỉnh kích thước robot theo số đo thực tế (v5) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
>
> **Khi bắt đầu thực thi:** copy file plan này vào `docs/superpowers/plans/2026-09-15-kich-thuoc-v5.md` (đúng quy ước repo) rồi làm việc trên bản đó.

**Goal:** Đưa mô hình (bảng DH → IK → URDF → CAD) về đúng **7 số đo thực tế** người dùng đo trên robot thật, gồm một thay đổi **về chất**: cánh tay lệch ngang 21 mm khỏi trục khớp 1 — điều mà thuật toán IK giải tích hiện tại **không xử lý được** và phải mở rộng.

**Architecture:** Giữ nguyên nguyên tắc "bảng DH là nguồn sự thật duy nhất". Độ lệch ngang được nhét vào **`a` của hàng 3** (hàng đang là Rz(90°) thuần) — chỗ duy nhất nằm **sau** `Rz(q1)` và **trước** chuỗi phẳng, nên nó quay theo `q1` đúng như vật lý. IK mở rộng từ "mặt phẳng qua trục" thành "mặt phẳng lệch trục" (bài toán vai-có-offset kinh điển), nghiệm vẫn đóng, vẫn thuần numpy. URDF và CAD bám theo số mới; phần cơ khí của `link_1` phải dời ngang 21 mm (tấm ngang trên horn 1 chính là chi tiết tạo ra độ lệch này).

**Tech Stack:** numpy (IK/FK), xacro + ROS 2 Jazzy (URDF), FreeCAD 1.1.1 snap `freecad.cmd` (CAD), pytest. Repo `/home/ncd/learnspaces/robot`, nhánh `canhtay-v2`.

**Spec:** 7 số đo + 1 nhận xét người dùng đo trên robot thật (nguyên văn ở mục Context), cùng 4 quyết định đã chốt qua hỏi đáp:
1. 21 mm là lệch **NGANG** (nhìn từ trên: đường dọc cánh tay **không đi qua** tâm đầu motor 1).
2. 219 mm **chia đôi đều**: 109.5 mm mỗi đốt.
3. Bớt 9.5 mm chiều cao **ở cột nhôm** (149.5 → 140), các chi tiết khác giữ nguyên.
4. Hai chữ U làm **bằng độ sâu** luôn.

---

## Global Constraints

- Comment/docstring/tên biến trong **code**: tiếng Việt **KHÔNG DẤU**. Markdown: có dấu. Commit: không dấu.
- **Bảng DH (`canhtay/dong_hoc_v2.py`) là nguồn sự thật duy nhất.** Mọi hằng IK phải **suy ra** từ `DH_ROWS`, tuyệt đối không chép tay số đo.
- Đồng bộ ROS bằng đúng quy trình `cp` + `sed` ở `ros2_ws/src/canhtay_arm/README.md:267-283`; `diff canhtay/dong_hoc_v2.py ros2_ws/.../dong_hoc_v2.py` phải **rỗng**.
- Đơn vị: CAD mm, URDF/Python mét. `thong_so.py` = property xacro × 1000.
- Macro `hang_dh` chỉ đúng khi `alpha` và `theta` **không đồng thời khác 0** — hàng 3 có `alpha = 0` nên thêm `a` vào là hợp lệ.
- Không đổi `GIOI_HAN` (giới hạn cơ điện của servo, độc lập kích thước) trừ khi bước kiểm chứng phát hiện va chạm.
- Test bằng pytest thuần, tên test tiếng Việt không dấu.

---

## Context

### Số đo người dùng cung cấp (nguyên văn rút gọn) → tham số

| # | Số đo thực tế | Tham số | Cũ | **Mới** |
|---|---|---|---|---|
| 1 | Mặt bàn → tâm vòng trắng motor 2 = **20.6 cm** | `d1` (cao khớp 1) | 200 | **190.5** mm (cột nhôm 149.5 → **140**) |
| 2 | Motor 1 xoay dọc lại, đầu vẫn hướng lên | rpy `servo_1` | `(0,0,0)` | **`(0,0,π/2)`** |
| 3 | Tâm đầu motor 1 → đường dọc cánh tay, vuông góc = **2.1 cm** | **`a3` (MỚI)** | 0 | **+21** mm |
| 4 | Điểm vuông góc → tâm vòng bi motor 4 = **21.9 cm** | `a5`, `a6` | −200, −200 | **−109.5, −109.5** |
| 5 | Motor 3 và 4 lắp ngược (horn ↔ vòng bi) | vị trí `horn_3/4`, `bac_dan_3/4` | horn ở +X | **horn ở −X** |
| 6 | Tâm vòng bi motor 4 → mặt chứa đầu gripper = **2.4 cm** | `a7` (a hàng 8) | 25 | **24** mm |
| 7 | Điểm đó → đầu gripper = **16.8 cm** | `d10` | 141.75 | **168** mm |
| 8 | "2 chữ U vẫn chưa bằng nhau" | `U_NAP_X`, `LUNG_X` | ±21.25 | **±24.75** |

### Vì sao số 3 là thay đổi VỀ CHẤT, không chỉ đổi số

Docstring IK (`canhtay/dong_hoc_nguoc.py:7-14`) ghi rõ giả định nền tảng:

> `1. Hang 1 (q1) quay quanh Z the gioi -> chi XOAY MAT PHANG chua ca canh tay.`

và công thức `:26`: `q1 = atan2(px, -py)`.

Công thức này chỉ đúng khi mặt phẳng cánh tay **chứa trục khớp 1**. Với lệch ngang 21 mm, mặt phẳng tay **tiếp tuyến** với hình trụ bán kính 21 mm quanh trục khớp 1 ⇒ `q1` phải giải từ ràng buộc `p · n(q1) = OFF`. Đây là bài toán **vai có offset** kinh điển:

```
R = hypot(px, py) ;  phi = atan2(py, px)
R·cos(q1 − phi) = OFF   =>   q1 = phi ± acos(OFF / R)
```

Hai dấu `±` thay đúng vai trò 2 nhánh `lui ∈ (0, π)` hiện có. **Khi `OFF = 0`, `acos(0) = π/2` và công thức rút về đúng `atan2(px, −py)` cũ** — tính chất này cho phép viết test hồi quy chặt (Task 2).

Thêm hệ quả: điểm có `hypot(px, py) < 21 mm` **nằm trong hình trụ chết**, không mặt phẳng nào chứa được ⇒ `ly_do_khong_voi` cần thêm một lý do mới.

### Vì sao đặt độ lệch vào `a` hàng 3

Hàng 3 hiện là `(alpha=0, a=0, d=0, theta=+90°)` — Rz thuần. Modified DH: `T = Rx(0)·Tx(a)·Rz(90°)`, nên `Tx(a)` chạy dọc **trục x của frame sau hàng 2**, tức đã qua `Rz(q1)` ⇒ **độ lệch quay theo `q1`**, đúng vật lý. Không chọn hàng 2 vì `d2` ở đó có ý nghĩa cơ khí rõ (`horn_1 + tấm ngang + nửa thân servo 2`), nhét thêm `a` vào sẽ làm mờ nghĩa.

`S_Z = DH_ROWS[0][2] + DH_ROWS[1][2]` vẫn đúng vì hàng 3 có `d = 0`. `ws = p·u − S_J3` cũng vẫn đúng vì `p·u` là hình chiếu lên hướng **trong** mặt phẳng, không đổi khi tịnh tiến theo pháp tuyến.

### Hệ quả cơ khí của độ lệch (quan trọng khi sửa URDF/CAD)

`servo_2` + `cup_2` + 2 ốc tai nằm trong `link_1`, tức **trước** hàng 3 ⇒ chúng **không** tự dời theo `a3`. Phải dời tay **+21 mm theo x của `link_1`**. Điều này đúng vật lý: tấm ngang bắt trên horn 1 chính là chi tiết đưa motor 2 lệch sang bên. `horn_1` giữ nguyên trên trục khớp 1.

### Tư thế home mới (q = 0)

| Frame | Cũ | **Mới** |
|---|---|---|
| J1 | (0, 0, 0.2) | **(0, 0, 0.1905)** |
| J2 | (0, 0, 0.2155) | **(0.021, 0, 0.206)** |
| J3 | (0, −0.2, 0.2155) | **(0.021, −0.1095, 0.206)** |
| J4 | (0, −0.4, 0.2155) | **(0.021, −0.219, 0.206)** |
| J5 | (0, −0.4, 0.1905) | **(0.021, −0.219, 0.182)** |
| tool0 | (0, −0.54175, 0.1905) | **(0.021, −0.387, 0.182)** |

### Hằng IK mới (tự suy ra, chỉ để đối chiếu)

`S_Z = 0.206` · `OFF = 0.021` · `S_J3 = 0.1095` · `L1 = 0.1095` · `L2 = hypot(0.168, 0.024) = 0.1697056` · `PHI0 = atan2(−0.024, 0.168) = −8.1301°` · `R_MIN = 0.0602056` · `R_MAX = 0.2792056`

### Tầm với co lại rất nhiều → quỹ đạo mẫu hiện tại VÔ NGHIỆM

Ở độ cao mặt bàn `z = 0.015`: `wh = 0.015 − 0.206 = −0.191`, nên `ws_max = sqrt(R_MAX² − 0.191²) = 0.20365` ⇒ **`s` tối đa chỉ 0.31315 m**. Quỹ đạo hiện tại (đường tròn tâm `(0, −0.39)`, đường thẳng `y = −0.36`) nằm **ngoài tầm với** ⇒ Task 3 bắt buộc, không phải tuỳ chọn.

### Hai giả định phải nêu rõ (người dùng chưa đo trực tiếp)

1. **`d10 = 168` được dồn vào `KIM_LUI`**: `d10 = Z_HORN_5 + HORN_H + KIM_TAI + KIM_LUI` ⇒ `KIM_LUI = 168 − 31.25 − 3.5 − 27 = **106.25**` (cũ 80). Nếu thực tế đoạn dài thêm nằm ở `KIM_TAI` hay `Z_HORN_5` thì sửa lại chỗ đó, tổng `d10` giữ nguyên 168.
2. **`a7 = 24` trở thành số ĐO**, không còn suy ra `(TAM_RONG + SV_RONG)/2 = 25`. Giữ tên `A7` nhưng đổi comment thành "số đo thực tế".

### Rủi ro đã biết (từ khảo sát)

- **`d1 = 0.2` là literal ở 3 chỗ** trong `canhtay.urdf.xacro` (`:49` `z_de`, `:78` `servo_1`, `:82` `joint_1 d`) — Task 4 gom thành property `d1` **trước** khi đổi số.
- **`a5`/`a6` phải khớp `khung_h dai=`** (`:112`, `:123`). Nếu chỉ sửa `a="-0.2"` mà quên `dai`, `test_urdf_trung_bang_dh` **vẫn PASS** nhưng mô hình đứt đoạn.
- **Chiều dài đốt 200 mm không có hằng số**, hard-code 6 chỗ trong `cad/khung_robot/lap_rap.py` (`:101`, `:105`, `:145`, `:146`, `:156`, và `:148/:152/:154/:155` phái sinh) — Task 5 đặt tên `DAI_DOT` trước.
- ⚠️ **Đốt rút gần một nửa (200 → 109.5) nhưng thân servo vẫn 40 mm** ⇒ nguy cơ chi tiết đâm nhau. Đã kiểm số: chữ U cúp trải `x −56.75…−109.5` cộng đầu bo tròn r15 tới **−124.5**, còn 2 lỗ tai servo con ở **−75.5** và **−123.5** ⇒ vẫn lọt, nhưng chỉ dư **1 mm**. Không test tự động nào bắt được va chạm này (`test_lap_rap_khong_chi_tiet_nao_duoi_mat_ban` chỉ kiểm `z ≥ 0`) ⇒ **bắt buộc kiểm mắt trong RViz/FreeCAD** ở Task 7 Step 3. Nếu đâm nhau, giảm `TAI_DAI`/`U6_DAI` hoặc báo lại để đo thêm — **không** tự ý kéo dài `DAI_DOT` cho dễ.
- **`test_khung.py:24-60` có 36 dòng `TAM_MONG_DOI`** hard-code toạ độ tâm khối — gánh nặng cập nhật lớn nhất.
- `_h_bracket` (`lap_rap.py:140`) đặt **cả horn của khớp cha lẫn servo của khớp con** trong một hàm ⇒ muốn đảo riêng khớp 3/4 phải thêm tham số.

---

## File Structure

```
canhtay/dong_hoc_v2.py          # DH_ROWS: d1, a3 (MOI), a5, a6, a7, d10 + docstring
canhtay/dong_hoc_nguoc.py       # IK: them OFF, sua _mat_phang + ly_do_khong_voi
canhtay/quy_dao.py              # chinh lai tam/ban kinh 3 quy dao theo tam voi moi
canhtay/quy_dao_so_6.py         # chinh w/h hinh so 6
canhtay/kiem_tra_v2.py          # cap nhat mong_doi
ros2_ws/src/canhtay_arm/canhtay_arm/{4 file tren}   # cp + sed
ros2_ws/src/canhtay_arm/urdf/canhtay.urdf.xacro     # d1 (gom property), a3, a5/a6, a7, d10, lech 21mm cho link_1
ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro    # U_NAP_X, COI_CAO, KIM_LUI
ros2_ws/src/canhtay_arm/test/{test_dong_hoc_v2,test_dong_hoc_nguoc,test_khung,test_bang_khop}.py
cad/khung_robot/thong_so.py     # Z_KHOP_1, DAI_DOT, A3 (moi) + so moi
cad/khung_robot/lap_rap.py      # dung hang so, xoay servo_1, dao horn/bac dan khop 3-4, lech 21mm
cad/khung_robot/chi_tiet.py     # u_cup sau bang u_rong
cad/khung_robot/kiem_tra_cad.py # cap nhat test #1, #8, #9, #12, #13, #15
README.md (ca 2)                # bang DH, toa do home, hang IK, mo ta co khi
```

---

## Task 1: Bảng DH mới + hằng số có tên

**Files:**
- Modify: `canhtay/dong_hoc_v2.py` (docstring `:1-24`, `DH_ROWS` `:30-42`)
- Modify: `canhtay/kiem_tra_v2.py:17-18` (`mong_doi`)

**Interfaces:**
- Produces: `DH_ROWS` với `d1=0.1905`, `a3=0.021` (hàng 3), `a5=a6=−0.1095`, `a8=0.024`, `d10=0.168`. Mọi task sau đọc từ đây.

- [ ] **Step 1: Viết test trước — sửa `mong_doi` trong `canhtay/kiem_tra_v2.py:17-18`**

```python
    mong_doi = [(0, 0, 0.1905), (0.021, 0, 0.206), (0.021, -0.1095, 0.206),
                (0.021, -0.219, 0.206), (0.021, -0.219, 0.182), (0.021, -0.387, 0.182)]
```

- [ ] **Step 2: Chạy cho chắc là fail**

Run: `cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
Expected: FAIL ở `test_fk_tai_home` — FK vẫn trả toạ độ cũ `(0,0,0.2)…`.

- [ ] **Step 3: Sửa `DH_ROWS` trong `canhtay/dong_hoc_v2.py:31-42`**

```python
DH_ROWS = [
    (0,    0,     0.1905,  0,    0),     # hang 1  - KHOP 1 (cot nhom 140 + mica 5 + tam vuong 3 + day U 2 + servo 40.5)
    (0,    0,     0.0155,  0,    None),  # hang 2  - co dinh: horn 1 (3.5) + tam ngang (2) + nua than servo 2 nam ngang (10)
    (0,    0.021, 0,       PI2,  None),  # hang 3  - co dinh Rz(90) + LECH NGANG 21 mm (tam dau motor 1 -> mat phang tay)
    (PI2,  0,     0,       0,    1),     # hang 4  - KHOP 2
    (0,   -0.1095, 0,      0,    2),     # hang 5  - KHOP 3 (nua cua 219 mm do duoc)
    (0,   -0.1095, 0,      0,    3),     # hang 6  - KHOP 4 (nua cua 219 mm do duoc)
    (0,    0,     0,      -PI2,  None),  # hang 7  - co dinh Rz(-90)
    (0,    0.024, 0,       0,    None),  # hang 8  - co dinh: khop 5 THAP hon khop 4 24 mm (x7 = -Z)
    (PI2,  0,     0,       0,    4),     # hang 9  - KHOP 5
    (0,    0,     0.168,   0,    None),  # hang 10 - KHOP 6 + gripper: tool0 = tam ma kep
]
```

Sửa bảng trong docstring `:8-21` cho khớp (thêm cột `a` hàng 3 = 0.021), và thay 2 dòng toạ độ home `:19-20`:

```
Tai q = 0:  J1 (0,0,0.1905)  J2 (0.021,0,0.206)  J3 (0.021,-0.1095,0.206)
            J4 (0.021,-0.219,0.206)  J5 (0.021,-0.219,0.182)
            tool0 = tam ma kep (0.021,-0.387,0.182), truc z dung cu = (0,-1,0).
LUU Y: hang 3 co a = 0.021 -> mat phang canh tay LECH NGANG 21 mm khoi truc khop 1
       (do duoc tren robot that). Vi vay q1 KHONG con la atan2(px,-py) - xem dong_hoc_nguoc.py.
```

- [ ] **Step 4: Chạy lại cho chắc là pass**

Run: `canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
Expected: `test_fk_tai_home` PASS. `test_ik_giai_tich_vong_lap` và `test_kich_ban_ba_quy_dao` **vẫn FAIL** — đúng như dự kiến, Task 2 và 3 sẽ sửa.

- [ ] **Step 5: Commit**

```bash
git add canhtay/dong_hoc_v2.py canhtay/kiem_tra_v2.py
git commit -m "Bang DH v5: d1 190.5, them a3 = 21 lech ngang, dot 109.5, a7 24, d10 168"
```

---

## Task 2: Mở rộng IK cho mặt phẳng lệch trục

**Files:**
- Modify: `canhtay/dong_hoc_nguoc.py` (docstring `:1-33`, hằng `:41-48`, `_mat_phang` `:61-65`, `ik_tat_ca` `:68-84`, `ly_do_khong_voi` `:94-103`)
- Modify: `canhtay/kiem_tra_v2.py` (thêm test hồi quy)

**Interfaces:**
- Consumes: `DH_ROWS` từ Task 1
- Produces: `OFF = DH_ROWS[2][1]`; `_mat_phang(p, nhanh)` với `nhanh ∈ (+1.0, −1.0)` trả `None` khi ngoài hình trụ; `ik_tat_ca`, `voi_toi`, `ik`, `giai_quy_dao` giữ nguyên chữ ký công khai.

- [ ] **Step 1: Viết test trước — thêm vào `canhtay/kiem_tra_v2.py`**

```python
def test_ik_dung_voi_mat_phang_lech_truc():
    """FK(IK(p)) = p tren luoi diem trong tam voi - bat loi cong thuc q1 khi co lech ngang."""
    import numpy as np
    from dong_hoc_v2 import fk
    import dong_hoc_nguoc as dhn
    assert abs(dhn.OFF - 0.021) < 1e-12, 'OFF phai suy tu DH_ROWS[2][1]'
    n = 0
    for x in np.linspace(-0.15, 0.15, 7):
        for y in np.linspace(-0.30, -0.12, 7):
            for z in (0.015, 0.10, 0.19):
                p = np.array([x, y, z])
                for q in dhn.ik_tat_ca(p):
                    assert np.allclose(fk(q)[:3, 3], p, atol=1e-9), (p, q, fk(q)[:3, 3])
                    n += 1
    assert n >= 100, f'chi kiem duoc {n} nghiem - luoi qua hep'


def test_diem_trong_hinh_tru_chet_thi_vo_nghiem():
    """Diem co hypot(px,py) < OFF nam trong hinh tru ban kinh 21 mm -> khong mat phang nao chua."""
    import dong_hoc_nguoc as dhn
    assert dhn.ik_tat_ca([0.0, 0.0, 0.10]) == []
    assert 'hinh tru' in dhn.ly_do_khong_voi([0.0, 0.0, 0.10])
```

- [ ] **Step 2: Chạy cho chắc là fail**

Run: `canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
Expected: FAIL — `AttributeError: module 'dong_hoc_nguoc' has no attribute 'OFF'`.

- [ ] **Step 3: Sửa `canhtay/dong_hoc_nguoc.py`**

Thêm hằng sau dòng `S_Z` (`:42`):

```python
OFF = DH_ROWS[2][1]                          # 0.021 - mat phang tay LECH NGANG khoi truc khop 1
```

Thay nguyên hàm `_mat_phang` (`:61-65`):

```python
def _mat_phang(p, nhanh):
    """
    Tra (q1, ws, wh) cho MOT nhanh mat phang, hoac None neu diem nam trong hinh tru chet.

    Mat phang tay tiep tuyen hinh tru ban kinh OFF quanh truc khop 1, phap tuyen
    n(q1) = (cos q1, sin q1, 0).  Rang buoc p . n = OFF:
        R cos(q1 - phi) = OFF   voi R = hypot(px,py), phi = atan2(py,px)
        => q1 = phi +- acos(OFF / R)      (2 nhanh, nhanh = +1 / -1)
    OFF = 0 thi acos(0) = pi/2 -> rut ve dung atan2(px,-py) cua ban cu.
    """
    R = float(np.hypot(p[0], p[1]))
    if R < abs(OFF):
        return None                              # trong hinh tru ban kinh OFF: khong mat phang nao chua p
    phi = float(np.arctan2(p[1], p[0]))
    da = float(np.arccos(np.clip(OFF / R, -1.0, 1.0)))
    q1 = float(chuan(phi + nhanh * da))
    u = np.array([np.sin(q1), -np.cos(q1), 0.0])
    return q1, float(p @ u) - S_J3, float(p[2]) - S_Z
```

Trong `ik_tat_ca` (`:75-76`) đổi vòng lặp nhánh và thêm chốt `None`:

```python
    for nhanh in (1.0, -1.0):
        mp = _mat_phang(p, nhanh)
        if mp is None:
            break                                  # trong hinh tru chet -> ca 2 nhanh deu vo nghiem
        q1, ws, wh = mp
```

Trong `ly_do_khong_voi` (`:96-98`) thay 2 dòng đầu:

```python
    p = np.asarray(p, dtype=float)
    mp = _mat_phang(p, 1.0)
    if mp is None:
        return f'nam trong hinh tru chet ban kinh {abs(OFF):.3f} m quanh truc khop 1'
    _, ws, wh = mp
```

Cập nhật docstring: mục `VI SAO CO NGHIEM DONG` điểm 1 và mục `CONG THUC`:

```
  1. Hang 1 (q1) quay quanh Z the gioi -> xoay MAT PHANG chua ca canh tay. Mat phang nay
     KHONG di qua truc khop 1 ma LECH NGANG OFF = 21 mm (hang 3 co a = 0.021), tuc no
     tiep tuyen hinh tru ban kinh OFF. Diem co hypot(px,py) < OFF la VUNG CHET.
...
CONG THUC
  R    = hypot(px, py) ;  phi = atan2(py, px)
  q1   = phi +- acos(OFF / R)     [2 nhanh mat phang; OFF = 0 rut ve atan2(px,-py) cu]
  ws   = p . u - S_J3 ;  wh = pz - S_Z        (u = (sin q1, -cos q1, 0))
  cosd = (ws^2 + wh^2 - L1^2 - L2^2) / (2 L1 L2)      |cosd| > 1 -> ngoai tam voi
  d    = +-acos(cosd)                                  2 nhanh khuyu
  a    = atan2(wh, ws) - atan2(L2 sin d, L1 + L2 cos d)
  q3   = -a ;  q4 = PHI0 - d                           (chuan hoa ve (-pi, pi])
```

- [ ] **Step 4: Chạy cho chắc là pass**

Run: `canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
Expected: `test_ik_dung_voi_mat_phang_lech_truc` và `test_diem_trong_hinh_tru_chet_thi_vo_nghiem` PASS. `test_kich_ban_ba_quy_dao` **vẫn FAIL** (Task 3).

- [ ] **Step 5: Commit**

```bash
git add canhtay/dong_hoc_nguoc.py canhtay/kiem_tra_v2.py
git commit -m "IK: mat phang lech truc 21 mm (q1 = phi +- acos(OFF/R)), them vung chet hinh tru"
```

---

## Task 3: Chỉnh 3 quỹ đạo mẫu theo tầm với mới

**Files:**
- Modify: `canhtay/quy_dao.py:42` (`duong_thang`), `:48` (`duong_tron`)
- Modify: `canhtay/quy_dao_so_6.py:13` + docstring `:4-5`

**Interfaces:**
- Consumes: `voi_toi` từ Task 2
- Produces: 3 quỹ đạo nằm trọn trong tầm với mới (`s ≤ 0.313 m` tại `z = 0.015`)

- [ ] **Step 1: Viết test trước — thêm vào `canhtay/kiem_tra_v2.py`**

```python
def test_ba_quy_dao_nam_tron_trong_tam_voi():
    """Tam voi co lai con s <= 0.313 m tai mat ban -> 3 hinh mau phai duoc chinh cho vua."""
    import dong_hoc_nguoc as dhn
    from quy_dao import duong_thang, duong_tron, noi_suy, Z_VE
    from quy_dao_so_6 import diem_so_6
    for ten, duong in (('thang', duong_thang()), ('tron', duong_tron()),
                       ('so_6', noi_suy(diem_so_6(z=Z_VE)))):
        for i, p in enumerate(duong):
            assert dhn.voi_toi(p), f'{ten} diem {i} {p.round(4)}: {dhn.ly_do_khong_voi(p)}'
```

- [ ] **Step 2: Chạy cho chắc là fail**

Run: `canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
Expected: FAIL — `thang diem 0 [...]: xa qua tam voi (can 0.4xx m <= 0.279 m tinh tu J3)`.

- [ ] **Step 3: Đổi giá trị mặc định**

`canhtay/quy_dao.py` — `duong_thang` (`:42`) và `duong_tron` (`:48`):

```python
def duong_thang(a=(-0.06, -0.24), b=(0.06, -0.24), z=Z_VE, buoc=0.01):
...
def duong_tron(tam=(0.0, -0.24), r=0.04, z=Z_VE, n=60):
```

`canhtay/quy_dao_so_6.py` (`:13`):

```python
def diem_so_6(tam=(0.0, -0.24), w=0.07, h=0.07, z=Z_VE):
```
và sửa 2 dòng docstring `:4-5` cho khớp số mới (`tam (0, -0.24)`, `w = h = 0.07`).

Cơ sở số: tại `z = Z_VE = 0.015` thì `wh = −0.191`, `ws_max = sqrt(0.2792056² − 0.191²) = 0.20365` ⇒ `s_max = S_J3 + ws_max = 0.31315`. Điểm xa nhất của hình số 6 mới là `(0.035, −0.275)` → `s = 0.27643`, `r = hypot(0.16693, −0.191) = 0.25373 ≤ 0.2792` ✔.

- [ ] **Step 4: Chạy cho chắc là pass**

Run: `canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
Expected: **`TAT CA TEST DAT.`**, mã thoát 0.

Nếu vẫn fail vì `GIOI_HAN` (không phải tầm với), thu nhỏ `w/h` và `r` từng nấc 0.005 cho tới khi đạt — thông báo lỗi in ra chỉ rõ điểm nào và lý do gì.

- [ ] **Step 5: Commit**

```bash
git add canhtay/quy_dao.py canhtay/quy_dao_so_6.py canhtay/kiem_tra_v2.py
git commit -m "Quy dao: dua 3 hinh mau ve tam voi moi (tam y -0.24, tron r 40, so 6 70x70)"
```

---

## Task 4: Đồng bộ ROS + URDF

**Files:**
- Sync: 4 file `canhtay/*.py` → `ros2_ws/src/canhtay_arm/canhtay_arm/`
- Modify: `ros2_ws/src/canhtay_arm/urdf/canhtay.urdf.xacro` (`:23-27`, `:49`, `:78`, `:82`, `:88-98`, `:112`, `:116`, `:123`, `:127`)
- Modify: `ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro:53-54` (`kim_lui`)
- Modify: `ros2_ws/src/canhtay_arm/test/test_dong_hoc_v2.py:15-16`, `test_bang_khop.py:39,42,50`, `test_dong_hoc_nguoc.py` (các điểm mẫu), `test_khung.py:24-60` + các assert rải rác

**Interfaces:**
- Consumes: `DH_ROWS` mới (Task 1)
- Produces: URDF sinh ra pose `tool0` trùng `fk()` tới `atol=1e-9` (khoá bởi `test_urdf_trung_bang_dh`)

- [ ] **Step 1: Đồng bộ 4 file Python rồi chạy test để LỘ RA danh sách việc**

```bash
cd /home/ncd/learnspaces/robot
cp canhtay/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py
for f in dong_hoc_nguoc.py quy_dao.py quy_dao_so_6.py; do
  cp "canhtay/$f" "ros2_ws/src/canhtay_arm/canhtay_arm/$f"
  sed -i -E 's/^from (dong_hoc_v2|dong_hoc_nguoc|quy_dao) import/from canhtay_arm.\1 import/' \
      "ros2_ws/src/canhtay_arm/canhtay_arm/$f"
done
diff canhtay/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py   # phai RONG
source /opt/ros/jazzy/setup.bash && cd ros2_ws && source install/setup.bash
python3 -m pytest src/canhtay_arm/test -v 2>&1 | tail -40
```
Expected: nhiều FAIL, trong đó **`test_urdf_trung_bang_dh` FAIL** (URDF chưa đổi) — đây chính là test dẫn đường cho Step 2.

- [ ] **Step 2: Gom `d1` thành property rồi đổi số trong `canhtay.urdf.xacro`**

Thêm vào khối hằng DH (`:23-27`):

```xml
  <xacro:property name="d1" value="0.1905"/>    <!-- hang 1: cot nhom 140 + mica 5 + tam vuong 3 + day U 2 + servo 40.5 -->
  <xacro:property name="a3" value="0.021"/>     <!-- hang 3: LECH NGANG tam dau motor 1 -> mat phang tay (do thuc te) -->
  <xacro:property name="a_dot" value="0.1095"/> <!-- hang 5, 6: nua cua 219 mm do duoc -->
```
rồi đổi `d2` giữ `0.0155`, `a7` → `0.024`.

Thay **cả 3 chỗ** literal `0.2` của `d1`:
- `:49` → `<xacro:property name="z_de" value="${d1 - sv_cao - tam_day - de_day}"/>`
- `:78` → `servo_1` origin `xyz="0 0 ${d1}"`
- `:82` → `hang_dh` của `joint_1`: `d="${d1}"`

Hàng 3 (`fix_3`, quanh `:100`): thêm `a="${a3}"` thay cho `a="0"`.

Hàng 5, 6: `:116` `a="${-a_dot}"`, `:127` `a="${-a_dot}"`, **và** `:112`/`:123` `<xacro:khung_h dai="${a_dot}" .../>`.

Hàng 10: `d10` tự tính từ `kim_lui` — đổi `canhtay_khung.xacro:54` thành `<xacro:property name="kim_lui" value="0.10625"/>` (168 − 31.25 − 3.5 − 27 = 106.25 mm) và sửa comment.

**Dời cơ khí `link_1` sang ngang 21 mm** — `servo_2` (`:95`), `cup_2`, 2 ốc tai (`:88-89`): cộng `${a3}` vào thành phần **x** của `origin xyz`. `horn_1` (`:85`) **giữ nguyên** trên trục khớp 1.

- [ ] **Step 3: Xoay `servo_1` 90° và cập nhật `test_khung.py`**

`servo_1` (`:78`): `rpy="0 0 ${pi/2}"` (thân 40 mm chuyển từ dọc X sang dọc Y). Hai cánh U đế phải xoay theo — đổi trục kẹp từ X sang Y trong cùng khối.

Cập nhật `test_khung.py`: 36 dòng `TAM_MONG_DOI` (`:24-60`) và các assert `:199, 213, 214, 226, 233, 236, 277, 280, 284, 302, 321, 330, 337, 340`. Cách rẻ nhất và ít sai nhất: chạy `pytest -k test_vi_tri_khoi_tai_home -v`, lấy **giá trị thực tế** trong thông báo lỗi, đối chiếu tay với bảng "Tư thế home mới" ở mục Context rồi mới chép vào — **không** chép mù.

Cập nhật `test_dong_hoc_v2.py:15-16` và `test_bang_khop.py:39,42,50` theo bảng home mới (`tool0 = (0.021, -0.387, 0.182)`); `test_bang_khop.py:50` (xoay q1 90°) tính lại bằng chính `fk()`.

`test_dong_hoc_nguoc.py`: đổi các điểm mẫu ngoài tầm với — `:44` hộp lấy mẫu → `y ∈ (-0.30, -0.15)`, `:53`/`:80` điểm với tới → `[0.0, -0.24, 0.008]`, `:61`/`:66` điểm vô nghiệm → `[0.0, -0.45, 0.0]`, `:71-72` đường tròn → `tam (0, -0.24)`, `r = 0.04`, `:88` số điểm hình mới (lấy từ thông báo lỗi).

- [ ] **Step 4: Build và chạy toàn bộ test**

```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash
python3 -m pytest src/canhtay_arm/test -v
```
Expected: **tất cả PASS**, đặc biệt `test_urdf_trung_bang_dh` (chứng minh URDF ≡ bảng DH mới).

- [ ] **Step 5: Commit**

```bash
git add canhtay/ ros2_ws/src/canhtay_arm/canhtay_arm/ ros2_ws/src/canhtay_arm/urdf/ ros2_ws/src/canhtay_arm/test/
git commit -m "URDF v5 theo so do that: d1 190.5, a3 21 lech ngang, dot 109.5, a7 24, d10 168, servo 1 xoay doc"
```

---

## Task 5: CAD — hằng số có tên, xoay servo 1, đảo horn/vòng bi khớp 3-4

**Files:**
- Modify: `cad/khung_robot/thong_so.py:17-24` (+ hằng mới)
- Modify: `cad/khung_robot/lap_rap.py:71-108`, `:140-156`
- Modify: `cad/khung_robot/kiem_tra_cad.py` (test #1, #12, #13, #15)

**Interfaces:**
- Consumes: số đo giống Task 1 (mm = m × 1000)
- Produces: `Z_KHOP_1 = 190.5`, `DAI_DOT = 109.5`, `A3 = 21.0` trong `thong_so.py`

- [ ] **Step 1: Viết test trước — sửa `kiem_tra_cad.py` test #1 (`:37`) và #12 (`:189`)**

Trong `test_thong_so_trung_xacro` đổi các giá trị mong đợi:
```python
    assert ts.Z_KHOP_1 == 190.5 and ts.Z_DE == 145.0 and ts.Z_MICA == 140.0
    assert ts.DAI_DOT == 109.5 and ts.A3 == 21.0
    assert ts.D2 == 15.5 and ts.A7 == 24.0 and ts.D10 == 168.0
    assert ts.KIM_LUI == 106.25
```
Trong `test_lap_rap_vi_tri_khop_tai_home` đổi sang toạ độ bảng "Tư thế home mới" (mm):
`link_1 (0,0,190.5)`, `link_4 (21,0,206)`, `link_5 (21,-109.5,206)`, `link_6 (21,-219,206)`, `link_8/9 (21,-219,182)`, `tool0 (21,-387,182)`.

- [ ] **Step 2: Chạy cho chắc là fail**

Run: `cd /home/ncd/learnspaces/robot && freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"`
Expected: FAIL ở test #1 (`AttributeError: module 'thong_so' has no attribute 'Z_KHOP_1'`).

- [ ] **Step 3: Đặt tên hằng số rồi đổi giá trị**

`cad/khung_robot/thong_so.py` — thay khối đế (`:17-24`):

```python
# De
COT_CANH, MICA_DAY, DE_CANH, DE_DAY = 20.0, 5.0, 120.0, 3.0
Z_KHOP_1 = 190.5                              # mat bang -> mat truc servo 1 (cot nhom 140 do duoc)
Z_DE = Z_KHOP_1 - SV_CAO - TAM_DAY - DE_DAY   # 145.0: mat tren mica = day tam de
Z_MICA = Z_DE - MICA_DAY                      # 140.0: = chieu cao cot nhom

# Khoang cach DH v5 (so do thuc te tren robot that)
DAI_DOT = 109.5                               # 1 dot canh tay (219 mm do duoc / 2)
A3 = 21.0                                     # lech ngang: tam dau motor 1 -> mat phang canh tay
D2 = HORN_H + TAM_DAY + SV_RONG / 2           # 15.5: horn 1 + tam ngang + nua than servo 2 nam ngang
A7 = 24.0                                     # do duoc: khop 5 THAP hon khop 4 24 mm (khong con = (TAM_RONG+SV_RONG)/2)
```
và `KIM_LUI` (`:41`): `80.0 → 106.25` (giữ `D10 = Z_HORN_5 + HORN_H + KIM_TAI + KIM_LUI` → tự ra 168.0).

`cad/khung_robot/lap_rap.py` — thay mọi literal:
- `:84`, `:86`: `200` → `ts.Z_KHOP_1`
- `:101`, `:105`: `(-200, 0, 0)` → `(-ts.DAI_DOT, 0, 0)`
- `:145`, `:146`: `ct.u_rong(200)`, `ct.u_cup(200)` → `ct.u_rong(ts.DAI_DOT)`, `ct.u_cup(ts.DAI_DOT)`
- `:148`: `-102` → `-ts.DAI_DOT/2 - ts.TAM_DAY`
- `:152`, `:154`, `:155`: `-166`, `-214` → `-ts.DAI_DOT + 34`, `-ts.DAI_DOT - 14`
- `:156`: servo con `(-200, 0, …)` → `(-ts.DAI_DOT, 0, …)`
- `:92-93`: cộng `ts.A3` vào **x** của `servo_2` và của `cup_2` + 2 ốc tai (`horn_1` giữ nguyên)
- `:84`: `servo_1` thêm rpy `(0, 0, PI2)`; 2 cánh U đế (`:79-83`) đổi trục kẹp từ X sang Y tương ứng

- [ ] **Step 4: Đảo horn ↔ vòng bi cho khớp 3 và 4**

Thêm tham số `dao` vào `_h_bracket` (`:140`) và tách vị trí horn/bạc đạn:

```python
def _h_bracket(doc, link, ob, so, servo_ten, dao=False):
    """dao=True: horn cua khop cha nam phia -z (bac dan phia +z) - motor lap nguoc lai."""
    dau = -1.0 if dao else 1.0
    chi_tiet_vao(doc, link, f'horn_{so - 2}', ct.horn(), (0, 0, dau * ts.SV_CAO / 2),
                 (math.pi, 0, 0) if dao else (0, 0, 0), mau='bac')
    _bac_dan_vao(doc, link, ob, so - 2, dao)
```
và trong `_bac_dan_vao` (`:133`) nhân `z` với `-dau`. Gọi: `_h_bracket(..., 4, 'servo_3', dao=True)` và `_h_bracket(..., 5, 'servo_4', dao=True)`; khối `link_6` (`:107-108`) đảo tương tự.

⚠️ `u_cup()` có cửa sổ + 2 lỗ tai **chỉ trên nắp** — khi đảo servo con phải chuyển chúng sang lưng. Thêm tham số `guong=False` vào `ct.u_cup(dai, guong)` hoán đổi vai trò `U_NAP_X ↔ LUNG_X` khi `guong=True`.

Cập nhật `kiem_tra_cad.py:210-213` (`bac_dan_*` XMax ≤ −25.75): khớp 3 và 4 giờ ngược dấu — tách thành 2 assert riêng.

- [ ] **Step 5: Chạy test CAD, dựng lại file, commit**

```bash
cd /home/ncd/learnspaces/robot
freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"   # phai in TAT CA TEST DAT.
KHUNG_MAIN=1 freecad.cmd cad/khung_robot/lap_rap.py
git add cad/khung_robot/ cad/khung_robot.FCStd
git commit -m "CAD v5: hang so Z_KHOP_1/DAI_DOT/A3, servo 1 xoay doc, dao horn-bac dan khop 3-4"
```

---

## Task 6: Hai chữ U bằng độ sâu

**Files:**
- Modify: `cad/khung_robot/thong_so.py:28-30` (`U_NAP_X`, `LUNG_X`, `COI_CAO`)
- Modify: `ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro:34-36`
- Modify: `cad/khung_robot/kiem_tra_cad.py` test #1, #8; `ros2_ws/.../test_khung.py:302`

**Interfaces:**
- Consumes: `NUA_KHE_RONG = 24.75` (không đổi)
- Produces: `U_NAP_X = 24.75`, `LUNG_X = −24.75`, `COI_CAO = 8.25`

- [ ] **Step 1: Viết test trước — sửa `kiem_tra_cad.py` test #8 (`:108`)**

```python
    # 2 chu U gio BANG NHAU CA DO SAU: ca hai deu +-25.75 mat ngoai
    assert gan(bb_cup.ZMax, 25.75) and gan(bb_cup.ZMin, -25.75)
    assert gan(bb_rong.ZMax, 25.75) and gan(bb_rong.ZMin, -25.75)
```
và trong test #1: `assert ts.U_NAP_X == 24.75 and ts.LUNG_X == -24.75 and ts.COI_CAO == 8.25`.

- [ ] **Step 2: Chạy cho chắc là fail**

Run: `freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "FAIL|Traceback"`
Expected: FAIL — `u_cup` vẫn ở ±22.25.

- [ ] **Step 3: Đổi hằng số ở cả CAD lẫn URDF**

`cad/khung_robot/thong_so.py`:
```python
U_NAP_X = NUA_KHE_RONG                        # 24.75: nap U cup BANG DO SAU voi canh U rong
LUNG_X = -U_NAP_X                             # -24.75: lung cup doi xung
COI_CAO = U_NAP_X - NAP_X                     # 8.25: coi dem giua tai servo con va nap U cup
```
`ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro:34-36` sửa y hệt (đơn vị m):
```xml
  <xacro:property name="u_nap_x" value="${nua_khe_rong}"/>     <!-- 0.02475: 2 chu U bang ca do sau -->
  <xacro:property name="lung_x"  value="${-u_nap_x}"/>         <!-- -0.02475 -->
  <xacro:property name="coi_cao" value="${u_nap_x - nap_x}"/>  <!-- 0.00825 -->
```

⚠️ Lưng U cup giờ **hở 3.5 mm** so với mặt sau servo (trước đây áp sát). Đây đúng là chỗ vòng bi nằm vào — đặt `bac_dan` (dày 3.0) vào khe đó, khớp với nhận xét của người dùng rằng vòng trắng và vòng bi đối xứng nhau. Kiểm bằng `test_bac_dan_trang_lo_ngoai_canh` (`test_khung.py:321`) — đổi ngưỡng `-0.02575` cho phù hợp.

- [ ] **Step 4: Chạy cả 2 bộ test**

```bash
cd /home/ncd/learnspaces/robot
freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"
source /opt/ros/jazzy/setup.bash && cd ros2_ws && source install/setup.bash
python3 -m pytest src/canhtay_arm/test -v
```
Expected: cả hai đều xanh hết.

- [ ] **Step 5: Commit**

```bash
git add cad/khung_robot/ ros2_ws/src/canhtay_arm/urdf/ ros2_ws/src/canhtay_arm/test/
git commit -m "2 chu U bang ca do sau (+-24.75), coi dem 8.25"
```

---

## Task 7: Kiểm chứng end-to-end + cập nhật README

**Files:**
- Modify: `ros2_ws/src/canhtay_arm/README.md` (bảng DH `:12-21`, toạ độ home `:28`, hằng IK `:45-51`, mô tả cơ khí `:92, :99`, lệnh đo `:146`)
- Modify: `cad/README.md` (mục "Khung v4" → "v5", số mới)

- [ ] **Step 1: Kiểm URDF hợp lệ và dựng được trong Gazebo**

```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && source install/setup.bash
xacro src/canhtay_arm/urdf/canhtay.urdf.xacro > /tmp/canhtay.urdf && check_urdf /tmp/canhtay.urdf
gz sdf -p /tmp/canhtay.urdf > /dev/null && echo "SDF OK"
```
Expected: `check_urdf` in cây link không lỗi; `SDF OK`.

- [ ] **Step 2: Đo lại 7 số đo trên mô hình bằng TF**

```bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch canhtay_arm gazebo.launch.py headless:=true    # terminal 1
ros2 run tf2_ros tf2_echo base_link tool0                  # terminal 2
```
Expected `Translation: [0.021, -0.387, 0.182]` (±1e-3).

Đối chiếu từng số đo bằng `tf2_echo base_link <frame>`:

| Số đo thật | Frame | Giá trị phải thấy |
|---|---|---|
| 20.6 cm mặt bàn → motor 2 | `link_4` | `z = 0.206` |
| 2.1 cm lệch ngang | `link_4` | `x = 0.021` |
| 21.9 cm tới vòng bi motor 4 | `link_6` | `y = -0.219` |
| 2.4 cm hạ xuống | `link_9` | `z = 0.182` |
| 16.8 cm tới đầu gripper | `tool0` | `y = -0.387` |

⚠️ Nếu graph có node trùng tên / TF gãy: đó là **máy khác trong LAN** — xem mục cảnh báo đã ghi trong README, dùng `ROS_DOMAIN_ID` riêng.

- [ ] **Step 3: Kiểm mắt trong RViz — đây là bước duy nhất chốt được DẤU của `a3`**

```bash
ros2 launch canhtay_arm gazebo.launch.py rviz:=true
```
Nhìn **từ trên xuống** (nút TOP trong RViz): đầu motor 1 phải nằm **lệch sang một bên** khỏi đường dọc cánh tay đúng 21 mm, và về **phía có đầu (horn) của motor 2**. Nếu lệch sai bên → đổi dấu **một chỗ duy nhất**: `a3` trong `canhtay/dong_hoc_v2.py` hàng 3 (`0.021 → -0.021`), rồi chạy lại từ Step 1 của Task 4 (đồng bộ + `a3` trong xacro + `A3` trong `thong_so.py`).

Kiểm thêm: motor 1 **xoay dọc** (thân 40 mm nằm dọc theo Y, không phải X); motor 3 và 4 có **horn ở phía đối diện** so với trước; 2 chữ U của khung H **cùng độ sâu**.

**Kiểm va chạm (không có test tự động nào bắt được):** đốt tay giờ chỉ 109.5 mm mà thân servo 40 mm, khe dư chỉ ~1 mm ở đầu chữ U cúp. Mở CAD xem kỹ 2 khung H:
```bash
freecad cad/khung_robot.FCStd     # Spreadsheet goc_khop: thu q3 = 40, q4 = -60, q6 = 57
```
Xoay các khớp tới biên `GIOI_HAN` và nhìn xem thân servo con có đâm vào đáy chữ U / cánh U của khớp cha không. Nếu có: **dừng lại và báo người dùng đo thêm**, đừng tự nới `DAI_DOT`.

- [ ] **Step 4: Chạy vẽ hình để xác nhận vùng làm việc mới dùng được**

```bash
ros2 run canhtay_arm ve_hinh --ros-args -p use_sim_time:=true -p hinh:=so_6
```
Expected: vẽ trọn hình, in bảng sai số, **không** có `RuntimeError ... vo nghiem`. Ghi lại số `max`/`RMS` thật để thay vào mục "So lieu do duoc tren Gazebo" của README.

- [ ] **Step 5: Cập nhật README rồi commit**

Trong `ros2_ws/src/canhtay_arm/README.md`: bảng DH 10 hàng (thêm cột `a` hàng 3 = 0.021), toạ độ home mới, hằng IK mới (`S_Z 0.206`, `OFF 0.021`, `S_J3 = L1 = 0.1095`, `L2 0.169706`, `PHI0 −8.13°`, `R_MIN 0.0602`, `R_MAX 0.2792`), **thêm một đoạn mô tả IK vai-có-offset** (công thức `q1 = phi ± acos(OFF/R)` + vùng chết hình trụ 21 mm), số liệu sai số mới từ Step 4, và lệnh `tf2_echo` mong đợi `[0.021, -0.387, 0.182]`.

Trong `cad/README.md`: đổi tiêu đề mục thành "Khung v5 (theo số đo thực tế)", cập nhật `D2/A3/A7/D10`, chiều cao cột nhôm 140, đốt 109.5, ghi rõ 2 chữ U giờ **bằng cả độ sâu**, motor 3-4 đảo horn/vòng bi, servo 1 xoay dọc.

```bash
git add ros2_ws/src/canhtay_arm/README.md cad/README.md
git commit -m "README v5: bang DH moi, IK vai co offset, so do thuc te, so lieu sai so moi"
```

---

## Verification

**1. Test thuần Python (nhanh nhất, không cần ROS/FreeCAD):**
```bash
cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py
```
Đạt khi in `TAT CA TEST DAT.` — bao gồm `test_ik_dung_voi_mat_phang_lech_truc` (≥100 nghiệm, `FK(IK(p)) = p` tới 1e-9), khoá chặt phần toán mới.

**2. Test CAD:**
```bash
freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"
```
Đạt khi in `TAT CA TEST DAT.`, mã thoát 0 (15 test).

**3. Test ROS (gồm khoá URDF ⇄ DH):**
```bash
source /opt/ros/jazzy/setup.bash && cd ros2_ws && colcon build --symlink-install --packages-select canhtay_arm
source install/setup.bash && python3 -m pytest src/canhtay_arm/test -v
```
Đạt khi **76 test xanh**; `test_urdf_trung_bang_dh` là test quan trọng nhất — nó chứng minh URDF sinh ra pose trùng `fk()` tới **1e-9 m**, tức URDF và bảng DH không thể lệch nhau.

**4. End-to-end trên Gazebo:** Task 7 Step 2-4. Mốc quyết định là `tf2_echo base_link tool0` → `[0.021, -0.387, 0.182]`, và bảng 5 dòng đối chiếu từng số đo thật.

**Tiêu chí hoàn thành** (bám sát 7 số đo + 1 nhận xét):
- [ ] Mặt bàn → tâm motor 2 = **206 mm** (`link_4` z)
- [ ] Motor 1 **xoay dọc**, đầu hướng lên, lệch ngang **21 mm** khỏi đường dọc cánh tay (`link_4` x), đúng bên (kiểm mắt RViz)
- [ ] Điểm vuông góc → vòng bi motor 4 = **219 mm**, chia đều 109.5 + 109.5
- [ ] Motor 3 và 4 **đảo** horn ↔ vòng bi
- [ ] Vòng bi motor 4 → mặt chứa gripper = **24 mm**
- [ ] Điểm đó → đầu gripper = **168 mm**
- [ ] Hai chữ U **bằng cả độ sâu** (±24.75)
- [ ] IK giải được toàn bộ 3 quỹ đạo mẫu trong tầm với mới
