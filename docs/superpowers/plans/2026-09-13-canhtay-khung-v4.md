# Khung v4: hạ motor 5 xuống dưới motor 4, 2 chữ U bằng nhau, bỏ bút (tool0 = tâm má kẹp) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
>
> **Khi bắt đầu thực thi:** copy file plan này vào `docs/superpowers/plans/2026-09-13-canhtay-khung-v4.md` (đúng quy ước repo) rồi làm việc trên bản đó.

**Goal:** Sửa 3 điểm cơ khí trong CAD (FreeCAD) **và** URDF/ROS 2: (1) servo 5 nằm **ngay dưới** servo 4 và chỉ nhô tới trước **50 %** so với hiện tại; (2) 2 chữ U của H-bracket giữa motor 2–3 và 3–4 **cùng bản, cùng chiều dài, cúp đối xứng**; (3) **bỏ cây bút**, `tool0` dời về **tâm má kẹp**.

**Architecture:** Bảng DH vẫn là nguồn sự thật duy nhất (`canhtay/dong_hoc_v2.py` → copy byte-identical sang `ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py`). URDF sinh 1-1 từ 10 hàng DH qua macro `hang_dh`; khung cơ khí nằm trong macro của `canhtay_khung.xacro`; CAD FreeCAD mirror cùng số (mm = m × 1000) trong `cad/khung_robot/*.py`. Ba yêu cầu trên chạm vào **2 hàng DH** (hàng 8 `a7`, hàng 10 `d10`) nên thứ tự làm là: **DH + động học → URDF → CAD → README/kiểm tra tổng**.

**Tech Stack:** ROS 2 Jazzy, xacro, `check_urdf`, Gazebo Sim (`gz sdf`), gz_ros2_control (mimic joint chỉ state interface), pytest (venv `canhtay/venv`), roboticstoolbox 1.3.1; FreeCAD 1.1.1 snap (`freecad.cmd`, Part API, Spreadsheet). Repo `/home/ncd/learnspaces/robot`, nhánh `canhtay-v2`.

**Spec:** Yêu cầu người dùng (nguyên văn ở mục Context) + 2 quyết định đã chốt qua hỏi đáp: **U cúp "cùng bản + cùng dài, đối xứng"** và **bỏ bút + kéo tool0 về tâm má kẹp**. Ảnh tham chiếu: 5 ảnh `2aOboQx8*.jpg` (robot thật — ảnh `…jnx5…` chụp từ trên, `…jndkEBF7…` chụp ngang cổ tay), `DH.jpg`. Plan trước: `docs/superpowers/plans/2026-09-13-canhtay-khung-v3.md`.

---

## Context

### Yêu cầu người dùng → quyết định thiết kế

| # | Yêu cầu (nguyên văn rút gọn) | Quyết định |
|---|---|---|
| 1 | "xít 2 motor đó sát lại nhau một tí… motor 5 nhích tới khoảng **50 %** thôi" | `x_mat_servo_5`: **62.5 → 31.25 mm** (đúng 50 %). Số này ra từ hình học mới: tai servo 5 áp mặt trước **tấm treo** → `x_mat_servo_5 = u6_dai + 2·tam_day + tai_z + tai_day/2 = 20 + 4 + 6 + 1.25 = 31.25`. |
| 2 | "motor 5 **ngay phía dưới** motor 4 (kiểu dáng, hướng motor 5 đang đúng rồi, chỉ đặt lại vị trí)" | Giữ nguyên `rpy = (0, −π/2, 0)` của servo 5. Hạ trục khớp 5 xuống **25 mm**: `a7 = −0.002 → **+0.025**` (a7 chạy dọc x7 = −Z ⇒ a7 dương = khớp 5 **thấp hơn** khớp 4). `a7 = (tam_rong + sv_rong)/2 = 25` ⇒ **mặt trên thân servo 5 (Z = 200.5) ngang đúng mép dưới 2 cánh U rộng của link_6 (Z = 200.5)** → không đâm vào cánh U, thân servo 5 chui vào lòng chữ U, nằm ngay dưới servo 4. |
| 3 | "khung nhôm chữ U giữa motor 2,3 và 3,4 thiết kế lại cho **2 chữ U bằng nhau** (hiện 1 lớn 1 nhỏ)" | U cúp đổi sang **bản 30 (= `tam_rong`)**, **cùng chiều dài 98 + đầu bo tròn** y hệt cánh U rộng, và **đối xứng ±21.25** (`u_nap_x = −lung_x`). Nắp lên cao hơn tai servo 4.75 mm → thêm **2 cối đệm r3 cao 4.75** dưới 2 ốc bắt tai servo con. |
| 4 | (hỏi đáp) "**bỏ đi bút** + kéo tool0 về **tâm má kẹp**" | Xoá visual `but`/`ngoi_but` (URDF) và hàm `ct.but()` (CAD). `kim_lui` đổi nghĩa: **80 mm = tâm 2 bánh răng → tool0**, và `ma_dx = kim_lui − p1x` ⇒ tool0 rơi **đúng trung điểm 2 má kẹp** khi q6 = 0. `d10 = z_horn_5 + horn_h + kim_tai + kim_lui = 31.25 + 3.5 + 27 + 80 = **141.75 mm**` (cũ 200). |
| 5 | "còn lại giữ nguyên vì khá ổn rồi" | KHÔNG đụng: đế, link_1/cup_2, H-bracket phần U rộng, bạc đạn, cơ cấu kìm hình bình hành (5 mimic joint), `joint_6`, ros2_control, world `ban_ve.sdf`, các launch file. |

### Vì sao 2 chữ U không thể "y hệt 100 %"
Cánh U rộng phải **ôm ngoài horn** khớp cha ⇒ nửa khe = `sv_cao/2 + horn_h + tam_day/2 = 24.75`. Nắp U cúp phải **tì lên tai servo con** (tai nằm thấp hơn mặt horn 8.25 mm) ⇒ nếu đưa nắp lên ±24.75 thì (a) phải kê 8.25 mm và (b) nắp sẽ **đè lên cánh U rộng của link con** (2 chi tiết cùng z, chồng 33 mm). Người dùng đã chọn phương án "cùng bản + cùng dài + cúp đối xứng": kết quả 2 chữ U **cùng bản 30, cùng dài 98 + đầu bo tròn, cùng 4 lỗ đáy**, sâu 44.5 vs 51.5 (cũ: bản 24 vs 30, sâu 39.75 vs 51.5) → nhìn như một cặp.

### Bảng DH v4 (Modified DH, `T = Rx(α)·Tx(a)·Rz(θ)·Tz(d)`)

| i | α | a | d | θ | |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 0.2 | q1 | KHỚP 1 |
| 2 | 0 | 0 | 0.0155 | 0 | cố định |
| 3 | 0 | 0 | 0 | 90° | cố định |
| 4 | 90° | 0 | 0 | q2 | KHỚP 2 (khoá) |
| 5 | 0 | −0.2 | 0 | q3 | KHỚP 3 |
| 6 | 0 | −0.2 | 0 | q4 | KHỚP 4 |
| 7 | 0 | 0 | 0 | −90° | cố định |
| 8 | 0 | **+0.025** | 0 | 0 | cố định — khớp 5 **THẤP hơn** khớp 4 25 mm (x7 = −Z) |
| 9 | 90° | 0 | 0 | q5 | KHỚP 5 |
| 10 | 0 | 0 | **0.14175** | 0 | tool0 = **tâm má kẹp** |

**Home (q = 0)** — đã chạy thử bằng roboticstoolbox, khớp đúng:
`J1 (0, 0, 0.2)` · `J2 (0, 0, 0.2155)` · `J3 (0, −0.2, 0.2155)` · `J4 (0, −0.4, 0.2155)` · `J5/link_8 (0, −0.4, **0.1905**)` · `tool0 (0, **−0.54175**, 0.1905)`.
Hướng frame tại home **không đổi**: `base_link`,`link_1`: x=X y=Y z=Z · `link_4/5/6`: x=Y y=Z z=X · `link_7/8`: x=−Z y=Y z=X · `link_9`,`tool0`: x=−Z y=X z=−Y.

### Vùng với tới mới & hình số 6 (đã kiểm bằng IK thật)
Quét IK trên mặt bàn z = 0 dọc −Y với DH v4: **với tới r = 0.315 … 0.465** (v3: 0.39 … 0.538, do "link cuối" ngắn từ 200 → √(141.75² + 25²) ≈ 143.9 mm).
⇒ Hình 6 hiện tại `tâm (0, −0.46), 0.12 × 0.12` **KHÔNG còn giải được** (fail tại điểm `[-0.06, -0.47, 0]`).
⇒ Hình 6 mới: **`tâm (0, −0.39), 0.12 × 0.12`** — đã chạy `giai_dong_hoc_nguoc` trên toàn quỹ đạo nội suy: sai số vị trí max 2.5e-09 m, mọi góc nằm trong `GIOI_HAN`. (Các phương án `(0,−0.40)` và `(0,−0.38)` cũng đạt; chọn `−0.39` vì nằm giữa vành.)

### Bố trí đã tính (mm, toạ độ trong frame link; "X/Y/Z" = thế giới tại home)

Hằng số mới/đổi trong `thong_so.py` ⇄ `canhtay_khung.xacro` (×1000):

| tên | giá trị | công thức / ý nghĩa |
|---|---|---|
| `A7` / `a7` | **25** | `(TAM_RONG + SV_RONG)/2` — khớp 5 thấp hơn khớp 4 |
| `X_MAT_SERVO_5` / `x_mat_servo_5` | **31.25** | `U6_DAI + 2·TAM_DAY + TAI_Z + TAI_DAY/2` |
| `Z_HORN_5` / `z_horn_5` | **31.25** | `= X_MAT_SERVO_5` |
| `X_TREO_5` / `x_treo_5` | **23** | `U6_DAI + 1.5·TAM_DAY` — tâm tấm treo (x −24…−22) |
| `TREO_CAO` / `treo_cao` | **52** | `TAM_RONG/2 + A7 + SV_RONG/2 + TAM_DAY` (y −37…15) |
| `U_NAP_X` / `u_nap_x` | **21.25** | `= −LUNG_X` — nắp U cúp đối xứng với lưng |
| `COI_CAO` / `coi_cao` | **4.75** | `U_NAP_X − NAP_X` — cối đệm dưới nắp |
| `KIM_TAI` / `kim_tai` | **27** | tai gập đế kìm lùi 27 mm sau gốc G |
| `KIM_LUI` / `kim_lui` | **80** | tâm 2 bánh răng → tool0 (tâm má kẹp) |
| `MA_DX` / `ma_dx` | **52.8108** | `KIM_LUI − P1X` (thay cho `ngon_dai·cos(ngon_goc) − 2.35`) |
| `D10` / `d10` | **141.75** | `Z_HORN_5 + HORN_H + KIM_TAI + KIM_LUI` |
| *(xoá)* | | `X_NAP_5`, `BUT_R`, `BUT_DAI`, `NGOI_DAI`, material `but_xanh` |
| *(giữ nguyên)* | | `NAP_X = 16.5` (chỉ còn dùng cho `cup_2`), `CUP_RONG = 24` (chỉ còn cho `cup_2`), `CUP_DAI = 56` |

**link_6** (gốc J4 = (0, −400, 215.5); link_6: x = +Y, y = +Z, z = +X thế giới):
- `horn_4` z 20.25…23.75 · `bac_dan_4` z −28.75…−25.75 (không đổi)
- U rộng ngắn `u_6a`: 2 cánh x 0→−20 tại z ±24.75 (y ±15), đáy x −22…−20, y ±15, z ±25.75 — **thêm 4 lỗ r1.6 tại (y, z) = (±8, ±8)**
- **`treo_5` (MỚI)**: tấm 2 mm, x −24…−22, y −37…15, z −38…18; cửa sổ `SV_DAI × (SV_RONG+1)` = 40 × 21 tại y −35.5…−14.5, z −30…10 cho thân servo 5 lọt qua; 2 lỗ tai servo tại (y = −25, z = −34) và (y = −25, z = 14); 4 lỗ bắt vào đáy `u_6a` tại (y, z) = (±8, ±8)
- **`servo_5`**: mặt trục tại (−31.25, −25, 0), `rpy (0, −π/2, 0)` (không đổi) ⇒ thân x −31.25…9.25, y −35…−15, z −30…10; tai tại x −26.5…−24, z −38…−30 và 10…18
- 2 ốc tai servo 5 tại (−26.5, −25, −34) và (−26.5, −25, 14), `rpy (0, −π/2, 0)`; 4 ốc treo tại (−24, ±8, ±8), `rpy (0, −π/2, 0)`
- **XOÁ**: `cup_5()`, `tam_ngang_5`, `cup_5_nap`, `X_NAP_5`, `x_tn5_0`

*Kiểm chồng lấn (đã tính tay):* thân servo 5 (y ≤ −15) chỉ **chạm** mép dưới cánh U (y = −15), không giao; tấm treo (x −24…−22) tách khỏi cánh U (x −20…15), horn_4 (x ±10) và bạc đạn ✓. Thân servo 5 (Y −431.25…−390.75) chồng thân servo 4 (Y −410…−370) **19.25 mm theo Y** ⇒ đúng "nằm ngay dưới". Điểm thấp nhất tại home: mép dưới tấm treo Z = 178.5 > 0 ✓; servo 6 Z ≈ 135.5 > 0 ✓.

**link_4 / link_5 (H-bracket, `dai = 200`)** — chỉ đổi phần U cúp:
- U rộng: **không đổi** (2 cánh bản 30 x 0→−98 tại z ±24.75, đầu bo tròn tại x = 0, đáy x −100…−98 z ±25.75)
- U cúp **MỚI**: nắp **bản 30** tại z = **+21.25** (20.25…22.25), lưng bản 30 tại z = −21.25 (−22.25…−20.25); **cả 2 tấm dựng y hệt cánh U rộng**: dài 98 từ x = −102 → −200, **đầu bo tròn r15 tại x = −200** (tới −215), lỗ giữa mỗi 10 mm; đáy x −102…−100, **y ±15**, z −22.25…22.25 (đối xứng, tâm z = 0), 4 lỗ (y, z) = (±8, ±8)
- Nắp cắt **cửa sổ 40 × 21** (x −210…−170, y −10.5…10.5) cho đỉnh thân + horn servo con lọt qua; 2 lỗ ốc tai servo tại x = −166 và −214 (y = 0)
- **2 cối đệm `coi()`** r3 cao 4.75 (lỗ r1.6) tại (x = −166, y = 0, z 15.5…20.25) và (x = −214, …) — kê giữa mặt trên tai servo con và mặt dưới nắp
- 2 ốc tai servo lên z = **22.75** (`u_nap_x + tam_day/2 + oc_h/2`)

**link_9**: `horn_5` z **31.25…34.75** (cũ 62.5…66).
**tool0** (= (0, −541.75, 190.5)): **không còn bút**; gốc frame G = tool0 + (`kim_cao` = 9, 0, −`kim_lui` = −80) → thế giới **(0, −461.75, 181.5)**. Toàn bộ cụm kìm **lùi 31.25 mm theo Y và hạ 27 mm theo Z** so với v3, hình học nội bộ frame G **không đổi** (trừ `ma_dx` lệch 0.0005 mm).

**Tâm các khối tại home (dùng cho `TAM_MONG_DOI` trong `test_khung.py`)** — các mục *đổi*:

| khoá | v3 | **v4** |
|---|---|---|
| `('link_6','tam_ngang_5')` | (−0.010, −0.440875, 0.2065) | **xoá** |
| `('link_6','cup_5_nap')` | (−0.010, −0.45875, 0.2175) | **xoá** |
| `('link_6','treo_5')` | — | **(−0.010, −0.423, 0.2045)** |
| `('ct_servo_5','than')` | (−0.010, −0.44225, 0.2175) | **(−0.010, −0.411, 0.1905)** |
| `('link_9','horn_5')` | (0.0, −0.46425, 0.2175) | **(0.0, −0.433, 0.1905)** |
| `('tool0','ngoi_but')` | (0.0, −0.597, 0.2175) | **xoá** |
| `('tool0','de_kim')` | (0.0, −0.503, 0.2075) | **(0.0, −0.47175, 0.1805)** |
| `('tool0','tai_kim')` | (0.0, −0.467, 0.2115) | **(0.0, −0.43575, 0.1845)** |
| `('tool0','chan_kim')` | (0.013, −0.4745, 0.1945) | **(0.013, −0.44325, 0.1675)** |
| `('ct_servo_6','than')` | (0.013, −0.503, 0.18275) | **(0.013, −0.47175, 0.15575)** |
| `('ct_servo_6','boss')` | (0.013, −0.493, 0.2045) | **(0.013, −0.46175, 0.1775)** |
| `('finger_link','banh_rang')` | (0.013, −0.493, 0.2105) | **(0.013, −0.46175, 0.1835)** |
| `('finger_link','tay_quay')` | (0.019339, −0.506595, 0.2105) | **(0.019339, −0.475345, 0.1835)** |
| `('thanh_link_1','thanh')` | (0.034339, −0.500595, 0.2135) | **(0.034339, −0.469345, 0.1865)** |
| `('ngon_link_1','ma_kep')` | (0.00776, −0.573, 0.2175) | **(0.00776, −0.54175, 0.1905)** |
| `('ngon_link_2','ma_kep')` | (−0.00776, −0.573, 0.2175) | **(−0.00776, −0.54175, 0.1905)** |
| `('ct_u_4b_nap','tam')` *(Task 3)* | (0.0165, −0.160, 0.2155) | **(0.02125, −0.151, 0.2155)** |
| `('ct_u_4b_lung','tam')` | (−0.02125, −0.151, 0.2155) | *(giữ — tâm không đổi, chỉ rộng ra bản 30)* |
| `('ct_khung_4','u_b_day')` *(Task 3)* | (−0.002375, −0.101, 0.2155) | **(0.0, −0.101, 0.2155)** |

*(Quy tắc suy ra: mọi khối trong cụm kìm dịch ΔY = **+0.03125**, ΔZ = **−0.027**. `ct_u_4b_nap` dài 98 (không còn +18) nên tâm tấm chạy từ x −102 → −200 ⇒ tâm x = −151 ⇒ Y thế giới −0.151; z lên 21.25. `u_b_day` đối xứng nên tâm z về 0 ⇒ X thế giới 0. **2 dòng đánh dấu (Task 3) sửa ở Task 3**, các dòng còn lại sửa ở Task 2 — để mỗi task kết thúc với test xanh.)*

### Môi trường / lệnh
- ROS: `source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && ../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -v`
- Động học thuần: `cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
- CAD test: `cd /home/ncd/learnspaces/robot && freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"`
- CAD dựng file: `KHUNG_MAIN=1 freecad.cmd cad/khung_robot/lap_rap.py` · xuất: `KHUNG_MAIN=1 freecad.cmd cad/khung_robot/xuat.py`

---

## Global Constraints

- Đơn vị: URDF **mét**, CAD **mm**; mọi số CAD = số xacro × 1000 — chép thẳng từ bảng "Bố trí đã tính".
- Bảng DH chỉ sửa ở `canhtay/dong_hoc_v2.py` rồi **copy nguyên byte** sang `ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py` (`diff` phải rỗng).
- **Không đổi tên/thứ tự 10 joint DH** (`CHUOI_DH` trong cả 2 file test); joint thêm vào chỉ được là `ct_*_fix` (fixed) hoặc mimic joint gripper đã có.
- Mimic joint: URDF có `<mimic>`, trong `ros2_control` **chỉ** state interface (position, velocity).
- Chi tiết URDF dùng macro có sẵn (`hop`, `hop_nhin`, `tru`, `tru_nhin`, `oc`, `horn`, `bac_dan`, `canh`, `servo`); **mọi `<visual>` phải có `name`**; link có hình phải có `collision` + `mass` > 0.
- Tại home không khối nào dưới mặt bàn (z ≥ 0) — cả URDF (`test_khong_co_khoi_nao_duoi_mat_ban`) lẫn CAD (`test_lap_rap_khong_chi_tiet_nao_duoi_mat_ban`).
- Cánh U rộng của link con luôn **ngoài** U cúp của link cha (không trùng mặt): kiểm `|z| cánh ≥ 23.75 > 22.25 = |z| nắp/lưng`.
- Comment code tiếng Việt **không dấu**; file `.md` có dấu. Commit từng task, message **không dấu**; **không** `git add -A`; **không** đụng file untracked đang có (`*.jpg`, `Pasted image*.png`, `canhtay/a.md`, `docs/` ngoài file plan).
- CAD: luôn chạy từ gốc repo; thư mục tạm nằm trong repo (`cad/xuat/_test`), không dùng `/tmp`; `sys.stdout.flush()` trước `os._exit`; `cad/khung_robot.FCStd` **có** commit, `cad/xuat/**` và `*.FCBak` **không**.
- `Part::Feature.Shape` đã mang `Placement` cục bộ → muốn về toạ độ toàn cục thì gán `shape.Placement = obj.getGlobalPlacement()`, **không** `transformShape` thêm.

---

## File Structure

```
canhtay/dong_hoc_v2.py                            # DH_ROWS hàng 8 (+0.025) & hàng 10 (0.14175) + docstring
canhtay/kiem_tra_v2.py                            # mong_doi home mới
canhtay/venv/…                                    # (không đụng)
ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py   # copy byte-identical của file trên
ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao_so_6.py  # diem_so_6(tam=(0,-0.39)) + docstring vùng với tới mới
ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro     # hằng số mới, macro khung_h (U cúp bản 30 đối xứng + cối), bỏ hằng bút
ros2_ws/src/canhtay_arm/urdf/canhtay.urdf.xacro      # a7, d10, link_6 (treo_5 + servo 5 mới), tool0 bỏ bút
ros2_ws/src/canhtay_arm/test/test_khung.py           # TAM_MONG_DOI + 4 test sửa/đổi tên
ros2_ws/src/canhtay_arm/test/test_dong_hoc_v2.py     # home mới
ros2_ws/src/canhtay_arm/README.md                    # bảng DH + toạ độ home + mô tả khung v4
cad/khung_robot/thong_so.py                       # A7, X_MAT_SERVO_5, X_TREO_5, TREO_CAO, U_NAP_X, COI_CAO, KIM_TAI, KIM_LUI, MA_DX, D10; bỏ X_NAP_5 + hằng bút
cad/khung_robot/chi_tiet.py                       # u_cup() bản 30 đối xứng, u_6a() thêm lỗ, treo_5() MỚI, coi() MỚI, bỏ but(), bỏ cup_5()
cad/khung_robot/lap_rap.py                        # link_6 mới, cối trong _h_bracket, tool0 tại D10, _gripper bỏ bút
cad/khung_robot/xuat.py                           # danh sách chi tiết: bỏ 'but'/'cup_5', thêm 'treo_5'/'coi'
cad/khung_robot/kiem_tra_cad.py                   # 5 test sửa số + 1 test mới cho treo_5 / 2 chữ U
cad/README.md                                     # mục "Khung v4"
cad/khung_robot.FCStd                             # dựng lại ở Task 6
```

---

## Task 1: Bảng DH v4 + quỹ đạo số 6 mới

**Files:**
- Modify: `canhtay/dong_hoc_v2.py` (docstring + `DH_ROWS` hàng 8, 10)
- Modify: `ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py` (copy)
- Modify: `ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao_so_6.py` (docstring + mặc định `diem_so_6`)
- Test: `canhtay/kiem_tra_v2.py`, `ros2_ws/src/canhtay_arm/test/test_dong_hoc_v2.py`

**Interfaces:**
- Consumes: — (task đầu tiên)
- Produces: `DH_ROWS[7] = (0, 0.025, 0, 0, None)`, `DH_ROWS[9] = (0, 0, 0.14175, 0, None)`; `diem_so_6(tam=(0.0, -0.39), w=0.12, h=0.12, z=0.0)`; home `J5 = (0,−0.4,0.1905)`, `tool0 = (0,−0.54175,0.1905)`.

- [x] **Step 1: Sửa test home trong `canhtay/kiem_tra_v2.py` cho fail trước**

Trong `test_fk_tai_home`, đổi `mong_doi`:

```python
    mong_doi = [(0, 0, 0.2), (0, 0, 0.2155), (0, -0.2, 0.2155),
                (0, -0.4, 0.2155), (0, -0.4, 0.1905), (0, -0.54175, 0.1905)]
```

- [x] **Step 2: Chạy để chắc chắn fail**

Run: `cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
Expected: FAIL ở `test_fk_tai_home` (giá trị hiện tại là `0.2175` / `-0.6`).

- [x] **Step 3: Sửa `DH_ROWS` trong `canhtay/dong_hoc_v2.py`**

```python
    (0,    0.025, 0,    0,   None),  # hang 8  - co dinh: khop 5 THAP hon khop 4 25 mm (x7 = -Z)
    (PI2,  0,    0,    0,    4),     # hang 9  - KHOP 5
    (0,    0,    0.14175, 0, None),  # hang 10 - KHOP 6 + gripper: tool0 = tam ma kep
```

Và sửa docstring (bảng + dòng "Tai q = 0"):

```
 8 |   0    |+0.025|  0  |  0    | co dinh - khop 5 THAP hon khop 4 25 mm (x7 = -Z; servo 5 nam ngay duoi servo 4)
10 |   0    |  0   |0.14175| 0   | KHOP 6 + gripper: tool0 = TAM MA KEP (bo but)

Tai q = 0:  J1 (0,0,0.2)  J2 (0,0,0.2155)  J3 (0,-0.2,0.2155)  J4 (0,-0.4,0.2155)  J5 (0,-0.4,0.1905)
            tool0 = tam ma kep (0,-0.54175,0.1905), truc z dung cu = (0,-1,0)  -> tay nam ngang doc theo -Y.
Khop 1-2 sat nhau (servo 2 nam ngang trong cup) -> d2 nho; servo 5 treo NGAY DUOI servo 4 -> a7 = +0.025.
```

- [x] **Step 4: Chạy lại — home phải đạt**

Run: `cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py`
Expected: `test_fk_tai_home` PASS. Các test khác trong file này vẫn PASS (chúng không chốt cứng `0.2175`).

- [x] **Step 5: Sửa test quỹ đạo số 6 cho fail trước (gói ROS)**

Copy DH mới sang gói ROS rồi chạy test quỹ đạo:

```bash
cd /home/ncd/learnspaces/robot
cp canhtay/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py
diff canhtay/dong_hoc_v2.py ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py   # phai rong
```

Sửa `mong_doi` trong `ros2_ws/src/canhtay_arm/test/test_dong_hoc_v2.py::test_fk_tai_home` giống Step 1.

- [x] **Step 6: Chạy test động học — `test_kich_ban_so_6_trong_gioi_han` phải fail**

Run:
```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test/test_dong_hoc_v2.py -v
```
Expected: `test_fk_tai_home` PASS, `test_kich_ban_so_6_trong_gioi_han` FAIL với `RuntimeError: Khong giai duoc dong hoc nguoc tai diem 19: [-0.06 -0.47 0.]`.

- [x] **Step 7: Dời hình số 6 vào vùng với tới mới**

Trong `ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao_so_6.py`:

```python
"""
Quy dao ve so 6 kieu LED 7 doan (net lien: TR -> TL -> ML -> BL -> BR -> MR -> ML)
tren mat phang z = 0, dat trong tam voi cua canh tay v2 (tay nam ngang doc -Y).
DH v4 (J5 thap hon J4 25 mm, tool0 = tam ma kep cach J5 141.75): trong gioi han khop,
vung voi toi tren mat ban con vanh r = 0.315..0.465 -> hinh 6 0.12 x 0.12, tam (0, -0.39).
"""


def diem_so_6(tam=(0.0, -0.39), w=0.12, h=0.12, z=0.0):
```

- [x] **Step 8: Chạy lại test động học — tất cả phải đạt**

Run:
```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test/test_dong_hoc_v2.py -v
```
Expected: 4 test PASS (`test_urdf_trung_bang_dh` sẽ **FAIL** vì URDF chưa sửa — đó là mong đợi; ghi lại và để Task 2 xử lý. Nếu muốn xanh hoàn toàn trước khi commit thì chạy `-k "not urdf"`).

- [x] **Step 9: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add canhtay/dong_hoc_v2.py canhtay/kiem_tra_v2.py \
        ros2_ws/src/canhtay_arm/canhtay_arm/dong_hoc_v2.py \
        ros2_ws/src/canhtay_arm/canhtay_arm/quy_dao_so_6.py \
        ros2_ws/src/canhtay_arm/test/test_dong_hoc_v2.py
git commit -m "DH v4: a7 = +0.025 (khop 5 duoi khop 4), d10 = 0.14175 (tool0 = tam ma kep), so 6 tam (0,-0.39)"
```

---

## Task 2: URDF — hạ/kéo servo 5, tấm treo, bỏ bút, tool0 = tâm má kẹp

**Files:**
- Modify: `ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro` (hằng số gripper + bỏ hằng bút)
- Modify: `ros2_ws/src/canhtay_arm/urdf/canhtay.urdf.xacro` (`a7`, `d10`, `link_6`, `tool0`)
- Test: `ros2_ws/src/canhtay_arm/test/test_khung.py`

**Interfaces:**
- Consumes: `a7 = 0.025`, `d10 = 0.14175` (Task 1).
- Produces: property `x_treo_5 = 0.023`, `treo_cao = 0.052`, `kim_tai = 0.027`, `kim_lui = 0.080`, `ma_dx = ${kim_lui - p1x}`, `d10`; visual `('link_6','treo_5')`; **không còn** visual `tam_ngang_5`, `cup_5_nap`, `but`, `ngoi_but`.

- [x] **Step 1: Viết test mới cho fail trước**

Trong `ros2_ws/src/canhtay_arm/test/test_khung.py`:

(a) Cập nhật `TAM_MONG_DOI` theo bảng ở mục Context — **trừ 2 dòng đánh dấu (Task 3)**: xoá `tam_ngang_5`, `cup_5_nap`, `ngoi_but`; thêm `('link_6','treo_5'): (-0.010, -0.423, 0.2045)`; đổi 12 dòng `ct_servo_5` / `link_9` / `tool0` / `ct_servo_6` / `finger_link` / `thanh_link_1` / `ngon_link_*`.

(b) Thay `test_joint_6_tren_truc_servo_6_va_ngoi_but_tai_tool0` bằng:

```python
def test_joint_6_tren_truc_servo_6_va_tool0_tai_tam_ma_kep():
    root = _urdf_root()
    j6 = root.find("joint[@name='joint_6']")
    assert np.allclose([float(v) for v in j6.find('origin').get('xyz').split()], [0.009, 0.013, -0.080])
    assert j6.find('axis').get('xyz').split() == ['-1', '0', '0']
    pose = _pose_link(root, np.zeros(5))
    tam = _tam_visual(root, np.zeros(5))
    # ban le kim (goc finger_link = B1) nam tren truc servo 6 (tam boss) - cung x, y the gioi
    assert np.allclose(pose['finger_link'][:2, 3], tam[('ct_servo_6', 'boss')][0][:2], atol=1e-6)
    # tool0 = TRUNG DIEM 2 ma kep khi q6 = 0
    a, b = tam[('ngon_link_1', 'ma_kep')][0], tam[('ngon_link_2', 'ma_kep')][0]
    assert np.allclose((a + b) / 2, pose['tool0'][:3, 3], atol=1e-9)
    # khong con but trong mo hinh
    ten_visual = [v.get('name') for l in root.findall('link') for v in l.findall('visual')]
    assert 'but' not in ten_visual and 'ngoi_but' not in ten_visual
    # tai gap: mat +Y (x_G = -27) ap mat horn 5 tai Y = -0.43475, phu tron horn (Z 0.1805..0.2005)
    lo, hi = tam[('tool0', 'tai_kim')][1], tam[('tool0', 'tai_kim')][2]
    assert abs(hi[1] + 0.43475) < 1e-6 and lo[2] < 0.1805 and hi[2] > 0.2005
    assert abs(tam[('link_9', 'horn_5')][1][1] - (-0.43475)) < 1e-6
```

(c) Thay 2 dòng chốt cứng trong `test_gripper_hinh_binh_hanh_ma_kep_song_song`:

```python
        assert abs(a[0] + b[0]) < 1e-9 and abs(a[1] - b[1]) < 1e-9 and abs(a[2] - 0.1905) < 1e-9
...
    assert abs(dong[1][0] - 0.00401) < 1e-4                                   # dong: 2 ma kep cach nhau 8 mm
    # mo 57 do: P1' = B1 + 30(cos82, sin82) = (4.175, 42.708) G; ma kep tam = P1' + (52.811, -17.923) = (56.986, 24.785)
    # -> the gioi X = 0.024785, Y = -0.46175 - 0.056986 = -0.518736
    assert abs(mo[0][0] - 0.024785) < 1e-5 and abs(mo[0][1] + 0.518736) < 1e-5
```

(d) Thay phần servo 5 trong `test_servo_2_va_5_nam_ngang_trong_cup` (đổi tên hàm thành `test_servo_2_trong_cup_va_servo_5_treo_duoi_servo_4`):

```python
    # servo 5: than dai doc X, rong 20 theo Z, truc ra doc -Y; NAM NGAY DUOI servo 4
    lo5, hi5 = tam[('ct_servo_5', 'than')][1], tam[('ct_servo_5', 'than')][2]
    lo4, hi4 = tam[('ct_servo_4', 'than')][1], tam[('ct_servo_4', 'than')][2]
    assert abs((hi5 - lo5)[0] - 0.040) < 1e-6 and abs((hi5 - lo5)[2] - 0.020) < 1e-6
    assert hi5[2] <= lo4[2] + 1e-9                                  # dinh servo 5 khong cao hon day servo 4
    assert abs(hi5[2] - 0.2005) < 1e-9                              # dinh servo 5 ngang mep duoi canh U (0.2155 - 0.015)
    assert min(hi5[1], hi4[1]) - max(lo5[1], lo4[1]) > 0.015        # chong nhau theo Y >= 15 mm -> "ngay duoi"
    # tai servo 5 ap mat truoc tam treo; mat truoc tam treo tai Y = -0.424
    assert abs(tam[('link_6', 'treo_5')][1][1] - (-0.424)) < 1e-9
```

- [x] **Step 2: Chạy để chắc chắn fail**

Run:
```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test/test_khung.py -v
```
Expected: FAIL ở `test_vi_tri_khoi_tai_home` (thiếu visual `treo_5`), `test_joint_6_…`, `test_gripper_…`, `test_servo_2_…`.

- [x] **Step 3: Sửa hằng số trong `canhtay_khung.xacro`**

```xml
  <!-- Gripper (frame G: goc = giua 2 banh rang, x_G = huong ra ma kep = z_tool, y_G = y_tool, z_G = -x_tool = len).
       Goc G = tool0 + (kim_cao, 0, -kim_lui). Diem G (xg, yg, zg) -> tool0 (kim_cao - zg, yg, -kim_lui + xg).
       BO BUT: tool0 = TAM MA KEP -> kim_lui = 0.080 va ma_dx = kim_lui - p1x. -->
  <xacro:property name="kim_tai"  value="0.027"/>   <!-- tai gap de kim lui 27 mm sau goc G (ap mat horn 5) -->
  <xacro:property name="kim_lui"  value="0.080"/>   <!-- tam 2 banh rang -> tool0 (tam ma kep) -->
  <xacro:property name="kim_cao"  value="0.009"/>   <!-- truc kep cao 9 mm tren mat de kim -->
...
  <xacro:property name="ma_dx" value="${kim_lui - p1x}"/>          <!-- 0.0528108: tam ma kep tu P1 -->
```

Xoá 3 property `but_r`, `but_dai`, `ngoi_dai` và `<material name="but_xanh">`.

- [x] **Step 4: Sửa `canhtay.urdf.xacro` — a7, d10, link_6, tool0**

```xml
  <xacro:property name="a7" value="0.025"/>      <!-- hang 8: khop 5 THAP hon khop 4 25 mm (x7 = -Z) -->
  <xacro:property name="d10" value="${z_horn_5 + horn_h + kim_tai + kim_lui}"/>   <!-- 0.14175: tool0 = tam ma kep -->
```

`link_6` — thay `x_nap_5` / `x_tn5_0` bằng:

```xml
  <xacro:property name="x_treo_5" value="${u6_dai + 1.5*tam_day}"/>                  <!-- 0.023: tam tam treo servo 5 -->
  <xacro:property name="treo_cao" value="${tam_rong/2 + a7 + sv_rong/2 + tam_day}"/> <!-- 0.052: cao tam treo -->
```

và thay 2 khối `tam_ngang_5` + `cup_5_nap` bằng:

```xml
    <!-- tam treo servo 5: tam 2 mm bat vao mat truoc day u_6a, than servo 5 lo qua cua so -->
    <xacro:hop ten="treo_5" x="${tam_day}" y="${treo_cao}" z="${cup_dai}"
               xyz="${-x_treo_5} ${tam_rong/2 - treo_cao/2} ${-sv_lech}"/>
    <xacro:oc ten="oc_tai_5a" xyz="${-x_treo_5 - tam_day/2 - tai_day - oc_h/2} ${-a7} -0.034" rpy="0 ${-PI2} 0"/>
    <xacro:oc ten="oc_tai_5b" xyz="${-x_treo_5 - tam_day/2 - tai_day - oc_h/2} ${-a7}  0.014" rpy="0 ${-PI2} 0"/>
    <xacro:oc ten="oc_treo_1" xyz="${-x_treo_5 - tam_day/2 - oc_h/2} ${ 0.008} ${ 0.008}" rpy="0 ${-PI2} 0"/>
    <xacro:oc ten="oc_treo_2" xyz="${-x_treo_5 - tam_day/2 - oc_h/2} ${ 0.008} ${-0.008}" rpy="0 ${-PI2} 0"/>
    <xacro:oc ten="oc_treo_3" xyz="${-x_treo_5 - tam_day/2 - oc_h/2} ${-0.008} ${ 0.008}" rpy="0 ${-PI2} 0"/>
    <xacro:oc ten="oc_treo_4" xyz="${-x_treo_5 - tam_day/2 - oc_h/2} ${-0.008} ${-0.008}" rpy="0 ${-PI2} 0"/>
    <xacro:qt_hop m="0.05" x="0.045" y="0.052" z="0.056" xyz="-0.012 -0.011 -0.010"/>
```

(Kiểm: `xyz` của `treo_5` = `(-0.023, 0.015 - 0.026, -0.010) = (-0.023, -0.011, -0.010)` ⇒ thế giới `(-0.010, -0.423, 0.2045)` ✓.)

Comment servo 5 sửa lại và giữ nguyên dòng `<xacro:servo …>` (công thức không đổi, giá trị tự đổi theo `a7`/`x_mat_servo_5`):

```xml
  <!-- servo 5 NAM NGANG, TREO NGAY DUOI servo 4: rpy (0,-pi/2,0) -> truc ra = -Y, chieu dai = X (than X -30..10),
       rong 20 theo Z (180.5..200.5 - dinh than ngang mep duoi canh U rong). Mat truc tai x = -0.03125 (= 50% cua 0.0625 cu). -->
  <xacro:servo ten="servo_5" cha="link_6" xyz="${-x_mat_servo_5} ${-a7} 0" rpy="0 ${-PI2} 0"/>
```

Hàng 10 dùng `d10`:

```xml
  <xacro:hang_dh name="fix_10" type="fixed" parent="link_9" child="tool0" alpha="0" a="0" d="${d10}" theta="0"/>
```

`link tool0`: xoá 2 dòng `<xacro:tru ten="but" …>` và `<xacro:tru ten="ngoi_but" …>`; giữ nguyên phần còn lại.

- [x] **Step 5: Sửa `x_mat_servo_5` trong `canhtay_khung.xacro`**

```xml
  <xacro:property name="x_mat_servo_5" value="${u6_dai + 2*tam_day + tai_z + tai_day/2}"/>  <!-- 0.03125 -->
```

- [x] **Step 6: Chạy lại test khung + động học**

Run:
```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -v
```
Expected: **toàn bộ PASS** — `test_dong_hoc_v2.py` 4/4 (kể cả `test_urdf_trung_bang_dh` vốn đỏ sau Task 1) và `test_khung.py` đầy đủ (2 dòng H-bracket trong `TAM_MONG_DOI` vẫn để giá trị cũ nên chưa fail).

- [x] **Step 7: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add ros2_ws/src/canhtay_arm/urdf ros2_ws/src/canhtay_arm/test/test_khung.py
git commit -m "URDF v4: servo 5 treo ngay duoi servo 4 (a7 = +0.025, x_mat = 31.25, tam treo), bo but, tool0 = tam ma kep"
```

---

## Task 3: URDF — 2 chữ U của H-bracket bằng nhau

**Files:**
- Modify: `ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro` (macro `khung_h`, property `u_nap_x`, `coi_cao`)
- Test: `ros2_ws/src/canhtay_arm/test/test_khung.py`

**Interfaces:**
- Consumes: `tam_rong = 0.030`, `lung_x = -0.02125`, `nap_x = 0.0165`.
- Produces: `u_nap_x = ${-lung_x}` (0.02125), `coi_cao = ${u_nap_x - nap_x}` (0.00475); visual mới `('ct_khung_N','coi_1'/'coi_2')`; `ct_u_Nb_nap` dài `${dai/2 - tam_day}` bản `${tam_rong}`, có đầu bo tròn.

- [x] **Step 1: Viết test cho fail trước**

Thêm vào `test_khung.py`:

```python
def test_hai_chu_u_bang_nhau():
    """U rong va U cup cua H-bracket: cung ban 30, cung chieu dai, cung dau bo tron, cup doi xung."""
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    for so in (4, 5):
        rong, nap, lung = (tam[(f'ct_u_{so}a_canh_1', 'tam')], tam[(f'ct_u_{so}b_nap', 'tam')],
                           tam[(f'ct_u_{so}b_lung', 'tam')])
        for u in (nap, lung):
            assert np.allclose(u[2] - u[1], rong[2] - rong[1], atol=1e-9)     # cung ban 30 + cung dai
        # cup doi xung quanh truc link: |z nap| == |z lung| == 0.02125
        assert abs(nap[0][0] - 0.02125) < 1e-9 and abs(lung[0][0] + 0.02125) < 1e-9
        # 2 U deu co dau bo tron + oc o dau xa
        for ten in (f'ct_u_{so}b_nap', f'ct_u_{so}b_lung'):
            v = {x.get('name') for x in root.find(f"link[@name='{ten}']").findall('visual')}
            assert {'tam', 'dau_2', 'oc_2'} <= v, (ten, v)
        # canh U rong van om NGOAI nap cup (23.75 > 22.25)
        assert tam[(f'ct_u_{so}a_canh_1', 'tam')][1][0] > nap[2][0] + 1e-9
        # 2 coi dem duoi nap
        assert {(f'ct_khung_{so}', 'coi_1'), (f'ct_khung_{so}', 'coi_2')} <= set(tam)
```

Đồng thời cập nhật 2 dòng H-bracket trong `TAM_MONG_DOI`:

```python
    ('ct_khung_4', 'u_b_day'):   (0.0, -0.101, 0.2155),
    ('ct_u_4b_nap', 'tam'):      (0.02125, -0.151, 0.2155),
```

(`test_canh_co_dau_bo_tron_va_oc` không phải sửa: `ct_u_4a_canh_1` vẫn `{'tam','dau_1','oc_1'}`.)

- [x] **Step 2: Chạy để chắc chắn fail**

Run: `… -m pytest src/canhtay_arm/test/test_khung.py -k "hai_chu_u or vi_tri_khoi" -v`
Expected: FAIL (`ct_u_4b_nap` hiện bản 0.024, dài 0.116, không có `dau_2`).

- [x] **Step 3: Thêm property và sửa macro `khung_h` trong `canhtay_khung.xacro`**

```xml
  <xacro:property name="u_nap_x" value="${-lung_x}"/>            <!-- 0.02125: nap U cup DOI XUNG voi lung -->
  <xacro:property name="coi_cao" value="${u_nap_x - nap_x}"/>    <!-- 0.00475: coi dem giua tai servo con va nap -->
```

Trong macro `khung_h`, đổi 2 dòng nắp/lưng thành (cùng `dai`, cùng `rong`, cùng `bo_cuoi` như cánh U rộng):

```xml
    <xacro:canh ten="u_${so}b_nap"  cha="${cha}" xyz="${-dai/2 - tam_day} 0 ${u_nap_x}" rpy="0 0 ${pi}"     dai="${dai/2 - tam_day}" bo_dau="0"/>
    <xacro:canh ten="u_${so}b_lung" cha="${cha}" xyz="${-dai/2 - tam_day} 0 ${lung_x}"  rpy="${pi} 0 ${pi}" dai="${dai/2 - tam_day}" bo_dau="0"/>
```

Trong `link ct_khung_${so}`: đáy U cúp thành bản 30 đối xứng + ốc tai lên cao + 2 cối:

```xml
      <xacro:hop ten="u_b_day" x="${tam_day}" y="${tam_rong}" z="${u_nap_x - lung_x + tam_day}" xyz="${-dai/2 - tam_day/2} 0 0"/>
...
      <!-- oc bat tai servo con len nap (tai tai x = -dai+0.034 va -dai-0.014); coi dem 4.75 giua MAT TREN TAI
           (z = nap_x - tam_day/2 = 0.0155) va MAT DUOI NAP (z = u_nap_x - tam_day/2 = 0.02025) -> tam z = 0.017875 -->
      <xacro:tru_nhin ten="coi_1" r="0.003" h="${coi_cao}" xyz="${-dai + 0.034} 0 ${(nap_x + u_nap_x - tam_day)/2}" mau="bac"/>
      <xacro:tru_nhin ten="coi_2" r="0.003" h="${coi_cao}" xyz="${-dai - 0.014} 0 ${(nap_x + u_nap_x - tam_day)/2}" mau="bac"/>
      <xacro:oc ten="oc_tai_1" xyz="${-dai + 0.034} 0 ${u_nap_x + tam_day/2 + oc_h/2}"/>
      <xacro:oc ten="oc_tai_2" xyz="${-dai - 0.014} 0 ${u_nap_x + tam_day/2 + oc_h/2}"/>
```

Cập nhật comment đầu macro: "2 chữ U bản 30 cùng dài, U rộng ±24.75 ôm horn/bạc đạn, U cúp ±21.25 ôm servo con (nắp kê 4.75 trên tai bằng 2 cối)".

- [x] **Step 4: Chạy lại toàn bộ test khung**

Run:
```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && \
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash && \
../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -v
```
Expected: **toàn bộ PASS** (kể cả `check_urdf`, `gz sdf`, `test_khong_co_khoi_nao_duoi_mat_ban`, `test_h_bracket_hai_u_bat_day_vao_nhau`).

- [x] **Step 5: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro ros2_ws/src/canhtay_arm/test/test_khung.py
git commit -m "URDF v4: 2 chu U cua H-bracket cung ban 30, cung dai, cup doi xung +-21.25 + 2 coi dem"
```

---

## Task 4: CAD — thông số + chi tiết (tấm treo, cối, U cúp mới, bỏ bút)

**Files:**
- Modify: `cad/khung_robot/thong_so.py`
- Modify: `cad/khung_robot/chi_tiet.py`
- Test: `cad/khung_robot/kiem_tra_cad.py`

**Interfaces:**
- Consumes: hằng số hình học chung (`SV_*`, `TAM_*`, `TAI_*`, `U6_DAI`, `HORN_H`).
- Produces: `ts.A7 = 25`, `ts.X_MAT_SERVO_5 = 31.25`, `ts.Z_HORN_5 = 31.25`, `ts.X_TREO_5 = 23`, `ts.TREO_CAO = 52`, `ts.U_NAP_X = 21.25`, `ts.COI_CAO = 4.75`, `ts.KIM_TAI = 27`, `ts.KIM_LUI = 80`, `ts.MA_DX = KIM_LUI − P1X`, `ts.D10 = 141.75`; hàm `ct.treo_5()`, `ct.coi()`; `ct.u_cup(dai)` bản 30 đối xứng; `ct.u_6a()` có 4 lỗ; **xoá** `ct.but()`, `ct.cup_5()`.

- [x] **Step 1: Viết test cho fail trước**

Trong `cad/khung_robot/kiem_tra_cad.py`:

(a) `test_thong_so_trung_xacro` — đổi 2 dòng:

```python
    assert gan(ts.D2, 15.5) and gan(ts.A7, 25)
    assert gan(ts.NUA_KHE_RONG, 24.75) and gan(ts.NAP_X, 16.5) and gan(ts.LUNG_X, -21.25) and gan(ts.U_NAP_X, 21.25)
    assert gan(ts.X_MAT_SERVO_5, 31.25) and gan(ts.X_TREO_5, 23) and gan(ts.TREO_CAO, 52)
    assert gan(ts.KIM_LUI, 80) and gan(ts.D10, 141.75) and gan(ts.MA_DX, 52.8108, 1e-3)
```

(b) Thay `test_cup_2_va_cup_5` bằng `test_cup_2_va_treo_5`:

```python
def test_cup_2_va_treo_5():
    c2 = ct.cup_2()
    bb = c2.BoundBox
    assert gan(bb.XMin, -22.25) and gan(bb.XMax, 17.5) and gan(bb.YMin, -18) and gan(bb.YMax, 38) and gan(bb.ZMin, 3.5) and gan(bb.ZMax, 29.5)
    assert not c2.isInside(App.Vector(16.5, 10, 15.5), 1e-6, True)      # cua so nap (than servo lo qua)
    assert so_lo(c2, ts.LO_R) >= 2
    t5 = ct.treo_5()
    assert t5.isValid() and len(t5.Solids) == 1
    bb = t5.BoundBox
    assert gan(bb.XMin, -24) and gan(bb.XMax, -22) and gan(bb.YMin, -37) and gan(bb.YMax, 15) and gan(bb.ZMin, -38) and gan(bb.ZMax, 18)
    assert not t5.isInside(App.Vector(-23, -25, -10), 1e-6, True)       # cua so cho than servo 5
    assert t5.isInside(App.Vector(-23, 0, 0), 1e-6, True)               # phan tren van dac
    assert so_lo(t5, ts.LO_R) >= 2 + 4                                  # 2 lo tai servo + 4 lo bat day u_6a
    c = ct.coi()
    assert gan(c.BoundBox.ZLength, ts.COI_CAO) and so_lo(c, ts.LO_R) >= 1
```

(c) `test_bac_dan_va_u_rong` — đổi phần `u_cup` cho khớp hình mới:

```python
    c = ct.u_cup(200)
    assert c.isValid() and len(c.Solids) == 1
    bb = c.BoundBox
    assert gan(bb.XMax, -100) and gan(bb.XMin, -215) and gan(bb.ZMax, 22.25) and gan(bb.ZMin, -22.25) and gan(bb.YMax, 15)
    assert so_lo(c, ts.LO_R) >= 2 + 4                       # 2 lo tai servo tren nap + 4 lo day
    # cua so nap: khong co vat lieu tai (x=-190, y=0, z=21.25), co vat lieu o ria (y=13)
    assert not c.isInside(App.Vector(-190, 0, 21.25), 1e-6, True)
    assert c.isInside(App.Vector(-190, 13, 21.25), 1e-6, True)
    assert c.isInside(App.Vector(-150, 0, 21.25), 1e-6, True)
    u6 = ct.u_6a()
    assert gan(u6.BoundBox.XMin, -22) and gan(u6.BoundBox.XMax, 15)
    # 4 lo bat tam treo tren day u_6a (x -22..-20): co vat lieu tai (y=0,z=0), khong co tai (y=8,z=8)
    assert u6.isInside(App.Vector(-21, 0, 0), 1e-6, True)
    assert not u6.isInside(App.Vector(-21, 8, 8), 1e-6, True)
```

(d) `test_but_de_kim_tru_do_chot` — bỏ 2 dòng về `ct.but()`, đổi tên hàm thành `test_de_kim_tru_do_chot`.

- [x] **Step 2: Chạy để chắc chắn fail**

Run: `cd /home/ncd/learnspaces/robot && freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA"`
Expected: FAIL ở `test_thong_so_trung_xacro`, `test_cup_2_va_treo_5` (thiếu `ts.U_NAP_X`, `ct.treo_5`, `ct.coi`), `test_bac_dan_va_u_rong`.

- [x] **Step 3: Sửa `cad/khung_robot/thong_so.py`**

```python
# Khoang cach DH v4
D2 = HORN_H + TAM_DAY + SV_RONG / 2            # 15.5: horn 1 + tam ngang + nua than servo 2 nam ngang
A7 = (TAM_RONG + SV_RONG) / 2                  # 25: khop 5 THAP hon khop 4 (a7 doc x7 = -Z);
                                               #     mat tren than servo 5 ngang mep duoi canh U rong
# Cup bracket & U rong
NUA_KHE_RONG = SV_CAO / 2 + HORN_H + TAM_DAY / 2          # 24.75: canh U rong ap ngoai horn
NAP_X = SV_CAO / 2 - TAI_Z + TAI_DAY / 2 + TAM_DAY / 2    # 16.5: nap cup_2 nam tren tai servo 2
LUNG_X = -SV_CAO / 2 - TAM_DAY / 2                        # -21.25: lung cup ap mat sau servo
U_NAP_X = -LUNG_X                                         # 21.25: nap U cup DOI XUNG voi lung (2 chu U bang nhau)
COI_CAO = U_NAP_X - NAP_X                                 # 4.75: coi dem giua tai servo con va nap U cup
CUP_RONG, CUP_DAI = 24.0, SV_DAI + 2 * TAI_DAI            # 24 (chi con cup_2), 56
BAC_DAN_H = 3.0
U6_DAI = 20.0
X_MAT_SERVO_5 = U6_DAI + 2 * TAM_DAY + TAI_Z + TAI_DAY / 2    # 31.25 (= 50% cua 62.5 cu): tai servo 5 ap mat truoc tam treo
Z_HORN_5 = X_MAT_SERVO_5
X_TREO_5 = U6_DAI + 1.5 * TAM_DAY                             # 23: tam tam treo servo 5 (x -24..-22)
TREO_CAO = TAM_RONG / 2 + A7 + SV_RONG / 2 + TAM_DAY          # 52: cao tam treo (y -37..15)
# Gripper (frame G: goc giua 2 banh rang, x = huong ra ma kep, z = len). BO BUT -> tool0 = TAM MA KEP.
KIM_TAI = 27.0                                 # tai gap de kim lui 27 mm sau goc G (ap mat horn 5)
KIM_LUI, KIM_CAO, KIM_CACH, BANH_RANG_H = 80.0, 9.0, 13.0, 4.0
TAY_DAI, TAY_GOC = 30.0, math.radians(25.0)
THEO_DX, THEO_DY = -6.0, 15.0
NGON_DAI, NGON_GOC = 58.0, math.radians(18.0)
P1X, P1Y = TAY_DAI * math.cos(TAY_GOC), TAY_DAI * math.sin(TAY_GOC)      # 27.189, 12.679
MA_DX = KIM_LUI - P1X                          # 52.8108: tam ma kep tu P1 -> tool0 = trung diem 2 ma kep
MA_DY = NGON_DAI * math.sin(NGON_GOC)          # 17.923
MA_X, MA_Y, MA_Z = 12.0, 7.5, 14.0
D10 = Z_HORN_5 + HORN_H + KIM_TAI + KIM_LUI    # 141.75: hang 10 DH (khop 5 -> tam ma kep)
```

Xoá: `X_NAP_5`, `BUT_R`, `BUT_DAI`, `NGOI_DAI`.

- [x] **Step 4: Sửa `cad/khung_robot/chi_tiet.py`**

(a) `u_cup(dai)` — nắp dựng y hệt lưng (cùng `_canh_dat`), bản `TAM_RONG`, đáy đối xứng:

```python
def u_cup(dai):
    """U cup om servo con (frame link) - CUNG BAN/CUNG DAI/CUNG DAU BO TRON voi u_rong:
    nap tai z = U_NAP_X va lung tai z = LUNG_X, moi tam x -dai/2-2 -> -dai (dau bo tron r15 tai x = -dai),
    day x -dai/2-2..-dai/2 co 4 lo. Nap cat cua so SV_DAI x (SV_RONG+1) cho dinh than + horn servo con lo qua,
    2 lo bat tai servo (co coi dem COI_CAO ben duoi)."""
    x0 = -dai / 2 - ts.TAM_DAY
    l = dai / 2 - ts.TAM_DAY
    nap = _canh_dat(l, ts.TAM_RONG, False, True, ts.U_NAP_X, False)
    nap.translate(V(x0, 0, 0))
    nap = nap.cut(Part.makeBox(ts.SV_DAI, ts.SV_RONG + 1, ts.TAM_DAY + 0.2,
                               V(-dai - ts.SV_LECH, -(ts.SV_RONG + 1) / 2, ts.U_NAP_X - ts.TAM_DAY / 2 - 0.1)))
    nap = _cat_lo_z(nap, ts.LO_R, [(-dai + 34, 0), (-dai - 14, 0)], ts.U_NAP_X - 1, ts.U_NAP_X + 1)
    lung = _canh_dat(l, ts.TAM_RONG, False, True, ts.LUNG_X, True)
    lung.translate(V(x0, 0, 0))
    day = Part.makeBox(ts.TAM_DAY, ts.TAM_RONG, ts.U_NAP_X - ts.LUNG_X + ts.TAM_DAY,
                       V(x0, -ts.TAM_RONG / 2, ts.LUNG_X - ts.TAM_DAY / 2))
    day = _cat_lo_truc(day, ts.LO_R, [(x0 + 1, 8, 8), (x0 + 1, -8, 8), (x0 + 1, 8, -8), (x0 + 1, -8, -8)],
                       V(1, 0, 0), ts.TAM_DAY)
    return nap.fuse(lung).fuse(day).removeSplitter()
```

(b) `u_6a()` — thêm 4 lỗ bắt tấm treo vào đáy (ngay trước `return`):

```python
    day = _cat_lo_truc(day, ts.LO_R, [(-ts.U6_DAI - 1, 8, 8), (-ts.U6_DAI - 1, -8, 8),
                                      (-ts.U6_DAI - 1, 8, -8), (-ts.U6_DAI - 1, -8, -8)], V(1, 0, 0), ts.TAM_DAY)
```

(c) Thay `cup_5()` bằng:

```python
def treo_5():
    """Tam treo servo 5 (frame link_6): tam 2 mm x -24..-22, y -37..15, z -38..18, bat vao mat truoc day u_6a.
    Cua so SV_DAI x (SV_RONG+1) = 40 x 21 cho than servo 5 lo qua (servo treo NGAY DUOI servo 4);
    2 lo bat tai servo tai (y = -A7, z = -34 / 14), 4 lo bat vao day u_6a tai (y, z) = (+-8, +-8)."""
    x0 = -ts.X_TREO_5 - ts.TAM_DAY / 2
    s = Part.makeBox(ts.TAM_DAY, ts.TREO_CAO, ts.CUP_DAI,
                     V(x0, ts.TAM_RONG / 2 - ts.TREO_CAO, -ts.SV_LECH - ts.CUP_DAI / 2))
    s = s.cut(Part.makeBox(ts.TAM_DAY + 0.2, ts.SV_RONG + 1, ts.SV_DAI,
                           V(x0 - 0.1, -ts.A7 - (ts.SV_RONG + 1) / 2, -ts.SV_LECH - ts.SV_DAI / 2)))
    lo = [(x0 + 1, -ts.A7, -34), (x0 + 1, -ts.A7, 14),
          (x0 + 1, 8, 8), (x0 + 1, 8, -8), (x0 + 1, -8, 8), (x0 + 1, -8, -8)]
    return _cat_lo_truc(s, ts.LO_R, lo, V(1, 0, 0), ts.TAM_DAY).removeSplitter()


def coi():
    """Coi dem duoi nap U cup: tru r3 cao COI_CAO (z 0..4.75), lo r1.6."""
    return _tru_z(3.0, ts.COI_CAO).cut(_tru_z(ts.LO_R, ts.COI_CAO + 0.2, (0, 0, -0.1))).removeSplitter()
```

(d) Xoá hàm `but()`. Trong `de_kim()` đổi 3 số 27/26 sang `ts.KIM_TAI`:

```python
    tai = Part.makeBox(ts.TAM_DAY, 24, 36, V(-ts.KIM_TAI, -12, -15))
    tai = _cat_lo_truc(tai, ts.LO_R, [(-ts.KIM_TAI + 1, 8, ts.KIM_CAO), (-ts.KIM_TAI + 1, -8, ts.KIM_CAO),
                                      (-ts.KIM_TAI + 1, 0, ts.KIM_CAO + 8), (-ts.KIM_TAI + 1, 0, ts.KIM_CAO - 8)],
                       V(1, 0, 0), ts.TAM_DAY)
    chan = Part.makeBox(17, 20, ts.TAM_DAY, V(-ts.KIM_TAI, 3, -15))
```

(e) Sửa docstring đầu file: "Khung v4: U rộng / U cúp **cùng bản 30 cùng dài**, tấm treo servo 5, gripper hình bình hành (frame G, tool0 = tâm má kẹp)".

- [x] **Step 5: Chạy lại test CAD**

Run: `cd /home/ncd/learnspaces/robot && freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"`
Expected: `test_thong_so_trung_xacro`, `test_cup_2_va_treo_5`, `test_bac_dan_va_u_rong`, `test_de_kim_tru_do_chot` PASS. Các test lắp ráp/xuất còn fail (Task 5).

- [x] **Step 6: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add cad/khung_robot/thong_so.py cad/khung_robot/chi_tiet.py cad/khung_robot/kiem_tra_cad.py
git commit -m "CAD v4: thong so moi (a7 = 25, x_mat_servo_5 = 31.25, d10 = 141.75), treo_5 + coi, u_cup ban 30 doi xung, bo but"
```

---

## Task 5: CAD — lắp ráp + xuất

**Files:**
- Modify: `cad/khung_robot/lap_rap.py`
- Modify: `cad/khung_robot/xuat.py`
- Test: `cad/khung_robot/kiem_tra_cad.py`

**Interfaces:**
- Consumes: `ct.treo_5()`, `ct.coi()`, `ct.u_cup()` mới, `ts.D10`, `ts.KIM_LUI`, `ts.A7`, `ts.X_MAT_SERVO_5`, `ts.X_TREO_5`, `ts.U_NAP_X`, `ts.COI_CAO`.
- Produces: cây lắp ráp v4 (`ob['tool0']` tại (0, −541.75, 190.5)); `cac_chi_tiet()` có khoá `'treo_5'`, `'coi'`, không còn `'but'`, `'cup_5'`.

- [x] **Step 1: Viết test cho fail trước**

Trong `kiem_tra_cad.py`:

(a) `test_lap_rap_vi_tri_khop_tai_home` — đổi bảng toạ độ:

```python
    for ten, p in (('link_1', (0, 0, 200)), ('link_4', (0, 0, 215.5)), ('link_5', (0, -200, 215.5)), ('link_6', (0, -400, 215.5)),
                   ('link_8', (0, -400, 190.5)), ('link_9', (0, -400, 190.5)), ('tool0', (0, -541.75, 190.5)),
                   ('finger_link', (13, -461.75, 181.5)), ('finger_link_2', (-13, -461.75, 181.5)),
                   ('thanh_link_1', (28, -455.75, 181.5)), ('thanh_link_2', (-28, -455.75, 181.5)),
                   ('ngon_link_1', (25.679, -488.939, 181.5)), ('ngon_link_2', (-25.679, -488.939, 181.5))):
```

và bảng servo:

```python
    for ten, p in (('servo_1', (0, 0, 200)), ('servo_2', (20.25, 0, 215.5)), ('servo_3', (20.25, -200, 215.5)),
                   ('servo_4', (20.25, -400, 215.5)), ('servo_5', (0, -431.25, 190.5)), ('servo_6', (13, -461.75, 176.0))):
```

Thêm 2 assert mới cuối hàm:

```python
    # servo 5 nam NGAY DUOI servo 4: dinh than servo 5 (Z = 200.5) <= day than servo 4 (Z = 205.5), chong nhau theo Y
    s5 = ob['servo_5'].Shape.copy(); s5.Placement = ob['servo_5'].getGlobalPlacement()
    s4 = ob['servo_4'].Shape.copy(); s4.Placement = ob['servo_4'].getGlobalPlacement()
    assert s5.BoundBox.ZMax <= s4.BoundBox.ZMin + 1e-6, (s5.BoundBox.ZMax, s4.BoundBox.ZMin)
    assert min(s5.BoundBox.YMax, s4.BoundBox.YMax) - max(s5.BoundBox.YMin, s4.BoundBox.YMin) > 15
```

(b) `test_lap_rap_goc_khop_qua_spreadsheet` — đổi 2 giá trị chốt cứng:

```python
    assert gan_v(ob['tool0'].getGlobalPlacement().Base, (541.75, 0, 190.5), 1e-6)     # Rz(90): (0,-541.75) -> (541.75,0)
...
    assert gan_v(p, (541.75 - 80 + 4.175, 42.708, 181.5), 1e-3), p
```

(c) `test_xuat_step_va_stl` — đổi danh sách tên chi tiết:

```python
    for ten in ('servo', 'horn', 'bac_dan', 'u_rong_200', 'u_cup_200', 'cup_2', 'treo_5', 'coi', 'de_kim',
                'banh_rang_tay_1', 'thanh_theo_1', 'ngon_thanh_1'):
```

và kiểm bounding box `link_4` (U cúp giờ chỉ tới −215):

```python
    assert bb.XMin < -214 and bb.XMax > 14 and abs(bb.ZMax - 25.75) < 0.5
```

- [x] **Step 2: Chạy để chắc chắn fail**

Run: `cd /home/ncd/learnspaces/robot && freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"`
Expected: FAIL ở 3 test lắp ráp/xuất ở trên.

- [x] **Step 3: Sửa `_h_bracket` trong `lap_rap.py` (2 cối + ốc tai lên cao)**

```python
    # coi() dung tu z = 0 len COI_CAO -> dat tai MAT TREN TAI servo con (z = NAP_X - TAM_DAY/2 = 15.5),
    # dinh coi cham MAT DUOI NAP (z = U_NAP_X - TAM_DAY/2 = 20.25)
    z_coi = ts.NAP_X - ts.TAM_DAY / 2
    for i, x in enumerate((-166, -214), 1):
        chi_tiet_vao(doc, link, f'coi_{so}_{i}', ct.coi(), (x, 0, z_coi), mau='bac')
    chi_tiet_vao(doc, link, f'oc_tai_{so}_1', ct.oc(), (-166, 0, ts.U_NAP_X + 1), mau='bac')
    chi_tiet_vao(doc, link, f'oc_tai_{so}_2', ct.oc(), (-214, 0, ts.U_NAP_X + 1), mau='bac')
```

- [x] **Step 4: Sửa khối link_6 trong `dung_tai_lieu`**

```python
    # ---------- khop 4 -> link_6: horn 4 + bac dan + U rong ngan + tam treo + servo 5 treo NGAY DUOI servo 4 ----------
    _, l6 = khop_quay(doc, l5, 'khop_4_goc', 'link_6', (-200, 0, 0), (0, 0, 0), 'q4')
    ob['link_6'] = l6
    chi_tiet_vao(doc, l6, 'horn_4', ct.horn(), (0, 0, ts.SV_CAO / 2), mau='bac')
    _bac_dan_vao(doc, l6, ob, 4)
    chi_tiet_vao(doc, l6, 'u_6a', ct.u_6a())
    chi_tiet_vao(doc, l6, 'treo_5', ct.treo_5())
    for i, (y, z) in enumerate(((8, 8), (8, -8), (-8, 8), (-8, -8)), 1):
        chi_tiet_vao(doc, l6, f'oc_treo_{i}', ct.oc(), (-ts.X_TREO_5 - ts.TAM_DAY / 2, y, z), (0, -ts.PI2, 0), mau='bac')
    x_oc_tai = -ts.X_TREO_5 - ts.TAM_DAY / 2 - ts.TAI_DAY
    chi_tiet_vao(doc, l6, 'oc_tai_5a', ct.oc(), (x_oc_tai, -ts.A7, -34), (0, -PI2, 0), mau='bac')
    chi_tiet_vao(doc, l6, 'oc_tai_5b', ct.oc(), (x_oc_tai, -ts.A7, 14), (0, -PI2, 0), mau='bac')
    # servo 5: rpy (0,-pi/2,0) -> truc ra = -Y, chieu dai = X; treo duoi servo 4, tai ap mat truoc tam treo
    ob['servo_5'] = chi_tiet_vao(doc, l6, 'servo_5', ct.servo(), (-ts.X_MAT_SERVO_5, -ts.A7, 0), (0, -PI2, 0))
```

- [x] **Step 5: Sửa tool0 + `_gripper` (bỏ bút)**

```python
    t0 = container(doc, l9, 'tool0', ts.dat((0, 0, ts.D10)))
```

Trong `_gripper`: xoá dòng `chi_tiet_vao(doc, t0, 'but', ct.but(), mau='xanh')`, sửa docstring thành "tool0 (= tâm má kẹp): (frame G) đế kìm, servo 6 treo, trụ đỡ, ốc tai; …". Thay `-27` trong vòng ốc tai kìm bằng `-ts.KIM_TAI`.

- [x] **Step 6: Sửa `xuat.py`**

```python
        'u_rong_200': ct.u_rong(200), 'u_cup_200': ct.u_cup(200), 'u_6a': ct.u_6a(), 'coi': ct.coi(),
        'cup_2': ct.cup_2(), 'treo_5': ct.treo_5(),
...
        'ngon_thanh_1': ct.ngon_thanh(1), 'ngon_thanh_2': ct.ngon_thanh(-1),
```

(bỏ `'but': ct.but()` và `'cup_5': ct.cup_5()`.)

- [x] **Step 7: Chạy lại toàn bộ test CAD**

Run: `cd /home/ncd/learnspaces/robot && freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"`
Expected: in `TAT CA TEST DAT.`, mã thoát 0 (`echo $?` → 0).

- [x] **Step 8: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add cad/khung_robot/lap_rap.py cad/khung_robot/xuat.py cad/khung_robot/kiem_tra_cad.py
git commit -m "CAD v4: lap rap link_6 (tam treo + servo 5 duoi servo 4), coi dem H-bracket, tool0 tai D10, bo but"
```

---

## Task 6: Dựng lại `.FCStd`, cập nhật README, kiểm tra tổng

**Files:**
- Modify: `cad/khung_robot.FCStd` (dựng lại bằng script)
- Modify: `cad/README.md`, `ros2_ws/src/canhtay_arm/README.md`
- Test: toàn bộ (pytest ROS + kiểm tra CAD + xem RViz/Gazebo)

**Interfaces:**
- Consumes: mọi thay đổi của Task 1–5.
- Produces: `.FCStd` v4 + tài liệu khớp thực tế.

- [x] **Step 1: Dựng lại file FreeCAD và xuất STEP/STL**

```bash
cd /home/ncd/learnspaces/robot
KHUNG_MAIN=1 freecad.cmd cad/khung_robot/lap_rap.py 2>&1 | tail -3
KHUNG_MAIN=1 freecad.cmd cad/khung_robot/xuat.py 2>&1 | tail -5
```
Expected: `DA LUU …/cad/khung_robot.FCStd - so object: <N>`; thư mục `cad/xuat/step` có `treo_5.step`, `coi.step`, **không** có `but.step`/`cup_5.step`; `cad/xuat/stl` có 13 link.

- [x] **Step 2: Cập nhật `ros2_ws/src/canhtay_arm/README.md`**

Sửa bảng DH (hàng 8 → `+0.025` "khop 5 THAP hon khop 4 25 mm"; hàng 10 → `0.14175` "tool0 = tam ma kep, khong con but"), dòng toạ độ home → `J5 (0, -0.4, 0.1905)`, `tool0 (0, -0.54175, 0.1905)`, và mục mô tả khung: 2 chữ U cùng bản 30/cùng dài + cối đệm, servo 5 treo dưới servo 4 bằng tấm treo, bỏ bút.

- [x] **Step 3: Cập nhật `cad/README.md`**

Thay mục "## Khung v3 (theo robot thật)" bằng "## Khung v4", ghi lại: `A7 = 25`, `X_MAT_SERVO_5 = 31.25`, `D10 = 141.75`, `KIM_LUI = 80`, home mới (`link_8/9 (0,−400,190.5)`, `tool0 (0,−541.75,190.5)`), mô tả `treo_5`, `coi`, `u_cup` bản 30 đối xứng, và **bỏ bút** (mục "Xuất file": bỏ `but` + `cup_5`, thêm `treo_5` + `coi` ⇒ vẫn 24 chi tiết STEP, 13 link STL).

- [x] **Step 4: Chạy toàn bộ kiểm tra**

```bash
cd /home/ncd/learnspaces/robot && canhtay/venv/bin/python canhtay/kiem_tra_v2.py
freecad.cmd cad/khung_robot/kiem_tra_cad.py 2>&1 | grep -E "FAIL|TAT CA"
source /opt/ros/jazzy/setup.bash && cd ros2_ws && colcon build --symlink-install --packages-select canhtay_arm && \
source install/setup.bash && ../canhtay/venv/bin/python -m pytest src/canhtay_arm/test -v
```
Expected: kiểm tra động học thuần đạt; CAD in `TAT CA TEST DAT.`; pytest ROS **toàn bộ PASS**.

- [ ] **Step 5: Xem bằng mắt (RViz + Gazebo)** — *người dùng tự chạy (cần GUI)*

```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && source install/setup.bash
ros2 launch canhtay_arm display.launch.py      # kiem: servo 5 nam ngay duoi servo 4, 2 chu U bang nhau, khong con but
```
và (tuỳ chọn) `ros2 launch canhtay_arm gazebo.launch.py` rồi `ros2 run canhtay_arm draw_six --ros-args -p use_sim_time:=true` để xem quỹ đạo số 6 mới (tâm (0, −0.39)).
Mở CAD kiểm mắt: `freecad cad/khung_robot.FCStd` (bật hiển thị `base_link` bằng phím Space nếu không thấy gì).

- [x] **Step 6: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add cad/khung_robot.FCStd cad/README.md ros2_ws/src/canhtay_arm/README.md
git commit -m "Khung v4: dung lai FCStd, cap nhat README (DH moi, 2 chu U bang nhau, bo but)"
```

---

## Verification (tổng kết)

| Hạng mục | Lệnh | Kỳ vọng |
|---|---|---|
| Động học thuần | `canhtay/venv/bin/python canhtay/kiem_tra_v2.py` | mọi test đạt; home `tool0 = (0, −0.54175, 0.1905)` |
| URDF hợp lệ | `pytest src/canhtay_arm/test/test_khung.py::test_check_urdf_hop_le` | `Successfully Parsed XML` |
| URDF ⇄ DH | `pytest …::test_urdf_trung_bang_dh` | trùng tới 1e-9 trên 10 bộ góc ngẫu nhiên |
| Gazebo SDF | `pytest …::test_gz_sdf_chuyen_doi_duoc` | `<model name='canhtay'>` |
| Vị trí khối | `pytest …::test_vi_tri_khoi_tai_home` | trùng `TAM_MONG_DOI` v4 (atol 1e-3) |
| Servo 5 dưới servo 4 | `pytest …::test_servo_2_trong_cup_va_servo_5_treo_duoi_servo_4` | đỉnh servo 5 = 0.2005 ≤ đáy servo 4 = 0.2055; chồng Y > 15 mm |
| 2 chữ U bằng nhau | `pytest …::test_hai_chu_u_bang_nhau` | nắp/lưng cùng kích thước với cánh U rộng, đối xứng ±0.02125 |
| tool0 = tâm má kẹp | `pytest …::test_joint_6_tren_truc_servo_6_va_tool0_tai_tam_ma_kep` | trung điểm 2 má kẹp ≡ gốc tool0 (1e-9); không còn visual `but` |
| Quỹ đạo số 6 | `pytest …::test_kich_ban_so_6_trong_gioi_han` | sai số < 1e-4 m, mọi góc trong `GIOI_HAN` |
| CAD | `freecad.cmd cad/khung_robot/kiem_tra_cad.py` | `TAT CA TEST DAT.`, exit 0 |
| CAD dựng/xuất | `KHUNG_MAIN=1 freecad.cmd cad/khung_robot/lap_rap.py` / `xuat.py` | lưu `.FCStd`, xuất STEP/STL không lỗi |
| Mắt thường | `ros2 launch canhtay_arm display.launch.py`, `freecad cad/khung_robot.FCStd` | servo 5 ngay dưới servo 4 và chỉ nhô tới 31.25 mm; 2 chữ U mỗi đoạn nhìn như một cặp; không còn bút |

## Rủi ro đã lường & cách xử lý

1. **`test_urdf_trung_bang_dh` lệch do float** — `d10` trong URDF là biểu thức `z_horn_5 + horn_h + kim_tai + kim_lui`, trong `DH_ROWS` là literal `0.14175`; sai lệch ~1e-17 « `atol = 1e-9` ✓.
2. **Má kẹp chọc dưới mặt bàn khi vẽ** — tool0 giờ là tâm má kẹp, má kẹp cao 14 mm nên khi tool0 ở z = 0 mép dưới má kẹp xuống −7 mm. Test `test_khong_co_khoi_nao_duoi_mat_ban` chỉ kiểm tại home (q = 0) nên không fail. Nếu muốn tránh hẳn: đổi `diem_so_6(z=0.007)`; **không làm trong plan này** vì ngoài phạm vi yêu cầu.
3. **`removeSplitter()` lỗi khi cửa sổ tiếp tuyến với horn** — cửa sổ nắp U cúp và tấm treo đã lấy `SV_RONG + 1` (21 mm) thay vì 20 để chừa 0.5 mm quanh horn r10 / thân servo, tránh boolean tiếp tuyến.
4. **Va chạm servo 5 ↔ cánh U rộng link_6** — `A7 = (TAM_RONG + SV_RONG)/2 = 25` đặt mặt trên thân servo 5 **đúng ngang** mép dưới cánh U (Z = 200.5): chạm mặt, không giao thể tích. Nếu FreeCAD báo lỗi giao nhau khi kiểm, tăng `A7` lên 26 (thêm 1 mm hở) và cập nhật lại toàn bộ số Z trong 2 bộ test.
5. **Thứ tự task làm test đỏ tạm thời** — Task 1 để `test_urdf_trung_bang_dh` đỏ (URDF chưa sửa), Task 2 để nhóm test H-bracket đỏ. Cả hai đều xanh sau Task 3; nếu quy trình bắt buộc xanh trước mỗi commit thì dùng `-k` để loại trừ như đã ghi trong từng Step.
