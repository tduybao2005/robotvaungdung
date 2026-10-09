# Động học ngược canhtay_nhom7: viết "TDBAO" (Arial) lên mặt z = 0 — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> **Repo này:** user chỉ cho **1 subagent / plan** (memory `mot-subagent-cho-moi-plan`), chạy tuần tự Task 1→5; sau đó tự chạy lại test + kiểm Gazebo độc lập.
> Bước đầu tiên khi thực thi: chép file này sang `docs/superpowers/plans/2026-10-06-ik-nhom7-viet-tdbao.md`. (Plan trước, "trang vẽ 2D", đã được chép theo yêu cầu user vào `docs/superpowers/plans/2026-10-06-ve-2d-net-chu-z0.md`, chưa thực thi.)

**Goal:** Viết một file Python `dong_hoc_nguoc.py` cho `canhtay_nhom7`, trong file có bảng DH của nhom7. File làm 4 việc:
1. lấy viền chữ **"TDBAO" font Arial** (cao chữ hoa 30 mm) đặt trên mặt z = 0;
2. tính **động học ngược** cho từng điểm (điểm → góc khớp);
3. gửi cả quỹ đạo góc khớp vào `/arm_controller/joint_trajectory` của nhom7;
4. **thoát**. Tay tự đi viết; user xem nét chữ trên trang web 2D đang làm.

**Architecture:** Một file chạy độc lập, không nằm trong gói ROS. Bạn bè cũng viết node của họ kiểu này.
- **Bảng DH chuẩn** 6 hàng, suy từ URDF nhom7, cho FK (gốc frame 6 = điểm cuối) và Jacobi.
- **IK số**: `scipy.optimize.least_squares` cho khớp 1–4 (khớp 5 = 6 = 0), có giới hạn ±88°. Nghiệm được chọn gần tư thế tham chiếu `[0, 45, 45, 45]°`, xuất phát từ nghiệm của điểm trước để quỹ đạo trơn.
- **Viền chữ**: matplotlib `TextPath` + `iter_bezier` (lấy mẫu đúng trên đường cong font).
- **Gửi**: một bản tin `JointTrajectory` (đủ 6 tên khớp, `time_from_start` cho mọi điểm). Chờ có subscriber, publish, `wait_for_all_acked`, rồi thoát.

**Tech Stack:** Python 3.12 hệ thống, numpy, scipy (`least_squares`, `cKDTree` khi kiểm), matplotlib (`TextPath`, chỉ đọc font), rclpy / trajectory_msgs (ROS 2 Jazzy, cũng chạy được trên Humble), pytest. **Không** dùng roboticstoolbox.

**Spec:** Yêu cầu user 06/10/2026 trong phiên này, cùng 4 câu trả lời đã chốt dưới đây. Không có file spec riêng.

---

## Context

- `canhtay_nhom7` (ROS_DOMAIN_ID 2) đang làm **chuẩn** cho các nhóm bạn kiểm bảng DH. Bạn bè gửi góc khớp vào `/arm_controller/joint_trajectory` để viết chữ lên mặt z = 0. User đang làm (plan riêng) trang web 2D để xem nét `/tcp_pose` vạch ra. Giờ user muốn tự viết một file IK có bảng DH của nhom7, cho tay viết "TDBAO".
- Hình học nhom7 lấy từ `canhtay_nhom7/ros2/canhtay_nhom7/urdf/canhtay.urdf.xacro`:
  - mọi `rpy` = 0; joint_1 thẳng đứng ở z = 77.2 mm; joint_2, 3, 4 song song (trục y);
  - joint_5, joint_6 luôn gửi 0 (quy ước, `TOPIC_DIEU_KHIEN.md`); giới hạn ±90°;
  - điểm cuối ở q = 0 là (33.242, 18.429, 428.230) mm.
- Đã đo trong phiên này (bằng code nguyên mẫu, không ghi file):
  - **Bảng DH** dưới đây khớp URDF gốc tới **0.017 mm** trên 3000 tư thế ngẫu nhiên. Bản suy ra không làm tròn trục thì có d₂ = 8662 mm, vì trục joint_2 lệch 0.002° (nhiễu CAD).
  - **Bút thẳng đứng tuyệt đối** thì chỉ chạm z = 0 trong dải bán kính 100–136 mm, và chỉ nhấc lên được 14 mm, không đủ chỗ. Vì vậy **hướng bút để tự do**. IK chọn nghiệm gần `Q_THAM_CHIEU`, nên bút nghiêng 3–49°. Với hướng tự do, z = 0 với tới bán kính khoảng 84–330 mm, z = 15 với tới khoảng 100–335 mm.
  - **Chữ** "TDBAO" Arial cao chữ hoa 30 mm: 10 vòng (T1 D2 B3 A2 O2), dài 141.5 mm, khung x 139.24…280.76, y −15.52…15.52, tổng chu vi khoảng 781 mm. `to_polygons()` của matplotlib làm gãy đường cong (lệch 0.32 mm), nên phải lấy mẫu bằng `iter_bezier`.
  - **IK cho cả quỹ đạo** (1161 điểm): lệch ≤ 1e-6 mm, |q| ≤ 87.8°, không chạm biên, bước khớp lớn nhất 0.015 rad, mất khoảng 15 s.
- Điều khiển trong Gazebo: `position_proportional_gain: 1.0` (`config/controllers.yaml`), `update_rate: 100`. gz_ros2_control đổi lệnh vị trí thành vận tốc = `gain × update_rate × sai số`, nên tay trễ cỡ một chu kỳ 10 ms; ở 20 mm/s lệch cỡ 0.2 mm. Task 5 đo thật để xác nhận.
- Hai phiên Gazebo của user (domain 1, 2) **đang chạy**; có thể bạn bè đang dùng.

## Đã chốt với user (06/10/2026)

- Chữ chạy theo **+x** (ra xa robot), đầu chữ hướng **+y**. Nhìn từ trên xuống (x sang phải, y lên trên), tức trang 2D, thì chữ đọc xuôi. **Tâm khung chữ (210, 0) mm.**
- **Cao chữ hoa 30 mm** (cả dòng khoảng 141.5 mm).
- **Đầu ra:** tính IK → tự gửi góc khớp vào topic của canhtay_nhom7 → **gửi xong thì dừng chương trình**. Không vẽ ảnh xem trước, không đọc `/tcp_pose` trong file chính. Ảnh và số đo chỉ có ở công cụ kiểm của Task 5.
- **numpy/scipy thuần**, chạy bằng `python3` hệ thống cùng ROS.
- Font Arial dùng nét **viền** (bút đi theo đường bao từng chữ, chữ rỗng). Đó là cách duy nhất để vẽ đúng font TrueType Arial bằng bút; Arial không có bản nét đơn.

## Global Constraints

- **Chỉ tạo file mới** trong `canhtay_nhom7/dong_hoc_nguoc/`. Không sửa gói ROS `canhtay_nhom7/ros2/`, URDF, `cong_lenh.py`, `ket_noi_tu_xa/`, `canhtay_moi/`, `ros2_ws/`.
- **Không đụng 2 phiên Gazebo đang chạy** (domain 1, 2) và domain 78. Test chạy ở domain 97. Gazebo thử chạy domain 79, partition `kiem_tdbao`, headless, chỉ kill đúng PGID mình ghi. RTF < 0.5 thì DỪNG và báo user. Chạy thật trên domain 2 là việc **user quyết** (Task 5, bàn giao).
- Mọi lệnh ROS phải `unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE` trước. pytest chạy dưới `env -u AMENT_PREFIX_PATH -u PYTHONPATH`, sau `source /opt/ros/jazzy/setup.bash`.
- Đơn vị trong file: **mm** và **rad**. Bảng DH ghi góc bằng **độ** cho dễ đọc. Góc gửi đi là góc URDF (cùng chiều dương với bảng DH, không đổi dấu).
- Mọi lệnh gửi đủ 6 tên `joint_1..joint_6`, joint_5 = joint_6 = 0.0. Giới hạn IK ±88°, chừa 2° để `cong_lenh` không kẹp làm méo chữ.
- Font: `/usr/share/fonts/truetype/msttcorefonts/Arial.ttf`. Thiếu file thì báo lỗi rõ ràng, **không** tự thay font khác.
- Comment/docstring trong code: không dấu, theo kiểu repo. `README.md`: tiếng Việt có dấu.
- Chỉ commit khi user đồng ý. File plan phải `git add -f` (`~/.config/git/ignore` chặn `docs/superpowers/`).

## Review Focus

1. **Máy chưa có font Arial** (máy bạn, máy mới cài): phải báo rõ cách cài, không được lặng lẽ dùng DejaVu rồi vẽ ra chữ khác. Ghim bằng `test_thieu_font_bao_ro` (Task 3).
2. **Điểm nằm ngoài tầm tay** (đổi `TAM_CHU`/`CAO_CHU_MM` quá tay): IK phải báo lỗi và chương trình **không gửi gì**, không được gửi một quỹ đạo sai một nửa. Ghim bằng `test_ik_diem_ngoai_tam_bao_loi` (Task 2) và nhánh `KHONG GUI` của `main` (Task 4).
3. **nhom7 không chạy hoặc sai ROS_DOMAIN_ID:** không được treo mãi và không được báo "đã gửi". Phải thoát với mã 1 và gợi ý kiểm ROS_DOMAIN_ID. Ghim bằng `test_gui_khong_ai_nghe_tra_false_khong_treo` (Task 4).
4. **Thoát ngay sau publish** mà bản tin lớn (khoảng 1100 điểm) chưa tới nơi: phải chờ DDS báo nhận. Ghim bằng `test_gui_toi_nguoi_nghe_nhan_du_diem` (Task 4).
5. **Góc chạm giới hạn hoặc nhảy nghiệm giữa 2 điểm:** `cong_lenh` sẽ kẹp, hoặc tay quất ngang làm méo chữ. Ghim bằng `test_quy_dao_khop_dung_tron_trong_gioi_han` (|q| ≤ 88°, bước < 0.05 rad, < 1 rad/s; Task 3). Chữ bị lật gương hoặc lộn ngược ghim bằng `test_chu_khong_lat_khong_nguoc` (Task 3).

---

## File Structure

```
canhtay_nhom7/dong_hoc_nguoc/
  dong_hoc_nguoc.py        TAO  bang DH + FK + Jacobi + IK + vien chu Arial + duong di + gui JointTrajectory; main
  test_dong_hoc_nguoc.py   TAO  pytest (DH vs URDF, IK, chu, quy dao, ban tin, gui that qua DDS)
  kiem_gazebo_tdbao.py     TAO  ghi /tcp_pose luc tay viet tren Gazebo, so voi vien Arial, anh PNG, DAT/HONG
  README.md                TAO  cach chay, bang DH, tham so, ket qua kiem Gazebo
  kiem_chung/              SINH log + tdbao_gazebo.png + tdbao_tcp.npy (Task 5)
```

Lệnh test (gọi là **[TESTIK]**, `<CHON>` = rỗng hoặc `-k <ten>`):

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 \
  bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest test_dong_hoc_nguoc.py -q -p no:cacheprovider <CHON> 2>&1 | tail -15"
```

---

### Task 1: Bảng DH + FK + Jacobi

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (docstring, import, mọi hằng số, động học thuận)
- Create: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py`

**Interfaces:**
- Produces:
  - Hằng: `BANG_DH_DO` (6×4: theta_offset °, d mm, a mm, alpha °), `KHOP`, `GIOI_HAN`, `Q_THAM_CHIEU`, `LAM`, `SAI_SO_MM`, `FONT_ARIAL`, `CHU`, `CAO_CHU_MM`, `TAM_CHU`, `Z_VIET`, `Z_NHAC`, `BUOC_VIET`, `BUOC_DI`, `V_VIET`, `V_HA`, `V_DI`, `T_DAU`.
  - `khung_dh(q6) -> list[np.ndarray 4x4]` gồm 7 khung (0 = base … 6 = điểm cuối), mm.
  - `diem_cuoi(q4) -> np.ndarray (3,)` mm, với khớp 5 = 6 = 0.
  - `jacobi(q4) -> np.ndarray (3, 4)` mm/rad.

- [ ] **Step 1: Viết test fail** — tạo `test_dong_hoc_nguoc.py`:

```python
"""dong_hoc_nguoc.py (canhtay_nhom7): bang DH dung voi URDF, IK dung + trong gioi han, vien chu Arial
dung co/vi tri/chieu, quy dao tron, ban tin du 6 khop, gui that qua DDS."""
import math
import os
import re
import threading
import time

import numpy as np
import pytest

import dong_hoc_nguoc as dh

URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ros2', 'canhtay_nhom7', 'urdf',
                    'canhtay.urdf.xacro')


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


def test_bang_dh_khop_urdf_goc():
    chuoi = _urdf_chuoi()
    assert len(chuoi) == 7                                  # 6 khop + tcp_joint
    rng = np.random.default_rng(0)
    lech = 0.0
    for _ in range(3000):
        q = rng.uniform(-math.pi / 2, math.pi / 2, 6)
        lech = max(lech, np.linalg.norm(dh.khung_dh(q)[6][:3, 3] - _fk_urdf(chuoi, q)))
    assert lech < 0.05, lech                                # do 06/10/2026: 0.017 mm


def test_q0_la_dang_base_kim_chia_len():
    assert np.allclose(dh.diem_cuoi(np.zeros(4)), [33.242, 18.429, 428.230], atol=0.01)
    assert np.allclose(dh.khung_dh(np.zeros(6))[4][:3, 2], [0.0, 0.0, 1.0], atol=1e-6)   # z4 = huong kim


def test_jacobi_khop_sai_phan():
    rng = np.random.default_rng(1)
    h = 1e-6
    for _ in range(20):
        q = rng.uniform(-1.4, 1.4, 4)
        so = np.column_stack([(dh.diem_cuoi(q + h * e) - dh.diem_cuoi(q - h * e)) / (2 * h) for e in np.eye(4)])
        assert np.allclose(dh.jacobi(q), so, atol=1e-4)
```

- [ ] **Step 2: Chạy, xác nhận fail** — **[TESTIK]**. Expected: `ModuleNotFoundError: No module named 'dong_hoc_nguoc'`.

- [ ] **Step 3: Viết `dong_hoc_nguoc.py` (phần đầu)**

```python
"""
Dong hoc nguoc canhtay_nhom7 + viet chu "TDBAO" (font Arial) len mat phang z = 0.

Chay (cung ROS_DOMAIN_ID voi canhtay_nhom7 - mac dinh 2):
    unset RMW_IMPLEMENTATION CYCLONEDDS_URI
    source /opt/ros/jazzy/setup.bash          # hoac humble
    export ROS_DOMAIN_ID=2
    python3 dong_hoc_nguoc.py                 # tinh IK -> gui 1 quy dao -> thoat (tay tu viet ~1 phut)
    python3 dong_hoc_nguoc.py --chi-tinh      # chi tinh + in tom tat, khong gui

Cac buoc:
  1. Vien chu "TDBAO" font Arial (matplotlib TextPath, lay mau dung tren tung doan Bezier): cao chu hoa
     30 mm, tam khung (210, 0) mm, chu chay theo +x, dau chu huong +y -> nhin tu tren (x phai, y len) doc xuoi.
  2. Duong but: nhac but (z = 15) toi dau vien -> ha but (z = 0) -> di het vien -> nhac but -> vien sau.
  3. Moi diem -> DONG HOC NGUOC theo BANG DH (khop 1..4; khop 5 = khop 6 = 0 nhu quy uoc gui lenh).
  4. Gui CA quy dao trong 1 ban tin JointTrajectory (moi diem co time_from_start) roi thoat; controller tu
     chay het. Ai gui lenh khac giua chung se de len quy dao nay.
Don vi: mm, rad (bang DH ghi do cho de doc). Goc gui di = goc URDF = goc trong bang DH.
"""
import argparse
import os
import sys

import numpy as np
from scipy.optimize import least_squares

# ---------------------------------------------------------------------------
#  BANG DH CHUAN (Standard DH) cua canhtay_nhom7
# ---------------------------------------------------------------------------
#   i-1_T_i = Rz(theta_i) . Tz(d_i) . Tx(a_i) . Rx(alpha_i),    theta_i = q_i + theta_offset_i
#
#  i | theta_offset (do) |  d (mm)  |  a (mm)  | alpha (do) | khop
# ---+-------------------+----------+----------+------------+--------------------------------
#  1 |      0.000000     |  92.5970 |  10.6250 |    -90     | joint_1 (de, quay quanh z)
#  2 |    -89.796704     |   0      |  77.7865 |      0     | joint_2 (vai)
#  3 |     -0.203296     |   0      | 101.9860 |      0     | joint_3 (khuyu)
#  4 |     90.000000     |  15.5630 |  27.2950 |     90     | joint_4 (co tay gat len xuong)
#  5 |    -91.910309     |  70.6860 |  13.0722 |     90     | joint_5 (xoay kim)  - luon 0
#  6 |    100.490408     |   5.0468 |  86.6229 |      0     | joint_6 (servo kim) - luon 0
#
# Frame 0 = base_link (goc = tam mat duoi de, z len). Goc frame 6 = DIEM CUOI (cho 2 ngon kim cham) ->
# khong can ma tran dung cu. Truc z frame 4 = truc khop 5 = huong kim (q = 0: chia thang len).
# Suy tu urdf/canhtay.urdf.xacro (06/10/2026), lam tron truc khop ve huong ly tuong (joint_2 lech 0.002 do,
# joint_5 lech 0.0014 do - nhieu CAD; khong tron thi d2 = 8662 mm): diem cuoi lech URDF goc <= 0.017 mm.
BANG_DH_DO = np.array([
    [0.000000, 92.5970, 10.6250, -90.0],
    [-89.796704, 0.0, 77.7865, 0.0],
    [-0.203296, 0.0, 101.9860, 0.0],
    [90.000000, 15.5630, 27.2950, 90.0],
    [-91.910309, 70.6860, 13.0722, 90.0],
    [100.490408, 5.0468, 86.6229, 0.0],
])
_TH0 = np.radians(BANG_DH_DO[:, 0])
_D = BANG_DH_DO[:, 1]
_A = BANG_DH_DO[:, 2]
_AL = np.radians(BANG_DH_DO[:, 3])

KHOP = ['joint_%d' % i for i in range(1, 7)]
GIOI_HAN = np.radians(88.0)                          # URDF +-90 do; chua 2 do de cong_lenh khong kep
Q_THAM_CHIEU = np.radians([0.0, 45.0, 45.0, 45.0])   # tu the giua tam: IK chon nghiem gan no nhat
LAM = 0.01                                           # trong so keo ve Q_THAM_CHIEU - nho, khong lech vi tri
SAI_SO_MM = 0.01                                     # IK lech hon muc nay = khong toi duoc -> bao loi

FONT_ARIAL = '/usr/share/fonts/truetype/msttcorefonts/Arial.ttf'
CHU = 'TDBAO'
CAO_CHU_MM = 30.0            # chieu cao chu hoa (chu T)
TAM_CHU = (210.0, 0.0)       # tam khung bao ca dong chu (mm)
Z_VIET, Z_NHAC = 0.0, 15.0   # mm: but cham mat / nhac but (trang 2D coi > 10 mm la nhac but)
BUOC_VIET = 1.0              # mm giua 2 diem khi but cham mat va khi ha/nhac but
BUOC_DI = 2.0                # mm giua 2 diem khi di chuyen tren cao
V_VIET, V_HA, V_DI = 20.0, 15.0, 40.0    # mm/s: viet / ha-nhac but / di chuyen tren cao
T_DAU = 3.0                  # s: tu tu the hien tai toi diem dau (nhac but tren vien dau)


def _A_dh(i, q):
    """Ma tran 1 hang Standard DH: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    t = _TH0[i] + q
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(_AL[i]), np.sin(_AL[i])
    return np.array([[ct, -st * ca, st * sa, _A[i] * ct],
                     [st, ct * ca, -ct * sa, _A[i] * st],
                     [0.0, sa, ca, _D[i]],
                     [0.0, 0.0, 0.0, 1.0]])


def khung_dh(q6):
    """7 khung 4x4 (mm): frame 0 (base) .. frame 6 (diem cuoi)."""
    T = np.eye(4)
    ds = [T]
    for i in range(6):
        T = T @ _A_dh(i, q6[i])
        ds.append(T)
    return ds


def diem_cuoi(q4):
    """Diem cuoi (mm) khi khop 1..4 = q4, khop 5 = khop 6 = 0."""
    return khung_dh([*q4, 0.0, 0.0])[6][:3, 3]


def jacobi(q4):
    """Jacobi vi tri 3x4 (mm/rad): cot i = z_i x (p - o_i), z_i = truc khop i+1 (khung i)."""
    K = khung_dh([*q4, 0.0, 0.0])
    p = K[6][:3, 3]
    return np.column_stack([np.cross(K[i][:3, 2], p - K[i][:3, 3]) for i in range(4)])
```

- [ ] **Step 4: Chạy test** — **[TESTIK]**. Expected: `3 passed`.

- [ ] **Step 5: Commit (nếu user đồng ý)**

```bash
git add canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py
git commit -m "dong_hoc_nguoc nhom7: bang DH chuan (lech URDF 0.017 mm) + FK + Jacobi"
```

---

### Task 2: Động học ngược

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (thêm sau `jacobi`)
- Modify: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py` (thêm cuối file)

**Interfaces:**
- Consumes: `diem_cuoi`, `jacobi`, `GIOI_HAN`, `Q_THAM_CHIEU`, `LAM`, `SAI_SO_MM` (Task 1).
- Produces: `dong_hoc_nguoc(p, q_dau, q_tham_chieu=Q_THAM_CHIEU) -> np.ndarray (4,)` rad. Không tới được thì `ValueError` với thông điệp chứa `'ngoai tam'`.

- [ ] **Step 1: Viết test fail** (thêm cuối file test):

```python
@pytest.mark.parametrize('z', [0.0, 15.0])
@pytest.mark.parametrize('y', [-16.0, 0.0, 16.0])
@pytest.mark.parametrize('x', [140.0, 175.0, 210.0, 245.0, 281.0])
def test_ik_dung_vi_tri_trong_gioi_han_quanh_vung_chu(x, y, z):
    q = dh.dong_hoc_nguoc([x, y, z], dh.Q_THAM_CHIEU)
    assert np.linalg.norm(dh.diem_cuoi(q) - [x, y, z]) < dh.SAI_SO_MM
    assert np.all(np.abs(q) <= dh.GIOI_HAN + 1e-9)


def test_ik_diem_ngoai_tam_bao_loi():
    """Khong toi duoc thi BAO LOI, khong tra goc sai (do 06/10/2026: lech 162 / 31 / 59 mm)."""
    for p in ([500.0, 0.0, 0.0], [0.0, 0.0, 0.0], [210.0, 0.0, -200.0]):
        with pytest.raises(ValueError, match='ngoai tam'):
            dh.dong_hoc_nguoc(p, dh.Q_THAM_CHIEU)
```

- [ ] **Step 2: Chạy, xác nhận fail** — **[TESTIK]** với `<CHON>` = `-k ik`. Expected: `AttributeError: module 'dong_hoc_nguoc' has no attribute 'dong_hoc_nguoc'`.

- [ ] **Step 3: Viết IK** (thêm sau `jacobi`):

```python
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

- [ ] **Step 4: Chạy test** — **[TESTIK]**. Expected: `34 passed` (3 + 30 + 1).

- [ ] **Step 5: Commit (nếu user đồng ý)**

```bash
git add canhtay_nhom7/dong_hoc_nguoc/
git commit -m "dong_hoc_nguoc nhom7: IK least_squares co gioi han, chon nghiem gan tu the tham chieu"
```

---

### Task 3: Viền chữ Arial → đường bút → quỹ đạo khớp

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (thêm sau `dong_hoc_nguoc`)
- Modify: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py`

**Interfaces:**
- Consumes: `dong_hoc_nguoc`, các hằng chữ/đường đi (Task 1, 2).
- Produces:
  - `net_chu(chu=CHU, cao=CAO_CHU_MM, tam=TAM_CHU, font=FONT_ARIAL) -> list[np.ndarray (n, 2)]`: vòng kín (điểm đầu = điểm cuối), mm, theo thứ tự chữ. Thiếu font thì `FileNotFoundError` chứa `'ttf-mscorefonts-installer'`.
  - `lay_mau_vong(vong, buoc=BUOC_VIET) -> np.ndarray (m, 2)`: lấy mẫu đều dọc vòng kín.
  - `duong_di(vongs) -> (P: np.ndarray (N, 3) mm, t: np.ndarray (N,) s)`.
  - `quy_dao_khop(P, q_dau=Q_THAM_CHIEU) -> np.ndarray (N, 4)` rad.

- [ ] **Step 1: Viết test fail** (thêm cuối file test):

```python
def test_vien_chu_arial_dung_co_va_vi_tri():
    v = dh.net_chu()
    assert len(v) == 10                                         # T1 D2 B3 A2 O2
    for x in v:
        assert np.linalg.norm(x[0] - x[-1]) < 1e-6              # vong kin
    tat = np.vstack(v)
    assert np.allclose((tat.min(0) + tat.max(0)) / 2, dh.TAM_CHU, atol=1e-6)
    assert np.isclose(np.ptp(v[0][:, 1]), dh.CAO_CHU_MM, atol=1e-6)   # vong 1 = chu T: day -> dinh
    assert 140.0 < np.ptp(tat[:, 0]) < 143.0                    # ca dong 141.5 mm (Arial, do 06/10/2026)


def test_chu_khong_lat_khong_nguoc():
    v = dh.net_chu()
    tam_x = [x[:, 0].mean() for x in v]
    assert tam_x[0] < tam_x[1] and tam_x[-1] > tam_x[3]         # T truoc (x nho), O sau: chay theo +x
    T = v[0]
    rong = lambda d: np.ptp(d[:, 0])                            # noqa: E731
    assert rong(T[T[:, 1] > T[:, 1].max() - 5]) > 20            # gach ngang T o TREN (+y): 23.8 mm
    assert rong(T[T[:, 1] < T[:, 1].min() + 5]) < 6             # chan T o duoi: 4.0 mm
    D = v[1]                                                    # vong ngoai chu D
    trai = D[D[:, 0] < D[:, 0].min() + 0.5]
    phai = D[D[:, 0] > D[:, 0].max() - 0.5]
    assert np.ptp(trai[:, 1]) > 28 and np.ptp(phai[:, 1]) < 15  # than thang ben TRAI, bung cong ben phai


def test_thieu_font_bao_ro(tmp_path):
    with pytest.raises(FileNotFoundError, match='ttf-mscorefonts-installer'):
        dh.net_chu(font=str(tmp_path / 'khong_co.ttf'))


@pytest.fixture(scope='module')
def quy_dao():
    P, t = dh.duong_di(dh.net_chu())
    return P, t, dh.quy_dao_khop(P)


def test_duong_di_nhac_ha_but_va_van_toc(quy_dao):
    P, t, _ = quy_dao
    assert P[0][2] == dh.Z_NHAC and t[0] == dh.T_DAU and P[-1][2] == dh.Z_NHAC
    assert np.all(np.diff(t) > 0)
    assert np.all((P[:, 2] >= dh.Z_VIET - 1e-9) & (P[:, 2] <= dh.Z_NHAC + 1e-9))
    v = np.linalg.norm(np.diff(P, axis=0), axis=1) / np.diff(t)
    assert v.max() <= dh.V_DI + 1e-6
    cham = P[:, 2] <= dh.Z_VIET + 1e-9
    assert np.sum(cham[1:] & ~cham[:-1]) == 10                  # ha but dung 10 lan = 10 vong


def test_diem_cham_mat_nam_tren_vien_chu(quy_dao):
    from scipy.spatial import cKDTree
    P, _, _ = quy_dao
    vien = np.vstack([dh.lay_mau_vong(v, 0.1) for v in dh.net_chu()])
    d, _ = cKDTree(vien).query(P[P[:, 2] <= 1e-9, :2])
    assert d.max() < 0.06


def test_quy_dao_khop_dung_tron_trong_gioi_han(quy_dao):
    P, t, Q = quy_dao
    lech = max(np.linalg.norm(dh.diem_cuoi(q) - p) for q, p in zip(Q, P))
    assert lech < dh.SAI_SO_MM
    assert np.all(np.abs(Q) <= dh.GIOI_HAN + 1e-9)
    buoc = np.abs(np.diff(Q, axis=0))
    assert buoc.max() < 0.05                                    # khong nhay nghiem (do: 0.015 rad)
    assert (buoc / np.diff(t)[:, None]).max() < 1.0             # rad/s; URDF cho 2
```

- [ ] **Step 2: Chạy, xác nhận fail** — **[TESTIK]**. Expected: các test mới báo `AttributeError: ... 'net_chu'` / `'duong_di'`, còn 34 test cũ pass.

- [ ] **Step 3: Viết code** (thêm sau `dong_hoc_nguoc`):

```python
def net_chu(chu=CHU, cao=CAO_CHU_MM, tam=TAM_CHU, font=FONT_ARIAL):
    """Vien chu `chu` theo font `font`: list vong kin (n x 2, mm, diem dau = diem cuoi), da dat len mat
    z = 0: chu hoa cao `cao` mm, tam khung bao = `tam`, chu chay theo +x, dau chu huong +y.
    Lay mau DUNG tren tung doan Bezier (~0.2 mm) - to_polygons() cua matplotlib lam gay duong cong."""
    if not os.path.isfile(font):
        raise FileNotFoundError('khong thay font Arial %s - cai: sudo apt install ttf-mscorefonts-installer'
                                % font)
    from matplotlib.font_manager import FontProperties
    from matplotlib.path import Path
    from matplotlib.textpath import TextPath
    fp = FontProperties(fname=font)
    em = cao / TextPath((0, 0), 'T', size=1, prop=fp).vertices[:, 1].max()   # T: day 0 -> dinh = chu hoa
    vongs, cur = [], None
    for bez, code in TextPath((0, 0), chu, size=em, prop=fp).iter_bezier():
        P = bez.control_points
        if code == Path.MOVETO:
            if cur is not None and len(cur) > 1:
                vongs.append(np.array(cur))
            cur = [P[0]]
            continue
        n = 1 if code == Path.LINETO else max(2, int(np.ceil(
            np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)) / 0.2)))
        cur.extend(bez(s) for s in np.linspace(0.0, 1.0, n + 1)[1:])
    if cur is not None and len(cur) > 1:
        vongs.append(np.array(cur))
    tat_ca = np.vstack(vongs)
    dich = np.asarray(tam, float) - (tat_ca.min(0) + tat_ca.max(0)) / 2
    return [v + dich for v in vongs]


def lay_mau_vong(vong, buoc=BUOC_VIET):
    """Lay mau deu `buoc` mm doc vong kin (diem cuoi = diem dau)."""
    v = np.asarray(vong, float)
    if np.linalg.norm(v[0] - v[-1]) > 1e-9:
        v = np.vstack([v, v[:1]])
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(v, axis=0), axis=1))])
    giu = np.concatenate([[True], np.diff(s) > 1e-12])         # bo diem trung: np.interp can s tang
    v, s = v[giu], s[giu]
    n = max(2, int(np.ceil(s[-1] / buoc)) + 1)
    u = np.linspace(0.0, s[-1], n)
    return np.column_stack([np.interp(u, s, v[:, 0]), np.interp(u, s, v[:, 1])])


def duong_di(vongs):
    """Diem dau but (N x 3, mm) + thoi diem (N, s). Moi vong: nhac but (Z_NHAC) toi tren dau vong ->
    ha but -> di het vong -> nhac but. Diem dau tien = nhac but tren dau vong 1, luc T_DAU (controller
    tu noi tu the hien tai toi do)."""
    P, t = [], []

    def toi(p, v, buoc):                # di thang tu diem cuoi hien tai toi p, van toc v, chia buoc mm
        p = np.asarray(p, float)
        if not P:
            P.append(p)
            t.append(T_DAU)
            return
        a = P[-1]
        L = np.linalg.norm(p - a)
        if L < 1e-9:
            return
        n = max(1, int(np.ceil(L / buoc)))
        for k in range(1, n + 1):
            P.append(a + (p - a) * k / n)
            t.append(t[-1] + L / n / v)

    for vong in vongs:
        m = lay_mau_vong(vong)
        toi([m[0][0], m[0][1], Z_NHAC], V_DI, BUOC_DI)
        toi([m[0][0], m[0][1], Z_VIET], V_HA, BUOC_VIET)
        for xy in m[1:]:
            toi([xy[0], xy[1], Z_VIET], V_VIET, BUOC_VIET)
        toi([m[-1][0], m[-1][1], Z_NHAC], V_HA, BUOC_VIET)
    return np.array(P), np.array(t)


def quy_dao_khop(P, q_dau=Q_THAM_CHIEU):
    """IK lan luot tung diem; nghiem diem truoc lam diem xuat phat diem sau -> N x 4 (rad)."""
    Q = np.empty((len(P), 4))
    q = np.asarray(q_dau, float)
    for i, p in enumerate(P):
        q = dong_hoc_nguoc(p, q)
        Q[i] = q
    return Q
```

- [ ] **Step 4: Chạy test** — **[TESTIK]**. Expected: `40 passed` (34 + 6), mất khoảng 20–30 s vì fixture `quy_dao` tính IK khoảng 1100 điểm.

- [ ] **Step 5: Commit (nếu user đồng ý)**

```bash
git add canhtay_nhom7/dong_hoc_nguoc/
git commit -m "dong_hoc_nguoc nhom7: vien chu TDBAO Arial 30 mm -> duong but -> quy dao khop"
```

---

### Task 4: Bản tin `JointTrajectory`, gửi, `main`

**Files:**
- Modify: `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (thêm cuối file)
- Modify: `canhtay_nhom7/dong_hoc_nguoc/test_dong_hoc_nguoc.py`

**Interfaces:**
- Consumes: `net_chu`, `duong_di`, `quy_dao_khop`, `diem_cuoi`, `KHOP` (Task 1–3).
- Produces:
  - `tao_lenh(Q, t) -> trajectory_msgs.msg.JointTrajectory`.
  - `gui(lenh, cho_s=10.0) -> bool`: True khi đã gửi và DDS báo nhận đủ. Tự `rclpy.init/shutdown` nếu chưa init.
  - `main(argv=None) -> int`: 0 là đã gửi (hoặc `--chi-tinh` OK), 1 là không gửi.

- [ ] **Step 1: Viết test fail** (thêm cuối file test):

```python
def test_tao_lenh_du_6_khop(quy_dao):
    P, t, Q = quy_dao
    m = dh.tao_lenh(Q, t)
    assert m.joint_names == ['joint_%d' % i for i in range(1, 7)]
    assert len(m.points) == len(Q)
    for d, q, ti in zip(m.points[::50], Q[::50], t[::50]):
        assert len(d.positions) == 6 and d.positions[4] == 0.0 and d.positions[5] == 0.0
        assert np.allclose(d.positions[:4], q)
        assert abs(d.time_from_start.sec + d.time_from_start.nanosec * 1e-9 - ti) < 1e-6


@pytest.fixture
def ros():
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.try_shutdown()


def test_gui_khong_ai_nghe_tra_false_khong_treo(ros):
    from trajectory_msgs.msg import JointTrajectory
    t0 = time.monotonic()
    assert dh.gui(JointTrajectory(), cho_s=0.5) is False
    assert time.monotonic() - t0 < 3.0


def test_gui_toi_nguoi_nghe_nhan_du_diem(ros, quy_dao):
    from rclpy.executors import SingleThreadedExecutor
    from trajectory_msgs.msg import JointTrajectory
    _, t, Q = quy_dao
    nhan = []
    nghe = ros.create_node('nghe_thu')
    nghe.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory', nhan.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(nghe)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        assert dh.gui(dh.tao_lenh(Q, t), cho_s=5.0) is True
        het = time.monotonic() + 5.0
        while not nhan and time.monotonic() < het:
            time.sleep(0.05)
        assert len(nhan) == 1 and len(nhan[0].points) == len(Q)
    finally:
        ex.shutdown()
        nghe.destroy_node()
```

- [ ] **Step 2: Chạy, xác nhận fail** — **[TESTIK]**. Expected: 3 test mới báo `AttributeError: ... 'tao_lenh'` / `'gui'`.

- [ ] **Step 3: Viết code** (thêm cuối file):

```python
def tao_lenh(Q, t):
    """1 ban tin JointTrajectory: du 6 ten khop, khop 5 = khop 6 = 0, time_from_start = t (s)."""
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


def gui(lenh, cho_s=10.0):
    """Gui `lenh` vao /arm_controller/joint_trajectory: doi toi khi canhtay_nhom7 (node cong_lenh) dang
    nghe, gui 1 lan, doi DDS bao da nhan (ban tin lon, chuong trinh thoat ngay sau do). Khong ai nghe
    sau cho_s giay hoac khong nhan du -> False."""
    import time
    import rclpy
    from rclpy.duration import Duration
    from trajectory_msgs.msg import JointTrajectory
    tu_init = not rclpy.ok()
    if tu_init:
        rclpy.init()
    node = rclpy.create_node('dong_hoc_nguoc_tdbao')
    try:
        pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        het = time.monotonic() + cho_s
        while pub.get_subscription_count() == 0:
            if time.monotonic() > het:
                return False
            time.sleep(0.1)
        pub.publish(lenh)
        return bool(pub.wait_for_all_acked(Duration(seconds=10.0)))
    finally:
        node.destroy_node()
        if tu_init:
            rclpy.shutdown()


def main(argv=None):
    ap = argparse.ArgumentParser(description='IK canhtay_nhom7: viet "%s" (Arial) len mat z = 0' % CHU)
    ap.add_argument('--chi-tinh', action='store_true', help='chi tinh IK + in tom tat, khong gui')
    a = ap.parse_args(argv)
    vongs = net_chu()
    P, t = duong_di(vongs)
    tat = np.vstack(vongs)
    print('chu "%s" Arial, chu hoa cao %.0f mm: %d vong, %d diem, tay viet het %.0f s'
          % (CHU, CAO_CHU_MM, len(vongs), len(P), t[-1]))
    print('khung chu (z = 0): x %.1f..%.1f mm, y %.1f..%.1f mm'
          % (tat[:, 0].min(), tat[:, 0].max(), tat[:, 1].min(), tat[:, 1].max()))
    try:
        Q = quy_dao_khop(P)
    except ValueError as e:
        print('KHONG GUI: %s' % e)
        return 1
    lech = max(np.linalg.norm(diem_cuoi(q) - p) for q, p in zip(Q, P))
    print('IK (bang DH): lech toi da %.1e mm; goc khop 1..4 (do) tu %s den %s'
          % (lech, np.round(np.degrees(Q.min(0)), 1), np.round(np.degrees(Q.max(0)), 1)))
    if a.chi_tinh:
        return 0
    if not gui(tao_lenh(Q, t)):
        print('KHONG GUI DUOC: khong thay canhtay_nhom7 nghe /arm_controller/joint_trajectory '
              '(ROS_DOMAIN_ID = %s - nhom7 la 2; Gazebo da chay?)' % os.environ.get('ROS_DOMAIN_ID', '0'))
        return 1
    print('DA GUI %d diem. canhtay_nhom7 dang viet "%s", xong sau ~%.0f s.' % (len(Q), CHU, t[-1]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
```

- [ ] **Step 4: Chạy test + chạy thử `--chi-tinh`**

**[TESTIK]**. Expected: `43 passed`.

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI ROS_DOMAIN_ID=97 bash -c \
  "source /opt/ros/jazzy/setup.bash && time python3 dong_hoc_nguoc.py --chi-tinh; echo EXIT=\$?; \
   python3 dong_hoc_nguoc.py; echo EXIT=\$?"
```
Expected:
- `--chi-tinh`: in `10 vong`, khoảng 1160 điểm, `viet het` khoảng 70 s, khung x `139.2..280.8`, `lech toi da` ≤ 1e-5 mm, `EXIT=0`.
- Lần chạy thứ hai (domain 97, không có nhom7): sau khoảng 10 s in `KHONG GUI DUOC ... ROS_DOMAIN_ID = 97`, `EXIT=1`.

- [ ] **Step 5: Commit (nếu user đồng ý)**

```bash
git add canhtay_nhom7/dong_hoc_nguoc/
git commit -m "dong_hoc_nguoc nhom7: gui 1 quy dao JointTrajectory roi thoat (--chi-tinh de chi tinh)"
```

---

### Task 5: Kiểm trên Gazebo thật + README + bàn giao

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/kiem_gazebo_tdbao.py`
- Create: `canhtay_nhom7/dong_hoc_nguoc/README.md`
- Sinh: `canhtay_nhom7/dong_hoc_nguoc/kiem_chung/{kiem.log,tdbao_gazebo.png,tdbao_tcp.npy}`

**Interfaces:**
- Consumes: `net_chu`, `duong_di`, `lay_mau_vong` (Task 3); topic `/tcp_pose` (PointStamped, mét, `frame_id = base_link`).
- Produces: `python3 kiem_gazebo_tdbao.py [--het-gio 600]`, exit 0 nghĩa là ĐẠT.

- [ ] **Step 1: Viết `kiem_gazebo_tdbao.py`**

```python
"""
Kiem dong_hoc_nguoc.py tren Gazebo THAT: ghi /tcp_pose trong luc canhtay_nhom7 viet "TDBAO", so voi vien
chu Arial. Chay script nay TRUOC dong_hoc_nguoc.py, cung ROS_DOMAIN_ID:
    python3 kiem_gazebo_tdbao.py &         # doi tay viet xong (toi da --het-gio giay)
    python3 dong_hoc_nguoc.py
Chi xet mau tu luc but cham mat lan dau (bo doan tay di tu tu the cu toi chu). Tieu chi (DAT = exit 0):
  (a) moi mau z < 5 mm cach vien chu <= 1.5 mm          (khong ve lung tung ngoai net)
  (b) moi diem vien chu (lay mau 1 mm) co mau z < 3 mm cach <= 1.5 mm   (khong bo sot net)
  (c) >= 90% mau z < 5 mm co |z| <= 1 mm                 (viet dung mat z = 0)
  (d) z lon nhat trong [13, 18] mm                       (nhac but ~15 mm)
Luu kiem_chung/tdbao_gazebo.png (net Gazebo de len vien Arial) va kiem_chung/tdbao_tcp.npy.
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
    P, _ = dh.duong_di(dh.net_chu())
    dich = P[-1]                         # nhac but tren cuoi vong O trong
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
    vongs = dh.net_chu()
    vien = np.vstack([dh.lay_mau_vong(v, 0.2) for v in vongs])
    can = np.vstack([dh.lay_mau_vong(v, 1.0) for v in vongs])
    thap, sat = mau[mau[:, 2] < 5.0], mau[mau[:, 2] < 3.0]
    return {'a': cKDTree(vien).query(thap[:, :2])[0].max() if len(thap) else np.inf,
            'b': cKDTree(sat[:, :2]).query(can)[0].max() if len(sat) else np.inf,
            'c': float(np.mean(np.abs(thap[:, 2]) <= 1.0)) if len(thap) else 0.0,
            'd': float(mau[:, 2].max())}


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


def main():
    ap = argparse.ArgumentParser(description='kiem dong_hoc_nguoc.py tren Gazebo that')
    ap.add_argument('--het-gio', type=float, default=600.0)
    a = ap.parse_args()
    mau, xong = ghi(a.het_gio)
    print('ghi %d mau /tcp_pose; %s' % (len(mau), 'tay da viet xong' if xong else 'HET GIO truoc khi viet xong'))
    dau = np.flatnonzero(mau[:, 2] < 1.0) if len(mau) else []
    if len(dau) == 0:
        print('KET QUA: HONG - khong thay but cham mat lan nao')
        return 1
    mau = mau[dau[0]:]
    kq = so_sanh(mau)
    dat = {'xong': xong, 'a': kq['a'] <= 1.5, 'b': kq['b'] <= 1.5, 'c': kq['c'] >= 0.9,
           'd': 13.0 <= kq['d'] <= 18.0}
    print('(a) mau gan mat xa vien chu nhat %.3f mm (<= 1.5)  %s' % (kq['a'], 'OK' if dat['a'] else 'FAIL'))
    print('(b) diem vien chu xa mau nhat     %.3f mm (<= 1.5)  %s' % (kq['b'], 'OK' if dat['b'] else 'FAIL'))
    print('(c) ti le |z| <= 1 mm khi viet    %.3f    (>= 0.9)  %s' % (kq['c'], 'OK' if dat['c'] else 'FAIL'))
    print('(d) z lon nhat sau khi bat dau    %.2f mm ([13,18]) %s' % (kq['d'], 'OK' if dat['d'] else 'FAIL'))
    os.makedirs(KIEM_CHUNG, exist_ok=True)
    np.save(os.path.join(KIEM_CHUNG, 'tdbao_tcp.npy'), mau)
    ve_anh(mau, os.path.join(KIEM_CHUNG, 'tdbao_gazebo.png'))
    print('KET QUA: %s' % ('DAT' if all(dat.values()) else 'HONG'))
    return 0 if all(dat.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
```

- [ ] **Step 2: Chạy Gazebo thử riêng (domain 79), kiểm**

Dùng `run_in_background` cho bước dài và kiểm PGID như các plan trước. `S` là scratchpad của phiên.
```bash
S=/tmp/claude-1000/-home-ncd-learnspaces-robot/af6d5b1f-81e5-4053-86f8-56fb8e4e9b8c/scratchpad
R=/home/ncd/learnspaces/robot; IK=$R/canhtay_nhom7/dong_hoc_nguoc
# 0. domain 79 / partition kiem_tdbao phai trong
for p in $(pgrep -f "ros2 launch|gz sim"); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null \
  | grep -qE "^(ROS_DOMAIN_ID=79|GZ_PARTITION=kiem_tdbao)$" && echo "DUNG: tien trinh $p dang dung domain 79"; done
# 1. Gazebo headless rieng
env -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=79 GZ_PARTITION=kiem_tdbao \
  setsid bash -c "echo \$\$ > $S/tdbao.pgid; source /opt/ros/jazzy/setup.bash && \
  source $R/canhtay_nhom7/ros2/install/setup.bash && exec ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true" \
  > $S/tdbao_gz.log 2>&1 < /dev/null &
timeout 120 bash -c "until grep -q 'Configured and activated arm_controller' $S/tdbao_gz.log; do sleep 1; done" && echo SAN_SANG
# 2. RTF (< 0.5 -> DUNG, bao user)
env GZ_PARTITION=kiem_tdbao bash -c "source /opt/ros/jazzy/setup.bash && timeout 30 gz topic -e -t /world/ban_ve/stats -n 20" \
  | awk '/real_time_factor/ {s+=$2; n++} END {printf "RTF %.2f\n", (n ? s/n : 0)}'; uptime
```
Nếu RTF ≥ 0.5 thì tiếp:
```bash
cd $IK && env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI ROS_DOMAIN_ID=79 bash -c \
 "source /opt/ros/jazzy/setup.bash && (python3 kiem_gazebo_tdbao.py > $S/tdbao_kiem.log 2>&1; echo EXIT_KIEM=\$? >> $S/tdbao_kiem.log) & \
  sleep 3 && python3 dong_hoc_nguoc.py; echo EXIT_IK=\$?; wait"
cat $S/tdbao_kiem.log
# 3. tat DUNG PGID minh mo, kiem khong sot
G=$(cat $S/tdbao.pgid); kill -INT -- -$G; sleep 8; kill -KILL -- -$G 2>/dev/null; sleep 1
echo "con sot (phai 0): $(ps -eo pgid= | grep -cE "^ *$G$")"; grep -cE "Dantzig|exit code 134|process has died" $S/tdbao_gz.log
mkdir -p $IK/kiem_chung && cp $S/tdbao_kiem.log $IK/kiem_chung/kiem.log
```
Expected:
- `EXIT_IK=0`, in `DA GUI ... diem`;
- `kiem.log`: (a)–(d) đều `OK`, `KET QUA: DAT`, `EXIT_KIEM=0`;
- còn sót 0; `gazebo chết` = 0;
- có `kiem_chung/tdbao_gazebo.png`. **Đọc ảnh (Read)**, phải thấy rõ chữ "TDBAO" đọc xuôi, không méo. Đưa ảnh cho user.

Nếu (a) hoặc (c) FAIL vì tay trễ khi viết, đọc `tdbao_tcp.npy` để biết lệch ở đâu (góc chữ hay đoạn cong). Theo superpowers:systematic-debugging, sửa bằng cách hạ `V_VIET`/`V_HA` trong `dong_hoc_nguoc.py`, **không** sửa `controllers.yaml` của gói (memory: gain ≥ 3 làm mất ổn định), rồi chạy lại. Không nới tiêu chí kiểm chỉ để qua.

- [ ] **Step 3: Viết `README.md`** (tiếng Việt có dấu)

Gồm:
- (1) File làm gì, theo 4 bước như docstring.
- (2) Cách chạy: `export ROS_DOMAIN_ID=2`, `python3 dong_hoc_nguoc.py`, `--chi-tinh`.
- (3) Bảng DH (chép đúng bảng trong code) và giải thích frame 6 = điểm cuối, lệch URDF 0.017 mm.
- (4) Các hằng đổi được: `CHU`, `CAO_CHU_MM`, `TAM_CHU`, `Z_NHAC`, `V_VIET`. Lưu ý vùng với tới ở z = 0 là bán kính khoảng 84–330 mm, đổi quá thì IK báo `ngoai tam` và không gửi gì.
- (5) Vì sao bút không thẳng đứng: thẳng đứng thì chỉ có dải bán kính 100–136 mm.
- (6) Kết quả Gazebo Task 5: **số thật** của (a)–(d), số điểm, thời gian viết, kèm ảnh `kiem_chung/tdbao_gazebo.png`.
- (7) Trên trang 2D (plan trang vẽ), nét viết z ≈ 0 hiện đen, đoạn nhấc bút 15 mm hiện xám đứt.

- [ ] **Step 4: Chạy lại toàn bộ (bằng chứng cuối)** — **[TESTIK]**: `43 passed`. `pgrep -af "ros2 launch|gz sim"` chỉ còn 2 phiên của user (domain 1, 2).

- [ ] **Step 5: Bàn giao cho user (không tự làm)**

Báo user:
- Kết quả Gazebo kèm ảnh.
- Lệnh chạy thật trên nhom7 domain 2, do user tự chạy khi chắc không bạn nào đang dùng tay. Ai gửi lệnh giữa chừng sẽ đè lên quỹ đạo:
  ```bash
  cd ~/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc
  unset RMW_IMPLEMENTATION CYCLONEDDS_URI; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=2
  python3 dong_hoc_nguoc.py
  ```
- Hỏi có commit không. Có thì commit theo task, plan `git add -f`, không commit `kiem_chung/*.npy`.

```bash
git add canhtay_nhom7/dong_hoc_nguoc/kiem_gazebo_tdbao.py canhtay_nhom7/dong_hoc_nguoc/README.md \
        canhtay_nhom7/dong_hoc_nguoc/kiem_chung/kiem.log canhtay_nhom7/dong_hoc_nguoc/kiem_chung/tdbao_gazebo.png
git commit -m "dong_hoc_nguoc nhom7: kiem Gazebo that viet TDBAO (DAT) + README"
```

---

## Verification (tóm tắt end-to-end)

1. `test_dong_hoc_nguoc.py`: **43 test**:
   - bảng DH khớp URDF gốc < 0.05 mm (đo 0.017); q = 0 đúng; Jacobi khớp sai phân;
   - IK đúng ở 30 điểm quanh vùng chữ (z = 0 và z = 15); điểm ngoài tầm báo lỗi;
   - viền Arial đúng cỡ, vị trí và chiều (không lật, không ngược); thiếu font báo rõ;
   - đường bút đúng: 10 lần hạ bút, vận tốc, điểm chạm nằm trên viền;
   - quỹ đạo khớp trơn, trong ±88°;
   - bản tin đủ 6 khớp; gửi thật qua DDS: không ai nghe thì False sau 0.5 s; có người nghe thì nhận đủ điểm.
2. `--chi-tinh` in tóm tắt. Chạy thật khi không có nhom7 thì thoát mã 1 và báo ROS_DOMAIN_ID.
3. Gazebo thật (headless, domain 79, RTF ≥ 0.5): (a) không vẽ ngoài nét ≤ 1.5 mm; (b) không sót nét ≤ 1.5 mm; (c) ≥ 90% điểm viết có |z| ≤ 1 mm; (d) nhấc bút 13–18 mm; kèm ảnh PNG.
4. User tự chạy trên domain 2 và xem trên trang 2D khi trang đó xong.

## Thực thi

Theo memory: **1 subagent chạy tuần tự cả plan** (Task 1→5), báo output test thật và ảnh Gazebo. Sau đó mình tự chạy lại **[TESTIK]**, đọc `kiem_chung/kiem.log` và xem ảnh trước khi báo xong.
