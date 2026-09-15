# Bảng chỉnh từng khớp + ô toạ độ điểm cuối — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
>
> **Khi bắt đầu thực thi:** copy file plan này vào `docs/superpowers/plans/2026-09-15-bang-chinh-khop.md` (đúng quy ước repo) rồi làm việc trên bản đó.

**Goal:** Thêm node `bang_khop` — một bảng tkinter có slider chỉnh **từng khớp** của cánh tay đang chạy trong Gazebo, kèm **một ô hiển thị toạ độ X/Y/Z của điểm cuối `tool0`** tính bằng FK giải tích từ `/joint_states` đo được.

**Architecture:** Một file duy nhất `canhtay_arm/bang_khop.py` chứa 3 tầng tách bạch: (1) **hàm thuần** (`gioi_han_do`, `kep_do`, `chuoi_diem_cuoi`) — không ROS, không GUI, test được bằng pytest thuần; (2) **node ROS** `BangKhop` — publish `JointTrajectory` tới `/arm_controller/joint_trajectory`, subscribe `/joint_states`; (3) **GUI** `GiaoDien` — dựng widget tkinter và chạy một vòng nhịp `root.after(50, ...)` gọi `rclpy.spin_once(timeout_sec=0)` (đơn luồng, không cần thread/executor riêng). Vòng nhịp **so sánh** giá trị slider với lệnh đã gửi lần trước rồi mới gửi ⇒ tự động giới hạn 20 Hz và **không gửi gì lúc khởi động**.

**Tech Stack:** ROS 2 Jazzy, `rclpy`, `trajectory_msgs`, `sensor_msgs`, **numpy**, **tkinter** (có sẵn trong python hệ thống — `tkinter 8.6` đã kiểm tra). Không thêm thư viện ngoài. Repo `/home/ncd/learnspaces/robot`, nhánh `canhtay-v2`.

**Spec:** Yêu cầu người dùng: *"hãy tạo 1 cái bảng có thể chỉnh từng khớp"* + *"hãy có thể hiện ra trên bảng chỉnh từng khớp đó thêm 1 ô hiện toạ độ điểm cuối (end effect)"*, cùng 4 quyết định đã chốt:

1. Bảng điều khiển **Gazebo** qua `arm_controller` (robot chạy có vật lý), ô toạ độ lấy từ `/joint_states` thực đo.
2. GUI dùng **tkinter** (không thêm dependency, chạy được bằng `ros2 run`).
3. Ô điểm cuối chỉ hiện **vị trí X, Y, Z** (không hiện hướng roll/pitch/yaw, không hiện sai số).
4. **Không** làm chiều ngược lại (nhập toạ độ → IK); **5 slider** `joint_1..joint_5` (`joint_2` hiện dạng read-only vì bị khoá), **không** có slider gripper; chạy bằng **`ros2 run` riêng**, không sửa `gazebo.launch.py`.

---

## Global Constraints

- Comment/docstring/tên biến trong **code**: tiếng Việt **KHÔNG DẤU**. Markdown/README mục mới: tiếng Việt **có dấu**. Commit message: tiếng Việt không dấu.
- **Không sửa** `canhtay_arm/dong_hoc_v2.py` và `canhtay_arm/dong_hoc_nguoc.py` — chúng là **bản copy** của `canhtay/` (quy trình đồng bộ ở `README.md:226-246`). Chỉ **import** từ chúng.
- **Không sửa** `launch/gazebo.launch.py`, `config/controllers.yaml`, `urdf/`.
- `arm_controller` đặt `allow_partial_joints_goal: false` ⇒ **mọi `JointTrajectory` phải đủ 5 khớp** `joint_1..joint_5`. Dùng lại `tao_trajectory` sẵn có (`canhtay_arm/ik_node.py:46`), **không viết lại**.
- Giới hạn khớp lấy **từ `GIOI_HAN`** trong `dong_hoc_v2.py:48-54`, **không chép tay số** vào file mới.
- Node theo khuôn repo: subclass `rclpy.node.Node`, `self.declare_parameter(...)`, `main()` module-level, docstring module dài ở đầu file có kèm lệnh chạy mẫu.
- Test: **pytest thuần** (hàm `test_*`, `assert` trần, `pytest.approx`), tên test tiếng Việt không dấu.
- Đơn vị: **slider hiển thị độ**, message ROS và FK dùng **radian**.
- Chỉ dùng `numpy` + `rclpy` + `tkinter`; **không** `roboticstoolbox`, `spatialmath`, `matplotlib`.

---

## Context

### Vì sao làm việc này

Hiện muốn xem cánh tay ở một tư thế bất kỳ trong Gazebo thì phải gõ tay:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5], points: [{positions: [...], time_from_start: {sec: 2}}]}"
```

— dài, dễ sai, và **không thấy ngay điểm cuối đi tới đâu**. `joint_state_publisher_gui` (trong `display.launch.py:17`) có slider nhưng chỉ publish thẳng `/joint_states` cho RViz: **không** điều khiển được Gazebo (không qua controller, không vật lý) và **không có chỗ** hiện toạ độ điểm cuối.

Bảng này lấp đúng hai chỗ trống đó: kéo slider → robot trong Gazebo chạy thật; ô toạ độ đọc `/joint_states` do `joint_state_broadcaster` phát rồi chạy `fk()` ⇒ **hiện vị trí `tool0` thực tế đo được**, không phải vị trí mong muốn.

### Sự thật quan trọng về số khớp (đã kiểm chứng trong code)

Tên đề tài là "cánh tay 6 khớp" nhưng **chuỗi động học tới `tool0` chỉ có 5 khớp**:

| Khớp | Vai trò | Ảnh hưởng vị trí `tool0`? |
|---|---|---|
| `joint_1` | base, xoay quanh Z | **Có** |
| `joint_2` | vai — **KHOÁ CỨNG = 0** (`GIOI_HAN[1] = (0.0, 0.0)`) | Không (luôn 0) |
| `joint_3` | khuỷu | **Có** |
| `joint_4` | cổ tay pitch | **Có** |
| `joint_5` | cổ tay roll, trục z dọc theo dụng cụ | **Không** (roll quanh chính trục dụng cụ) |
| `joint_6` | gripper, controller **riêng** | Không (ngoài chuỗi tới `tool0`) |

⇒ Bảng có **5 slider**; kéo `joint_2` (disabled) và `joint_5` sẽ **không** làm ô toạ độ đổi số — đây là **đúng vật lý**, cần ghi rõ trong README để người xem không tưởng là lỗi.

Tại `q = 0` (home): `tool0 = (0, −0.54175, 0.1905)` m (`dong_hoc_v2.py:19-20`).

### Những thứ có sẵn phải dùng lại

| Thứ | Ở đâu | Dùng để |
|---|---|---|
| `fk(q)` → ma trận 4×4 | `dong_hoc_v2.py:83` | `fk(q)[:3, 3]` = toạ độ `tool0` |
| `GIOI_HAN` (dict 0..4, rad) | `dong_hoc_v2.py:48-54` | dải slider |
| `TEN_KHOP` (5 tên) | `dong_hoc_v2.py:56` | lọc `/joint_states`, đặt `joint_names` |
| `tao_trajectory(ds_q5, ds_thoi_gian)` | `ik_node.py:46` | dựng message đủ 5 khớp |
| Pattern đọc `/joint_states` | `ik_node.py:29-32` | lặp lại y hệt trong `cb_joint` |

Tiền lệ import chéo giữa node: `ve_hinh.py:23` đã `from canhtay_arm.ik_node import tao_trajectory`.

---

## File Structure

```
ros2_ws/src/canhtay_arm/
  canhtay_arm/bang_khop.py     # TẠO MỚI - 3 tầng: ham thuan / node ROS / GUI tkinter
  test/test_bang_khop.py       # TẠO MỚI - pytest thuần + 1 smoke test GUI (skip neu khong co DISPLAY)
  setup.py                     # SỬA - them entry point 'bang_khop'
  package.xml                  # SỬA - them exec_depend python3-tk
  README.md                    # SỬA - them muc "6. Bang chinh tung khop"
```

Một file `bang_khop.py` là đúng mức: ~170 dòng, ba tầng tách bằng class/hàm rõ ràng, và tách file ra sẽ phải import vòng vèo mà không được gì. Repo cũng đang theo kiểu "một node một file".

---

## Task 1: Hàm thuần — giới hạn khớp và chuỗi toạ độ điểm cuối

**Files:**
- Create: `ros2_ws/src/canhtay_arm/canhtay_arm/bang_khop.py`
- Create: `ros2_ws/src/canhtay_arm/test/test_bang_khop.py`

**Interfaces:**
- Consumes: `fk`, `GIOI_HAN`, `TEN_KHOP` từ `canhtay_arm.dong_hoc_v2`
- Produces: `gioi_han_do(j) -> (float, float)` (độ); `kep_do(j, goc_do) -> float` (độ, đã kẹp); `chuoi_diem_cuoi(q5) -> str`; hằng `R2D`, `D2R`

- [ ] **Step 1: Viết test trước (sẽ fail)**

Tạo `ros2_ws/src/canhtay_arm/test/test_bang_khop.py`:

```python
"""
Test bang chinh khop. Cac test ham thuan khong can ROS chay va khong can man hinh;
rieng test smoke GUI tu bo qua khi khong co DISPLAY.
Chay: python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v
"""
import os
import re

import numpy as np
import pytest

from canhtay_arm.bang_khop import gioi_han_do, kep_do, chuoi_diem_cuoi


def test_gioi_han_khop_1_doi_ra_do():
    lo, hi = gioi_han_do(0)
    assert lo == pytest.approx(-80.0)
    assert hi == pytest.approx(90.0)


def test_khop_2_bi_khoa_dai_bang_khong():
    assert gioi_han_do(1) == pytest.approx((0.0, 0.0))


def test_gioi_han_lay_tu_GIOI_HAN_khong_chep_tay():
    """Moi khop deu phai khop voi GIOI_HAN trong dong_hoc_v2 (nguon su that duy nhat)."""
    from canhtay_arm.dong_hoc_v2 import GIOI_HAN
    for j, (lo, hi) in GIOI_HAN.items():
        assert gioi_han_do(j) == pytest.approx((np.degrees(lo), np.degrees(hi)))


def test_kep_do_cat_gia_tri_ngoai_han():
    assert kep_do(2, 999.0) == pytest.approx(136.0)     # joint_3 max = 136 do
    assert kep_do(2, -999.0) == pytest.approx(-38.0)    # joint_3 min = -38 do
    assert kep_do(2, 10.0) == pytest.approx(10.0)       # trong han -> giu nguyen


def test_chuoi_diem_cuoi_tai_home():
    """q = 0 -> tool0 = (0, -0.54175, 0.1905) theo bang DH."""
    s = chuoi_diem_cuoi(np.zeros(5))
    so = [float(x) for x in re.findall(r'[-+]\d+\.\d+', s)]
    assert so == pytest.approx([0.0, -0.54175, 0.1905], abs=1e-4)


def test_chuoi_diem_cuoi_doi_khi_xoay_khop_1():
    """Xoay joint_1 90 do -> tay quay sang truc X, y ve 0."""
    q = np.zeros(5)
    q[0] = np.pi / 2
    so = [float(x) for x in re.findall(r'[-+]\d+\.\d+', chuoi_diem_cuoi(q))]
    assert so == pytest.approx([0.54175, 0.0, 0.1905], abs=1e-4)


def test_khop_5_khong_doi_vi_tri_diem_cuoi():
    """joint_5 la roll quanh chinh truc dung cu -> keo slider q5 khong doi X/Y/Z.
    So sanh SO da tach ra, khong so sanh chuoi: sai so 1e-17 co the lat dau '+0.0000'/'-0.0000'."""
    q = np.zeros(5)
    q[4] = np.pi / 3
    so_q5 = [float(x) for x in re.findall(r'[-+]\d+\.\d+', chuoi_diem_cuoi(q))]
    so_0 = [float(x) for x in re.findall(r'[-+]\d+\.\d+', chuoi_diem_cuoi(np.zeros(5)))]
    assert so_q5 == pytest.approx(so_0, abs=1e-9)
```

- [ ] **Step 2: Chạy test cho chắc là fail**

```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && source install/setup.bash
python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v
```
Expected: FAIL — `ModuleNotFoundError: No module named 'canhtay_arm.bang_khop'`

- [ ] **Step 3: Viết phần đầu `bang_khop.py` (docstring + import + 3 hàm thuần)**

Tạo `ros2_ws/src/canhtay_arm/canhtay_arm/bang_khop.py`:

```python
"""
BANG CHINH TUNG KHOP (tkinter) + O HIEN TOA DO DIEM CUOI tool0.

Keo slider mot khop -> gui JointTrajectory 1 diem du ca 5 khop toi
/arm_controller/joint_trajectory -> robot trong Gazebo chay that (co vat ly).
O toa do hien VI TRI DO DUOC, khong phai vi tri mong muon: doc /joint_states do
joint_state_broadcaster phat, chay FK giai tich (dong_hoc_v2.fk) roi lay cot dich [:3, 3].
Vi vay khi dang chay, so trong o chay dan toi gia tri moi (do tre cua bo dieu khien).

LUU Y ve so khop: chuoi dong hoc toi tool0 chi co 5 khop joint_1..joint_5.
  - joint_2 KHOA CUNG = 0 (GIOI_HAN[1] = (0, 0)) -> slider de disabled, keo khong duoc.
  - joint_5 la roll quanh chinh truc dung cu -> keo no KHONG doi X/Y/Z (dung vat ly, khong phai loi).
  - joint_6 la gripper, controller rieng, ngoai chuoi toi tool0 -> khong co trong bang nay.

Chay:  ros2 launch canhtay_arm gazebo.launch.py                              # terminal 1
       ros2 run canhtay_arm bang_khop --ros-args -p use_sim_time:=true       # terminal 2
Tham so: thoi_gian (giay de toi goc moi, mac dinh 0.5).
"""
import tkinter as tk

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from canhtay_arm.dong_hoc_v2 import fk, GIOI_HAN, TEN_KHOP
from canhtay_arm.ik_node import tao_trajectory

R2D = 180.0 / np.pi
D2R = np.pi / 180.0
NHIP_MS = 50            # chu ky vong nhip GUI (ms) -> toi da 20 lenh/giay xuong controller


def gioi_han_do(j):
    """Gioi han khop j (0..4) doi tu radian (GIOI_HAN) ra do."""
    lo, hi = GIOI_HAN[j]
    return lo * R2D, hi * R2D


def kep_do(j, goc_do):
    """Kep goc (do) vao trong gioi han cua khop j - dung khi nguoi dung GO so vao o nhap."""
    lo, hi = gioi_han_do(j)
    return float(min(max(float(goc_do), lo), hi))


def chuoi_diem_cuoi(q5):
    """Chuoi hien thi toa do tool0 (m) ung voi 5 goc khop q5 (rad)."""
    p = fk(q5)[:3, 3]
    return f'X = {p[0]:+.4f}      Y = {p[1]:+.4f}      Z = {p[2]:+.4f}      (m)'
```

- [ ] **Step 4: Chạy test cho chắc là pass**

```bash
python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v
```
Expected: PASS 7 test.

- [ ] **Step 5: Commit**

```bash
cd /home/ncd/learnspaces/robot
git add ros2_ws/src/canhtay_arm/canhtay_arm/bang_khop.py ros2_ws/src/canhtay_arm/test/test_bang_khop.py
git commit -m "Bang chinh khop: ham thuan gioi_han_do / kep_do / chuoi_diem_cuoi"
```

---

## Task 2: Node ROS `BangKhop` — gửi lệnh khớp, đọc `/joint_states`

**Files:**
- Modify: `ros2_ws/src/canhtay_arm/canhtay_arm/bang_khop.py` (thêm class `BangKhop` sau các hàm thuần)
- Modify: `ros2_ws/src/canhtay_arm/test/test_bang_khop.py` (thêm test message)

**Interfaces:**
- Consumes: `tao_trajectory` (`ik_node.py:46`), `TEN_KHOP`
- Produces: `BangKhop(Node)` với thuộc tính `q_do` (ndarray 5, rad — góc đo được), `co_do` (bool — đã nhận `/joint_states` chưa) và phương thức `gui_lenh(q5)`

- [ ] **Step 1: Viết test trước (sẽ fail)**

Thêm vào cuối `test/test_bang_khop.py`:

```python
def test_lenh_gui_di_du_ca_5_khop():
    """arm_controller dat allow_partial_joints_goal: false -> thieu khop la controller tu choi."""
    from canhtay_arm.ik_node import tao_trajectory
    from canhtay_arm.dong_hoc_v2 import TEN_KHOP
    traj = tao_trajectory([np.deg2rad([10.0, 0.0, 20.0, -30.0, 5.0])], [0.5])
    assert list(traj.joint_names) == TEN_KHOP
    assert len(traj.points) == 1
    assert len(traj.points[0].positions) == 5
    assert traj.points[0].positions[2] == pytest.approx(np.deg2rad(20.0))


def test_node_doc_duoc_joint_states():
    """cb_joint phai loc dung theo ten khop, bo qua cac joint mimic cua gripper."""
    import rclpy
    from sensor_msgs.msg import JointState
    from canhtay_arm.bang_khop import BangKhop

    rclpy.init()
    node = BangKhop()
    try:
        assert node.co_do is False
        msg = JointState()
        msg.name = ['joint_1', 'joint_3', 'joint_6', 'joint_ngon_1']   # co ca joint ngoai chuoi
        msg.position = [0.5, 1.0, 0.9, -0.9]
        node.cb_joint(msg)
        assert node.co_do is True
        assert node.q_do[0] == pytest.approx(0.5)
        assert node.q_do[2] == pytest.approx(1.0)
        assert node.q_do[1] == pytest.approx(0.0)      # joint_2 khong co trong msg -> giu 0
    finally:
        node.destroy_node()
        rclpy.shutdown()
```

- [ ] **Step 2: Chạy test cho chắc là fail**

```bash
python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v -k "5_khop or joint_states"
```
Expected: `test_lenh_gui_di_du_ca_5_khop` PASS (dùng hàm sẵn có), `test_node_doc_duoc_joint_states` FAIL với `ImportError: cannot import name 'BangKhop'`.

- [ ] **Step 3: Thêm class `BangKhop` vào `bang_khop.py`**

Chèn ngay sau hàm `chuoi_diem_cuoi`:

```python
class BangKhop(Node):
    """Phan ROS cua bang: gui goc khop xuong arm_controller, doc goc that tu /joint_states."""

    def __init__(self):
        super().__init__('bang_khop')
        self.declare_parameter('thoi_gian', 0.5)
        self.q_do = np.zeros(5)        # goc DO DUOC (rad), cap nhat tu /joint_states
        self.co_do = False             # da nhan duoc ban tin /joint_states nao chua
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint, 10)
        self.get_logger().info('bang_khop san sang - keo slider de dieu khien Gazebo')

    def cb_joint(self, msg):
        for ten, goc in zip(msg.name, msg.position):
            if ten in TEN_KHOP:
                self.q_do[TEN_KHOP.index(ten)] = goc
                self.co_do = True

    def gui_lenh(self, q5):
        """Gui 1 diem JointTrajectory (du ca 5 khop - arm_controller khong nhan thieu khop)."""
        t = self.get_parameter('thoi_gian').value
        self.pub.publish(tao_trajectory([q5], [t]))
```

- [ ] **Step 4: Chạy test cho chắc là pass**

```bash
python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v
```
Expected: PASS 9 test.

- [ ] **Step 5: Commit**

```bash
git add ros2_ws/src/canhtay_arm/canhtay_arm/bang_khop.py ros2_ws/src/canhtay_arm/test/test_bang_khop.py
git commit -m "Bang chinh khop: node ROS gui JointTrajectory + doc /joint_states"
```

---

## Task 3: Giao diện tkinter — 5 slider + ô toạ độ điểm cuối

**Files:**
- Modify: `ros2_ws/src/canhtay_arm/canhtay_arm/bang_khop.py` (thêm class `GiaoDien` + `main()`)
- Modify: `ros2_ws/src/canhtay_arm/test/test_bang_khop.py` (thêm smoke test GUI)

**Interfaces:**
- Consumes: `BangKhop`, `gioi_han_do`, `kep_do`, `chuoi_diem_cuoi`, `NHIP_MS`
- Produces: `GiaoDien(node, root)` với `bien` (list 5 `tk.DoubleVar`, đơn vị độ), `thanh` (list 5 `tk.Scale`), `q_lenh() -> ndarray(5)` (rad), `nhip()`; và `main()` cho entry point

**Thiết kế vòng nhịp (quan trọng — đọc trước khi code):** không dùng callback `command=` của Scale để gửi lệnh. Thay vào đó `nhip()` chạy mỗi 50 ms: quay ROS một vòng → đồng bộ slider lần đầu → **so** giá trị slider với lệnh đã gửi lần trước, khác thì mới gửi. Cách này cho 3 thứ miễn phí: tự giới hạn 20 lệnh/giây, **không gửi gì lúc khởi động** (robot đứng yên, không giật về home), và đồng bộ slider lần đầu không vô tình đẩy robot đi.

**Hai chỗ Tk hay giở chứng — nếu gặp thì xử lý thế này, đừng loay hoay:**
1. `tk.Scale(from_=0.0, to=0.0)` cho `joint_2` (dải rỗng vì khớp bị khoá). Nếu Tk báo lỗi hoặc vẽ hỏng, đổi thành `from_=0.0, to=1.0` **và giữ nguyên** `state='disabled'` — slider vẫn không kéo được, nhãn vẫn `KHOA = 0`, `kep_do(1, ...)` vẫn kẹp về 0 nên lệnh gửi đi không đổi.
2. Dùng chung một `tk.DoubleVar` cho cả `Scale` và `Entry`: trong lúc gõ dở (ví dụ vừa gõ mỗi dấu `-`), nội dung var không parse được thành số. `q_lenh()` và `khi_go_so()` đã bắt `tk.TclError` cho việc này. Nếu **Tk vẫn ném lỗi từ bên trong Scale**, tách ra: `Entry` dùng `tk.StringVar` riêng, chỉ ghi ngược vào `DoubleVar` khi bấm Enter (trong `khi_go_so`), và trong `nhip()` cập nhật lại `StringVar` từ `DoubleVar` khi hai bên lệch nhau.

- [ ] **Step 1: Viết test trước (sẽ fail)**

Thêm vào cuối `test/test_bang_khop.py`:

```python
@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='khong co man hinh X -> bo qua test GUI')
def test_dung_duoc_bang_5_slider():
    import tkinter as tk
    import rclpy
    from canhtay_arm.bang_khop import BangKhop, GiaoDien

    rclpy.init()
    root = tk.Tk()
    root.withdraw()                     # khong hien cua so that khi chay test
    node = BangKhop()
    try:
        gd = GiaoDien(node, root)
        assert len(gd.thanh) == 5, 'phai co dung 5 slider joint_1..joint_5'
        assert str(gd.thanh[1]['state']) == 'disabled', 'joint_2 bi khoa -> slider phai disabled'

        # keo slider joint_1 sang 30 do -> q_lenh doi ra radian
        gd.bien[0].set(30.0)
        assert gd.q_lenh()[0] == pytest.approx(np.deg2rad(30.0))

        # khoi dong khong duoc gui lenh nao (robot phai dung yen)
        assert gd.q_gui == pytest.approx(np.zeros(5))
    finally:
        node.destroy_node()
        root.destroy()
        rclpy.shutdown()


@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='khong co man hinh X -> bo qua test GUI')
def test_dong_bo_lan_dau_khong_day_robot():
    """Lan dau nhan /joint_states: slider nhay ve tu the that, va KHONG gui lenh nguoc lai."""
    import tkinter as tk
    import rclpy
    from sensor_msgs.msg import JointState
    from canhtay_arm.bang_khop import BangKhop, GiaoDien

    rclpy.init()
    root = tk.Tk()
    root.withdraw()
    node = BangKhop()
    try:
        gd = GiaoDien(node, root)
        msg = JointState()
        msg.name = ['joint_1', 'joint_3']
        msg.position = [np.deg2rad(45.0), np.deg2rad(20.0)]
        node.cb_joint(msg)
        gd.dong_bo_lan_dau()
        assert gd.bien[0].get() == pytest.approx(45.0, abs=0.2)
        assert gd.q_gui[0] == pytest.approx(gd.q_lenh()[0])   # coi nhu da gui -> nhip se khong gui
        assert gd.da_dong_bo is True
    finally:
        node.destroy_node()
        root.destroy()
        rclpy.shutdown()
```

- [ ] **Step 2: Chạy test cho chắc là fail**

```bash
python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v -k "slider or dong_bo"
```
Expected: FAIL — `ImportError: cannot import name 'GiaoDien'`

- [ ] **Step 3: Thêm class `GiaoDien` và `main()` vào cuối `bang_khop.py`**

```python
class GiaoDien:
    """Cua so tkinter: 5 hang slider + o toa do diem cuoi. Chay ROS bang vong nhip after()."""

    def __init__(self, node, root):
        self.node = node
        self.root = root
        self.bien = []          # tk.DoubleVar cho tung khop, don vi DO
        self.thanh = []         # tk.Scale tuong ung
        self.da_dong_bo = False

        root.title('Bang chinh tung khop - canh tay v2')
        khung = tk.Frame(root, padx=12, pady=10)
        khung.pack(fill='both', expand=True)

        tk.Label(khung, text='Keo slider (hoac go so roi Enter) de dieu khien canh tay trong Gazebo',
                 fg='#444').grid(row=0, column=0, columnspan=4, sticky='w', pady=(0, 8))

        for j, ten in enumerate(TEN_KHOP):
            lo, hi = gioi_han_do(j)
            khoa = (hi - lo) < 1e-9                     # joint_2: dai bang 0 -> khoa cung
            var = tk.DoubleVar(value=0.0)
            self.bien.append(var)

            tk.Label(khung, text=f'q{j + 1}  {ten}', width=14, anchor='w').grid(row=j + 1, column=0, sticky='w')
            thanh = tk.Scale(khung, from_=lo, to=hi, resolution=0.5, orient='horizontal',
                             length=300, variable=var, showvalue=False,
                             state=('disabled' if khoa else 'normal'))
            thanh.grid(row=j + 1, column=1, padx=6)
            self.thanh.append(thanh)

            o_nhap = tk.Entry(khung, width=8, justify='right', textvariable=var,
                              state=('disabled' if khoa else 'normal'))
            o_nhap.grid(row=j + 1, column=2)
            o_nhap.bind('<Return>', lambda _e, jj=j: self.khi_go_so(jj))

            chu_thich = 'KHOA = 0' if khoa else f'do   ({lo:.0f} .. {hi:.0f})'
            tk.Label(khung, text=chu_thich, fg=('#b00' if khoa else '#444'),
                     anchor='w', width=20).grid(row=j + 1, column=3, sticky='w', padx=(6, 0))

        tk.Frame(khung, height=2, bg='#ccc').grid(row=6, column=0, columnspan=4, sticky='ew', pady=10)
        tk.Label(khung, text='DIEM CUOI (tool0) - do duoc tu /joint_states:',
                 font=('TkDefaultFont', 10, 'bold')).grid(row=7, column=0, columnspan=4, sticky='w')
        self.o_toa_do = tk.Label(khung, text='(dang cho /joint_states ...)', font=('TkFixedFont', 12),
                                 fg='#060', anchor='w')
        self.o_toa_do.grid(row=8, column=0, columnspan=4, sticky='w', pady=(4, 0))

        self.q_gui = self.q_lenh()      # = 0 -> khoi dong KHONG gui lenh nao, tay dung yen

    def q_lenh(self):
        """5 goc dang dat tren slider, doi ra radian."""
        q = np.zeros(5)
        for j, var in enumerate(self.bien):
            try:
                q[j] = kep_do(j, var.get()) * D2R
            except tk.TclError:         # dang go do dang (vd moi go dau '-') -> giu goc do duoc
                q[j] = self.node.q_do[j]
        return q

    def khi_go_so(self, j):
        """Nguoi dung go so vao o nhap roi Enter -> kep vao gioi han."""
        try:
            v = self.bien[j].get()
        except tk.TclError:
            v = self.node.q_do[j] * R2D
        self.bien[j].set(round(kep_do(j, v), 1))

    def dong_bo_lan_dau(self):
        """Lan dau nhan duoc /joint_states: keo slider ve dung tu the that cua robot,
        va coi nhu da gui lenh do -> nhip se khong day robot di dau ca."""
        if self.da_dong_bo or not self.node.co_do:
            return
        for j, var in enumerate(self.bien):
            var.set(round(kep_do(j, self.node.q_do[j] * R2D), 1))
        self.q_gui = self.q_lenh()
        self.da_dong_bo = True

    def nhip(self):
        """Mot nhip 50 ms: quay ROS, gui lenh neu slider vua doi, cap nhat o toa do."""
        rclpy.spin_once(self.node, timeout_sec=0)
        self.dong_bo_lan_dau()

        q = self.q_lenh()
        if np.any(np.abs(q - self.q_gui) > 1e-6):
            self.node.gui_lenh(q)
            self.q_gui = q

        if self.node.co_do:
            self.o_toa_do.config(text=chuoi_diem_cuoi(self.node.q_do))
        else:
            self.o_toa_do.config(text='(chua co /joint_states - da chay gazebo.launch.py chua?)')

        self.root.after(NHIP_MS, self.nhip)


def main():
    rclpy.init()
    node = BangKhop()
    root = tk.Tk()
    gd = GiaoDien(node, root)
    try:
        gd.nhip()
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

- [ ] **Step 4: Chạy test cho chắc là pass**

```bash
python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v
```
Expected: PASS 11 test (hoặc 9 pass + 2 skip nếu chạy nơi không có `DISPLAY`).

- [ ] **Step 5: Commit**

```bash
git add ros2_ws/src/canhtay_arm/canhtay_arm/bang_khop.py ros2_ws/src/canhtay_arm/test/test_bang_khop.py
git commit -m "Bang chinh khop: giao dien tkinter 5 slider + o toa do diem cuoi"
```

---

## Task 4: Đăng ký node + dependency + README

**Files:**
- Modify: `ros2_ws/src/canhtay_arm/setup.py:28-32` (entry_points)
- Modify: `ros2_ws/src/canhtay_arm/package.xml:10-25` (exec_depend)
- Modify: `ros2_ws/src/canhtay_arm/README.md` (thêm mục chạy, sau mục "5. Ve hinh")
- Modify: `ros2_ws/src/canhtay_arm/test/test_bang_khop.py` (thêm test đăng ký)

**Interfaces:**
- Consumes: `main()` từ Task 3
- Produces: lệnh `ros2 run canhtay_arm bang_khop`

- [ ] **Step 1: Viết test trước (sẽ fail)**

Thêm vào cuối `test/test_bang_khop.py`:

```python
GOC_GOI = os.path.join(os.path.dirname(__file__), '..')


def test_setup_py_dang_ky_entry_point():
    """Khong co dong nay thi 'ros2 run canhtay_arm bang_khop' bao khong tim thay."""
    noi_dung = open(os.path.join(GOC_GOI, 'setup.py')).read()
    assert 'bang_khop = canhtay_arm.bang_khop:main' in noi_dung


def test_package_xml_khai_bao_tkinter():
    """tkinter khong phai thu vien chuan cai san moi noi -> phai khai bao python3-tk."""
    noi_dung = open(os.path.join(GOC_GOI, 'package.xml')).read()
    assert '<exec_depend>python3-tk</exec_depend>' in noi_dung


def test_readme_co_huong_dan_chay_bang():
    noi_dung = open(os.path.join(GOC_GOI, 'README.md')).read()
    assert 'ros2 run canhtay_arm bang_khop' in noi_dung
```

- [ ] **Step 2: Chạy test cho chắc là fail**

```bash
python3 -m pytest src/canhtay_arm/test/test_bang_khop.py -v -k "setup_py or package_xml or readme"
```
Expected: FAIL cả 3.

- [ ] **Step 3: Sửa 3 file**

`setup.py` — thêm 1 dòng vào `console_scripts` (giữ nguyên thứ tự alphabet không bắt buộc, đặt trên `fk_node` cho dễ thấy):

```python
    entry_points={
        'console_scripts': [
            'bang_khop = canhtay_arm.bang_khop:main',
            'fk_node = canhtay_arm.fk_node:main',
            'ik_node = canhtay_arm.ik_node:main',
            've_hinh = canhtay_arm.ve_hinh:main',
        ],
    },
```

`package.xml` — thêm 1 dòng ngay sau `<exec_depend>rclpy</exec_depend>`:

```xml
  <exec_depend>python3-tk</exec_depend>
```

`README.md` — thêm mục mới ngay sau mục "**5. Ve hinh + do sai so (3 quy dao):**" (trước mục "## Gia dinh / ghi chu"):

````markdown
**6. Bảng chỉnh từng khớp (tkinter) + ô toạ độ điểm cuối:**
```bash
ros2 launch canhtay_arm gazebo.launch.py                              # terminal 1
ros2 run canhtay_arm bang_khop --ros-args -p use_sim_time:=true       # terminal 2
```
Cửa sổ có 5 slider `joint_1..joint_5` (kéo, hoặc gõ số vào ô bên phải rồi Enter) và một ô
hiện **toạ độ `tool0` đo được**: node đọc `/joint_states` do `joint_state_broadcaster` phát
rồi chạy FK giải tích, nên số trong ô **chạy dần** tới giá trị mới đúng như robot đang chuyển
động, không nhảy tức thì.

Ba điểm dễ tưởng là lỗi nhưng đúng vật lý:
- `joint_2` bị **khoá cứng = 0** (`GIOI_HAN[1] = (0, 0)`) → slider để `disabled`, kéo không được.
- Kéo `joint_5` **không đổi** X/Y/Z — nó là roll quanh chính trục dụng cụ.
- Lúc mới mở bảng, tay **đứng yên**: bảng chỉ gửi lệnh khi có slider đổi giá trị, và lần đầu
  nhận `/joint_states` thì slider tự nhảy về đúng tư thế hiện tại của robot.

Tham số `thoi_gian` (mặc định 0.5 s) là thời gian controller đi tới góc mới — giảm cho tay
bám nhanh hơn, tăng cho mượt hơn:
```bash
ros2 run canhtay_arm bang_khop --ros-args -p use_sim_time:=true -p thoi_gian:=1.0
```
````

- [ ] **Step 4: Build lại rồi chạy toàn bộ test**

```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws
colcon build --symlink-install --packages-select canhtay_arm
source install/setup.bash
python3 -m pytest src/canhtay_arm/test -v
```
Expected: toàn bộ test cũ vẫn PASS + 14 test của `test_bang_khop.py` PASS. Kiểm entry point có thật:
```bash
ros2 run canhtay_arm bang_khop --help 2>&1 | head -3     # khong duoc bao 'No executable found'
```

- [ ] **Step 5: Commit**

```bash
git add ros2_ws/src/canhtay_arm/setup.py ros2_ws/src/canhtay_arm/package.xml \
        ros2_ws/src/canhtay_arm/README.md ros2_ws/src/canhtay_arm/test/test_bang_khop.py
git commit -m "Dang ky node bang_khop (entry point, python3-tk, README)"
```

---

## Task 5: Kiểm chứng end-to-end trên Gazebo

**Files:** không sửa code — chạy tay, ghi số liệu thật vào README nếu lệch mong đợi.

- [ ] **Step 1: Mở Gazebo**

```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws && source install/setup.bash
ros2 launch canhtay_arm gazebo.launch.py
```
Đợi tới khi `ros2 control list_controllers` (terminal khác) báo `joint_state_broadcaster`,
`arm_controller`, `gripper_controller` đều `active`.

- [ ] **Step 2: Mở bảng, kiểm 5 việc**

```bash
ros2 run canhtay_arm bang_khop --ros-args -p use_sim_time:=true
```

Kiểm đúng thứ tự, tick từng cái:
1. Cửa sổ hiện **5 slider**; `joint_2` xám (disabled), nhãn đỏ `KHOA = 0`.
2. Ô toạ độ hiện `X = +0.0000   Y = -0.5418   Z = +0.1905` (± vài chục µm) — khớp giá trị home trong bảng DH.
3. Tay **đứng yên** lúc mở bảng (không giật về đâu cả).
4. Kéo `joint_1` sang ~45° → tay trong Gazebo quay, số trong ô **chạy dần** rồi dừng ở giá trị mới.
5. Kéo `joint_5` → tay xoay cổ tay nhưng X/Y/Z trong ô **không đổi** (đúng: roll quanh trục dụng cụ).

- [ ] **Step 3: Đối chiếu số bằng TF (nguồn độc lập)**

Để slider ở một tư thế bất kỳ (ví dụ `q1 = 45`, `q3 = 20`, `q4 = -30`), rồi terminal khác:

```bash
ros2 run tf2_ros tf2_echo base_link tool0
```
Expected: 3 số `Translation` trùng ô toạ độ trên bảng tới ~1e-3 m. (Sai khác lớn hơn ⇒ FK
hoặc thứ tự khớp sai — quay lại Task 1/2, **không** chỉnh số cho khớp.)

- [ ] **Step 4: Kiểm không làm hỏng node cũ**

```bash
ros2 run canhtay_arm ve_hinh --ros-args -p use_sim_time:=true -p hinh:=so_6
```
Expected: vẫn vẽ và in bảng sai số như trước (bảng `bang_khop` nếu còn mở sẽ **không** cướp
quyền vì nó chỉ gửi khi slider đổi — nhưng nên **đóng bảng** trước khi chạy `ve_hinh` để hai
node không cùng ra lệnh cho `arm_controller`). Ghi chú điều này vào README nếu chưa có.

- [ ] **Step 5: Commit phần README bổ sung (nếu có sửa)**

```bash
git add ros2_ws/src/canhtay_arm/README.md
git commit -m "README: ghi chu kiem chung bang_khop tren Gazebo"
```

---

## Verification

Chạy đủ 3 mức, từ rẻ tới đắt:

**1. Test tự động (không cần Gazebo, ~5 giây):**
```bash
source /opt/ros/jazzy/setup.bash && cd /home/ncd/learnspaces/robot/ros2_ws
colcon build --symlink-install --packages-select canhtay_arm && source install/setup.bash
python3 -m pytest src/canhtay_arm/test -v
```
Đạt khi: toàn bộ test cũ vẫn xanh + 14 test mới trong `test_bang_khop.py` xanh (2 test GUI sẽ
`skip` nếu chạy nơi không có `DISPLAY` — máy này có `DISPLAY=:1` nên phải chạy thật).

**2. Kiểm nhanh không cần GUI:**
```bash
ros2 run canhtay_arm bang_khop --help 2>&1 | head -3      # entry point ton tai
ros2 topic info /arm_controller/joint_trajectory          # dung topic dang dung
```

**3. End-to-end trên Gazebo:** làm hết Task 5 — mốc quyết định là **Step 3**: toạ độ trên bảng
phải trùng `tf2_echo base_link tool0` tới ~1e-3 m ở một tư thế bất kỳ. Đây là đối chiếu hai
nguồn độc lập (FK numpy tự viết vs TF của `robot_state_publisher` dựng từ URDF), nên trùng
nghĩa là cả bảng lẫn chuỗi động học đều đúng.

**Tiêu chí hoàn thành** (bám sát 2 yêu cầu gốc):
- [ ] Có bảng chỉnh được **từng khớp** → 5 slider, kéo tới đâu robot trong Gazebo chạy tới đó.
- [ ] Trên bảng đó có **ô hiện toạ độ điểm cuối** → X/Y/Z của `tool0`, đo được, khớp TF.
