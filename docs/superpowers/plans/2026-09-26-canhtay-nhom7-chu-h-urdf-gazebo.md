# canhtay_nhom7 — chữ H khớp 3–4, lật motor 2/3, URDF + Gazebo + gói gửi bạn — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> **Riêng repo này (memory của user):** chạy cả plan bằng **đúng 1 subagent, tuần tự**, bắt nó dán output thật; có **1 điểm dừng** sau Task 3 (user xem ảnh FreeCAD trước khi sang ROS 2 — resume đúng subagent đó bằng SendMessage); cuối cùng người điều phối **tự chạy lại** test + xem ảnh (Task 8).

**Goal:** Từ `canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd` (bản v1) dựng bản `canhtay_nhom7_h.FCStd`: bỏ ống `1-1`, nối motor 3–4 bằng **chữ H thật** (2 chữ U đế-với-đế) để khớp 4 xoay được, lật motor 2 và 3 (đầu horn quay về phía bạc cũ); rồi xuất URDF + Gazebo + node đọc toạ độ điểm cuối **từ plugin Gazebo** + gói gửi bạn (chỉ định nghĩa topic/msg), tất cả trong `canhtay_nhom7/`.

**Architecture:** Hai tầng. (1) FreeCAD: `dung_nhom7_h.py` đo trên v1 rồi áp phép biến đổi CỨNG lên `Placement` theo nhóm chi tiết (giống `dung_nhom7.py`), chép bracket/horn/ốc sẵn có cho chữ H mới, quét va chạm để ra tầm khớp hình học, ghi JSON báo cáo. (2) ROS 2: `xuat_ros2_nhom7.py` (FreeCAD) chia 7 link, xuất STL/quán tính/URDF/`khop.json` vào gói `canhtay_nhom7` (ament_python) có Gazebo (`gz_ros2_control`, `arm_controller` 6 khớp) + plugin `PosePublisher` + node `tcp_gazebo`. Không có bảng DH ở đâu cả.

**Tech Stack:** FreeCAD 1.1 snap (`freecad.cmd`/`freecad`), module có sẵn `canhtay_moi/script/{doc_kit,xuat_ros2,tinh_quan_tinh,dung_kit}.py`, `canhtay_nhom7/script/hinh_hoc.py`; ROS 2 Jazzy + Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`, `joint_trajectory_controller`), `colcon`, `pytest`.

**Spec:** phần *Context* + *Quyết định đã chốt* ngay dưới (tin nhắn user 26/09/2026 + 4 câu trả lời AskUserQuestion) và `canhtay_moi/TONG_QUAN_GUI_BAN.md` (mẫu cần làm giống).

---

## Context

Bản v1 (`canhtay_nhom7.FCStd`) treo motor 5 dưới motor 4 bằng holder, nên horn motor 4 không kéo gì — **khớp 4 chết**. User muốn:

1. Bỏ ống nối motor 3 → 4 (`1-1`, Ø12×50), nối bằng cách giống motor 2 → 3 (**2 chữ U ngược thành chữ H**) để motor 4 xoay được.
2. Motor 2 và 3 **đổi hướng cho nhau**: giữ chỗ, xoay quanh trục Z (của motor 1) để đầu motor (horn) quay về phía bạc đạn/vòng bi.
3. Làm URDF, Gazebo, **node đọc toạ độ điểm cuối từ plugin Gazebo** (không qua động học), topic điều khiển từng khớp / đọc góc từng khớp / đọc toạ độ điểm cuối — **giống `canhtay_moi`** nhưng khớp với cánh tay nhom7.

### Đã đo (chỉ đọc, file v1, hệ robot mm, gốc trên trục khớp 1, +Z lên)

| Thứ | Số đo |
|---|---|
| Chuỗi v1 | motor 2 (horn −Y, trục khớp 2 qua (−10.81, ·, 92.60)) → chữ H `bracket-2`+`bracket-3` → **trục** motor 3 (horn +Y, (−10.81, ·, 194.58)); thân motor 3 → holder 3 → `3. Angle bracket-2` (chữ L) → đĩa `-5` → ống `1-1` → đĩa `-8` → `3. Angle bracket-1` → holder 4 + motor 4 (horn +Y, (119.52, ·, 201.42)) → holder 5 + motor 5 → gripper |
| Vì sao không đặt được H thứ 2 lên trục motor 3 | trục motor 3 đã bị càng chữ U trên của cột kẹp (horn 3 + bạc) |
| Lỗ bắt | đế chữ U `mid link servo bracket`: Ø8 + **4×Ø2 (M2) bán kính 6 mm** · đế holder: Ø8 + 4×Ø3 (M3) bán kính 7 mm (**không khớp** đế U) · chữ L: chân đứng Ø8 + 4×M2 r6 (**khớp đế U**), chân nằm Ø8 + 4×M3 r7 (khớp holder) |
| U kit | 2 càng giống hệt nhau (Ø8 + 4×Ø2), cách 57 mm, dài 65; trục cách mặt đế 50 mm |
| Ốc nối | đế-đế bracket-2/3: `pan cross head_am 1-23…26` + `hex nut style 1_am-14/15/17/18` · horn 2↔càng: `1-18, 1-19` + tán `11, 12` · holder 2↔horn 1: `1-13/14/15/17` + tán `7…10` · L↔holder 3: `1-28…31` · đĩa -5↔L: `1-42…44` · đĩa -8↔L-1: `1-37…40` · L-1↔holder 4: `1-32, 34, 35, 36` · horn 3↔bracket-3: `1-45…48` |
| **Thử bố trí H thật (mô phỏng, không lưu)** | L (kèm holder 3 + motor 3) đặt chân đứng lên đế bracket-2 (hướng `d = −X`): motor 3 **tự lật** (horn −Y), trục khớp 3 về (−10.62, ·, 170.37) → **tay trên 77.8 mm** (v1: 102). bracket-3 (vẫn kẹp motor 3) + U mới đế-đế → **cẳng tay 102 mm** chĩa +X, trục khớp 4 ≈ (91.3, ·, 175.1). Chỉ đụng: L↔bracket-2 3.6 mm³ (mặt trùng số học → chừa khe 0.01 mm) |
| Đặt motor 4 vào U mới theo đúng quan hệ motor 2 ↔ bracket-2, xoay quanh trục cho holder 4 giữ hướng v1 (holder 5 + motor 5 + gripper **dưới**, gripper chĩa +X) | không va chạm tại tư thế base; **khớp 4 quay tự do ≈ −60° … +10°** (bước 10°; + = mũi kìm chúc xuống). Giới hạn do holder 5 dài 60.7 mm > khoảng trong 2 càng U (53 mm), nằm sát 14 mm dưới trục |
| TCP `canhtay_moi` tại base | Gazebo đọc (298.7167, −19.6942, 217.8022) mm; `DIEM_TCP` = điểm hai ngón chạm nhau lấy bằng `distToShape(5. holder-1, 5. holder-2)` |
| ROS | Jazzy có `ros_gz_bridge` (map `gz.msgs.Pose_V` ↔ `tf2_msgs/msg/TFMessage` giữ **tên link**), `gz_ros2_control`, `joint_trajectory_controller`; `canhtay_moi` dùng `arm_controller` 6 khớp, `allow_partial_joints_goal: false`, khớp 5/6 luôn gửi 0.0 |

### Quyết định đã chốt (user trả lời 26/09/2026)

1. **H thật: dời thân motor 3** — tay trên = `bracket-2` → `3. Angle bracket-2` (chữ L, chân đứng áp đế bracket-2) → holder 3 + motor 3 (thân bắt cứng lên tay trên). Cẳng tay = chữ H mới: `bracket-3` (kẹp trục motor 3) + 1 U mới (chép `bracket-2`) đế-đế, U mới kẹp trục motor 4 y như bracket-2 kẹp motor 2. Bỏ ống `1-1`, đĩa `-5`, `-8`, `3. Angle bracket-1`.
2. **Topic điều khiển cả 6 khớp như `canhtay_moi`**: `arm_controller` giữ đủ 6 khớp, mọi lệnh gửi đủ 6 tên, **khớp 5, 6 luôn 0**.
3. **Msg giống `canhtay_moi`** (kiểu chuẩn ROS 2, bản sao `.msg`), đổi tên/nội dung cho khớp nhom7.
4. **Chỉ file `.msg` không có giá trị** (bỏ giá trị mặc định/hằng số trong bản sao); tài liệu vẫn gửi hướng trục + giới hạn min/max như `GOC_KHOP.md`.
5. **(bổ sung 26/09) Khớp 3 dựng thẳng lên ở tư thế base**: thay vì cẳng tay nằm ngang (hạ ~87°), xoay cẳng tay quanh trục khớp 3 cho đường trục 3 → trục 4 **thẳng đứng hướng lên**. Cổ tay + gripper đi theo cẳng tay như khối cứng (gripper chĩa lên).
6. **(bổ sung 26/09) Giới hạn mọi khớp = base 0, xoay ±90°** (cả 6 khớp), không dùng tầm đo kiểu `canhtay_moi/.../GOC_KHOP.md`.

### Lựa chọn của plan (nêu rõ để user duyệt)

- **Lật motor 2** = xoay 180° quanh trục đứng qua tâm 4 ốc bắt holder 2 vào horn 1 (≈ trục khớp 1) → holder 2 vẫn bắt đúng lỗ horn 1. Chữ U đối xứng nên cả phần trên **tịnh tiến** ≈ (+21.4, +24.9, 0) mm (cánh tay dời về trước và sang +Y).
- **Lật motor 3** = chọn hướng đặt chữ L sao cho horn 3 quay ngược v1 (tự ra `d = −X`), không cần tháo holder khỏi chữ L.
- **Cổ tay giữ quan hệ với cẳng tay như v1** (holder 5 + motor 5 + gripper nằm phía holder 4 như v1; khi cẳng tay còn nằm ngang thì gripper chĩa +X), rồi cả cẳng tay + cổ tay xoay lên thẳng đứng (quyết định 5). Hệ quả: **khớp 4 về hình học chỉ quay ≈ −60°…+10°** quanh base (quá đó holder 5 đâm càng U). Phương án lật cổ tay chỉ được ≈ −10°…+30° nên không chọn.
- `/model/canhtay_nhom7/pose` bắc cầu thành `tf2_msgs/msg/TFMessage` (giữ tên link) thay vì `PoseArray` (mất tên, phải đoán `poses[0]` — bẫy của `canhtay_moi`). Node `tcp_gazebo` lọc đúng link `tcp` rồi phát `/tcp_pose` (`PointStamped`).
- Không làm bảng chỉnh khớp (GUI `bang_khop` của `canhtay_moi` phụ thuộc DH/xung — user chưa cho đụng). Không làm RViz launch.
- Giới hạn khớp URDF: **cả 6 khớp ±90°** (quyết định 6). Tầm hình học (quét va chạm) vẫn tính và ghi vào `khop.json` (`tam_hinh_hoc_do`) + README/GOC_KHOP để cảnh báo: Gazebo không kiểm tự va chạm nên sim cho quay đủ ±90°, robot thật thì khớp 4 đâm càng U ngoài ≈ −60°…+10°.

## Global Constraints

- **KHÔNG sửa/ghi file nào trong `canhtay_moi/`** — chỉ đọc + import module từ `canhtay_moi/script/`. **KHÔNG ghi đè `canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd`** (v1): luôn `doc.saveAs(FILE_RA)` sang file mới.
- **Không đụng bảng DH / xung / `xung_base.json`** (thứ tự user: FreeCAD → đo thật → mới DH). Không commit trừ khi user bảo.
- Mọi lệnh chạy từ gốc repo `/home/ncd/learnspaces/robot`.
- Snap FreeCAD **không đọc/ghi được `/tmp` và thư mục ẩn**; trong snap `~` là HOME khác → chỉ dùng đường dẫn tuyệt đối trong repo.
- **Không dùng `freecad.cmd -c "<chuỗi dài>"`** (≥ ~5 KB là crash). Chạy file script.
- `freecad.cmd` **trả exit 0 kể cả khi exception** → luôn grep output (`OK|FAIL|TEST|xception`). Luôn `sys.stdout.flush()`.
- Guard biến môi trường: `NHOM7_MAIN` (build/xuất/chụp), `KIEM_NHOM7` (test). `hinh_hoc` đã pop `KIT_MAIN`.
- `Part.Compound` không có `CenterOfMass` → `hh.tam_khoi()`. `App.Vector.multiply()` sửa tại chỗ → dùng toán tử `*`. Ghép ma trận bằng `hh.nhan(...)`.
- FreeCAD lưu luôn **góc camera** vào file → script GUI phải về toàn cảnh (`viewAxonometric` + `ViewFit`) **trước lần `doc.save()` cuối**.
- Lệnh ROS: mỗi lệnh Bash phải `source /opt/ros/jazzy/setup.bash` (và `source install/setup.bash` sau khi build). Chạy Gazebo thử **luôn** kèm `export ROS_DOMAIN_ID=77 GZ_PARTITION=nhom7_kiem` (máy đang có phiên Claude khác chạy `canhtay_moi`), tắt bằng `kill -- -<pgid>` của chính mình, **không** `pkill gz` bừa.
- Tên hàm/biến tiếng Việt không dấu, comment không dấu như cả repo; tài liệu `.md` tiếng Việt có dấu.

## Review Focus

1. **Mở `canhtay_nhom7_h.FCStd` bằng GUI chỉ thấy mảng xám** (camera lưu cận cảnh) → Task 3 `test_file_mo_len_thay_ca_canh_tay`.
2. **`/tcp_pose` âm thầm lấy nhầm link** (đổi thứ tự mảng, tên có tiền tố `model::`) → Task 5 `test_tcp_gazebo.py` (lọc theo tên, không nhầm `tcp_joint`/`xtcp`) + Task 6 so `/tcp_pose` tại base với TCP đo trên CAD (±2 mm).
3. **Người dùng gửi lệnh chỉ 4 tên khớp** → controller phải từ chối cả lệnh (không trôi khớp 5/6) → Task 6 `kiem_gazebo` gửi lệnh 4 tên, kiểm khớp 4 đứng yên; tài liệu ghi rõ.
4. **Khớp 5/6 trôi khi Gazebo chạy** (bài học `canhtay_moi` 23/09) → Task 5 test `ros2_control` giữ `command_interface` cả 6 khớp; Task 6 kiểm khớp 5, 6 vẫn ≈ 0 sau khi điều khiển khớp 4.
5. **Build lỡ ghi đè v1 hoặc `canhtay_moi/`** → Task 2 `test_file_vao_khong_bi_sua` (md5 v1 lưu trong JSON) + Task 0/8 so md5 `canhtay_moi`.

---

## File Structure

```
canhtay_nhom7/
├── README.md                         ← cập nhật: thêm bản H, hệ quả, ROS 2, gói gửi bạn
├── TONG_QUAN_GUI_BAN.md              ← MỚI (kiểu canhtay_moi/TONG_QUAN_GUI_BAN.md)
├── script/
│   ├── hinh_hoc.py                   ← SỬA: thêm khung, lo_d, mat_phang_xa_nhat, chieu_len_mat, huong_ra, gan_nhat, quet_khop
│   ├── dung_nhom7_h.py               ← MỚI: v1 → canhtay_nhom7_h.FCStd + bao_cao_nhom7_h.json
│   ├── kiem_tra_nhom7_h.py           ← MỚI: test FreeCAD cho bản H + xuất URDF
│   ├── chup_nhom7_h.py               ← MỚI: GUI tô màu, lưu, chụp anh/h_*.png
│   ├── xuat_ros2_nhom7.py            ← MỚI: bản H → meshes/, urdf/canhtay.urdf.xacro, config/khop.json
│   └── xuat_step_nhom7.py            ← MỚI: bản H → goi_gui_ban/freecad/canhtay_nhom7_h.step
├── mo_hinh/  canhtay_nhom7_h.FCStd, bao_cao_nhom7_h.json   (v1 giữ nguyên)
├── anh/      h_*.png
├── ros2/canhtay_nhom7/               ← MỚI: gói ament_python
│   ├── package.xml, setup.py, setup.cfg, resource/canhtay_nhom7
│   ├── canhtay_nhom7/__init__.py, tcp_gazebo.py, kiem_gazebo.py
│   ├── urdf/canhtay.urdf.xacro (sinh), ros2_control.xacro, tcp_gazebo.xacro
│   ├── config/controllers.yaml, khop.json (sinh)
│   ├── launch/gazebo.launch.py, worlds/ban_ve.sdf (chép), meshes/*.stl (sinh)
│   └── test/test_urdf.py, test_tcp_gazebo.py
└── goi_gui_ban/                      ← MỚI: gửi bạn (không code, không URDF/mesh/DH)
    ├── README.md, CAI_DAT.md
    ├── freecad/canhtay_nhom7_h.FCStd, canhtay_nhom7_h.step
    └── gazebo_ros2/TOPIC_DIEU_KHIEN.md, topic.zip, topic/{README.md, GOC_KHOP.md, CHUNG_MINH_TOPIC.md, package.xml, msg/…}
```

---

### Task 0: Chuẩn bị

**Files:** Modify: `.gitignore`

- [ ] **Step 1:** Ghi md5 nguồn để Task 8 so:
  `find canhtay_moi -type f \( -name "*.FCStd" -o -name "*.py" -o -name "*.xacro" -o -name "*.yaml" -o -name "*.md" \) -not -path "*/build/*" -not -path "*/install/*" -not -path "*/log/*" -print0 | sort -z | xargs -0 md5sum > /tmp/claude-1000/-home-ncd-learnspaces-robot/4b35aacc-6efe-40c3-a115-be7217a15c2c/scratchpad/md5_canhtay_moi.txt && md5sum canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd >> /tmp/claude-1000/-home-ncd-learnspaces-robot/4b35aacc-6efe-40c3-a115-be7217a15c2c/scratchpad/md5_canhtay_moi.txt`
  (Lưu ý: phiên Claude khác có thể đang sửa `canhtay_moi/` — Task 8 chỉ kết luận "không phải do mình" bằng cách xem file nào đổi có nằm trong đường ghi của script mình không.)
- [ ] **Step 2:** Thêm vào cuối `.gitignore`:

```
# canhtay_nhom7: artefact colcon + backup FreeCAD
canhtay_nhom7/ros2/build/
canhtay_nhom7/ros2/install/
canhtay_nhom7/ros2/log/
canhtay_nhom7/mo_hinh/*.FCBak
```

---

### Task 1: `hinh_hoc.py` — hàm mới + test hàm thuần

**Files:**
- Modify: `canhtay_nhom7/script/hinh_hoc.py` (thêm vào cuối file)
- Create: `canhtay_nhom7/script/kiem_tra_nhom7_h.py`

**Interfaces:**
- Consumes: hàm sẵn có trong `hinh_hoc.py`: `GOC, SAI_LO, ten_ngan, la_oc, mon, tim, tam_khoi, nhan, xoay, tinh_tien, truc_horn, he_servo, mat_de, giao`, `dk._truc_lo`.
- Produces: `khung(e1, e2, o) -> Matrix`, `lo_d(shape, d, huong=None) -> [(p: Vector, a: Vector)]`, `mat_phang_xa_nhat(shape, n, gan, ban_kinh=20.0) -> Face`, `chieu_len_mat(p, n, f) -> Vector`, `huong_ra(servo, horn) -> Vector`, `gan_nhat(o, ung_vien: [(ten, shape)]) -> ten`, `quet_khop(dong: {ten: shape}, tinh: {ten: shape}, p, a, buoc=10, gioi=180, nguong=0.5) -> (lo, hi, cham_lo, cham_hi)`.

- [ ] **Step 1: Viết test hỏng trước** — tạo `canhtay_nhom7/script/kiem_tra_nhom7_h.py`:

```python
"""Test canhtay_nhom7_h (chu H khop 3-4) - chay TRONG FreeCAD (kieu kiem_tra_nhom7.py).
CHAY TU GOC REPO:
    KIEM_NHOM7=1 freecad.cmd canhtay_nhom7/script/kiem_tra_nhom7_h.py 2>&1 | grep -E "OK|FAIL|TEST|xception"
"""
import hashlib
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET
import zipfile

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIEM_NHOM7', None))
import hinh_hoc as hh

NGUON = os.path.join(hh.GOC, 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd')
V1 = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd')
V2 = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd')
BAO_CAO = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/bao_cao_nhom7_h.json')
_mo = {}


def mo(path):
    if path not in _mo:
        _mo[path] = App.openDocument(path)
    return _mo[path]


def bao():
    with open(BAO_CAO) as f:
        return json.load(f)


def test_khung_truc_chuan():
    o = App.Vector(1, 2, 3)
    M = hh.khung(App.Vector(0, 0, -1), App.Vector(-1, 0, 0.3), o)
    e = [App.Vector(M.A11, M.A21, M.A31), App.Vector(M.A12, M.A22, M.A32), App.Vector(M.A13, M.A23, M.A33)]
    assert (M.multVec(App.Vector()) - o).Length < 1e-12
    assert (e[0] - App.Vector(0, 0, -1)).Length < 1e-12
    assert (e[1] - App.Vector(-1, 0, 0)).Length < 1e-12          # da tru phan // e1
    assert (e[0].cross(e[1]) - e[2]).Length < 1e-12


def test_quet_khop_hai_hop():
    """Thanh dai 20 quay quanh Z; hop o goc phan tu thu nhat -> quay duong cham o 20 do,
    quay am tu do toi -180."""
    tay = Part.makeBox(20, 2, 2, App.Vector(0, -1, -1))
    tuong = Part.makeBox(10, 10, 2, App.Vector(5, 5, -1))
    lo, hi, c_lo, c_hi = hh.quet_khop({'tay': tay}, {'tuong': tuong}, App.Vector(), App.Vector(0, 0, 1))
    assert (lo, hi) == (-180, 10), (lo, hi)
    assert c_lo is None and c_hi == ['tay', 'tuong'], (c_lo, c_hi)


def main():
    ten = [k for k in sorted(globals()) if k.startswith('test_')]
    hong = 0
    for k in ten:
        try:
            globals()[k]()
            print('  OK   %s' % k)
        except Exception as e:
            hong += 1
            print('  FAIL %s: %r' % (k, e))
    print('TAT CA TEST DAT.' if not hong else '%d/%d TEST HONG.' % (hong, len(ten)))
    sys.stdout.flush()
    return hong


if _CHAY:
    main()
```

- [ ] **Step 2: Chạy, xác nhận hỏng**

Run: `KIEM_NHOM7=1 freecad.cmd canhtay_nhom7/script/kiem_tra_nhom7_h.py 2>&1 | grep -E "OK|FAIL|TEST|xception"`
Expected: 2 dòng `FAIL ... has no attribute 'khung'` / `'quet_khop'`.

- [ ] **Step 3: Thêm vào cuối `canhtay_nhom7/script/hinh_hoc.py`**

```python
def khung(e1, e2, o):
    """Matrix 4x4: cot e1, e2 (da tru phan // e1), e3 = e1 x e2; goc o."""
    e1 = App.Vector(e1)
    e1.normalize()
    e2 = App.Vector(e2) - e1 * App.Vector(e2).dot(e1)
    e2.normalize()
    e3 = e1.cross(e2)
    return App.Matrix(e1.x, e2.x, e3.x, o.x, e1.y, e2.y, e3.y, o.y, e1.z, e2.z, e3.z, o.z, 0, 0, 0, 1)


def lo_d(shape, d, huong=None):
    """[(diem, truc)] cac lo duong kinh d (+-0.1 mm); huong: chi lay lo co truc // huong."""
    ra = []
    for dd, a, p in dk._truc_lo(shape):
        a = App.Vector(a)
        if abs(dd - d) < 0.1 and (huong is None or abs(a.dot(huong)) > 0.99):
            ra.append((App.Vector(p), a))
    return ra


def mat_phang_xa_nhat(shape, n, gan, ban_kinh=20.0):
    """Mat phang cua shape co phap tuyen // n, tam cach `gan` < ban_kinh, xa nhat theo +n."""
    fs = [f for f in shape.Faces if f.Surface.TypeId == 'Part::GeomPlane'
          and abs(App.Vector(f.Surface.Axis).dot(n)) > 0.998 and (f.CenterOfMass - gan).Length < ban_kinh]
    if not fs:
        raise RuntimeError('khong co mat phang // %s gan %s' % (n, gan))
    return max(fs, key=lambda f: f.CenterOfMass.dot(n))


def chieu_len_mat(p, n, f):
    """Chieu diem p doc n len mat phang f."""
    return p + n * (f.CenterOfMass - p).dot(n)


def huong_ra(servo, horn):
    """Truc ra cua servo, CHIA VE PHIA HORN (cot a cua he_servo)."""
    M = he_servo(servo, horn)
    return App.Vector(M.A11, M.A21, M.A31)


def gan_nhat(o, ung_vien):
    """Ten mon (trong ung_vien = [(ten, shape)]) gan o nhat; loc bbox +-3 mm cho nhanh."""
    bb = App.BoundBox(o.Shape.BoundBox)
    bb.enlarge(3.0)
    ds = [x for x in ung_vien if bb.intersect(x[1].BoundBox)] or ung_vien
    return min(ds, key=lambda x: o.Shape.distToShape(x[1])[0])[0]


def quet_khop(dong, tinh, p, a, buoc=10, gioi=180, nguong=0.5):
    """Xoay nhom `dong` quanh truc (p, a) tung `buoc` do tu 0 ra hai phia, dung o goc dau tien
    co cap (dong, tinh) giao > nguong mm3. Tra (lo, hi, cham_lo, cham_hi): lo/hi = goc TU DO xa
    nhat (do, chieu tay phai quanh a), cham_* = [ten dong, ten tinh] o buoc bi chan (None neu toi gioi)."""
    def cham(phi):
        M = xoay(p, a, phi)
        for t1, s0 in dong.items():
            s1 = s0.copy()
            s1.transformShape(M)
            for t2, s2 in tinh.items():
                if giao(s1, s2) > nguong:
                    return [t1, t2]
        return None

    c0 = cham(0)
    if c0:
        raise RuntimeError('tu the base da va cham: %s' % c0)
    ra = []
    for dau in (-1, 1):
        g, vc = 0, None
        while abs(g + dau * buoc) <= gioi:
            vc = cham(g + dau * buoc)
            if vc:
                break
            g += dau * buoc
        ra.append((g, vc))
    return ra[0][0], ra[1][0], ra[0][1], ra[1][1]
```

- [ ] **Step 4: Chạy lại** — Expected: 2 dòng `OK`, `TAT CA TEST DAT.`
- [ ] **Step 5: Test cũ của v1 vẫn đạt** (chỉ thêm hàm, không sửa hàm cũ):
  `KIEM_NHOM7=1 freecad.cmd canhtay_nhom7/script/kiem_tra_nhom7.py 2>&1 | grep -E "OK|FAIL|TEST|xception"` → 15 `OK`.

---

### Task 2: `dung_nhom7_h.py` — dựng bản H + test

**Files:**
- Create: `canhtay_nhom7/script/dung_nhom7_h.py`
- Modify: `canhtay_nhom7/script/kiem_tra_nhom7_h.py` (thêm test TRƯỚC `def main()`)

**Interfaces:**
- Consumes: Task 1 (`hh.khung, lo_d, mat_phang_xa_nhat, chieu_len_mat, huong_ra, gan_nhat, quet_khop`) + hàm cũ của `hinh_hoc`.
- Produces (Task 3–7 dùng): hằng `FILE_VAO, FILE_RA, FILE_BAO_CAO, H, SV, HORN{1..6}, SERVO{1..6}, B2, B3, AB2, U_MOI, TIEN_TO, M3, CANG, BO, CHEP_H34, HUONG_QUY_UOC{1..6}, LINK{base_link..link_6: [ten ngan]}, THU_TU`; hàm `diem_tcp(doc) -> Vector (mm)`, `tinh_R3(tt, M_B) -> (Matrix, goc)`; file `mo_hinh/canhtay_nhom7_h.FCStd`; JSON khoá: `md5_v1, so_mon_v1, bo, them, thay, nguon_chep{moi: nguon}, D2, tam_lat_m2, huong_d, goc4, goc3_dung, truc{"1".."6": [px,py,pz,ax,ay,az]}, khe_ho{}, gioi_han_hinh_hoc{"2","3","4": [lo,hi]}, cham_bien{}, tcp_mm`.

- [ ] **Step 1: Thêm test hỏng** vào `kiem_tra_nhom7_h.py` (trước `def main()`):

```python
def _truc(doc, k):
    import dung_nhom7_h as d7
    return hh.truc_horn(hh.tim(doc, d7.HORN[k]).Shape)


def test_file_vao_khong_bi_sua():
    with open(V1, 'rb') as f:
        assert hashlib.md5(f.read()).hexdigest() == bao()['md5_v1']


def test_motor2_lat_van_bat_vao_horn1():
    import dung_nhom7_h as d7
    v1, v2 = mo(V1), mo(V2)
    a_cu = hh.huong_ra(hh.tim(v1, d7.SERVO[2]).Shape, hh.tim(v1, d7.HORN[2]).Shape)
    a_moi = hh.huong_ra(hh.tim(v2, d7.SERVO[2]).Shape, hh.tim(v2, d7.HORN[2]).Shape)
    assert a_cu.dot(a_moi) < -0.99, (a_cu, a_moi)
    h2 = hh.tim(v2, d7.H % 2).Shape
    assert h2.distToShape(hh.tim(v2, d7.HORN[1]).Shape)[0] < 0.05
    for i in (13, 14, 15, 17):                              # 4 oc bat holder 2 vao horn 1: dung yen, van xuyen holder
        t = 'pan cross head_am 1-%d' % i
        oc1, oc2 = hh.tim(v1, t).Shape, hh.tim(v2, t).Shape
        assert (hh.tam_khoi(oc1) - hh.tam_khoi(oc2)).Length < 1e-6, t
        assert oc2.distToShape(h2)[0] < 0.05 and hh.giao(oc2, h2) < 0.5, t


def test_motor3_lat_than_bat_len_tay_tren():
    import dung_nhom7_h as d7
    v1, v2 = mo(V1), mo(V2)
    a_cu = hh.huong_ra(hh.tim(v1, d7.SERVO[3]).Shape, hh.tim(v1, d7.HORN[3]).Shape)
    a_moi = hh.huong_ra(hh.tim(v2, d7.SERVO[3]).Shape, hh.tim(v2, d7.HORN[3]).Shape)
    assert a_cu.dot(a_moi) < -0.99, (a_cu, a_moi)
    ab2, b2 = hh.tim(v2, d7.AB2).Shape, hh.tim(v2, d7.B2).Shape
    assert ab2.distToShape(b2)[0] < 0.05 and hh.giao(ab2, b2) < 0.5
    lo_ab = [p for p, a in hh.lo_d(ab2, 2.0) if abs(a.z) > 0.99]
    lo_b2 = [p for p, a in hh.lo_d(b2, 2.0) if abs(a.z) > 0.99]
    trung = [p for p in lo_ab if any(math.hypot(p.x - q.x, p.y - q.y) < hh.SAI_LO for q in lo_b2)]
    assert len(trung) >= 4, (lo_ab, lo_b2)                  # 4 lo M2 chan L trung 4 lo M2 de bracket-2
    assert hh.tim(v2, d7.B3).Shape.distToShape(b2)[0] > 1.0  # chu H cu tren cot da thao


def test_chu_H34_giong_chu_H23():
    import dung_nhom7_h as d7
    v1, v2 = mo(V1), mo(V2)
    u, b3 = hh.tim(v2, d7.U_MOI).Shape, hh.tim(v2, d7.B3).Shape
    assert u.distToShape(b3)[0] < 0.05
    (p2, a2), (p3, _) = _truc(v1, 2), _truc(v1, 3)
    (q3, b3a), (q4, b4a) = _truc(v2, 3), _truc(v2, 4)

    def kc(p, q, a):
        v = q - p
        return (v - a * v.dot(a)).Length
    assert abs(kc(q3, q4, b3a) - kc(p2, p3, a2)) < 0.1, (kc(q3, q4, b3a), kc(p2, p3, a2))
    assert abs(b3a.dot(b4a)) > 0.999


def test_motor4_trong_U_moi():
    import dung_nhom7_h as d7
    v2 = mo(V2)
    u = hh.tim(v2, d7.U_MOI).Shape
    horn4, s4 = hh.tim(v2, d7.HORN[4]).Shape, hh.tim(v2, d7.SERVO[4]).Shape
    assert horn4.distToShape(s4)[0] < 1.0                    # xuat_ros2.truc_khop can
    assert horn4.distToShape(u)[0] < 0.05                    # horn 4 bat vao cang U moi
    for t in (d7.H % 5, d7.SERVO[4], d7.H % 6, d7.SERVO[5]):
        assert hh.giao(hh.tim(v2, t).Shape, u) < 0.5, t


def test_bo_ong_va_angle_bracket_1():
    import dung_nhom7_h as d7
    v2, b = mo(V2), bao()
    ten = [hh.ten_ngan(o.Label) for o in hh.mon(v2)]
    for t in d7.BO:
        assert t not in ten, t
    for t in b['bo']:
        assert t in d7.BO or hh.la_oc(t), t
    assert len(ten) == len(set(ten))
    assert len(ten) == b['so_mon_v1'] - len(b['bo']) + len(b['them']) - len(b['thay']), len(ten)
    assert sum('intermidiate servo holder' in t for t in ten) == 5
    assert sum(t.split('/')[-1].startswith('Servo 3-') for t in ten) == 6
    assert sum('mid link servo bracket' in t for t in ten) == 3


def test_cang_tay_dung_thang_co_tay_theo():
    """User 26/09/2026: base khop 3 = cang tay THANG DUNG LEN; co tay di theo nhu khoi cung."""
    import dung_nhom7_h as d7
    v2 = mo(V2)
    (q3, a3), (q4, _) = _truc(v2, 3), _truc(v2, 4)
    w = q4 - q3
    w = w - a3 * w.dot(a3)
    w.normalize()
    assert w.z > math.cos(math.radians(0.5)), w              # truc 3 -> truc 4 thang dung, huong LEN
    _, a5 = _truc(v2, 5)
    assert abs(a5.z) > math.cos(math.radians(3)), a5         # gripper chia len theo cang tay
    n4, _ = hh.mat_de(hh.tim(v2, d7.H % 5).Shape, hh.tam_khoi(hh.tim(v2, d7.SERVO[4]).Shape))
    assert abs(n4.dot(w)) < math.sin(math.radians(8)), n4    # de holder 4 van // cang tay nhu v1


def test_khop4_quay_duoc():
    g = bao()['gioi_han_hinh_hoc']
    lo, hi = g['4']
    assert -70 <= lo <= -50 and 0 <= hi <= 20, (lo, hi)     # do khi lap plan 26/09/2026: [-60, +10], buoc 10
    for k in ('2', '3'):
        assert g[k][0] < 0 < g[k][1], (k, g[k])


def _cap_giao(doc, nguon):
    """{(a, b): the tich} moi cap mon KET CAU giao > 0.5 mm3; ten mon chep quy ve ten nguon."""
    ds = [(hh.ten_ngan(o.Label), o.Shape) for o in hh.mon(doc) if not hh.la_oc(o.Label)]
    ra = {}
    for i, (ta, sa) in enumerate(ds):
        for tb, sb in ds[i + 1:]:
            g = hh.giao(sa, sb)
            if g > 0.5:
                ra[tuple(sorted((nguon.get(ta, ta), nguon.get(tb, tb))))] = g
    return ra


def test_khong_va_cham_moi():
    b = bao()
    cu, moi = _cap_giao(mo(V1), {}), _cap_giao(mo(V2), b['nguon_chep'])
    them = {k: round(v, 1) for k, v in moi.items() if k not in cu}
    assert not them, them


def _mo_coi(doc):
    ket = [o.Shape for o in hh.mon(doc) if not hh.la_oc(o.Label)]
    ra = set()
    for o in hh.mon(doc):
        if not hh.la_oc(o.Label):
            continue
        bb = App.BoundBox(o.Shape.BoundBox)
        bb.enlarge(1.0)
        if not any(bb.intersect(s.BoundBox) and o.Shape.distToShape(s)[0] < 0.3 for s in ket):
            ra.add(hh.ten_ngan(o.Label))
    return ra


def test_khong_sinh_them_oc_mo_coi():
    nguon = bao()['nguon_chep']
    moi = {nguon.get(t, t) for t in _mo_coi(mo(V2))} - _mo_coi(mo(V1))
    assert not moi, sorted(moi)


def test_oc_chu_H_moi_khong_dam():
    """Oc chep sang chu H moi + 4 oc de-de cu (nay bat L) khong chong ket cau / oc khac."""
    import dung_nhom7_h as d7
    v2 = mo(V2)
    soi = [o for o in hh.mon(v2) if hh.la_oc(o.Label) and (hh.ten_ngan(o.Label).startswith(d7.TIEN_TO)
           or hh.ten_ngan(o.Label) in ('pan cross head_am 1-%d' % i for i in (23, 24, 25, 26)))]
    loi = []
    for a in soi:
        for b in hh.mon(v2):
            if b.Name == a.Name:
                continue
            g = hh.giao(a.Shape, b.Shape)
            if g > 0.5:
                loi.append((hh.ten_ngan(a.Label), hh.ten_ngan(b.Label), round(g, 2)))
    assert not loi, loi


def test_tcp_nguon_trung_gazebo_canhtay_moi():
    import dung_nhom7_h as d7
    p = d7.diem_tcp(mo(NGUON))
    assert (p - App.Vector(298.7167, -19.6942, 217.8022)).Length < 0.5, p   # Gazebo canhtay_moi tai base


def test_tcp_ban_H_trong_bao_cao():
    import dung_nhom7_h as d7
    p = d7.diem_tcp(mo(V2))
    assert (p - App.Vector(*bao()['tcp_mm'])).Length < 1e-3, p
```

- [ ] **Step 2: Chạy, xác nhận hỏng** — Expected: 2 test Task 1 `OK`, các test mới `FAIL` (chưa có `dung_nhom7_h` / file ra).

- [ ] **Step 3: Viết `canhtay_nhom7/script/dung_nhom7_h.py`**

```python
"""
Dung canhtay_nhom7_h.FCStd tu canhtay_nhom7.FCStd (v1) - KHONG ghi vao file vao:
  1) LAT motor 2: xoay 180 do quanh truc dung qua tam 4 oc bat holder 2 vao horn 1 -> horn 2
     sang phia bac cu, holder 2 van bat dung lo horn 1. Chu U doi xung nen phan tren TINH TIEN.
  2) Tay tren moi: bracket-2 -> '3. Angle bracket-2' (chan dung ap de bracket-2, 4 lo M2 trung)
     -> holder 3 + motor 3: THAN motor 3 bat cung len tay tren; chon huong dat cho horn 3 LAT.
  3) Cang tay = chu H moi: bracket-3 (van kep truc motor 3) + 1 U MOI (chep bracket-2) de-de,
     dung quan he bracket-2/bracket-3 cua chu H khop 2-3. U moi kep truc motor 4 (horn 4 = ban
     chep horn 2 + bac chep bo truc phu khop 2) y nhu bracket-2 kep motor 2.
  4) Bo ong 1-1, dia -5, dia -8, Angle bracket-1 + oc cua chung.
  5) Cum co tay (motor 4, holder 4, holder 5, motor 5, gripper) giu quan he voi cang tay nhu v1.
  6) Xoay cang tay + co tay quanh truc khop 3 cho truc 3 -> truc 4 THANG DUNG LEN (user 26/09/2026:
     base khop 3 dung thang thay vi nam ngang ~87 do).
  7) Quet va cham khop 2, 3, 4 -> tam hinh hoc (chua do robot that, chi de canh bao).
Moi phep doi la bien doi CUNG tren Placement (giong dung_nhom7.py).
CHAY TU GOC REPO:  NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/dung_nhom7_h.py
"""
import hashlib
import json
import math
import os
import sys

import FreeCAD as App
import Part

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('NHOM7_MAIN', None))
import hinh_hoc as hh

FILE_VAO = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd')
FILE_RA = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd')
FILE_BAO_CAO = os.path.join(hh.GOC, 'canhtay_nhom7/mo_hinh/bao_cao_nhom7_h.json')

X, Y, Z = App.Vector(1, 0, 0), App.Vector(0, 1, 0), App.Vector(0, 0, 1)
KHE_MAT = 0.01      # mm - chua khe giua 2 mat phang ap nhau, tranh the tich giao so hoc (da do 3.6 mm3)
H = 'Servo assembly 1-%s/4. intermidiate servo holder- independent-1'
SV = 'Servo assembly 1-%s/Servo 3-1'
HORN = {1: '1. Disk-1', 2: '1. Disk 1 (edited)-1', 3: '1. Disk 1 (edited)-4',
        4: '1. Disk 1 (edited)-9', 5: '1. Disk 1 (edited)-10', 6: '1. Disk 1 (edited)-11'}
SERVO = {1: SV % 1, 2: SV % 2, 3: SV % 3, 4: SV % 5, 5: 'Servo 3-2', 6: 'Servo 3-3'}
B2, B3, AB2 = '5. mid link servo bracket-2', '5. mid link servo bracket-3', '3. Angle bracket-2'
TIEN_TO = 'H34/'
U_MOI = TIEN_TO + '5. mid link servo bracket'
NHAN_H34 = 'khop 4 (co tay 1)'
# huong truc khop theo quy uoc canhtay_moi (GOC_KHOP.md): 1 len, 2-3-4 sang phai khi dung doi
# dien canh tay (= +Y), 5 ve phia dau kim (+X), 6 len (+Z, nhu canhtay_moi)
HUONG_QUY_UOC = {1: Z, 2: Y, 3: Y, 4: Y, 5: Z, 6: X * -1}   # 5, 6 = anh quy uoc cu (+X, +Z) qua phep dung cang tay

# ---- nhom KET CAU theo cach di chuyen (oc vit tu theo mon ket cau gan nhat, tru OC_GAN_TAY) ----
DE = ['2. Base-1', '2. Base-2', H % 1, SV % 1, HORN[1]]
M2 = [H % 2, SV % 2, HORN[2]]
TAY_TREN = [B2]
M3 = [H % 3, SV % 3, AB2]                 # than motor 3 tren tay tren
CANG = [HORN[3], B3]                      # cang tay: horn 3 bat vao bracket-3, quay theo khop 3
BO = ['1-1', '1. Disk 1 (edited)-5', '1. Disk 1 (edited)-8', '3. Angle bracket-1']
CO_TAY = [H % 5, SV % 5, H % 6, 'Servo 3-2', HORN[5], 'Flange 2-1', '9. gripper_new_base 2-1',
          '1. cylinder-1', '1. cylinder-2', 'Servo 3-3', '8. gear link holder-1',
          '8. gear link holder-2', '8. gear link holder-3', HORN[6], '3. gear_link-2',
          '4. gear link smal hole-2', '5. holder-1', '5. holder-2', '6. link1-1', '6. link1-2']
# HORN[4] cu bi XOA, thay bang ban chep horn 2 dat len cang U moi.

# Oc noi 2 nhom khac nhau -> chot tay (do 26/09/2026), khong theo luat "gan nhat":
OC_GAN_TAY = {}
for _i in (13, 14, 15, 17):          # 4 oc bat holder 2 vao horn 1: lat 180 quanh tam chung -> trung cho cu
    OC_GAN_TAY['pan cross head_am 1-%d' % _i] = 'DE'
for _i in (7, 8, 9, 10):             # 4 tan duoi horn 1
    OC_GAN_TAY['hex nut style 1_am-%d' % _i] = 'DE'
for _t in ('pan cross head_am 1-18', 'pan cross head_am 1-19', 'hex nut style 1_am-11',
           'hex nut style 1_am-12',  # oc bat horn 2 vao cang bracket-2: theo horn 2 sang cang kia
           'flat washer narrow_am-2', 'pan cross head_am 1-22', 'hex nut style 1_am-13',
           'flat washer regular_am-3'):   # bo truc phu khop 2: van vao vach holder 2
    OC_GAN_TAY[_t] = 'M2'
for _t in ('flat washer narrow_am-3', 'pan cross head_am 1-53', 'hex nut style 1_am-47',
           'flat washer regular_am-4'):   # bo truc phu khop 3
    OC_GAN_TAY[_t] = 'M3'
for _t in ('pan cross head_am 1-23', 'pan cross head_am 1-24', 'pan cross head_am 1-25',
           'pan cross head_am 1-26', 'hex nut style 1_am-14', 'hex nut style 1_am-15',
           'hex nut style 1_am-17', 'hex nut style 1_am-18'):   # oc de-de cu: o lai, nay bat L
    OC_GAN_TAY[_t] = 'TAY_TREN'
# Phan cung chep sang chu H moi bang M_B (y nhu chep nua duoi chu H khop 2-3):
CHEP_H34 = [B2, HORN[2],
            'pan cross head_am 1-18', 'pan cross head_am 1-19', 'hex nut style 1_am-11', 'hex nut style 1_am-12',
            'flat washer narrow_am-2', 'pan cross head_am 1-22', 'hex nut style 1_am-13', 'flat washer regular_am-3',
            'pan cross head_am 1-23', 'pan cross head_am 1-24', 'pan cross head_am 1-25', 'pan cross head_am 1-26',
            'hex nut style 1_am-14', 'hex nut style 1_am-15', 'hex nut style 1_am-17', 'hex nut style 1_am-18']

# ---- link DONG HOC cua ban H (quet khop + xuat URDF dung chung) ----
THU_TU = ['base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6']
LINK = {
    'base_link': ['2. Base-1', '2. Base-2', H % 1, SV % 1],
    'link_1': [HORN[1], H % 2, SV % 2],
    'link_2': [HORN[2], B2, AB2, H % 3, SV % 3],
    'link_3': [HORN[3], B3, U_MOI, HORN[4]],
    'link_4': [H % 5, SV % 5, H % 6, 'Servo 3-2'],
    'link_5': [HORN[5], 'Flange 2-1', '9. gripper_new_base 2-1', '1. cylinder-1', '1. cylinder-2',
               'Servo 3-3', '8. gear link holder-1', '8. gear link holder-2', '8. gear link holder-3'],
    'link_6': [HORN[6], '3. gear_link-2', '4. gear link smal hole-2', '5. holder-1', '5. holder-2',
               '6. link1-1', '6. link1-2'],
}


def nhom_cua(o):
    for g in o.InList:
        if g.TypeId == 'App::DocumentObjectGroup':
            return g
    return None


def dat(o, M):
    o.Placement = App.Placement(M).multiply(o.Placement)


def bien(M, s):
    s = s.copy()
    s.transformShape(M)
    return s


def vl(v):
    return [round(v.x, 4), round(v.y, 4), round(v.z, 4)]


def truc_quy_uoc(horn, k):
    p, a = hh.truc_horn(horn)
    return p, (a if a.dot(HUONG_QUY_UOC[k]) > 0 else a * -1)


def diem_tcp(doc):
    """Diem hai ngon kim cham nhau = trung diem cap diem gan nhat giua '5. holder-1' va
    '5. holder-2' (cung cach chot DIEM_TCP cua canhtay_moi/dong_hoc.py)."""
    d, cap, _ = hh.tim(doc, '5. holder-1').Shape.distToShape(hh.tim(doc, '5. holder-2').Shape)
    if d > 0.05:
        raise RuntimeError('hai ngon kim khong cham nhau (%.3f mm)' % d)
    a, b = cap[0]
    return (App.Vector(a) + App.Vector(b)) * 0.5


def tinh_M_B(tt, a3_v1):
    """Phep dat chan dung Angle bracket-2 (kem holder 3, motor 3, bracket-3) len de bracket-2.
    Tra (M, d): d la huong ngang ma chan nam cua L chia toi - chon cai lam horn 3 LAT."""
    S = lambda t: tt[t].Shape
    tam_h3 = hh.tam_khoi(S(H % 3))
    lo_ngang = [x for x in hh.lo_d(S(AB2), 8.0) if abs(x[1].z) < 0.5]
    if len(lo_ngang) != 1:
        raise RuntimeError('lo O8 chan dung Angle bracket-2: %d' % len(lo_ngang))
    p_ab, a_ab = lo_ngang[0]
    if a_ab.dot(p_ab - tam_h3) < 0:
        a_ab = a_ab * -1                                     # chia RA XA holder 3 = mat ngoai
    O_AB = hh.chieu_len_mat(p_ab, a_ab, hh.mat_phang_xa_nhat(S(AB2), a_ab, p_ab))
    lo_de = hh.lo_d(S(B2), 8.0, Z)
    if len(lo_de) != 1:
        raise RuntimeError('lo O8 de bracket-2: %d' % len(lo_de))
    p_b2 = lo_de[0][0]
    O_B2 = hh.chieu_len_mat(p_b2, Z, hh.mat_phang_xa_nhat(S(B2), Z, p_b2)) + Z * KHE_MAT
    nguon = hh.khung(a_ab, Z, O_AB)
    for d in (X * -1, X):
        M = hh.nhan(hh.khung(Z * -1, d, O_B2), nguon.inverse())
        if hh.huong_ra(bien(M, S(SERVO[3])), bien(M, S(HORN[3]))).dot(a3_v1) < -0.99:
            p3, _ = hh.truc_horn(bien(M, S(HORN[3])))
            if hh.tam_khoi(bien(M, S(B3))).x < p3.x + 20:
                raise RuntimeError('cang tay khong chia ve phia truoc')
            return M, d
    raise RuntimeError('khong huong nao lam motor 3 lat')


def tinh_M_C(tt, M_B):
    """Dat motor 4 vao U moi dung quan he motor 2 <-> bracket-2, roi xoay quanh truc khop 4
    (buoc 90 do) sao cho holder 4 giu huong v1 nhat."""
    S = lambda t: tt[t].Shape
    p2, a2 = hh.truc_horn(S(HORN[2]))
    p4 = M_B.multVec(p2)
    a4 = M_B.multVec(p2 + a2) - p4
    giong2 = hh.nhan(M_B, hh.he_servo(S(SERVO[2]), S(HORN[2])),
                     hh.he_servo(S(SERVO[4]), S(HORN[4])).inverse())
    n_v1, _ = hh.mat_de(S(H % 5), hh.tam_khoi(S(SERVO[4])))
    tot = None
    for g in (0, 90, 180, 270):
        M = hh.nhan(hh.xoay(p4, a4, g), giong2)
        n, _ = hh.mat_de(bien(M, S(H % 5)), hh.tam_khoi(bien(M, S(SERVO[4]))))
        if tot is None or n.dot(n_v1) > tot[0]:
            tot = (n.dot(n_v1), M, g)
    if tot[0] < 0.99:
        raise RuntimeError('khong goc nao giu huong holder 4 nhu v1 (%.3f)' % tot[0])
    return tot[1], tot[2]


def tinh_R3(tt, M_B):
    """Xoay quanh truc khop 3 (sau M_B) cho duong truc 3 -> truc 4 thang dung, huong LEN (+Z).
    Tra (Matrix, goc do)."""
    S = lambda t: tt[t].Shape
    p3, a3 = hh.truc_horn(bien(M_B, S(HORN[3])))
    p2, _ = hh.truc_horn(S(HORN[2]))
    w = M_B.multVec(p2) - p3                  # truc 3 -> truc 4 (= anh truc 2 qua M_B)
    w = w - a3 * w.dot(a3)
    t = Z - a3 * Z.dot(a3)
    goc = math.degrees(math.atan2(a3.dot(w.cross(t)), w.dot(t)))
    return hh.xoay(p3, a3, goc), goc


def chon_bo(tt):
    """BO + oc cham chung (< 0.6 mm) + tan/long den chi con cham oc da bo."""
    S = lambda t: tt[t].Shape
    bo = list(BO)
    for t, o in tt.items():
        if not hh.la_oc(t) or t in OC_GAN_TAY or t.startswith('Servo assembly'):
            continue
        if any(o.Shape.BoundBox.intersect(S(b).BoundBox) and o.Shape.distToShape(S(b))[0] < 0.6 for b in BO):
            bo.append(t)
    con = [S(t) for t in tt if not hh.la_oc(t) and t not in BO and t != HORN[4]]
    oc_bo = [S(t) for t in bo if hh.la_oc(t)]
    for t, o in tt.items():
        if not hh.la_oc(t) or t in bo or t in OC_GAN_TAY or t.startswith('Servo assembly'):
            continue
        bb = App.BoundBox(o.Shape.BoundBox)
        bb.enlarge(1.0)
        if (any(bb.intersect(s.BoundBox) and o.Shape.distToShape(s)[0] < 0.3 for s in oc_bo)
                and not any(bb.intersect(s.BoundBox) and o.Shape.distToShape(s)[0] < 0.3 for s in con)):
            bo.append(t)
    return bo


def gan_nhom(tt, bo):
    nhom = {}
    for ten, ds in (('DE', DE), ('M2', M2), ('TAY_TREN', TAY_TREN), ('M3', M3), ('CANG', CANG),
                    ('CO_TAY', CO_TAY)):
        for t in ds:
            nhom[t] = ten
    ket = [(t, tt[t].Shape) for t in list(nhom)]
    for t, o in tt.items():
        if t in nhom or t in bo or t == HORN[4]:
            continue
        if not hh.la_oc(t):
            raise RuntimeError('mon ket cau %r chua gan nhom' % t)
        nhom[t] = OC_GAN_TAY.get(t) or nhom[hh.gan_nhat(o, ket)]
    return nhom


def main():
    with open(FILE_VAO, 'rb') as f:
        md5 = hashlib.md5(f.read()).hexdigest()
    doc = App.openDocument(FILE_VAO)
    tt = {hh.ten_ngan(o.Label): o for o in hh.mon(doc)}
    so_mon_v1 = len(tt)
    ket = sorted(t for t in tt if not hh.la_oc(t))
    khai = sorted(DE + M2 + TAY_TREN + M3 + CANG + CO_TAY + BO + [HORN[4]])
    if khai != ket:
        raise RuntimeError('nhom ket cau lech file: thieu %s, thua %s'
                           % (sorted(set(ket) - set(khai)), sorted(set(khai) - set(ket))))
    S = lambda t: tt[t].Shape
    a_v1 = {k: hh.huong_ra(S(SERVO[k]), S(HORN[k])) for k in (2, 3)}

    # ---- 1) DO tren v1, chua sua gi ----
    oc = [S('pan cross head_am 1-%d' % i) for i in (13, 14, 15, 17)]
    c1 = sum((hh.tam_khoi(s) for s in oc), App.Vector()) * 0.25
    R2 = hh.xoay(c1, Z, 180.0)
    p2, a2 = hh.truc_horn(S(HORN[2]))
    m2 = p2 + a2 * (hh.tam_khoi(S(B2)) - p2).dot(a2)          # tam chu U tren truc khop 2
    D2 = R2.multVec(m2) - m2
    M_B, huong_d = tinh_M_B(tt, a_v1[3])
    M_C, goc4 = tinh_M_C(tt, M_B)
    R3, goc3 = tinh_R3(tt, M_B)
    bo = chon_bo(tt)
    nhom = gan_nhom(tt, bo)
    T2 = hh.tinh_tien(D2)
    BIEN = {'DE': None, 'M2': R2, 'TAY_TREN': T2, 'M3': hh.nhan(T2, M_B),
            'CANG': hh.nhan(T2, R3, M_B), 'CO_TAY': hh.nhan(T2, R3, M_C)}
    M_CHEP = hh.nhan(T2, R3, M_B)

    # ---- 2) SUA: xoa horn 4 cu + mon bo, chep (can vi tri v1), roi moi doi cho ----
    nguon_chep, them = {}, []
    ban_chep = [(t, tt[t]) for t in CHEP_H34]
    doc.removeObject(tt[HORN[4]].Name)
    for t in bo:
        doc.removeObject(tt[t].Name)
    for t, o in ban_chep:
        m = doc.addObject('Part::Feature', 'h34')
        m.Shape = o.Shape.copy()
        m.Placement = App.Placement(M_CHEP).multiply(o.Placement)
        ten = HORN[4] if t == HORN[2] else (U_MOI if t == B2 else TIEN_TO + t)
        m.Label = '%s | %s' % (NHAN_H34, ten)
        g = nhom_cua(o)
        if g is not None:
            g.addObject(m)
        them.append(ten)
        nguon_chep[ten] = t
    for t, g in nhom.items():
        if BIEN[g] is not None:
            dat(tt[t], BIEN[g])
    doc.recompute()

    # ---- 3) KIEM + QUET + LUU ----
    t2 = {hh.ten_ngan(o.Label): o.Shape for o in hh.mon(doc)}
    if len(t2) != len(hh.mon(doc)):
        raise RuntimeError('nhan ngan bi trung sau khi chep')
    for k in (2, 3):
        if hh.huong_ra(t2[SERVO[k]], t2[HORN[k]]).dot(a_v1[k]) > -0.99:
            raise RuntimeError('motor %d chua lat' % k)
    truc = {k: truc_quy_uoc(t2[HORN[k]], k) for k in range(1, 7)}
    w = truc[4][0] - truc[3][0]
    w = w - truc[3][1] * w.dot(truc[3][1])
    w.normalize()
    if w.z < math.cos(math.radians(0.5)):
        raise RuntimeError('cang tay chua thang dung: %s' % w)
    khe = {
        'ab2_bracket2': t2[AB2].distToShape(t2[B2])[0],
        'umoi_bracket3': t2[U_MOI].distToShape(t2[B3])[0],
        'holder4_umoi': t2[H % 5].distToShape(t2[U_MOI])[0],
        'holder5_umoi': t2[H % 6].distToShape(t2[U_MOI])[0],
        'servo3_bracket2': t2[SERVO[3]].distToShape(t2[B2])[0],
        'holder3_bracket3': t2[H % 3].distToShape(t2[B3])[0],
    }
    print('KHE HO: %s' % {k: round(v, 3) for k, v in khe.items()})
    sys.stdout.flush()
    nen = Part.makeBox(800, 800, 10, App.Vector(-400, -400, -10))    # mat ban (z < 0)
    gioi, cham = {}, {}
    for k in (2, 3, 4):
        dong = {t: t2[t] for l in THU_TU[k:] for t in LINK[l] if t != HORN[k]}
        tinh = {t: t2[t] for l in THU_TU[:k] for t in LINK[l] if t != HORN[k]}
        tinh['mat_ban'] = nen
        lo, hi, c_lo, c_hi = hh.quet_khop(dong, tinh, truc[k][0], truc[k][1])
        gioi[str(k)], cham[str(k)] = [lo, hi], [c_lo, c_hi]
        print('QUET khop %d: tu do [%d, %d] do  (cham %s | %s)' % (k, lo, hi, c_lo, c_hi))
        sys.stdout.flush()
    tcp = diem_tcp(doc)
    doc.saveAs(FILE_RA)
    bc = {
        'md5_v1': md5, 'so_mon_v1': so_mon_v1, 'bo': bo, 'them': them, 'thay': [HORN[4]],
        'nguon_chep': nguon_chep, 'D2': vl(D2), 'tam_lat_m2': vl(c1), 'huong_d': vl(huong_d),
        'goc4': goc4, 'goc3_dung': round(goc3, 4),
        'truc': {str(k): vl(p) + vl(a) for k, (p, a) in truc.items()},
        'khe_ho': {k: round(v, 3) for k, v in khe.items()},
        'gioi_han_hinh_hoc': gioi, 'cham_bien': cham, 'tcp_mm': vl(tcp),
    }
    with open(FILE_BAO_CAO, 'w') as f:
        json.dump(bc, f, indent=2, ensure_ascii=False)
    print('BO %d mon: %s' % (len(bo), bo))
    print('THEM %d mon, THAY %s' % (len(them), [HORN[4]]))
    print('LAT M2 quanh %s, D2 = %s | L huong %s | goc4 %d | dung cang tay %.3f do'
          % (vl(c1), vl(D2), vl(huong_d), goc4, goc3))
    for k in range(1, 7):
        print('TRUC %d qua %s huong %s' % (k, vl(truc[k][0]), vl(truc[k][1])))
    print('TCP %s' % vl(tcp))
    print('DA LUU %s' % FILE_RA)
    sys.stdout.flush()


if _CHAY:
    main()
```

- [ ] **Step 4: Chạy build** (quét va chạm mất vài–mười mấy phút)

Run: `NHOM7_MAIN=1 timeout 3000 freecad.cmd canhtay_nhom7/script/dung_nhom7_h.py 2>&1 | grep -E "^KHE|^QUET|^BO|^THEM|^LAT|^TRUC|^TCP|^DA LUU|xception"`
Expected (xấp xỉ, từ mô phỏng khi lập plan): `LAT M2 ... D2 ≈ [21.4, 24.9, 0]`, `L huong [-1.0, 0.0, 0.0]`, `dung cang tay` ≈ −87…−88 độ (dấu tuỳ chiều trục), `TRUC 3` ≈ (11, ·, 170.4), `TRUC 4` ≈ (11, ·, 272) (thẳng trên trục 3, cách 102 mm), `QUET khop 4: tu do [-60, 10]` (tầm khớp 4 so với cẳng tay không đổi khi dựng đứng), `THEM 18 mon`, không có `xception`. Nếu build báo `tu the base da va cham` ở quét khớp → dừng, báo (tư thế dựng đứng bị đụng).
Nếu `BO` có món lạ (không phải 4 món `BO` hay ốc) hoặc `QUET khop 4` ra ngoài [−70…−50, 0…20] → **dừng, báo người điều phối**, không nới điều kiện.

- [ ] **Step 5: Chạy toàn bộ test** — `KIEM_NHOM7=1 freecad.cmd canhtay_nhom7/script/kiem_tra_nhom7_h.py 2>&1 | grep -E "OK|FAIL|TEST|xception"` → tất cả `OK`. Test đỏ → sửa CODE cho đúng spec; không sửa số neo trừ khi chứng minh số neo sai (ghi lý do vào báo cáo).
- [ ] **Step 6:** `md5sum canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd` trùng dòng trong `md5_canhtay_moi.txt` (v1 không bị ghi).

---

### Task 3: Ảnh GUI + camera test — rồi **DỪNG cho user xem**

**Files:**
- Create: `canhtay_nhom7/script/chup_nhom7_h.py`
- Modify: `canhtay_nhom7/script/kiem_tra_nhom7_h.py` (thêm test trước `def main()`)

**Interfaces:**
- Consumes: `mo_hinh/canhtay_nhom7_h.FCStd` (Task 2); `dung_kit.to_mau(doc)` (có sẵn).
- Produces: `anh/h_{iso,truoc,tren,phai}.png`, `anh/h_{tay_tren,chu_H34,co_tay}_{iso,truoc}.png`; FCStd lưu lại có ViewProvider + camera toàn cảnh.

- [ ] **Step 1: Thêm test hỏng** vào `kiem_tra_nhom7_h.py`:

```python
def test_file_mo_len_thay_ca_canh_tay():
    """FreeCAD luu camera vao file: phai la toan canh (> 200 mm) va khong mon nao bi an."""
    z = zipfile.ZipFile(V2)
    g = z.read('GuiDocument.xml').decode()
    cao = [float(x) for x in re.findall(r'height ([0-9.eE+-]+)', g)]
    assert cao and cao[-1] > 200, cao
    an = []
    for vp in ET.fromstring(g).iter('ViewProvider'):
        for pr in vp.iter('Property'):
            if pr.get('name') == 'Visibility':
                b = pr.find('Bool')
                if b is not None and b.get('value') == 'false':
                    an.append(vp.get('name'))
    assert not an, an
```

- [ ] **Step 2:** Chạy test → `test_file_mo_len_thay_ca_canh_tay` `FAIL` (file lưu từ `freecad.cmd` chưa có camera/ViewProvider).
- [ ] **Step 3: Viết `canhtay_nhom7/script/chup_nhom7_h.py`**

```python
"""Mo canhtay_nhom7_h.FCStd bang GUI, to mau, chup anh, LUU LAI voi camera toan canh roi thoat.
CHAY TU GOC REPO:  NHOM7_MAIN=1 DISPLAY=:1 freecad canhtay_nhom7/script/chup_nhom7_h.py
  -> canhtay_nhom7/anh/h_*.png   (~20 giay, can GUI that vi saveImage doi 3D view)
"""
import os
import sys

import FreeCAD as App
import FreeCADGui as Gui

GOC = '/home/ncd/learnspaces/robot'
os.chdir(GOC)
sys.path.insert(0, os.path.join(GOC, 'canhtay_moi', 'script'))
os.environ.pop('KIT_MAIN', None)
FILE = os.path.join(GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd')
RA = os.path.join(GOC, 'canhtay_nhom7/anh')
H = 'Servo assembly 1-%s/4. intermidiate servo holder- independent-1'
CAN = {
    'h_tay_tren': ['5. mid link servo bracket-2', '3. Angle bracket-2', H % 3, 'Servo assembly 1-3/Servo 3-1'],
    'h_chu_H34': ['5. mid link servo bracket-3', 'H34/5. mid link servo bracket',
                  '1. Disk 1 (edited)-4', '1. Disk 1 (edited)-9'],
    'h_co_tay': [H % 5, H % 6, 'Servo assembly 1-5/Servo 3-1', 'Servo 3-2'],
}


def chup_anh(v, ten):
    Gui.updateGui()
    p = os.path.join(RA, '%s.png' % ten)
    v.saveImage(p, 1500, 1100, 'White')
    print('CHUP %s -> %d KB' % (p, os.path.getsize(p) // 1024))


def chup():
    import dung_kit
    doc = App.openDocument(FILE)
    v = Gui.activeDocument().activeView()
    v.setAnimationEnabled(False)
    print('TO MAU: %d mon' % dung_kit.to_mau(doc))
    Gui.updateGui()
    os.makedirs(RA, exist_ok=True)
    for ten, ham in (('h_iso', v.viewAxonometric), ('h_truoc', v.viewFront),
                     ('h_tren', v.viewTop), ('h_phai', v.viewRight)):
        ham()
        Gui.SendMsgToActiveView('ViewFit')
        chup_anh(v, ten)
    for ten, ds in CAN.items():
        Gui.Selection.clearSelection()
        for o in doc.Objects:
            if o.TypeId == 'Part::Feature' and o.Label.split(' | ')[-1] in ds:
                Gui.Selection.addSelection(o)          # to xanh cum can xem
        for hau_to, ham in (('iso', v.viewAxonometric), ('truoc', v.viewFront)):
            ham()
            Gui.SendMsgToActiveView('ViewSelection')
            chup_anh(v, '%s_%s' % (ten, hau_to))
    Gui.Selection.clearSelection()
    v.viewAxonometric()                         # FreeCAD luu CA camera: ve toan canh truoc khi luu
    Gui.SendMsgToActiveView('ViewFit')
    Gui.updateGui()
    doc.save()
    print('XONG - thoat')
    sys.stdout.flush()
    os._exit(0)                     # getMainWindow().close() treo (da do o chup_gui.py)


if os.environ.get('NHOM7_MAIN'):
    from PySide import QtCore
    QtCore.QTimer.singleShot(1500, chup)
```

- [ ] **Step 4: Chạy chụp** — `NHOM7_MAIN=1 DISPLAY=:1 timeout 180 freecad canhtay_nhom7/script/chup_nhom7_h.py`; kiểm `ls -la canhtay_nhom7/anh/h_*.png` có đủ 10 ảnh mới (print trong GUI không ra terminal).
- [ ] **Step 5:** Chạy lại toàn bộ `kiem_tra_nhom7_h.py` → tất cả `OK`. Xoá `canhtay_nhom7/mo_hinh/canhtay_nhom7_h.*.FCBak` (backup tự sinh).
- [ ] **Step 6: Xem ảnh** bằng Read tool: `h_iso.png`, `h_tay_tren_iso.png`, `h_chu_H34_iso.png`, `h_co_tay_iso.png`. Phải thấy: không còn ống; motor 3 ngồi trên đỉnh cột (L áp đế bracket-2); cẳng tay là 2 chữ U đế-đế **dựng thẳng đứng** trên motor 3; motor 4 nằm giữa 2 càng U mới ở trên cùng; holder 5 + motor 5 + gripper bám theo holder 4, gripper chĩa lên. Ảnh sai → quay lại Task 2.
- [ ] **Step 7: ĐIỂM DỪNG.** Subagent báo cáo (output build + test + đường dẫn ảnh) rồi dừng. Người điều phối gửi user 4 ảnh trên + các số `D2`, trục 3/4, tầm khớp 2/3/4, và chờ user nói tiếp tục. User đòi sửa → sửa Task 2 rồi chạy lại Task 2–3.

---

### Task 4: `xuat_ros2_nhom7.py` — mesh, quán tính, URDF, `khop.json`

**Files:**
- Create: `canhtay_nhom7/script/xuat_ros2_nhom7.py`
- Modify: `canhtay_nhom7/script/kiem_tra_nhom7_h.py` (thêm test trước `def main()`)

**Interfaces:**
- Consumes: `dung_nhom7_h.{FILE_RA, FILE_BAO_CAO, LINK, HUONG_QUY_UOC, diem_tcp}`; `xuat_ros2.{CHA, KHOP_CUA_LINK, MAU, GIOI_HAN_KHOP, truc_khop, goc_link, xuat_stl}`; `tinh_quan_tinh.quan_tinh_link(ds, goc) -> (kg, Vector mm, I kg.m2)`.
- Produces: `ros2/canhtay_nhom7/meshes/{base_link,link_1..link_6}.stl`, `ros2/canhtay_nhom7/urdf/canhtay.urdf.xacro`, `ros2/canhtay_nhom7/config/khop.json` với khoá `truc_mm{"joint_i": [px,py,pz,ax,ay,az]}`, `gioi_han_do{"1".."6": [lo,hi]}`, `tcp_mm [x,y,z]`, `tcp_link6_m [x,y,z]`, `khoi_luong_kg{link: kg}`; hàm `chia_link(doc) -> {link: [Part::Feature]}`.

- [ ] **Step 1: Thêm test hỏng** vào `kiem_tra_nhom7_h.py`:

```python
def test_chia_link_ban_H_du_va_dung_cho():
    import xuat_ros2_nhom7 as x7
    import dung_nhom7_h as d7
    lk = x7.chia_link(mo(V2))
    assert sum(len(v) for v in lk.values()) == len(hh.mon(mo(V2)))
    ten = {k: {hh.ten_ngan(o.Label) for o in v} for k, v in lk.items()}
    assert d7.SERVO[3] in ten['link_2'] and d7.SERVO[4] in ten['link_4'] and d7.U_MOI in ten['link_3']
    for k, v in lk.items():                                  # moi link lien khoi ket cau
        assert any(not hh.la_oc(o.Label) for o in v), k


def test_urdf_va_khop_json_sinh_ra():
    import xuat_ros2_nhom7 as x7
    with open(x7.FILE_KHOP) as f:
        k = json.load(f)
    r = ET.parse(x7.FILE_URDF).getroot()
    j = {e.get('name'): e for e in r.findall('joint')}
    assert all(j['joint_%d' % i].get('type') == 'revolute' for i in range(1, 7))
    assert j['joint_4'].find('limit') is not None
    assert all(k['gioi_han_do'][str(i)] == [-90.0, 90.0] for i in range(1, 7)), k['gioi_han_do']
    assert k['tam_hinh_hoc_do'] == bao()['gioi_han_hinh_hoc']
    for i in range(1, 7):
        assert os.path.getsize(os.path.join(x7.THU_MUC_MESH, 'link_%d.stl' % i)) > 1000
    assert (App.Vector(*k['tcp_mm']) - App.Vector(*bao()['tcp_mm'])).Length < 1e-3
```

- [ ] **Step 2:** Chạy test → 2 test mới `FAIL` (chưa có module).
- [ ] **Step 3: Viết `canhtay_nhom7/script/xuat_ros2_nhom7.py`**

```python
"""
Dua canhtay_nhom7_h.FCStd sang ROS 2: chia 7 link (dung_nhom7_h.LINK), xuat STL moi link trong
he truc rieng, tinh quan tinh, sinh URDF + config/khop.json cho goi canhtay_nhom7.
KHONG co bang DH: moi joint = 1 phep tinh tien + 1 truc quay, q = 0 = tu the trong FreeCAD.
CHAY TU GOC REPO:  NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/xuat_ros2_nhom7.py
"""
import json
import math
import os
import sys

import FreeCAD as App

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('NHOM7_MAIN', None))
import hinh_hoc as hh
import dung_nhom7_h as d7
import xuat_ros2 as xr
import tinh_quan_tinh as tq

GOI = os.path.join(hh.GOC, 'canhtay_nhom7/ros2/canhtay_nhom7')
FILE_URDF = os.path.join(GOI, 'urdf', 'canhtay.urdf.xacro')
THU_MUC_MESH = os.path.join(GOI, 'meshes')
FILE_KHOP = os.path.join(GOI, 'config', 'khop.json')
# User 26/09/2026: moi khop lay base = 0 va cho xoay +-90 do (khong dung tam do cu cua canhtay_moi).
# Tam hinh hoc (quet va cham trong dung_nhom7_h) chi ghi vao khop.json 'tam_hinh_hoc_do' de canh bao:
# Gazebo khong kiem tu va cham nen sim quay du +-90, robot that khop 4 dam cang U som hon.
GIOI_HAN = {i: (-90.0, 90.0) for i in range(1, 7)}
MACRO_THAN = [
    '  <xacro:macro name="than" params="ten mau_r mau_g mau_b m cx cy cz ixx ixy ixz iyy iyz izz">',
    '    <link name="${ten}">',
    '      <visual>',
    '        <geometry><mesh filename="${mesh}/${ten}.stl" scale="0.001 0.001 0.001"/></geometry>',
    '        <material name="mau_${ten}"><color rgba="${mau_r} ${mau_g} ${mau_b} 1"/></material>',
    '      </visual>',
    '      <collision>',
    '        <geometry><mesh filename="${mesh}/${ten}.stl" scale="0.001 0.001 0.001"/></geometry>',
    '      </collision>',
    '      <inertial>',
    '        <mass value="${m}"/><origin xyz="${cx} ${cy} ${cz}"/>',
    '        <inertia ixx="${ixx}" ixy="${ixy}" ixz="${ixz}" iyy="${iyy}" iyz="${iyz}" izz="${izz}"/>',
    '      </inertial>',
    '    </link>',
    '  </xacro:macro>', '']


def chia_link(doc):
    """{link: [Part::Feature]} - ket cau theo d7.LINK, oc vit theo mon ket cau gan nhat."""
    obj = hh.mon(doc)
    theo_ten = {hh.ten_ngan(o.Label): o for o in obj}
    link, cua = {k: [] for k in d7.LINK}, {}
    for k, ds in d7.LINK.items():
        for t in ds:
            if t not in theo_ten:
                raise RuntimeError('khong tim thay %r' % t)
            link[k].append(theo_ten[t])
            cua[theo_ten[t].Name] = k
    con = [o for o in obj if o.Name not in cua]
    thieu = [hh.ten_ngan(o.Label) for o in con if not hh.la_oc(o.Label)]
    if thieu:
        raise RuntimeError('mon ket cau chua gan link: %s' % thieu)
    xuong = [(o.Name, o.Shape) for o in obj if o.Name in cua]
    for o in con:
        link[cua[hh.gan_nhat(o, xuong)]].append(o)
    return link


def sinh_urdf(truc, goc, qt, gioi, tcp_m):
    d = ['<?xml version="1.0"?>', '<!--',
         '  Canh tay nhom7 (chu H khop 3-4, motor 2/3 lat) - SINH TU DONG boi',
         '  canhtay_nhom7/script/xuat_ros2_nhom7.py tu mo_hinh/canhtay_nhom7_h.FCStd. DUNG SUA TAY.',
         '  Goc moi link nam tren truc khop dan dong no, huong truc = he the gioi cua file CAD,',
         '  nen moi joint chi la 1 phep TINH TIEN (rpy = 0) va q = 0 la dung tu the trong FreeCAD.',
         '  Khong co bang DH (user: do robot that roi moi lam DH).',
         '  Gioi han moi khop +-90 do quanh base (user chot); tam va cham hinh hoc xem config/khop.json.',
         '-->',
         '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="canhtay_nhom7">', '',
         '  <xacro:arg name="use_gazebo" default="false"/>',
         '  <xacro:property name="mesh" value="package://canhtay_nhom7/meshes"/>', ''] + MACRO_THAN
    d += ['  <link name="world"/>',
          '  <joint name="world_fixed" type="fixed"><parent link="world"/><child link="base_link"/></joint>', '']
    for link in ['base_link'] + list(xr.CHA):
        r, g, b = xr.MAU[link]
        q = qt[link]
        c = [v / 1000.0 for v in q['tam_khoi']]
        I = q['quan_tinh']
        d.append('  <xacro:than ten="%s" mau_r="%g" mau_g="%g" mau_b="%g" m="%.5f"'
                 ' cx="%.6f" cy="%.6f" cz="%.6f"'
                 ' ixx="%.9f" ixy="%.9f" ixz="%.9f" iyy="%.9f" iyz="%.9f" izz="%.9f"/>'
                 % (link, r, g, b, q['khoi_luong'], c[0], c[1], c[2],
                    I[0][0], I[0][1], I[0][2], I[1][1], I[1][2], I[2][2]))
    d.append('')
    for i, link in enumerate(xr.CHA, 1):
        cha = xr.CHA[link]
        v = goc[link] - goc[cha]
        a = truc[link][1]
        lo, hi = gioi[i]
        d += ['  <!-- %s: %s -->' % (xr.KHOP_CUA_LINK[link], link),
              '  <joint name="joint_%d" type="revolute">' % i,
              '    <parent link="%s"/><child link="%s"/>' % (cha, link),
              '    <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>' % (v.x / 1000, v.y / 1000, v.z / 1000),
              '    <axis xyz="%.6f %.6f %.6f"/>' % (a.x, a.y, a.z),
              '    <limit lower="%.6f" upper="%.6f" effort="5" velocity="2"/>'
              % (math.radians(lo), math.radians(hi)),
              '  </joint>', '']
    d += ['  <!-- diem cuoi: noi hai ngon kim cham nhau (dung_nhom7_h.diem_tcp). revolute 0..0 chu',
          '       khong fixed: fixed bi Gazebo gop (lump) vao link_6, PosePublisher khong thay. -->',
          '  <link name="tcp">',
          '    <visual><geometry><sphere radius="0.006"/></geometry>',
          '      <material name="do_tcp"><color rgba="1 0 0 1"/></material></visual>',
          '    <inertial><mass value="0.000001"/>',
          '      <inertia ixx="1e-12" ixy="0" ixz="0" iyy="1e-12" iyz="0" izz="1e-12"/></inertial>',
          '  </link>',
          '  <joint name="tcp_joint" type="revolute">',
          '    <parent link="link_6"/><child link="tcp"/>',
          '    <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>' % (tcp_m.x, tcp_m.y, tcp_m.z),
          '    <axis xyz="0 0 1"/><limit lower="0" upper="0" effort="0" velocity="0"/>',
          '  </joint>', '',
          '  <xacro:if value="$(arg use_gazebo)">',
          '    <xacro:include filename="$(find canhtay_nhom7)/urdf/ros2_control.xacro"/>',
          '    <xacro:include filename="$(find canhtay_nhom7)/urdf/tcp_gazebo.xacro"/>',
          '  </xacro:if>', '</robot>']
    return '\n'.join(d) + '\n'


def main():
    doc = App.openDocument(d7.FILE_RA)
    with open(d7.FILE_BAO_CAO) as f:
        bao = json.load(f)
    link_mon = chia_link(doc)
    tho = xr.truc_khop(doc)
    truc = {}
    for i, link in enumerate(xr.CHA, 1):
        p, a = tho[link]
        truc[link] = (p, a if a.dot(d7.HUONG_QUY_UOC[i]) > 0 else a * -1)
    goc = xr.goc_link(truc)
    xr.xuat_stl(link_mon, goc, THU_MUC_MESH)
    qt = {}
    for link in ['base_link'] + list(xr.CHA):
        m, c, I = tq.quan_tinh_link(link_mon[link], goc[link])
        qt[link] = {'khoi_luong': round(m, 6), 'tam_khoi': [round(c.x, 4), round(c.y, 4), round(c.z, 4)],
                    'quan_tinh': [[round(v, 10) for v in h] for h in I]}
    tcp = d7.diem_tcp(doc)
    tcp_m = (tcp - goc['link_6']) * 0.001
    gioi = GIOI_HAN
    os.makedirs(os.path.dirname(FILE_URDF), exist_ok=True)
    os.makedirs(os.path.dirname(FILE_KHOP), exist_ok=True)
    with open(FILE_URDF, 'w') as f:
        f.write(sinh_urdf(truc, goc, qt, gioi, tcp_m))
    khop = {
        'truc_mm': {'joint_%d' % i: d7.vl(truc[l][0]) + d7.vl(truc[l][1]) for i, l in enumerate(xr.CHA, 1)},
        'gioi_han_do': {str(i): [round(gioi[i][0], 3), round(gioi[i][1], 3)] for i in range(1, 7)},
        'tam_hinh_hoc_do': bao['gioi_han_hinh_hoc'],
        'tcp_mm': d7.vl(tcp), 'tcp_link6_m': [round(tcp_m.x, 6), round(tcp_m.y, 6), round(tcp_m.z, 6)],
        'khoi_luong_kg': {k: v['khoi_luong'] for k, v in qt.items()},
    }
    with open(FILE_KHOP, 'w') as f:
        json.dump(khop, f, indent=2)
    for i, l in enumerate(xr.CHA, 1):
        print('KHOP %d qua %s huong %s gioi han %s' % (i, d7.vl(truc[l][0]), d7.vl(truc[l][1]), gioi[i]))
    print('TCP %s mm (link_6: %s m)' % (d7.vl(tcp), khop['tcp_link6_m']))
    print('DA GHI %s + %s' % (FILE_URDF, FILE_KHOP))
    sys.stdout.flush()


if _CHAY:
    main()
```

- [ ] **Step 4: Chạy** — `NHOM7_MAIN=1 timeout 1800 freecad.cmd canhtay_nhom7/script/xuat_ros2_nhom7.py 2>&1 | grep -E "^STL|TONG|^KHOP|^TCP|^DA GHI|xception"` → 7 dòng `STL`, 6 dòng `KHOP`, không `xception`.
- [ ] **Step 5:** Chạy toàn bộ `kiem_tra_nhom7_h.py` → tất cả `OK`.

---

### Task 5: Gói ROS 2 `canhtay_nhom7` + pytest

**Files (tạo hết dưới `canhtay_nhom7/ros2/canhtay_nhom7/`):** `package.xml`, `setup.py`, `setup.cfg`, `resource/canhtay_nhom7` (file rỗng), `canhtay_nhom7/__init__.py` (rỗng), `canhtay_nhom7/tcp_gazebo.py`, `urdf/ros2_control.xacro`, `urdf/tcp_gazebo.xacro`, `config/controllers.yaml`, `launch/gazebo.launch.py`, `worlds/ban_ve.sdf` (chép), `test/test_urdf.py`, `test/test_tcp_gazebo.py`.

**Interfaces:**
- Consumes: `urdf/canhtay.urdf.xacro`, `meshes/*.stl`, `config/khop.json` (Task 4).
- Produces: executable `tcp_gazebo`, launch `gazebo.launch.py` (args `headless`, `tcp_pose`), topic `/tcp_pose` (`geometry_msgs/msg/PointStamped`, frame `base_link`), bridge `/model/canhtay_nhom7/pose` (`tf2_msgs/msg/TFMessage`), hàm `tcp_gazebo.tim_link(tf_msg, ten='tcp') -> TransformStamped | None`.

- [ ] **Step 1: Viết test hỏng trước** — `test/test_tcp_gazebo.py`:

```python
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

from canhtay_nhom7.tcp_gazebo import tim_link


def _tf(*ten):
    m = TFMessage()
    for i, t in enumerate(ten):
        x = TransformStamped()
        x.child_frame_id = t
        x.transform.translation.x = float(i)
        m.transforms.append(x)
    return m


def test_tim_link_tcp_co_tien_to_model():
    t = tim_link(_tf('canhtay_nhom7::link_6', 'canhtay_nhom7::tcp'))
    assert t is not None and t.transform.translation.x == 1.0


def test_tim_link_tcp_khong_tien_to():
    assert tim_link(_tf('link_6', 'tcp')).transform.translation.x == 1.0


def test_khong_nham_ten_gan_giong():
    assert tim_link(_tf('tcp_joint', 'xtcp', 'canhtay_nhom7::tcp_x')) is None
```

  và `test/test_urdf.py`:

```python
"""URDF nhom7 khop voi FreeCAD (config/khop.json do xuat_ros2_nhom7.py sinh)."""
import json
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

GOI = 'canhtay_nhom7'
KHOP = ['joint_%d' % i for i in range(1, 7)]


def _share():
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory(GOI)
    except Exception:
        pytest.skip('chua colcon build canhtay_nhom7')


def _urdf(gz):
    f = os.path.join(_share(), 'urdf', 'canhtay.urdf.xacro')
    return ET.fromstring(xacro.process_file(f, mappings={'use_gazebo': 'true' if gz else 'false'}).toxml())


def _khop():
    with open(os.path.join(_share(), 'config', 'khop.json')) as f:
        return json.load(f)


def _joint(r):
    return {e.get('name'): e for e in r.findall('joint')}


def test_du_6_khop_quay_va_tcp_khong_lump():
    j = _joint(_urdf(False))
    assert all(j[k].get('type') == 'revolute' for k in KHOP)
    lim = j['tcp_joint'].find('limit')
    assert j['tcp_joint'].get('type') == 'revolute'
    assert float(lim.get('lower')) == 0.0 == float(lim.get('upper'))


def test_goc_link_nam_tren_truc_khop_cad():
    j, k = _joint(_urdf(False)), _khop()
    tong = np.zeros(3)
    for ten in KHOP:
        o = j[ten].find('origin')
        assert o.get('rpy') == '0 0 0'
        tong += np.array([float(x) for x in o.get('xyz').split()])
        # moi origin in %.6f (sai +-5e-7 m) -> cong 6 bac toi 3e-6
        assert np.allclose(tong, np.array(k['truc_mm'][ten][:3]) / 1000.0, atol=5e-6), ten


def test_huong_truc_theo_quy_uoc():
    j = _joint(_urdf(False))
    # dung_nhom7_h.HUONG_QUY_UOC sau khi dung cang tay: 1 +Z, 2-3-4 +Y, 5 +Z (ra dau kim), 6 -X
    quy = {1: (2, 1), 2: (1, 1), 3: (1, 1), 4: (1, 1), 5: (2, 1), 6: (0, -1)}   # (thanh phan, dau)
    for i, (c, dau) in quy.items():
        a = [float(x) for x in j['joint_%d' % i].find('axis').get('xyz').split()]
        assert dau * a[c] > 0.9, (i, a)


def test_gioi_han_theo_khop_json_va_0_nam_trong():
    j, k = _joint(_urdf(False)), _khop()
    for i in range(1, 7):
        lim = j['joint_%d' % i].find('limit')
        lo, hi = float(lim.get('lower')), float(lim.get('upper'))
        assert np.allclose([lo, hi], np.radians(k['gioi_han_do'][str(i)]), atol=1e-6), i
        assert lo < 0.0 < hi, i


def test_tcp_tai_base_trung_cad():
    j, k = _joint(_urdf(False)), _khop()
    p = sum(np.array([float(x) for x in j[t].find('origin').get('xyz').split()]) for t in KHOP)
    p = p + np.array([float(x) for x in j['tcp_joint'].find('origin').get('xyz').split()])
    assert np.allclose(p, np.array(k['tcp_mm']) / 1000.0, atol=5e-6), p


def test_mesh_du_7_file():
    for l in ['base_link'] + ['link_%d' % i for i in range(1, 7)]:
        assert os.path.getsize(os.path.join(_share(), 'meshes', l + '.stl')) > 1000, l


def test_ros2_control_6_khop_deu_co_lenh_vi_tri_va_plugin_pose():
    r = _urdf(True)
    rc = r.find('ros2_control')
    ds = rc.findall('joint')
    assert [e.get('name') for e in ds] == KHOP
    assert all(e.find('command_interface').get('name') == 'position' for e in ds)
    assert any(p.get('filename') == 'gz-sim-pose-publisher-system' for p in r.iter('plugin'))


def test_controller_6_khop_tu_choi_lenh_thieu():
    with open(os.path.join(_share(), 'config', 'controllers.yaml')) as f:
        p = yaml.safe_load(f)['arm_controller']['ros__parameters']
    assert p['joints'] == KHOP and p['allow_partial_joints_goal'] is False
```

- [ ] **Step 2: Viết các file gói.** `package.xml`:

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>canhtay_nhom7</name>
  <version>0.1.0</version>
  <description>Canh tay nhom7 (chu H khop 3-4) - URDF mesh tu FreeCAD, Gazebo, toa do diem cuoi tu plugin Gazebo.</description>
  <maintainer email="tranduybao7605.work@gmail.com">ncd</maintainer>
  <license>MIT</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>ament_index_python</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>xacro</exec_depend>
  <exec_depend>builtin_interfaces</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>trajectory_msgs</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>tf2_msgs</exec_depend>
  <exec_depend>controller_manager</exec_depend>
  <exec_depend>joint_trajectory_controller</exec_depend>
  <exec_depend>joint_state_broadcaster</exec_depend>
  <exec_depend>ros_gz_sim</exec_depend>
  <exec_depend>ros_gz_bridge</exec_depend>
  <exec_depend>gz_ros2_control</exec_depend>

  <test_depend>python3-pytest</test_depend>
  <test_depend>python3-yaml</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

`setup.py`:

```python
import os
from glob import glob
from setuptools import setup

package_name = 'canhtay_nhom7'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.stl')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.json')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ncd',
    maintainer_email='tranduybao7605.work@gmail.com',
    description='Canh tay nhom7 - URDF, Gazebo, toa do diem cuoi tu plugin Gazebo.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'tcp_gazebo = canhtay_nhom7.tcp_gazebo:main',
            'kiem_gazebo = canhtay_nhom7.kiem_gazebo:main',
        ],
    },
)
```

`setup.cfg`:

```
[develop]
script_dir=$base/lib/canhtay_nhom7
[install]
install_scripts=$base/lib/canhtay_nhom7
```

`canhtay_nhom7/tcp_gazebo.py`:

```python
"""
Node: toa do diem cuoi DOC THANG TU PLUGIN GAZEBO (gz-sim-pose-publisher-system), khong qua dong
hoc / DH nao. Plugin phat vi tri moi link (gz.msgs.Pose_V) len /model/canhtay_nhom7/pose;
gazebo.launch.py bac cau sang ROS 2 thanh tf2_msgs/msg/TFMessage - GIU TEN link trong
child_frame_id (khac PoseArray cua canhtay_moi: mat ten, phai doan poses[0]). Node chon dung
link 'tcp' (khai bao trong urdf/canhtay.urdf.xacro) roi phat /tcp_pose.

Chay: ros2 run canhtay_nhom7 tcp_gazebo   (gazebo.launch.py tu chay)
"""
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

TOPIC_GAZEBO = '/model/canhtay_nhom7/pose'
TEN_LINK = 'tcp'
KHUNG = 'base_link'     # PosePublisher phat pose link so voi model; model gan cung tai goc = base_link


def tim_link(tf_msg, ten=TEN_LINK):
    """TransformStamped cua link `ten` (ten co the kem tien to 'model::'), hoac None."""
    for t in tf_msg.transforms:
        if t.child_frame_id.split('::')[-1] == ten:
            return t
    return None


class TcpGazebo(Node):
    def __init__(self):
        super().__init__('tcp_gazebo')
        self.pub = self.create_publisher(PointStamped, '/tcp_pose', 10)
        self.create_subscription(TFMessage, TOPIC_GAZEBO, self._nhan, 10)
        self._da_bao = False

    def _nhan(self, msg):
        t = tim_link(msg)
        if t is None:
            if not self._da_bao:
                self.get_logger().error('khong thay link %r trong %s, chi co: %s'
                                        % (TEN_LINK, TOPIC_GAZEBO, [x.child_frame_id for x in msg.transforms]))
                self._da_bao = True
            return
        p = PointStamped()
        p.header.stamp = t.header.stamp
        p.header.frame_id = KHUNG
        v = t.transform.translation
        p.point.x, p.point.y, p.point.z = v.x, v.y, v.z
        self.pub.publish(p)


def main():
    rclpy.init()
    node = TcpGazebo()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

`urdf/ros2_control.xacro` (6 khớp đều có `command_interface` — bài học `canhtay_moi` 23/09: bỏ đi là khớp trôi):

```xml
<?xml version="1.0"?>
<!-- ros2_control cho canhtay_nhom7: CA 6 khop deu co command_interface position. Khop 5, 6 khoa
     o 0 bang QUY UOC gui lenh (controllers.yaml), khong bo command_interface - canhtay_moi da
     kiem chung 23/09/2026: bo di thi Gazebo khong giu, khop troi theo trong luc. -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <ros2_control name="GazeboSimSystem" type="system">
    <hardware>
      <plugin>gz_ros2_control/GazeboSimSystem</plugin>
    </hardware>
    <xacro:macro name="khop_ctrl" params="name">
      <joint name="${name}">
        <command_interface name="position"/>
        <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
        <state_interface name="velocity"/>
      </joint>
    </xacro:macro>
    <xacro:khop_ctrl name="joint_1"/>
    <xacro:khop_ctrl name="joint_2"/>
    <xacro:khop_ctrl name="joint_3"/>
    <xacro:khop_ctrl name="joint_4"/>
    <xacro:khop_ctrl name="joint_5"/>
    <xacro:khop_ctrl name="joint_6"/>
  </ros2_control>

  <gazebo>
    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
      <parameters>$(find canhtay_nhom7)/config/controllers.yaml</parameters>
    </plugin>
  </gazebo>
</robot>
```

`urdf/tcp_gazebo.xacro`:

```xml
<?xml version="1.0"?>
<!-- Plugin GOC cua Gazebo tu doc vi tri moi link (ke ca link "tcp") trong luc mo phong, phat
     /model/canhtay_nhom7/pose (gz.msgs.Pose_V). Khong code project nao tinh toan. -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <gazebo>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_link_pose>true</publish_link_pose>
      <publish_collision_pose>false</publish_collision_pose>
      <publish_visual_pose>false</publish_visual_pose>
      <publish_nested_model_pose>false</publish_nested_model_pose>
      <use_pose_vector_msg>true</use_pose_vector_msg>
    </plugin>
  </gazebo>
</robot>
```

`config/controllers.yaml`:

```yaml
# gain: gz_ros2_control dieu khien vi tri bang P-control ra van toc; tu ~3 tro len mat on dinh
# (do o canhtay_moi). Giu 1.0.
gz_ros_control:
  ros__parameters:
    position_proportional_gain: 1.0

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
    open_loop_control: false
    constraints:
      goal_time: 0.0
      stopped_velocity_tolerance: 0.05
```

`launch/gazebo.launch.py`:

```python
"""Chay canh tay nhom7 trong Gazebo.

    ros2 launch canhtay_nhom7 gazebo.launch.py                  # co cua so Gazebo
    ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true   # server-only
    ros2 launch canhtay_nhom7 gazebo.launch.py tcp_pose:=false  # khong chay node tcp_gazebo

Bac cau /model/canhtay_nhom7/pose (gz.msgs.Pose_V cua PosePublisher) sang tf2_msgs/msg/TFMessage
(giu ten link) - node tcp_gazebo loc link "tcp" phat /tcp_pose.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import xacro

TEN = 'canhtay_nhom7'


def generate_launch_description():
    pkg = get_package_share_directory(TEN)
    robot_description = xacro.process_file(os.path.join(pkg, 'urdf', 'canhtay.urdf.xacro'),
                                           mappings={'use_gazebo': 'true'}).toxml()
    world_file = os.path.join(pkg, 'worlds', 'ban_ve.sdf')
    # Gazebo doi package:// thanh model:// roi tim trong GZ_SIM_RESOURCE_PATH - thieu la khong thay mesh
    dat_duong = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(pkg) + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', ''))
    co_gz = PythonExpression(["'-r -s ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r '"])
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [co_gz, world_file]}.items())
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', TEN, '-z', '0.0'], output='screen')
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                             '/model/%s/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' % TEN],
                  output='screen')
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'], output='screen')
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller'], output='screen')
    tcp = Node(package=TEN, executable='tcp_gazebo', parameters=[{'use_sim_time': True}],
               output='screen', condition=IfCondition(LaunchConfiguration('tcp_pose')))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server-only'),
        DeclareLaunchArgument('tcp_pose', default_value='true', description='chay node tcp_gazebo'),
        dat_duong, gz, rsp, bridge, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, tcp])),
    ])
```

  Chép thế giới: `mkdir -p canhtay_nhom7/ros2/canhtay_nhom7/worlds && cp canhtay_moi/ros2/canhtay_kit/worlds/ban_ve.sdf canhtay_nhom7/ros2/canhtay_nhom7/worlds/` (chỉ đọc nguồn). Tạo `resource/canhtay_nhom7` và `canhtay_nhom7/__init__.py` rỗng. `kiem_gazebo.py` viết ở Task 6 — tạm tạo file có `def main(): raise SystemExit('chua viet')` để `setup.py` build được.

- [ ] **Step 3: Build + test**

Run: `cd /home/ncd/learnspaces/robot/canhtay_nhom7/ros2 && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install 2>&1 | tail -3 && source install/setup.bash && colcon test --packages-select canhtay_nhom7 2>&1 | tail -3; colcon test-result --verbose | tail -15`
Expected: build `Finished`, `11 tests, 0 errors, 0 failures, 0 skipped` (8 test_urdf + 3 test_tcp_gazebo). Test `skipped` = môi trường chưa source → sửa lệnh, không bỏ qua.

---

### Task 6: Chạy Gazebo thật — `kiem_gazebo`

**Files:** Create: `canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/kiem_gazebo.py` (thay file tạm)

**Interfaces:**
- Consumes: topic `/joint_states`, `/tcp_pose`, `/arm_controller/joint_trajectory`; `config/khop.json` (`tcp_mm`).
- Produces: log `OK/FAIL` + dòng `SO LIEU ...` (Task 7 dán vào `CHUNG_MINH_TOPIC.md`).

- [ ] **Step 1: Viết `kiem_gazebo.py`**

```python
"""Kiem canh tay nhom7 tren Gazebo THAT (chay SAU khi da launch gazebo.launch.py).
    ros2 run canhtay_nhom7 kiem_gazebo
In OK/FAIL tung buoc, thoat 0 neu dat het. Dong 'SO LIEU' dung cho CHUNG_MINH_TOPIC.md."""
import json
import math
import os
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

KHOP = ['joint_%d' % i for i in range(1, 7)]


class Kiem(Node):
    def __init__(self):
        super().__init__('kiem_gazebo')
        self.q, self.tcp = {}, None
        self.create_subscription(JointState, '/joint_states', self._q, 10)
        self.create_subscription(PointStamped, '/tcp_pose', self._tcp, 10)
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

    def _q(self, m):
        if m.header.frame_id == 'base_link':          # bo ke la tren mang LAN
            self.q.update(zip(m.name, m.position))

    def _tcp(self, m):
        self.tcp = (m.point.x, m.point.y, m.point.z)

    def cho(self, giay, xong=lambda: False):
        het = time.time() + giay
        while time.time() < het and not xong():
            rclpy.spin_once(self, timeout_sec=0.1)

    def gui(self, ten, goc, giay=2):
        m = JointTrajectory()
        m.joint_names = list(ten)
        d = JointTrajectoryPoint()
        d.positions = [float(x) for x in goc]
        d.time_from_start = Duration(sec=giay)
        m.points = [d]
        self.pub.publish(m)


def main():
    rclpy.init()
    n = Kiem()
    loi = []

    def kiem(dat, ten):
        print('  %s %s' % ('OK  ' if dat else 'FAIL', ten))
        sys.stdout.flush()
        if not dat:
            loi.append(ten)

    with open(os.path.join(get_package_share_directory('canhtay_nhom7'), 'config', 'khop.json')) as f:
        tcp_cad = [v / 1000.0 for v in json.load(f)['tcp_mm']]
    n.cho(90, lambda: all(k in n.q for k in KHOP) and n.tcp is not None)
    kiem(all(k in n.q for k in KHOP), '/joint_states co du 6 khop')
    kiem(n.tcp is not None, '/tcp_pose co du lieu tu plugin Gazebo')
    if loi:
        sys.exit(1)
    n.cho(3)
    lech = math.dist(n.tcp, tcp_cad) * 1000
    print('SO LIEU base: q = %s  tcp = %s' % ([round(n.q[k], 4) for k in KHOP], [round(v, 5) for v in n.tcp]))
    kiem(lech < 2.0, 'tcp tai base trung CAD (lech %.2f mm)' % lech)
    q4 = n.q['joint_4']
    n.gui(KHOP[:4], [0, 0, 0, -0.3])
    n.cho(5)
    kiem(abs(n.q['joint_4'] - q4) < 0.02, 'lenh chi 4 ten bi controller tu choi (khop 4 dung yen)')
    tcp0 = n.tcp
    n.gui(KHOP, [0, 0, 0, -0.5, 0, 0])
    n.cho(10)
    kiem(abs(n.q['joint_4'] + 0.5) < 0.05, 'khop 4 toi -0.5 rad (%.3f)' % n.q['joint_4'])
    kiem(abs(n.q['joint_5']) < 0.02 and abs(n.q['joint_6']) < 0.02,
         'khop 5, 6 van o 0 (%.4f, %.4f)' % (n.q['joint_5'], n.q['joint_6']))
    doi = math.dist(n.tcp, tcp0) * 1000
    print('SO LIEU joint_4=-0.5: q = %s  tcp = %s' % ([round(n.q[k], 4) for k in KHOP], [round(v, 5) for v in n.tcp]))
    kiem(doi > 5.0, 'tcp doi theo khop 4 (%.1f mm)' % doi)
    n.gui(KHOP, [0] * 6)
    n.cho(6)
    print('TAT CA DAT.' if not loi else 'HONG: %s' % loi)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if loi else 0)


if __name__ == '__main__':
    main()
```

- [ ] **Step 2: Build lại** (Task 5 Step 3, phần `colcon build`).
- [ ] **Step 3: Chạy Gazebo nền (cô lập domain/partition, lưu PGID)**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/ros2 && source /opt/ros/jazzy/setup.bash && source install/setup.bash \
 && export ROS_DOMAIN_ID=77 GZ_PARTITION=nhom7_kiem \
 && setsid ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true \
    > /tmp/claude-1000/-home-ncd-learnspaces-robot/4b35aacc-6efe-40c3-a115-be7217a15c2c/scratchpad/gz_nhom7.log 2>&1 &
echo $! > /tmp/claude-1000/-home-ncd-learnspaces-robot/4b35aacc-6efe-40c3-a115-be7217a15c2c/scratchpad/gz_nhom7.pid
```

- [ ] **Step 4: Chạy kiểm** — cùng môi trường: `... && export ROS_DOMAIN_ID=77 GZ_PARTITION=nhom7_kiem && timeout 180 ros2 run canhtay_nhom7 kiem_gazebo`
  Expected: 7 dòng `OK`, 2 dòng `SO LIEU`, `TAT CA DAT.` Nếu `/tcp_pose` không có dữ liệu → đọc log `gz_nhom7.log` + `ros2 topic echo --once /model/canhtay_nhom7/pose` (xem `child_frame_id` thật), sửa `tim_link` + test cho đúng tên thật; **không** quay về lấy `poses[0]`.
- [ ] **Step 5: Tắt đúng Gazebo của mình**: `kill -- -$(cat .../scratchpad/gz_nhom7.pid); sleep 3; pgrep -f "GZ_PARTITION=nhom7_kiem|nhom7_kiem" || echo DA_TAT` (không `pkill gz`).
- [ ] **Step 6:** Lưu nguyên văn output Step 4 vào `.../scratchpad/kiem_gazebo.txt` cho Task 7.

---

### Task 7: Gói gửi bạn + tổng quan + STEP

**Files:**
- Create: `canhtay_nhom7/script/xuat_step_nhom7.py`, `canhtay_nhom7/TONG_QUAN_GUI_BAN.md`, toàn bộ `canhtay_nhom7/goi_gui_ban/…`

**Interfaces:**
- Consumes: `mo_hinh/canhtay_nhom7_h.FCStd`, `ros2/canhtay_nhom7/config/khop.json`, output Task 6.
- Produces: thư mục `goi_gui_ban/` như File Structure, `gazebo_ros2/topic.zip`.

- [ ] **Step 1: STEP** — tạo `canhtay_nhom7/script/xuat_step_nhom7.py`:

```python
"""Xuat canhtay_nhom7_h.FCStd ra STEP cho ban dung CAD khac.
CHAY TU GOC REPO:  NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/xuat_step_nhom7.py"""
import os
import sys

import FreeCAD as App
import Import

GOC = '/home/ncd/learnspaces/robot'
VAO = os.path.join(GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd')
RA = os.path.join(GOC, 'canhtay_nhom7/goi_gui_ban/freecad/canhtay_nhom7_h.step')

if os.environ.pop('NHOM7_MAIN', None):
    doc = App.openDocument(VAO)
    os.makedirs(os.path.dirname(RA), exist_ok=True)
    Import.export([o for o in doc.Objects if o.TypeId == 'Part::Feature'], RA)
    print('DA LUU %s (%.1f MB)' % (RA, os.path.getsize(RA) / 1048576))
    sys.stdout.flush()
```

  Run: `NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/xuat_step_nhom7.py 2>&1 | grep -E "DA LUU|xception"` rồi `cp canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd canhtay_nhom7/goi_gui_ban/freecad/`.

- [ ] **Step 2: Bản sao `.msg` + bỏ giá trị** (quyết định 4):

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/goi_gui_ban/gazebo_ros2/topic
for m in builtin_interfaces/Time builtin_interfaces/Duration std_msgs/Header sensor_msgs/JointState \
         trajectory_msgs/JointTrajectory trajectory_msgs/JointTrajectoryPoint geometry_msgs/Point \
         geometry_msgs/PointStamped geometry_msgs/Vector3 geometry_msgs/Quaternion geometry_msgs/Transform \
         geometry_msgs/TransformStamped tf2_msgs/TFMessage; do
  mkdir -p msg/$(dirname $m); cp /opt/ros/jazzy/share/$(dirname $m)/msg/$(basename $m).msg msg/$m.msg
done
python3 - <<'EOF'
import glob
for f in glob.glob('msg/*/*.msg'):
    ra = []
    for d in open(f).read().splitlines():
        than, dau, chu = d.partition('#')
        tu = than.split()
        if len(tu) >= 3 or '=' in than:          # "kieu ten gia_tri" / "KIEU TEN=GIA_TRI" -> bo gia tri
            d = '%s %s' % (tu[0], tu[1].split('=')[0]) + ('  #' + chu if dau else '')
        ra.append(d)
    open(f, 'w').write('\n'.join(ra) + '\n')
EOF
python3 -c "import glob; bad=[(f,d) for f in glob.glob('msg/*/*.msg') for d in open(f) if len(d.partition('#')[0].split())>=3 or '=' in d.partition('#')[0]]; print('CON GIA TRI:', bad) if bad else print('MSG SACH:', len(glob.glob('msg/*/*.msg')), 'file')"
```

  Expected: `MSG SACH: 13 file` (chỉ `Quaternion.msg` bị bỏ `0 0 0 1`).

- [ ] **Step 3: `topic/package.xml`**:

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>canhtay_nhom7_topic_ref</name>
  <version>0.1.0</version>
  <description>
    KHONG chua code, KHONG chua Node. Chi khai bao cac goi ROS 2 chuan can cai de
    publish/subscribe dung cac topic that cua canh tay nhom7 trong Gazebo:
    /arm_controller/joint_trajectory, /joint_states, /tf, /tcp_pose, /model/canhtay_nhom7/pose.
    File trong msg/ la BAN SAO tham khao (da bo gia tri mac dinh), khong dung de build lai.
  </description>
  <maintainer email="tranduybao7605.work@gmail.com">ncd</maintainer>
  <license>MIT</license>

  <exec_depend>std_msgs</exec_depend>
  <exec_depend>builtin_interfaces</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>trajectory_msgs</exec_depend>
  <exec_depend>tf2_msgs</exec_depend>
</package>
```

- [ ] **Step 4: `goi_gui_ban/gazebo_ros2/TOPIC_DIEU_KHIEN.md`** (chép thành `topic/TOPIC_DIEU_KHIEN.md` luôn):

````markdown
# Topic ROS 2 / Gazebo của cánh tay nhom7

Chỉ liệt kê topic điều khiển/đọc dữ liệu khi chạy trong Gazebo + định dạng gói tin. Không kèm
URDF, mesh, bảng DH, code động học hay code publish/subscribe — bạn tự viết node theo framework
của mình và tự truyền giá trị. Bản sao `.msg` (đã bỏ giá trị mặc định) ở `topic/msg/`.

Đánh số `joint_1` … `joint_6`, đơn vị **radian**. Hướng trục + giới hạn: `topic/GOC_KHOP.md`.

| Topic | Kiểu gói tin | Chiều |
|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | ghi — **đủ 6 tên**, `joint_5`, `joint_6` luôn `0.0` |
| `/joint_states` | `sensor_msgs/msg/JointState` | đọc — góc 6 khớp (~100 Hz) |
| `/tf` | `tf2_msgs/msg/TFMessage` | đọc — gốc từng link (không phải điểm cuối) |
| `/tcp_pose` | `geometry_msgs/msg/PointStamped` | đọc — điểm cuối, **lấy thẳng từ plugin Gazebo** |
| `/model/canhtay_nhom7/pose` | `tf2_msgs/msg/TFMessage` | đọc — dữ liệu thô của plugin: mọi link, có tên (`…tcp` là điểm cuối) |

## 1. Điều khiển khớp — `/arm_controller/joint_trajectory`

- Mỗi lệnh phải có **đủ 6 tên**: `["joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"]`.
- **Khớp 5, 6 cố định**: luôn gửi `0.0` ở hai vị trí đó.
- Lệnh thiếu tên (ví dụ chỉ 4 khớp) bị controller **từ chối cả lệnh**, không khớp nào chạy.

```
trajectory_msgs/JointTrajectory
  string[] joint_names          # du 6 ten
  JointTrajectoryPoint[] points
    float64[] positions         # goc muc tieu (radian), cung thu tu joint_names
    duration  time_from_start   # vd 2 s
```

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, 0.2, -0.3, -0.5, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

## 2. Đọc góc khớp — `/joint_states`

```
sensor_msgs/JointState
  std_msgs/Header header   (frame_id = "base_link")
  string[]  name           # joint_1 .. joint_6
  float64[] position       # radian
  float64[] velocity
  float64[] effort
```

Nếu chạy trên LAN chung, lọc `header.frame_id == "base_link"` để bỏ bản tin lạ.

## 3. Toạ độ điểm cuối

**`/tcp_pose`** (dùng cái này): `geometry_msgs/PointStamped`, `frame_id = "base_link"`, `point.x/y/z`
(mét) là điểm hai ngón kìm chạm nhau. Node `tcp_gazebo` lấy nó **trực tiếp từ plugin Gazebo**
`gz-sim-pose-publisher-system` (vị trí link `tcp` trong bộ giải vật lý) — không qua động học/DH.

**`/model/canhtay_nhom7/pose`**: dữ liệu thô của plugin, `tf2_msgs/TFMessage`; mỗi phần tử
`transforms[i]` có `child_frame_id` là tên link — chọn phần tử có tên kết thúc bằng `tcp`.
Khác `canhtay_moi` (mảng `PoseArray` không tên, phải nhớ `poses[0]`).

`/tf` chỉ phát từng cặp cha–con liền kề (`base_link→link_1→…→link_6`), không có điểm cuối.
````

- [ ] **Step 5: `topic/GOC_KHOP.md`** — in bảng giới hạn (±90) + tầm va chạm hình học từ JSON rồi dán vào file:
  `python3 -c "import json; k=json.load(open('canhtay_nhom7/ros2/canhtay_nhom7/config/khop.json')); [print('| joint_%s | %.1f° | %.1f° |' % (i, *k['gioi_han_do'][i])) for i in sorted(k['gioi_han_do'])]; print(k['tam_hinh_hoc_do'])"`

```markdown
# Góc khớp — dáng base và giới hạn min/max

Không cung cấp chiều dài khâu — tự đo từ `freecad/canhtay_nhom7_h.step`. File này chỉ cung cấp góc.

## Gốc toạ độ (`base_link`)

Tâm đế, ngay trên trục khớp 1, trục Z thẳng đứng lên trên. Mọi toạ độ điểm cuối tính từ đây.

## Dáng base (q = 0)

Cả 6 khớp = 0° đúng ở tư thế lưu trong file FreeCAD/STEP đã gửi: tay trên và cẳng tay
**thẳng đứng**, kìm chĩa lên.

## Trục Z từng khớp (chiều dương theo quy tắc bàn tay phải)

Mốc nhìn: đứng ở **phía motor 6** (servo kìm chìa ra một phía cột ở đỉnh tay; tấm đế chìa phía ngược lại), nhìn vào cột:
- **joint_1**: chỉ lên trên
- **joint_2, joint_3, joint_4**: chỉ sang **tay phải**; góc dương = tay ngả về phía mình (phía motor 6)
- **joint_5**: dọc cẳng tay, chỉ **lên trên**, hướng ra đầu kìm
- **joint_6**: nằm ngang dọc thân motor 6, chỉ từ phía mình vào cột — trục servo kìm

## Giới hạn min/max

| Khớp | Min | Max |
|---|---|---|
<dán 6 dòng in ra từ lệnh trên>

- Mọi khớp: base = 0°, cho xoay **±90°** (giới hạn trong mô phỏng).
- joint_5, joint_6: khoá cố định tại 0° (luôn gửi 0.0).
- ⚠️ Va chạm cơ khí thật (quét trên CAD, bước 10°, dán số `tam_hinh_hoc_do` in ra ở lệnh trên):
  joint_4 chỉ quay được ≈ −60°…+10° trước khi holder motor 5 đâm càng chữ U; Gazebo không
  kiểm va chạm giữa các khâu nên trong mô phỏng vẫn quay đủ ±90°.
```

- [ ] **Step 6: `topic/CHUNG_MINH_TOPIC.md`** — gồm: lệnh launch (`ros2 launch canhtay_nhom7 gazebo.launch.py`), 4 lệnh `ros2 topic echo --once` (`/joint_states`, `/tcp_pose`, `/model/canhtay_nhom7/pose`, `/tf`), lệnh `ros2 topic pub` ở mục 1, và **nguyên văn** các dòng `OK …` + 2 dòng `SO LIEU …` từ `scratchpad/kiem_gazebo.txt` (Task 6), ghi ngày chạy 26/09/2026. Không bịa số.
- [ ] **Step 7: `topic/README.md`** — viết theo khung `canhtay_moi/goi_gui_ban/gazebo_ros2/topic/README.md`: bảng "đọc file nào để làm gì" (TOPIC_DIEU_KHIEN, GOC_KHOP, CHUNG_MINH_TOPIC, CAI_DAT, STEP), bảng 5 topic ở Step 4, cây message (JointTrajectory, JointState, TFMessage→TransformStamped→Transform→Vector3/Quaternion, PointStamped→Point, Header→Time), mục "Cách dùng": **không build thư mục này bằng colcon** (bản sao tham khảo; build lại dưới tên gói khác thì kiểu không khớp topic thật), chỉ cần cài gói trong `package.xml` (có sẵn trong `ros-jazzy-desktop`); ghi chú `Quaternion.msg` đã bỏ giá trị mặc định (`w` mặc định 1 trên kiểu thật).
- [ ] **Step 8: `goi_gui_ban/CAI_DAT.md`**: `sed -e 's/canhtay_tu_the_base/canhtay_nhom7_h/g' -e 's/canhtay_kit/canhtay_nhom7/g' canhtay_moi/goi_gui_ban/CAI_DAT.md > canhtay_nhom7/goi_gui_ban/CAI_DAT.md`, rồi đọc lại, sửa câu nào không còn đúng.
- [ ] **Step 9: `goi_gui_ban/README.md`** — bảng nội dung (freecad FCStd/STEP; `gazebo_ros2/TOPIC_DIEU_KHIEN.md`; `gazebo_ros2/topic/` + `topic.zip`; `CAI_DAT.md`), mục **Không có trong gói**: bảng DH, code động học, code publish/subscribe, URDF/mesh/world; mục điểm cuối: `/tcp_pose` lấy thẳng từ plugin Gazebo.
- [ ] **Step 10:** `cd canhtay_nhom7/goi_gui_ban/gazebo_ros2 && zip -qr topic.zip topic && unzip -l topic.zip | tail -1`.
- [ ] **Step 11: `canhtay_nhom7/TONG_QUAN_GUI_BAN.md`** theo đúng 5 mục của `canhtay_moi/TONG_QUAN_GUI_BAN.md`: (1) ROS 2/Gazebo làm gì (URDF sinh từ CAD bản H, 6 khớp, `arm_controller` 6 khớp — khớp 5/6 khoá bằng quy ước gửi 0; `joint_state_broadcaster`; `robot_state_publisher`; link `tcp` + plugin PosePublisher + node `tcp_gazebo` → `/tcp_pose`; lệnh `ros2 launch canhtay_nhom7 gazebo.launch.py`), (2) bạn điều khiển thế nào, (3) bảng 5 topic, (4) bảng gói gửi, (5) cách đọc điểm cuối. Không có DH ở đâu cả.

---

### Task 8: README + người điều phối tự kiểm chứng

**Files:** Modify: `canhtay_nhom7/README.md`

- [ ] **Step 1: README** — thêm phần "Bản H (`mo_hinh/canhtay_nhom7_h.FCStd`)" (số lấy từ `bao_cao_nhom7_h.json`/`khop.json`, không gõ tay số khác): mở xem; thay đổi (lật motor 2 quanh tâm 4 ốc horn 1, `D2`; tay trên = bracket-2 → L → holder 3; cẳng tay = chữ H mới; bỏ `bo`; thêm `them`; horn 4 thay bằng bản chép horn 2); khe hở; trục 6 khớp; **Hệ quả phải biết**: (a) tư thế base = tay trên + cẳng tay thẳng đứng, kìm chĩa lên (cẳng tay đã xoay `goc3_dung` quanh trục 3); (b) giới hạn URDF mọi khớp ±90° (user chốt) nhưng va chạm thật: khớp 4 chỉ ≈ `gioi_han_hinh_hoc[4]`, khớp 2/3 xem `gioi_han_hinh_hoc`; (c) tay trên 77.8 mm, cẳng tay 102 mm (v1: 102 / 130), cánh tay dời `D2`; (d) horn 2/3/4 lắp lại → **xung base khớp 2, 3, 4, 5 phải dò lại**; (e) chưa có DH. Cách chạy lại (build → test → chụp → xuất ROS → colcon → Gazebo); bảng ảnh `h_*`; bẫy mới gặp (nếu có).
- [ ] **Step 2 (người điều phối, không giao subagent):** chạy lại độc lập Task 2 Step 5, Task 4 Step 5, Task 5 Step 3, Task 6 Step 3–5; dán output thật.
- [ ] **Step 3:** xem tận mắt 4 ảnh ở Task 3 Step 6; mở thử `canhtay_nhom7_h.FCStd` bằng GUI thấy cả cánh tay.
- [ ] **Step 4:** `md5sum canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd` và so danh sách `md5_canhtay_moi.txt` (`md5sum -c --quiet`); file nào đổi → kiểm có nằm trong đường ghi của script mình không (không được có), báo user nếu do phiên khác.
- [ ] **Step 5:** `git status --short canhtay_nhom7 canhtay_moi .gitignore` — chỉ `canhtay_nhom7/` + `.gitignore` đổi do plan này. Không commit (chờ user bảo).

## Verification (end-to-end)

1. `NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/dung_nhom7_h.py` → `QUET khop 4: tu do [-60, 10]`, `THEM 18 mon`, không `xception`.
2. `KIEM_NHOM7=1 freecad.cmd canhtay_nhom7/script/kiem_tra_nhom7_h.py 2>&1 | grep -E "OK|FAIL|TEST|xception"` → `TAT CA TEST DAT.` (18 test).
3. `NHOM7_MAIN=1 DISPLAY=:1 freecad canhtay_nhom7/script/chup_nhom7_h.py` → 10 ảnh `anh/h_*.png`; mở `canhtay_nhom7_h.FCStd` thấy cả tay, motor 3 trên đỉnh cột, cẳng tay chữ H dựng thẳng đứng, kìm chĩa lên.
3b. `khop.json`: `gioi_han_do` mọi khớp `[-90, 90]`; URDF `<limit>` ±1.570796.
4. `cd canhtay_nhom7/ros2 && colcon build --symlink-install && colcon test` → 11 test đạt.
5. Gazebo headless + `ros2 run canhtay_nhom7 kiem_gazebo` → 7 `OK`, `/tcp_pose` tại base lệch CAD < 2 mm, khớp 4 tới −0.5 rad, khớp 5/6 ≈ 0, lệnh 4 tên bị từ chối.
6. `goi_gui_ban/` đủ file, `MSG SACH: 13 file`, không có URDF/mesh/DH/code.
