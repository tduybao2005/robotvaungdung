# Cổng lệnh an toàn cho Gazebo — khớp kẹt ở giới hạn + đâm sàn làm tắt Gazebo — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> **Riêng repo này (memory của user):** chạy cả plan bằng **đúng 1 subagent, tuần tự**, bắt nó dán output thật của mọi lệnh test/Gazebo; cuối cùng người điều phối **tự chạy lại** test + 2 lần kiểm Gazebo (Task 4).

**Goal:** Trong Gazebo của cả `canhtay_nhom7` lẫn `canhtay_moi` (gói `canhtay_kit`): gửi góc vượt giới hạn thì khớp chỉ tới đúng giới hạn; lệnh làm tay đâm thớt/sàn thì tay dừng ngay trên mặt; Gazebo không bao giờ bị tắt; và **sau mọi trường hợp đó lệnh mới vẫn chạy, không kẹt**.

**Architecture:** Một node `cong_lenh` (file y hệt nhau ở hai gói) đứng giữa topic công khai `/arm_controller/joint_trajectory` và `arm_controller` (controller được đổi tên đầu vào thành topic ẩn `/arm_controller/_lenh_da_loc` qua `--controller-ros-args`). Node kẹp góc vào giới hạn URDF, rồi quét đường đi bằng FK từ URDF + vỏ lồi mesh + vật cản đọc từ world SDF để cắt lệnh ở chỗ còn cách mặt 2 mm. Lớp vật lý: Gazebo nhận URDF **nới giới hạn 5°** (chỉ lúc spawn) để khớp không bao giờ chạm chặn của DART, và world dùng bộ giải **PGS** thay Dantzig để va chạm (nếu vẫn xảy ra) không làm abort Gazebo.

**Tech Stack:** ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8, DART 6.13.2), `gz_ros2_control` 1.2.20, `controller_manager` 4.48 (spawner có `--controller-ros-args`), `joint_trajectory_controller`, Python (`numpy`, `scipy.spatial.ConvexHull`, `xacro`), `pytest`, `colcon`.

**Spec:** tin nhắn user 27/09/2026 (phần *Context* dưới) + kết quả tái hiện trong phần *Nguyên nhân*.

---

## Context

User báo hai lỗi:
1. `canhtay_nhom7`: xoay khớp (hình như khớp 4) tới ±90° thì **kẹt**, các lệnh sau không xoay/di chuyển được nữa.
2. `canhtay_moi`: vài trường hợp tay **đụng sàn mà vẫn ép xuống thì Gazebo tự tắt**. Muốn: góc vượt giới hạn → khớp chỉ tới giới hạn; chạm sàn → robot dừng ngay chỗ sàn (không đi hết giá trị), toạ độ điểm cuối vẫn đúng/kéo về được; **đặc biệt** sau các trường hợp đó vẫn gửi góc mới và di chuyển được, không kẹt.

## Nguyên nhân (đã tái hiện 27/09/2026, Gazebo headless, domain riêng)

| Thử | Kết quả |
|---|---|
| nhom7: lệnh khớp 4 = +90° (= giới hạn) rồi lệnh 0 | khớp 4 **đứng yên ở 90°** mãi; `controller_state.feedback` khớp 4 = 1.5707960000001726 (vượt giới hạn 1.7e-13), controller vẫn ra lệnh 0 |
| khớp 2, 3, 5 tới giới hạn | cũng kẹt; khớp 1 (trục đứng) **không** kẹt; khớp 2/4 chỉ nhả ra khi khớp 3 xoay làm đổi hướng trọng lực |
| lệnh 89.943° (giới hạn − 1e-3 rad), Dantzig | về 0 được. Nhưng với PGS, tay nặng đi động vẫn **vọt qua đích 0.06°** → chạm giới hạn → kẹt. Lùi 1e-5 rad thì kẹt ngay |
| **Nới giới hạn vật lý ±5° chỉ trong model spawn vào Gazebo**, lệnh đúng ±90° | khớp 2, 3, 4, 5 tới 90° rồi **về 0 được, không kẹt lần nào** |
| nhom7 `[0, 90, 90, 90, 0, 0]°` / kit `[0, 126, 0, 109, 0, 0]°` (đâm thớt) | Gazebo **abort** (exit 134): `BoxedLcpConstraintSolver → dSolveLCP → dLCP::transfer_i_from_C_to_N → _dLDLTRemove → abort` — bộ giải Dantzig của DART chết vì mesh 40k–150k tam giác cho quá nhiều điểm tiếp xúc |
| Cùng lệnh, world có `<dart><solver><solver_type>pgs</solver_type></solver></dart>` | **không crash**, tay dừng ở sàn, về 0 được (3/3 kịch bản kit, 2/2 nhom7). Nhưng lực tiếp xúc đẩy lệch cả khớp không ra lệnh (kit khớp 3 bị đẩy −37° khi lệnh 0), RTF tụt ~0.7 |
| Độ võng PGS so với Dantzig | lệnh khớp 2 = 80°: PGS 80.006°, Dantzig 80.000° (≈0.03 mm ở đầu kìm) |
| FK từ URDF + đỉnh vỏ lồi mesh + thớt/sàn đọc từ world | khoảng hở tính ra **−0.7 … +0.0 mm ở mọi tư thế Gazebo dừng thật vì chạm** (nhom7 2 tư thế, kit 4 tư thế); 0.3–2.7 ms mỗi tư thế |
| `spawner arm_controller --controller-ros-args '-r /arm_controller/joint_trajectory:=/arm_controller/_lenh_da_loc'` | controller nghe topic ẩn; topic cũ không còn subscriber |

Kết luận: (1) DART 6.13 **bỏ lệnh servo khi khớp nằm trên giới hạn vị trí**, trọng lực đè khớp dính luôn — bệnh chung cả hai tay, không riêng khớp 4. (2) "Gazebo tự tắt" là **crash** của bộ giải Dantzig khi mesh đâm thớt/sàn — cũng xảy ra ở cả hai tay.

## Hướng sửa (đã chứng minh từng phần bằng bản sao trong scratchpad)

1. **Node `cong_lenh`** nhận mọi lệnh ở topic công khai (tên giữ nguyên — bạn bè không phải đổi gì), kẹp góc vào giới hạn URDF, quét đường thẳng trong không gian khớp (cách JTC chạy lệnh 1 điểm) và cắt lệnh ở chỗ mọi link còn cách thớt/sàn 2 mm. Đang ở sát sàn mà lệnh có đích an toàn thì **luôn cho đi hết** — lệnh kéo tay về không bao giờ bị chặn.
2. **Gazebo nhận URDF nới giới hạn 5°** (`noi_rong_gioi_han`, chỉ ở `create -string`); `robot_state_publisher`, ros2_control và `cong_lenh` giữ URDF gốc → lệnh bị kẹp ở ±90° thật, khớp không bao giờ chạm chặn vật lý.
3. **World dùng PGS**: lớp dự phòng nếu vẫn có va chạm (ví dụ ai gọi action `follow_joint_trajectory`, không đi qua cổng).

Áp dụng **cho cả hai gói** — cả hai đều có đủ hai lỗi.

## Global Constraints

- **Không commit** trừ khi user bảo (`canhtay_nhom7/` còn untracked, user chưa quyết).
- **Không sửa file sinh tự động**: `urdf/canhtay.urdf.xacro`, `config/khop.json`, `meshes/*.stl` của cả hai gói. Giới hạn cho Gazebo chỉ nới lúc launch.
- **Không đụng** DH / xung / `xung_base.json` / `bang_khop.py` / `dong_hoc.py` / `tcp_pose.py` / `tcp_gazebo.py`.
- `cong_lenh.py` và `kiem_cong_lenh.py` **y hệt từng byte** ở `canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/` và `canhtay_moi/ros2/canhtay_kit/canhtay_kit/`.
- Hằng số: `TOPIC_VAO = '/arm_controller/joint_trajectory'`, `TOPIC_RA = '/arm_controller/_lenh_da_loc'`, `BIEN_VAT_LY = 5°`, `BIEN_SAN = 0.002 m`, `DUNG_SAI_SAN = 0.0005 m`, `BUOC_KIEM = 1°`.
- Mọi lệnh Bash: `source /opt/ros/jazzy/setup.bash` (+ `install/setup.bash` của workspace tương ứng). Chạy Gazebo thử **luôn** kèm `export ROS_DOMAIN_ID=87 GZ_PARTITION=kiem_cong_lenh ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (máy đang mở Gazebo cho bạn ở domain 1/2), chạy nền bằng `setsid`, tắt bằng `kill -INT -- -<pgid>` của **chính mình**, không `pkill gz`.
- Log/tạm: `NHAP=/tmp/claude-1000/-home-ncd-learnspaces-robot-ket-noi-tu-xa/a8c66299-dea9-4417-9319-52735abc9c45/scratchpad`.
- Tên hàm/biến tiếng Việt không dấu, comment không dấu như cả repo; tài liệu `.md` tiếng Việt có dấu.
- Mốc test trước khi sửa: nhom7 **11 passed**; kit **94 passed, 1 failed** (`test_urdf.py::test_truc_khop_dung_nhu_trong_freecad` — trục khớp 2 đã lật dấu so với hằng CAD trong test, lỗi có sẵn, **ngoài phạm vi, đừng sửa**).

## Review Focus

- **Lệnh có NaN/inf** (code DH của bạn chia cho 0) → bỏ lệnh, tay đứng yên, lệnh sau vẫn chạy — `test_lenh_co_nan_bi_bo` (Task 1).
- **Cổng lệnh lỗi nội bộ** (mesh/world đổi, numpy lỗi) → vẫn chuyển lệnh đã kẹp, không sinh ra kiểu "kẹt" mới — `test_loi_kiem_san_van_cho_lenh_da_kep_di_qua` (Task 1).
- **Đang nằm trên sàn (sau lần bị cắt) rồi lệnh về base** mà đường thẳng sượt sàn → vẫn đi hết; gửi lại lệnh đâm sàn thì chỉ lún thêm tối đa 0.5 mm — `test_dang_cham_san_ve_base_luon_di_duoc_lun_them_khong` + `test_gui_lai_lenh_dam_san_khong_lun_them` (Task 1).
- **Quỹ đạo nhiều điểm có `velocities`**, đoạn giữa đâm sàn → cắt ở đó, bỏ các điểm sau, bỏ velocities ở điểm cắt, lệnh gốc không bị sửa — `test_quy_dao_nhieu_diem_cat_tai_doan_dam_san` (Task 1).
- **`joint_names` đảo thứ tự** (bạn tự viết node) → kẹp đúng khớp theo tên, giữ thứ tự — `test_ten_khop_dao_thu_tu_van_kep_dung_khop` (Task 1).

---

## File Structure

| File | Việc |
|---|---|
| `canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py` (mới) | lõi thuần (URDF→chuỗi khớp, FK, STL→vỏ lồi, world→vật cản, khoảng hở, kẹp, quét đường, `loc_lenh`, `noi_rong_gioi_han`) + node `CongLenh` |
| `canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/kiem_cong_lenh.py` (mới) | kiểm trên Gazebo thật (OK/FAIL) |
| `canhtay_nhom7/ros2/canhtay_nhom7/test/test_cong_lenh.py` (mới) | test lõi trên mô hình nhom7 + world PGS + 2 bản sao y hệt |
| `canhtay_nhom7/ros2/canhtay_nhom7/{launch/gazebo.launch.py, worlds/ban_ve.sdf, setup.py, package.xml}` | nối cổng, nới giới hạn khi spawn, PGS, entry point, phụ thuộc |
| `canhtay_moi/ros2/canhtay_kit/canhtay_kit/{cong_lenh.py, kiem_cong_lenh.py}` (mới, **chép y hệt**) | như trên |
| `canhtay_moi/ros2/canhtay_kit/test/test_cong_lenh.py` (mới) | FK đối chiếu `dong_hoc.tcp_urdf`, khoảng hở ở tư thế Gazebo dừng thật, khớp 2 dừng trên thớt, world PGS |
| `canhtay_moi/ros2/canhtay_kit/{launch/gazebo.launch.py, worlds/ban_ve.sdf, setup.py, package.xml, README.md}` | như trên + ghi bẫy |
| `canhtay_nhom7/README.md`, `canhtay_nhom7/goi_gui_ban/gazebo_ros2/TOPIC_DIEU_KHIEN.md`, `…/topic/TOPIC_DIEU_KHIEN.md`, `canhtay_moi/goi_gui_ban/gazebo_ros2/topic/TOPIC_DIEU_KHIEN.md` | tài liệu hành vi mới |

---

### Task 1: Lõi `cong_lenh.py` + test trên mô hình nhom7

**Files:**
- Create: `canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py`
- Test: `canhtay_nhom7/ros2/canhtay_nhom7/test/test_cong_lenh.py`
- Create: `docs/superpowers/plans/2026-09-27-cong-lenh-gioi-han-san-gazebo.md` (bản chép plan này)

**Interfaces:**
- Consumes: gói `canhtay_nhom7` đã build sẵn (`canhtay_nhom7/ros2/install`, share có `urdf/`, `meshes/`, `worlds/ban_ve.sdf`, `config/khop.json`).
- Produces (module `<goi>.cong_lenh`):
  - hằng `GOI: str`, `TOPIC_VAO`, `TOPIC_RA`, `KHUNG_GAZEBO = 'base_link'`, `BIEN_VAT_LY`, `BIEN_SAN`, `DUNG_SAI_SAN`, `BUOC_KIEM`
  - `doc_urdf(goi=GOI) -> str`; `doc_chuoi(urdf_xml) -> dict[str, dict]`; `khung(chuoi, q: dict) -> dict[str, (R 3x3, p 3)]`
  - `doc_stl(duong) -> ndarray (n,3)`; `dinh_vo_loi(P) -> ndarray`; `doc_vat_can(sdf_duong) -> list[tuple]`; `khoang_ho(W, vat_can) -> float`
  - `class MoHinh(urdf_xml, thu_muc_mesh, sdf_duong)`: `.chuoi`, `.gioi_han: dict[str, (lo, hi)]`, `.vat_can`, `.dinh: dict[str, ndarray]`, `MoHinh.tu_goi(goi=GOI)`, `.kep(ten, goc) -> float`, `.khoang_ho(q: dict) -> float`, `.phan_an_toan(ten: list, q_dau, q_cuoi) -> float`
  - `loc_lenh(mo_hinh, msg: JointTrajectory, q_hien: dict) -> (JointTrajectory | None, list[str])`
  - `noi_rong_gioi_han(urdf_xml, bien=BIEN_VAT_LY) -> str`
  - `class CongLenh(Node)`, `main()`

- [ ] **Step 1: Chép plan vào repo**

```bash
cp /home/ncd/.claude/plans/t-mu-n-l-p-plan-imperative-cherny.md /home/ncd/learnspaces/robot/docs/superpowers/plans/2026-09-27-cong-lenh-gioi-han-san-gazebo.md
```

- [ ] **Step 2: Viết test (chưa có module → phải đỏ)**

`canhtay_nhom7/ros2/canhtay_nhom7/test/test_cong_lenh.py`:

```python
"""Cong lenh (cong_lenh.py) tren mo hinh canhtay_nhom7.

Tu the 'Gazebo dung that' do 27/09/2026: gui lenh dam san vao Gazebo (DART, bo giai PGS), doc
/joint_states luc tay nam im tren thot - mo hinh va cham phai cho khoang ho ~0 o do.
"""
import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_nhom7 import cong_lenh as cl

GOI = 'canhtay_nhom7'
KHOP = ['joint_%d' % i for i in range(1, 7)]
NUA_PI = 1.570796                       # gioi han URDF +-90 do (in %.6f)
DAM_SAN = [0, 1.5, 1.5, 1.5, 0, 0]      # rad - lenh lam Gazebo abort (Dantzig) 27/09/2026
GAZEBO_DUNG = [[0, 48.7, 58.8, 85.9, 0, 0], [0, 65.63, 26.245, 67.5, 0, 0]]    # do


@pytest.fixture(scope='module')
def mh():
    try:
        return cl.MoHinh.tu_goi(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_nhom7')


def _lenh(goc, giay=2.0, ten=KHOP):
    m = JointTrajectory()
    m.joint_names = list(ten)
    d = JointTrajectoryPoint()
    d.positions = [float(x) for x in goc]
    d.time_from_start = Duration(sec=int(giay), nanosec=int(round((giay % 1) * 1e9)))
    m.points = [d]
    return m


def _q(goc_do):
    return dict(zip(KHOP, np.radians(goc_do)))


def _giay(d):
    return d.sec + d.nanosec * 1e-9


def test_gioi_han_du_6_khop_bo_tcp_joint(mh):
    assert sorted(mh.gioi_han) == KHOP
    for t in KHOP:
        assert mh.gioi_han[t] == pytest.approx((-NUA_PI, NUA_PI), abs=1e-9), t


def test_chi_kiem_6_link_quay(mh):
    assert sorted(mh.dinh) == ['link_%d' % i for i in range(1, 7)]
    assert all(len(v) > 50 for v in mh.dinh.values())


def test_fk_tcp_tai_base_trung_khop_json(mh):
    with open(os.path.join(get_package_share_directory(GOI), 'config', 'khop.json')) as f:
        tcp = np.array(json.load(f)['tcp_mm']) / 1000.0
    assert np.allclose(cl.khung(mh.chuoi, {})['tcp'][1], tcp, atol=5e-6)


def test_fk_khop_1_quay_90_do_xoay_tcp_quanh_truc_z(mh):
    # truc khop 1 = +Z di qua x = y = 0 (khop.json truc_mm joint_1)
    p0 = cl.khung(mh.chuoi, {})['tcp'][1]
    p = cl.khung(mh.chuoi, {'joint_1': math.pi / 2})['tcp'][1]
    assert np.allclose(p, [-p0[1], p0[0], p0[2]], atol=1e-6)


def test_vat_can_doc_tu_world(mh):
    mat = [v for v in mh.vat_can if v[0] == 'mat']
    tru = [v for v in mh.vat_can if v[0] == 'tru']
    assert len(mat) == 1 and len(tru) == 1
    assert mat[0][1] == pytest.approx(-0.0345)
    assert tru[0][1:] == pytest.approx((-0.02522, 0.00075, 0.0, 0.13225), abs=1e-9)


def test_khoang_ho_base_xa_san(mh):
    assert mh.khoang_ho({}) > 0.05


@pytest.mark.parametrize('goc_do', GAZEBO_DUNG)
def test_khoang_ho_trung_cho_gazebo_dung_that(mh, goc_do):
    assert abs(mh.khoang_ho(_q(goc_do))) < 0.002


def test_goc_vuot_gioi_han_kep_ve_dung_gioi_han(mh):
    ra, ghi = cl.loc_lenh(mh, _lenh([-3.0, 0, 0, 2.5, 0, 0]), _q([0] * 6))
    d = ra.points[0]
    assert d.positions[0] == pytest.approx(-NUA_PI, abs=1e-9)
    assert d.positions[3] == pytest.approx(NUA_PI, abs=1e-9)
    assert list(d.positions[1:3]) + list(d.positions[4:]) == [0.0] * 4
    assert any('joint_4' in g for g in ghi) and any('joint_1' in g for g in ghi)


def test_lenh_trong_tam_xa_san_di_nguyen(mh):
    goc = [0.3, 0.2, -0.3, -0.5, 0, 0]
    ra, ghi = cl.loc_lenh(mh, _lenh(goc), _q([0] * 6))
    assert list(ra.points[0].positions) == pytest.approx(goc) and ghi == []
    assert _giay(ra.points[0].time_from_start) == pytest.approx(2.0)


def test_lenh_dam_san_bi_cat_dung_tren_san(mh):
    ra, ghi = cl.loc_lenh(mh, _lenh(DAM_SAN), _q([0] * 6))
    assert len(ra.points) == 1 and any('cham thot/san' in g for g in ghi)
    q = np.array(ra.points[0].positions)
    s = q[1] / DAM_SAN[1]
    assert 0.1 < s < 1.0
    assert np.allclose(q, s * np.array(DAM_SAN), atol=1e-9)          # nam tren doan thang
    assert _giay(ra.points[0].time_from_start) == pytest.approx(2.0 * s, abs=1e-6)
    assert cl.BIEN_SAN - 1e-4 <= mh.khoang_ho(dict(zip(KHOP, q))) <= cl.BIEN_SAN + 1e-3


def test_gui_lai_lenh_dam_san_khong_lun_them(mh):
    ra, _ = cl.loc_lenh(mh, _lenh(DAM_SAN), _q([0] * 6))
    q1 = dict(zip(KHOP, ra.points[0].positions))
    ra2, ghi = cl.loc_lenh(mh, _lenh(DAM_SAN), q1)
    q2 = dict(zip(KHOP, ra2.points[0].positions))
    assert any('cham thot/san' in g for g in ghi)
    assert mh.khoang_ho(q2) >= mh.khoang_ho(q1) - cl.DUNG_SAI_SAN - 1e-4


def test_dang_cham_san_ve_base_luon_di_duoc_lun_them_khong(mh):
    o_san = _q(GAZEBO_DUNG[0])                   # Gazebo dang tì thot, khoang ho ~ -0.7 mm
    ra, ghi = cl.loc_lenh(mh, _lenh([0] * 6), o_san)
    assert list(ra.points[0].positions) == [0.0] * 6 and ghi == []
    ra, ghi = cl.loc_lenh(mh, _lenh(DAM_SAN), o_san)
    q = dict(zip(KHOP, ra.points[0].positions))
    assert any('cham thot/san' in g for g in ghi)
    assert max(abs(q[t] - o_san[t]) for t in KHOP) < math.radians(3)
    assert mh.khoang_ho(q) >= mh.khoang_ho(o_san) - cl.DUNG_SAI_SAN - 1e-4


def test_quy_dao_nhieu_diem_cat_tai_doan_dam_san(mh):
    m = _lenh([0, 0.3, 0, 0, 0, 0], giay=1.0)
    for goc, giay in ((DAM_SAN, 3), ([0] * 6, 5)):
        d = JointTrajectoryPoint()
        d.positions = [float(x) for x in goc]
        d.time_from_start = Duration(sec=giay)
        m.points.append(d)
    for d in m.points:
        d.velocities = [0.0] * 6
    ra, ghi = cl.loc_lenh(mh, m, _q([0] * 6))
    assert len(ra.points) == 2
    assert list(ra.points[0].positions) == pytest.approx([0, 0.3, 0, 0, 0, 0])
    assert list(ra.points[0].velocities) == [0.0] * 6
    cuoi = ra.points[1]
    assert list(cuoi.velocities) == [] and 1.0 < _giay(cuoi.time_from_start) < 3.0
    assert mh.khoang_ho(dict(zip(KHOP, cuoi.positions))) >= cl.BIEN_SAN - 1e-4
    assert len(m.points) == 3                                # lenh goc khong bi sua


def test_ten_khop_dao_thu_tu_van_kep_dung_khop(mh):
    ten = KHOP[::-1]                                          # joint_6 .. joint_1
    ra, _ = cl.loc_lenh(mh, _lenh([0, 0, 2.5, 0, 0, 0], ten=ten), _q([0] * 6))
    assert list(ra.joint_names) == ten
    assert ra.points[0].positions[2] == pytest.approx(NUA_PI, abs=1e-9)    # o 2 = joint_4


def test_lenh_thieu_ten_chuyen_nguyen_xi(mh):
    m = _lenh([0, 0, 0, 2.5], ten=KHOP[:4])
    ra, ghi = cl.loc_lenh(mh, m, _q([0] * 6))
    assert ra is m and 'nguyen xi' in ghi[0]


def test_lenh_co_nan_bi_bo(mh):
    ra, ghi = cl.loc_lenh(mh, _lenh([0, float('nan'), 0, 0, 0, 0]), _q([0] * 6))
    assert ra is None and 'NaN' in ghi[0]


def test_loi_kiem_san_van_cho_lenh_da_kep_di_qua(mh, monkeypatch):
    def hong(q):
        raise RuntimeError('gia lap')
    monkeypatch.setattr(mh, 'khoang_ho', hong)
    ra, ghi = cl.loc_lenh(mh, _lenh([0, 0, 0, 2.5, 0, 0]), _q([0] * 6))
    assert ra.points[0].positions[3] == pytest.approx(NUA_PI, abs=1e-9)
    assert any(g.startswith('LOI') for g in ghi)


def test_noi_rong_gioi_han_chi_khop_quay_co_tam():
    try:
        goc = cl.doc_urdf(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_nhom7')

    def gh(x):
        return {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
                for j in ET.fromstring(x).findall('joint') if j.find('limit') is not None}

    a, b = gh(goc), gh(cl.noi_rong_gioi_han(goc))
    assert cl.BIEN_VAT_LY == pytest.approx(math.radians(5))
    for t in KHOP:
        assert b[t] == pytest.approx((a[t][0] - cl.BIEN_VAT_LY, a[t][1] + cl.BIEN_VAT_LY)), t
    assert b['tcp_joint'] == a['tcp_joint'] == (0.0, 0.0)
```

- [ ] **Step 3: Chạy test — phải đỏ**

Run: `cd /home/ncd/learnspaces/robot/canhtay_nhom7/ros2 && source /opt/ros/jazzy/setup.bash && source install/setup.bash && cd canhtay_nhom7 && python3 -m pytest -q -p no:cacheprovider test/test_cong_lenh.py 2>&1 | tail -3`
Expected: lỗi thu thập `ImportError: cannot import name 'cong_lenh'`.

- [ ] **Step 4: Viết `cong_lenh.py`**

`canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py`:

```python
"""
CONG LENH - loc moi lenh khop truoc khi toi arm_controller trong Gazebo.

    ros2 run <goi> cong_lenh          (gazebo.launch.py tu chay)

Moi nguoi van gui vao /arm_controller/joint_trajectory nhu cu (bang_khop, ros2 topic pub, may
ban qua Tailscale). arm_controller KHONG nghe topic do nua: gazebo.launch.py doi ten dau vao
cua no thanh TOPIC_RA (dau '_' = topic an, `ros2 topic list` khong hien). Node nay dung giua,
voi moi lenh:

  1. Kep goc vao [lower, upper] cua URDF - vuot gioi han thi khop chi toi DUNG gioi han.
  2. Quet quang duong (noi suy thang trong khong gian khop - cach JTC chay lenh 1 diem) xem
     link nao cham mat thot / san (doc tu worlds/ban_ve.sdf). Cham thi CAT lenh tai cho moi
     link con cach mat >= BIEN_SAN: tay dung ngay tren san, khong di het gia tri. Dang o sat
     san ma dich an toan thi cho di HET - lenh keo tay ve khong bao gio bi chan.
  3. Lenh sai ten khop / khong co diem -> chuyen NGUYEN XI (controller tu xu nhu truoc).
     Lenh co NaN/inf -> BO (gui toi Gazebo la no tung khop).
  Loi bat ky o buoc 2 -> van gui lenh DA KEP (buoc 1): cong hong khong duoc lam tay "ket".

Vi sao (tai hien 27/09/2026, Jazzy: DART 6.13.2, bo giai Dantzig mac dinh):
  - Khop NAM TREN gioi han vi tri thi DART bo lenh servo; trong luc de khop dinh luon o do,
    moi lenh sau khong nhuc nhich (khop 4 nhom7 len +90 do roi ket; khop 2, 3, 5 cung vay).
    Kep lui vao trong 1e-3 rad KHONG du: tay nang di dong van vot qua dich 0.06 do. Chong:
    gazebo.launch.py spawn vao Gazebo URDF NOI RONG gioi han BIEN_VAT_LY (noi_rong_gioi_han),
    con lenh bi kep o gioi han THAT -> khop khong bao gio cham chan vat ly cua DART.
  - Mesh link dam xuong thot/san lam Dantzig abort (dLCP::transfer_i_from_C_to_N -> abort,
    exit 134, Gazebo tat). Chong 2 lop: node nay chan truoc khi cham; world dung bo giai PGS
    (khong abort) phong khi van cham - vd ai goi action follow_joint_trajectory (khong qua cong).

Mo hinh va cham: dinh VO LOI mesh collision cua moi link sau khop quay + vat can static trong
world. Khoang ho tinh ra -0.7 .. +0.0 mm o dung nhung tu the Gazebo that dung vi cham san
(test_cong_lenh.py ghim lai).

BAN SAO Y HET: canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py va
canhtay_moi/ros2/canhtay_kit/canhtay_kit/cong_lenh.py (ca kiem_cong_lenh.py). Sua ben nay thi
chep sang ben kia - test_cong_lenh.py::test_hai_ban_sao_y_het cua canhtay_nhom7 chan lech.
"""
import copy
import math
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

GOI = __name__.split('.')[0]          # canhtay_nhom7 / canhtay_kit - cung mot file cho ca hai
TOPIC_VAO = '/arm_controller/joint_trajectory'
TOPIC_RA = '/arm_controller/_lenh_da_loc'
KHUNG_GAZEBO = 'base_link'            # frame_id cua joint_state_broadcaster - bo ke la tren LAN
BIEN_VAT_LY = math.radians(5.0)       # Gazebo cho khop qua gioi han URDF toi chung nay
BIEN_SAN = 0.002                      # m - tay dung cach mat thot/san chung nay
DUNG_SAI_SAN = 0.0005                 # m - dang sat san: nhac len / truot ngang van duoc
BUOC_KIEM = math.radians(1.0)         # buoc quet quang duong (khop di xa nhat moi buoc)


def _so(chuoi, mac_dinh='0 0 0'):
    return np.array([float(x) for x in (chuoi or mac_dinh).split()])


def R_rpy(rpy):
    """R = Rz(yaw).Ry(pitch).Rx(roll) - chuan URDF."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rodrigues(truc, goc):
    k = np.asarray(truc, dtype=float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(goc) * K + (1 - math.cos(goc)) * K @ K


def doc_urdf(goi=GOI):
    """URDF GOC (xacro da khai trien, use_gazebo=false) cua goi."""
    import xacro
    from ament_index_python.packages import get_package_share_directory
    return xacro.process_file(os.path.join(get_package_share_directory(goi), 'urdf',
                                           'canhtay.urdf.xacro')).toxml()


def doc_chuoi(urdf_xml):
    """{ten_link_con: dict(ten, loai, cha, xyz, rpy, truc, lo, hi)} - moi joint cua URDF."""
    ra = {}
    for j in ET.fromstring(urdf_xml).findall('joint'):
        o, a, gh = j.find('origin'), j.find('axis'), j.find('limit')
        ra[j.find('child').get('link')] = dict(
            ten=j.get('name'), loai=j.get('type'), cha=j.find('parent').get('link'),
            xyz=_so(None if o is None else o.get('xyz')),
            rpy=_so(None if o is None else o.get('rpy')),
            truc=_so(None if a is None else a.get('xyz'), '1 0 0'),
            lo=None if gh is None else float(gh.get('lower', '0')),
            hi=None if gh is None else float(gh.get('upper', '0')))
    return ra


def khung(chuoi, q):
    """{ten_link: (R 3x3, p 3)} trong he the gioi. q = {ten_joint: rad}, khop thieu = 0."""
    T = {}

    def lay(link):
        if link not in T:
            j = chuoi.get(link)
            if j is None:                                    # goc cay ('world')
                T[link] = (np.eye(3), np.zeros(3))
            else:
                R, p = lay(j['cha'])
                R2 = R @ R_rpy(j['rpy'])
                if j['loai'] in ('revolute', 'continuous'):
                    R2 = R2 @ rodrigues(j['truc'], q.get(j['ten'], 0.0))
                T[link] = (R2, p + R @ j['xyz'])
        return T[link]

    for link in chuoi:
        lay(link)
    return T


def doc_stl(duong):
    """STL nhi phan -> (n, 3) dinh, don vi GOC cua file (mesh CAD la mm)."""
    with open(duong, 'rb') as f:
        raw = f.read()
    n = struct.unpack('<I', raw[80:84])[0]
    if len(raw) != 84 + 50 * n:
        raise ValueError('%s khong phai STL nhi phan' % duong)
    v = np.frombuffer(raw, dtype=np.uint8, count=50 * n, offset=84).reshape(n, 50)[:, 12:48].copy()
    return v.view('<f4').reshape(n * 3, 3).astype(float)


def dinh_vo_loi(P):
    """Dinh vo loi: it hon mesh ~100 lan. Diem thap nhat (mat phang) van y het mesh goc."""
    from scipy.spatial import ConvexHull
    return P[ConvexHull(P).vertices]


def doc_vat_can(sdf_duong):
    """[('mat', z) | ('tru', cx, cy, z_tren, r)] - collision cua moi model static trong world.

    Chi hieu mat phang NAM NGANG va tru DUNG (du cho ban_ve.sdf). Gap hinh khac thi bao loi chu
    khong bo qua im lang - bo qua la cong lenh thung ma khong ai biet.
    """
    world = ET.parse(sdf_duong).getroot().find('world')
    ra = []
    for m in world.findall('model'):
        if (m.findtext('static') or '').strip() != 'true':
            continue
        for l in m.findall('link'):
            for c in l.findall('collision'):
                tu_the = [_so(e.findtext('pose'), '0 0 0 0 0 0') for e in (m, l, c)]
                if any(np.abs(t[3:]).max() > 1e-9 for t in tu_the):
                    raise ValueError('vat can %s bi xoay - chua ho tro' % m.get('name'))
                x, y, z = sum(t[:3] for t in tu_the)
                g = c.find('geometry')
                if g.find('plane') is not None:
                    if not np.allclose(_so(g.find('plane').findtext('normal')), [0, 0, 1]):
                        raise ValueError('mat phang %s khong nam ngang' % m.get('name'))
                    ra.append(('mat', float(z)))
                elif g.find('cylinder') is not None:
                    tru = g.find('cylinder')
                    ra.append(('tru', float(x), float(y),
                               float(z) + float(tru.findtext('length')) / 2,
                               float(tru.findtext('radius'))))
                else:
                    raise ValueError('vat can %s: hinh %s chua ho tro'
                                     % (m.get('name'), [e.tag for e in g]))
    return ra


def khoang_ho(W, vat_can):
    """Khoang cach NHO NHAT (m) tu cac diem W (n, 3) toi vat can; am = da lun vao."""
    d = math.inf
    for v in vat_can:
        if v[0] == 'mat':
            d = min(d, float((W[:, 2] - v[1]).min()))
            continue
        _, cx, cy, z_tren, r = v
        dr = np.hypot(W[:, 0] - cx, W[:, 1] - cy) - r        # > 0: ngoai mep tru
        dz = W[:, 2] - z_tren                                  # > 0: tren mat tru
        tren_hoac_trong = np.where(dz >= 0, dz, np.maximum(dz, dr))
        ngoai = np.where(dz <= 0, dr, np.hypot(dr, dz))
        d = min(d, float(np.where(dr <= 0, tren_hoac_trong, ngoai).min()))
    return d


class MoHinh:
    """Chuoi khop + gioi han + dinh vo loi moi link + vat can: du de kep lenh va do khoang ho."""

    def __init__(self, urdf_xml, thu_muc_mesh, sdf_duong):
        self.chuoi = doc_chuoi(urdf_xml)
        # khop dieu khien = revolute co tam > 0 (tcp_joint 0..0 chi de Gazebo khong lump link tcp)
        self.gioi_han = {j['ten']: (j['lo'], j['hi']) for j in self.chuoi.values()
                         if j['loai'] == 'revolute' and j['hi'] > j['lo']}
        self.vat_can = doc_vat_can(sdf_duong)
        self.dinh = {}              # chi link co mesh va nam SAU mot khop quay (base_link dung yen)
        for l in ET.fromstring(urdf_xml).findall('link'):
            mesh = l.find('collision/geometry/mesh')
            if mesh is None or not self._sau_khop_quay(l.get('name')):
                continue
            P = doc_stl(os.path.join(thu_muc_mesh, os.path.basename(mesh.get('filename'))))
            self.dinh[l.get('name')] = dinh_vo_loi(P * _so(mesh.get('scale'), '1 1 1'))

    @classmethod
    def tu_goi(cls, goi=GOI):
        from ament_index_python.packages import get_package_share_directory
        d = get_package_share_directory(goi)
        return cls(doc_urdf(goi), os.path.join(d, 'meshes'), os.path.join(d, 'worlds', 'ban_ve.sdf'))

    def _sau_khop_quay(self, link):
        while link in self.chuoi:
            if self.chuoi[link]['ten'] in self.gioi_han:
                return True
            link = self.chuoi[link]['cha']
        return False

    def kep(self, ten, goc):
        lo, hi = self.gioi_han[ten]
        return min(max(float(goc), lo), hi)

    def khoang_ho(self, q):
        """q {ten_joint: rad} -> khoang ho nho nhat (m) cua moi link toi thot/san."""
        T = khung(self.chuoi, q)
        return khoang_ho(np.vstack([P @ T[l][0].T + T[l][1] for l, P in self.dinh.items()]),
                         self.vat_can)

    def phan_an_toan(self, ten, q_dau, q_cuoi):
        """Phan s thuoc [0, 1] cua doan thang q_dau -> q_cuoi (khong gian khop) duoc di.

        - Dang xa san (khoang ho dau >= BIEN_SAN + DUNG_SAI_SAN): di toi khi moi link con cach
          mat BIEN_SAN.
        - Dang sat san (vua bi cat lan truoc, hay bi day vao): dich AN TOAN (>= BIEN_SAN) thi
          cho di HET - lenh keo tay ra khoi san LUON chay, khong bao gio ket; duong thang co set
          qua mat thi bo giai PGS lo. Dich van duoi san thi chi cho nhac len / truot ngang
          (khong xuong qua khoang ho dau - DUNG_SAI_SAN).
        Quet tung BUOC_KIEM roi chia doi 12 lan o doan dau tien thung nguong.
        """
        a, b = np.asarray(q_dau, dtype=float), np.asarray(q_cuoi, dtype=float)

        def ho(s):
            return self.khoang_ho(dict(zip(ten, a + s * (b - a))))

        ho_dau = ho(0.0)
        if ho_dau >= BIEN_SAN + DUNG_SAI_SAN:
            nguong = BIEN_SAN
        elif ho(1.0) >= BIEN_SAN:
            return 1.0
        else:
            nguong = ho_dau - DUNG_SAI_SAN
        n = max(1, int(math.ceil(float(np.abs(b - a).max()) / BUOC_KIEM)))
        s_ok = 0.0
        for i in range(1, n + 1):
            s = i / n
            if ho(s) < nguong:
                lo, hi = s_ok, s
                for _ in range(12):
                    giua = (lo + hi) / 2
                    lo, hi = (giua, hi) if ho(giua) >= nguong else (lo, giua)
                return lo
            s_ok = s
        return 1.0


def _giay(d):
    return d.sec + d.nanosec * 1e-9


def _thoi_luong(giay):
    ns = int(round(giay * 1e9))
    return Duration(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def loc_lenh(mo_hinh, msg, q_hien):
    """(lenh gui tiep | None, [ghi chu]). q_hien = {ten: rad} Gazebo dang o (/joint_states).

    None = bo lenh (co NaN/inf). Ba buoc: xem docstring module. Lenh goc KHONG bi sua.
    """
    ten = list(msg.joint_names)
    if sorted(ten) != sorted(mo_hinh.gioi_han) or not msg.points or \
            any(len(d.positions) != len(ten) for d in msg.points):
        return msg, ['chuyen nguyen xi: ten %s, %d diem - de controller tu xu' % (ten, len(msg.points))]
    if not all(math.isfinite(g) for d in msg.points for g in d.positions):
        return None, ['BO lenh co NaN/inf: %s' % [list(d.positions) for d in msg.points]]
    ra, ghi = copy.deepcopy(msg), []
    for d in ra.points:
        kep = [mo_hinh.kep(t, g) for t, g in zip(ten, d.positions)]
        ghi += ['%s: %.2f do ngoai gioi han -> kep ve %.2f do' % (t, math.degrees(g), math.degrees(k))
                for t, g, k in zip(ten, d.positions, kep) if abs(g - k) > 1e-12]
        d.positions = kep
    try:
        q_truoc, t_truoc = np.array([q_hien.get(t, 0.0) for t in ten]), 0.0
        for k, d in enumerate(ra.points):
            q, t = np.array(d.positions), _giay(d.time_from_start)
            s = mo_hinh.phan_an_toan(ten, q_truoc, q)
            if s < 1.0:
                q_dung = q_truoc + s * (q - q_truoc)
                d.positions = [float(x) for x in q_dung]
                d.velocities, d.accelerations, d.effort = [], [], []
                d.time_from_start = _thoi_luong(t_truoc + s * (t - t_truoc))
                ra.points = ra.points[:k + 1]
                ghi.append('cham thot/san: dung o %s do (%.0f%% quang duong toi diem %d)'
                           % ([round(math.degrees(x), 2) for x in q_dung], 100 * s, k))
                break
            q_truoc, t_truoc = q, t
    except Exception as e:           # cong hong van cho lenh DA KEP di qua - khong de tay ket
        ghi.append('LOI kiem san (%r) - chi kep gioi han, KHONG chan san' % e)
    return ra, ghi


def noi_rong_gioi_han(urdf_xml, bien=BIEN_VAT_LY):
    """URDF cho RIENG model spawn vao Gazebo: moi khop quay co tam > 0 noi rong `bien` moi dau.

    robot_state_publisher / ros2_control / cong lenh van dung URDF GOC. Lenh bi kep o gioi han
    goc nen khop khong bao gio cham chan vat ly cua DART (cham la DART bo lenh servo, trong luc
    de khop dinh luon - xem docstring module).
    """
    goc = ET.fromstring(urdf_xml)
    for j in goc.findall('joint'):
        gh = j.find('limit')
        if j.get('type') != 'revolute' or gh is None:
            continue
        lo, hi = float(gh.get('lower')), float(gh.get('upper'))
        if hi > lo:
            gh.set('lower', repr(lo - bien))
            gh.set('upper', repr(hi + bien))
    return ET.tostring(goc, encoding='unicode')


class CongLenh(Node):
    def __init__(self, mo_hinh):
        super().__init__('cong_lenh')
        self.mo_hinh, self.q_hien = mo_hinh, {}
        self.pub = self.create_publisher(JointTrajectory, TOPIC_RA, 10)
        self.create_subscription(JointState, '/joint_states', self._q, 10)
        self.create_subscription(JointTrajectory, TOPIC_VAO, self._lenh, 10)
        self.get_logger().info('%s -> %s | %d khop, kiem %d link, vat can %s'
                               % (TOPIC_VAO, TOPIC_RA, len(mo_hinh.gioi_han),
                                  len(mo_hinh.dinh), mo_hinh.vat_can))

    def _q(self, msg):
        if msg.header.frame_id == KHUNG_GAZEBO:
            self.q_hien.update(zip(msg.name, msg.position))

    def _lenh(self, msg):
        ra, ghi = loc_lenh(self.mo_hinh, msg, self.q_hien)
        for g in ghi:
            self.get_logger().warn(g)
        if ra is not None:
            self.pub.publish(ra)


def main():
    rclpy.init()
    node = CongLenh(MoHinh.tu_goi())
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

- [ ] **Step 5: Chạy test — phải xanh**

Run: như Step 3.
Expected: `19 passed`. Rồi chạy cả bộ: `python3 -m pytest -q -p no:cacheprovider test 2>&1 | tail -2` → `30 passed`.

---

### Task 2: Nối cổng vào Gazebo của nhom7 (launch + nới giới hạn + PGS) và kiểm trên Gazebo thật

**Files:**
- Create: `canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/kiem_cong_lenh.py`
- Modify: `canhtay_nhom7/ros2/canhtay_nhom7/launch/gazebo.launch.py`, `worlds/ban_ve.sdf`, `setup.py`, `package.xml`
- Test: `canhtay_nhom7/ros2/canhtay_nhom7/test/test_cong_lenh.py` (thêm 1 test)

**Interfaces:**
- Consumes: Task 1 — `cong_lenh.TOPIC_VAO`, `TOPIC_RA`, `KHUNG_GAZEBO`, `BIEN_SAN`, `MoHinh.tu_goi()`, `.gioi_han`, `.khoang_ho(q)`, `loc_lenh(mh, msg, q)`, `noi_rong_gioi_han(urdf)`.
- Produces: console script `cong_lenh`, `kiem_cong_lenh` của gói `canhtay_nhom7`; `gazebo.launch.py` chạy node `cong_lenh` và spawn Gazebo bằng URDF nới rộng.

- [ ] **Step 1: Thêm test world PGS vào cuối `test/test_cong_lenh.py`**

```python
def test_world_dung_bo_giai_pgs():
    try:
        d = get_package_share_directory(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_nhom7')
    w = ET.parse(os.path.join(d, 'worlds', 'ban_ve.sdf')).getroot()
    assert w.findtext('world/physics/dart/solver/solver_type') == 'pgs'
```

Run: `cd /home/ncd/learnspaces/robot/canhtay_nhom7/ros2 && source /opt/ros/jazzy/setup.bash && source install/setup.bash && cd canhtay_nhom7 && python3 -m pytest -q -p no:cacheprovider test/test_cong_lenh.py::test_world_dung_bo_giai_pgs 2>&1 | tail -2`
Expected: FAIL (`None == 'pgs'`).

- [ ] **Step 2: World dùng PGS** — trong `canhtay_nhom7/ros2/canhtay_nhom7/worlds/ban_ve.sdf` thay

```xml
      <real_time_factor>1.0</real_time_factor>
    </physics>
```

bằng

```xml
      <real_time_factor>1.0</real_time_factor>
      <!-- Bo giai PGS thay Dantzig mac dinh cua DART: mesh link dam xuong thot/san lam Dantzig
           abort (dLCP::transfer_i_from_C_to_N -> abort, exit 134, Gazebo tat) - tai hien
           27/09/2026. PGS khong abort; doi lai servo mem hon chut: khop 2 lenh 80 do doc
           80.006 do (Dantzig 80.000). Lop chan CHINH la node cong_lenh (chan truoc khi cham),
           day chi la lop do phong. -->
      <dart><solver><solver_type>pgs</solver_type></solver></dart>
    </physics>
```

Chạy lại test Step 1 → PASS (symlink-install: share trỏ về source).

- [ ] **Step 3: Viết `kiem_cong_lenh.py`**

`canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/kiem_cong_lenh.py`:

```python
"""Kiem CONG LENH tren Gazebo THAT - chay SAU gazebo.launch.py cua cung goi:

    ros2 run <goi> kiem_cong_lenh

In OK/FAIL tung buoc, thoat 0 neu dat het (~3 phut). Dong 'SO LIEU' ghi lai cho tai lieu.
1. Tung khop, ca hai phia: lenh VUOT gioi han 0.5 rad -> Gazebo toi dung dich cong lenh cho
   (gioi han, hoac cho dung tren san neu san chan truoc), roi VE 0 duoc - khong ket.
2. Mot tu the dam sau xuong san (chon trong mo hinh, hat giong co dinh) -> tay dung cach mat
   0..BIEN_SAN + 1 mm, Gazebo van chay (/clock tang), roi ve 0 va /tcp_pose ve dung cho cu.

BAN SAO Y HET giua canhtay_nhom7 va canhtay_kit - xem docstring cong_lenh.py.
"""
import math
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import cong_lenh as cl

SAI_GOC = math.radians(0.3)       # Gazebo toi dich trong chung nay (PGS vong ~0.006 do)
VE_0 = math.radians(0.5)
CHO_DI = 6.0                      # s: lenh 2 s + vong P cua gz_ros2_control bam theo


class Kiem(Node):
    def __init__(self):
        super().__init__('kiem_cong_lenh')
        self.q, self.sim, self.tcp = {}, None, None
        self.create_subscription(JointState, '/joint_states', self._q, 10)
        self.create_subscription(Clock, '/clock', self._dong_ho, 10)
        self.create_subscription(PointStamped, '/tcp_pose', self._tcp, 10)
        self.pub = self.create_publisher(JointTrajectory, cl.TOPIC_VAO, 10)

    def _q(self, m):
        if m.header.frame_id == cl.KHUNG_GAZEBO:
            self.q.update(zip(m.name, m.position))

    def _dong_ho(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9

    def _tcp(self, m):
        self.tcp = np.array([m.point.x, m.point.y, m.point.z])

    def cho(self, giay, xong=lambda: False):
        het = time.time() + giay
        while time.time() < het and not xong():
            rclpy.spin_once(self, timeout_sec=0.05)


def lenh(q, giay=2.0):
    m = JointTrajectory()
    m.joint_names = list(q)
    d = JointTrajectoryPoint()
    d.positions = [float(v) for v in q.values()]
    d.time_from_start = Duration(sec=int(giay), nanosec=int(round((giay % 1) * 1e9)))
    m.points = [d]
    return m


def tu_the_dam_san(mh, ten):
    """Tu the ngau nhien (hat giong co dinh) cua 4 khop dau, lun >= 5 cm xuong thot/san."""
    rng = np.random.default_rng(7)
    for _ in range(20000):
        q = {t: (rng.uniform(*mh.gioi_han[t]) if i < 4 else 0.0) for i, t in enumerate(ten)}
        if mh.khoang_ho(q) < -0.05:
            return q
    raise RuntimeError('khong tim duoc tu the dam san - mo hinh/world doi?')


def main():
    rclpy.init()
    n = Kiem()
    mh = cl.MoHinh.tu_goi()
    ten = sorted(mh.gioi_han)
    loi = []

    def kiem(dat, chu):
        print('  %s %s' % ('OK  ' if dat else 'FAIL', chu))
        sys.stdout.flush()
        if not dat:
            loi.append(chu)

    # doi ca cong_lenh da nghe TOPIC_VAO: gui truoc luc DDS noi xong la mat lenh
    n.cho(90, lambda: all(t in n.q for t in ten) and n.sim is not None
          and n.tcp is not None and n.pub.get_subscription_count() > 0)
    kiem(all(t in n.q for t in ten), '/joint_states du %d khop' % len(ten))
    kiem(n.pub.get_subscription_count() > 0, 'cong_lenh dang nghe %s' % cl.TOPIC_VAO)
    kiem(n.tcp is not None, '/tcp_pose co du lieu')
    if loi:
        sys.exit(1)
    n.cho(2)
    tcp_base = n.tcp.copy()

    def chay(q, chu):
        m = lenh(q)
        du_kien, _ = cl.loc_lenh(mh, m, dict(n.q))
        dich = dict(zip(du_kien.joint_names, du_kien.points[-1].positions))
        n.pub.publish(m)
        n.cho(CHO_DI)
        lech = max(abs(n.q[t] - dich[t]) for t in ten)
        kiem(lech < SAI_GOC, '%s: toi dung dich cong lenh (lech %.3f do)' % (chu, math.degrees(lech)))
        return {t: n.q[t] for t in ten}

    def ve_0(chu):
        n.pub.publish(lenh({t: 0.0 for t in ten}))
        n.cho(CHO_DI)
        xa = max(abs(n.q[t]) for t in ten)
        kiem(xa < VE_0, '%s -> ve 0 duoc, khong ket (xa nhat %.3f do)' % (chu, math.degrees(xa)))

    for t in ten:
        lo, hi = mh.gioi_han[t]
        for dich in (hi + 0.5, lo - 0.5):
            chu = '%s = %+.1f do' % (t, math.degrees(dich))
            chay({k: (dich if k == t else 0.0) for k in ten}, chu)
            ve_0(chu)

    q_san = tu_the_dam_san(mh, ten)
    chu = 'dam san %s do' % [round(math.degrees(v), 1) for v in q_san.values()]
    sim0 = n.sim
    q_do = chay(q_san, chu)
    ho = mh.khoang_ho(q_do)
    kiem(-0.0005 <= ho <= cl.BIEN_SAN + 0.001, '%s: dung cach mat %.2f mm' % (chu, ho * 1000))
    kiem(n.sim - sim0 > 3.0, 'Gazebo van chay (sim tang %.1f s)' % (n.sim - sim0))
    print('SO LIEU dung san: q = %s do  tcp = %s m'
          % ([round(math.degrees(v), 2) for v in q_do.values()], [round(float(v), 4) for v in n.tcp]))
    ve_0(chu)
    lech = float(np.linalg.norm(n.tcp - tcp_base)) * 1000
    kiem(lech < 2.0, '/tcp_pose ve dung cho base (lech %.2f mm)' % lech)
    print('TAT CA DAT.' if not loi else 'HONG: %s' % loi)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if loi else 0)


if __name__ == '__main__':
    main()
```

- [ ] **Step 4: Sửa `launch/gazebo.launch.py` (nhom7)**

(a) Cuối docstring module, trước `"""`, thêm:

```
Lenh khop di qua node cong_lenh (canhtay_nhom7/cong_lenh.py): moi nguoi van gui vao
/arm_controller/joint_trajectory, con arm_controller nghe TOPIC_RA. Gazebo nhan URDF NOI RONG
gioi han (noi_rong_gioi_han) - robot_state_publisher / ros2_control / cong_lenh giu URDF goc.
```

(b) Sau dòng `import xacro` thêm (cách 1 dòng trống):

```python

from canhtay_nhom7.cong_lenh import TOPIC_RA, TOPIC_VAO, noi_rong_gioi_han
```

(c) Thay khối `spawn`:

```python
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', TEN, '-z', '0.0'], output='screen')
```
bằng
```python
    # Gazebo nhan ban NOI RONG gioi han (cham chan vat ly la DART bo lenh servo -> khop ket)
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-string', noi_rong_gioi_han(robot_description), '-name', TEN, '-z', '0.0'],
                 output='screen')
```

(d) Thay khối `arm`:

```python
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller'], output='screen')
```
bằng
```python
    # arm_controller nghe TOPIC_RA (topic an); TOPIC_VAO de cho cong_lenh nhan lenh cua moi nguoi
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller', '--controller-ros-args', '-r %s:=%s' % (TOPIC_VAO, TOPIC_RA)],
               output='screen')
    cong = Node(package=TEN, executable='cong_lenh', parameters=[{'use_sim_time': True}],
                output='screen')
```

(e) Thay `RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, tcp])),` bằng `RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, cong, tcp])),`.

- [ ] **Step 5: `setup.py` + `package.xml` (nhom7)**

`setup.py`, trong `'console_scripts': [...]` thêm hai dòng:

```python
            'cong_lenh = canhtay_nhom7.cong_lenh:main',
            'kiem_cong_lenh = canhtay_nhom7.kiem_cong_lenh:main',
```

`package.xml`, sau `<exec_depend>gz_ros2_control</exec_depend>` thêm:

```xml
  <exec_depend>rosgraph_msgs</exec_depend>
  <exec_depend>python3-numpy</exec_depend>
  <exec_depend>python3-scipy</exec_depend>
```

- [ ] **Step 6: Build + chạy cả bộ test**

Run: `cd /home/ncd/learnspaces/robot/canhtay_nhom7/ros2 && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install 2>&1 | tail -3 && source install/setup.bash && cd canhtay_nhom7 && python3 -m pytest -q -p no:cacheprovider test 2>&1 | tail -2`
Expected: `Summary: 1 package finished`, `31 passed`.

- [ ] **Step 7: Gazebo thật — cổng lệnh + kiểm cũ**

```bash
NHAP=/tmp/claude-1000/-home-ncd-learnspaces-robot-ket-noi-tu-xa/a8c66299-dea9-4417-9319-52735abc9c45/scratchpad
cd /home/ncd/learnspaces/robot/canhtay_nhom7/ros2 && source /opt/ros/jazzy/setup.bash && source install/setup.bash \
 && export ROS_DOMAIN_ID=87 GZ_PARTITION=kiem_cong_lenh ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
 && (setsid ros2 launch canhtay_nhom7 gazebo.launch.py headless:=true > $NHAP/gz_nhom7.log 2>&1 &) \
 && timeout 420 ros2 run canhtay_nhom7 kiem_cong_lenh; echo EXIT $?
```
Expected: 12 cặp dòng `OK  joint_i = ±… do: toi dung dich cong lenh` + `OK  … -> ve 0 duoc, khong ket`, `OK  dam san …: dung cach mat 2.0x mm`, `OK  Gazebo van chay`, `OK  /tcp_pose ve dung cho base`, `TAT CA DAT.`, `EXIT 0`.

Sau đó (Gazebo vẫn chạy), cùng tiền tố `source … && export …`:
```bash
ros2 topic info -v /arm_controller/joint_trajectory | grep -E 'Node name|count'; ros2 topic info /arm_controller/_lenh_da_loc; timeout 200 ros2 run canhtay_nhom7 kiem_gazebo | tail -4; grep -c -E 'Aborted|process has died' $NHAP/gz_nhom7.log
```
Expected: subscriber của `/arm_controller/joint_trajectory` là `cong_lenh`; `_lenh_da_loc` có `Publisher count: 1`, `Subscription count: 1`; `kiem_gazebo` in `TAT CA DAT.` (lệnh 4 tên vẫn bị từ chối); `grep -c` in `0`.

Tắt: `for g in $(ps -eo pgid,cmd | grep '[r]os2 launch canhtay_nhom7 gazebo.launch.py headless:=true' | awk '{print $1}'); do kill -INT -- -$g; done`

Nếu có dòng FAIL: dán nguyên output + 40 dòng cuối `$NHAP/gz_nhom7.log`, **dừng lại báo**, không tự nới ngưỡng test.

---

### Task 3: Chép cổng sang `canhtay_kit` (canhtay_moi) + test + kiểm Gazebo thật

**Files:**
- Create (chép y hệt): `canhtay_moi/ros2/canhtay_kit/canhtay_kit/cong_lenh.py`, `…/kiem_cong_lenh.py`
- Test: `canhtay_moi/ros2/canhtay_kit/test/test_cong_lenh.py` (mới); `canhtay_nhom7/ros2/canhtay_nhom7/test/test_cong_lenh.py` (thêm test 2 bản sao)
- Modify: `canhtay_moi/ros2/canhtay_kit/{launch/gazebo.launch.py, worlds/ban_ve.sdf, setup.py, package.xml}`

**Interfaces:**
- Consumes: Task 1–2 (nguyên hai file module, không sửa một byte); `canhtay_kit.dong_hoc.tcp_urdf(q_user)`, `tu_urdf(q_urdf)`, `DIEM_TCP`.
- Produces: console script `cong_lenh`, `kiem_cong_lenh` của `canhtay_kit`; launch kit chạy cổng.

- [ ] **Step 1: Test kit (chưa có module → đỏ)**

`canhtay_moi/ros2/canhtay_kit/test/test_cong_lenh.py`:

```python
"""Cong lenh (cong_lenh.py - BAN SAO Y HET ben canhtay_nhom7) tren mo hinh canhtay_kit.

Tu the 'Gazebo dung that' do 27/09/2026 (goc URDF, do): gui lenh dam thot/san vao Gazebo (PGS),
doc /joint_states luc tay nam im - mo hinh va cham phai cho khoang ho ~0 o do.
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_kit import cong_lenh as cl
from canhtay_kit import dong_hoc as dh

GOI = 'canhtay_kit'
KHOP = ['joint_%d' % i for i in range(1, 7)]
GAZEBO_DUNG = [[0, 43.837, 0, 0, 0, 0], [0, 53.056, -36.954, 108.862, 0, 0],
               [0, 75.784, -85.944, 108.862, 0, 0], [24.962, 64.617, 0, -51.566, 0, 0]]


@pytest.fixture(scope='module')
def mh():
    try:
        return cl.MoHinh.tu_goi(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_kit')


def _lenh(goc, giay=2.0):
    m = JointTrajectory()
    m.joint_names = list(KHOP)
    d = JointTrajectoryPoint()
    d.positions = [float(x) for x in goc]
    d.time_from_start = Duration(sec=int(giay))
    m.points = [d]
    return m


def test_gioi_han_lay_thang_tu_urdf(mh):
    assert sorted(mh.gioi_han) == KHOP
    assert mh.gioi_han['joint_2'] == pytest.approx((-0.368264, 2.268928))


def test_fk_trung_dong_hoc_tcp_urdf(mh):
    """FK cua cong (URDF goc) = duong URDF doc lap da kiem cua dong_hoc.py."""
    rng = np.random.default_rng(3)
    for _ in range(20):
        q = np.array([rng.uniform(*mh.gioi_han[t]) for t in KHOP])
        R, p = cl.khung(mh.chuoi, dict(zip(KHOP, q)))['link_6']
        assert np.allclose(p + R @ dh.DIEM_TCP, dh.tcp_urdf(dh.tu_urdf(q)), atol=1e-9)


@pytest.mark.parametrize('goc_do', GAZEBO_DUNG)
def test_khoang_ho_trung_cho_gazebo_dung_that(mh, goc_do):
    assert abs(mh.khoang_ho(dict(zip(KHOP, np.radians(goc_do))))) < 0.002


def test_khoang_ho_base_va_truoc_khi_cham(mh):
    assert mh.khoang_ho({}) > 0.05
    assert mh.khoang_ho({'joint_2': math.radians(40)}) > 0.015


def test_khop_2_ha_qua_gioi_han_dung_tren_thot(mh):
    ra, ghi = cl.loc_lenh(mh, _lenh([0, 3.0, 0, 0, 0, 0]), dict.fromkeys(KHOP, 0.0))
    q2 = math.degrees(ra.points[0].positions[1])
    assert 40.0 < q2 < 43.837                        # Gazebo tì thot o 43.837 do
    assert any('kep' in g for g in ghi) and any('cham thot/san' in g for g in ghi)


def test_world_dung_bo_giai_pgs():
    try:
        d = get_package_share_directory(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build canhtay_kit')
    w = ET.parse(os.path.join(d, 'worlds', 'ban_ve.sdf')).getroot()
    assert w.findtext('world/physics/dart/solver/solver_type') == 'pgs'
```

Run: `cd /home/ncd/learnspaces/robot/ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash && cd /home/ncd/learnspaces/robot/canhtay_moi/ros2/canhtay_kit && python3 -m pytest -q -p no:cacheprovider test/test_cong_lenh.py 2>&1 | tail -3`
Expected: `ImportError: cannot import name 'cong_lenh'`.

- [ ] **Step 2: Chép hai module y hệt + test chống lệch**

```bash
cp /home/ncd/learnspaces/robot/canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py \
   /home/ncd/learnspaces/robot/canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7/kiem_cong_lenh.py \
   /home/ncd/learnspaces/robot/canhtay_moi/ros2/canhtay_kit/canhtay_kit/
```

Thêm vào cuối `canhtay_nhom7/ros2/canhtay_nhom7/test/test_cong_lenh.py`:

```python
def test_hai_ban_sao_y_het():
    """cong_lenh.py + kiem_cong_lenh.py phai giong HET ban trong canhtay_kit (docstring cong_lenh)."""
    day = os.path.dirname(os.path.realpath(cl.__file__))       # .../canhtay_nhom7/ros2/canhtay_nhom7/canhtay_nhom7
    kia = os.path.join(day, '..', '..', '..', '..', 'canhtay_moi', 'ros2', 'canhtay_kit', 'canhtay_kit')
    for ten in ('cong_lenh.py', 'kiem_cong_lenh.py'):
        b = os.path.join(kia, ten)
        if not os.path.isfile(b):
            pytest.skip('khong thay ban canhtay_kit: %s' % b)
        with open(os.path.join(day, ten), 'rb') as f1, open(b, 'rb') as f2:
            assert f1.read() == f2.read(), ten
```

- [ ] **Step 3: World kit dùng PGS** — trong `canhtay_moi/ros2/canhtay_kit/worlds/ban_ve.sdf` thay

```xml
      <real_time_factor>1.0</real_time_factor>
    </physics>
```

bằng

```xml
      <real_time_factor>1.0</real_time_factor>
      <!-- Bo giai PGS thay Dantzig mac dinh cua DART: mesh link dam xuong thot/san lam Dantzig
           abort (dLCP::transfer_i_from_C_to_N -> abort, exit 134, Gazebo tat) - tai hien
           27/09/2026. PGS khong abort; doi lai servo mem hon chut: khop 2 lenh 80 do doc
           80.006 do (Dantzig 80.000). Lop chan CHINH la node cong_lenh (chan truoc khi cham),
           day chi la lop do phong. -->
      <dart><solver><solver_type>pgs</solver_type></solver></dart>
    </physics>
```

Hai world vốn giống hệt nhau, sửa xong vẫn phải giống:

```bash
cmp /home/ncd/learnspaces/robot/canhtay_nhom7/ros2/canhtay_nhom7/worlds/ban_ve.sdf /home/ncd/learnspaces/robot/canhtay_moi/ros2/canhtay_kit/worlds/ban_ve.sdf && echo GIONG
```

- [ ] **Step 4: Sửa `launch/gazebo.launch.py` (kit)**

(a) Cuối docstring module, trước `"""`, thêm:

```

Lenh khop di qua node cong_lenh (canhtay_kit/cong_lenh.py): moi nguoi (ke ca bang_khop) van gui
vao /arm_controller/joint_trajectory, con arm_controller nghe TOPIC_RA. Gazebo nhan URDF NOI
RONG gioi han (noi_rong_gioi_han) - robot_state_publisher / ros2_control / cong_lenh giu URDF goc.
```

(b) Sau `import xacro` thêm:

```python

from canhtay_kit.cong_lenh import TOPIC_RA, TOPIC_VAO, noi_rong_gioi_han
```

(c) Thay

```python
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'canhtay_kit', '-z', '0.0'],
                 output='screen')
```
bằng
```python
    # Gazebo nhan ban NOI RONG gioi han (cham chan vat ly la DART bo lenh servo -> khop ket)
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-string', noi_rong_gioi_han(robot_description), '-name', 'canhtay_kit',
                            '-z', '0.0'],
                 output='screen')
```

(d) Thay

```python
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller'], output='screen')
```
bằng
```python
    # arm_controller nghe TOPIC_RA (topic an); TOPIC_VAO de cho cong_lenh nhan lenh cua moi nguoi
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller', '--controller-ros-args', '-r %s:=%s' % (TOPIC_VAO, TOPIC_RA)],
               output='screen')
    cong = Node(package='canhtay_kit', executable='cong_lenh', parameters=[{'use_sim_time': True}],
                output='screen')
```

(e) Thay `RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, bang, tcp_pose])),` bằng `RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, cong, bang, tcp_pose])),`.

- [ ] **Step 5: `setup.py` + `package.xml` (kit)**

`setup.py` `'console_scripts'` thêm:

```python
            'cong_lenh = canhtay_kit.cong_lenh:main',
            'kiem_cong_lenh = canhtay_kit.kiem_cong_lenh:main',
```

`package.xml` sau `<exec_depend>gz_ros2_control</exec_depend>` thêm:

```xml
  <exec_depend>ament_index_python</exec_depend>
  <exec_depend>builtin_interfaces</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>rosgraph_msgs</exec_depend>
  <exec_depend>python3-numpy</exec_depend>
  <exec_depend>python3-scipy</exec_depend>
```

- [ ] **Step 6: Build kit + test hai gói**

```bash
cd /home/ncd/learnspaces/robot/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select canhtay_kit 2>&1 | tail -3 && source install/setup.bash && cd /home/ncd/learnspaces/robot/canhtay_moi/ros2/canhtay_kit && python3 -m pytest -q -p no:cacheprovider test 2>&1 | tail -3
cd /home/ncd/learnspaces/robot/canhtay_nhom7/ros2 && source /opt/ros/jazzy/setup.bash && source install/setup.bash && cd canhtay_nhom7 && python3 -m pytest -q -p no:cacheprovider test 2>&1 | tail -2
```
Expected: kit `1 failed, 103 passed` — chỗ hỏng duy nhất là `test_truc_khop_dung_nhu_trong_freecad` có sẵn; nhom7 `32 passed`.

- [ ] **Step 7: Gazebo thật — kit**

```bash
NHAP=/tmp/claude-1000/-home-ncd-learnspaces-robot-ket-noi-tu-xa/a8c66299-dea9-4417-9319-52735abc9c45/scratchpad
cd /home/ncd/learnspaces/robot/ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash \
 && export ROS_DOMAIN_ID=87 GZ_PARTITION=kiem_cong_lenh ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
 && (setsid ros2 launch canhtay_kit gazebo.launch.py headless:=true bang:=false > $NHAP/gz_kit.log 2>&1 &) \
 && timeout 420 ros2 run canhtay_kit kiem_cong_lenh; echo EXIT $?; grep -c -E 'Aborted|process has died' $NHAP/gz_kit.log
```
Expected: `TAT CA DAT.`, `EXIT 0`, `0`. Dòng `joint_2 = +158.6 do` phải là OK với đích bị cắt trên thớt (~43.6°), không phải 130°.

Tắt: `for g in $(ps -eo pgid,cmd | grep '[r]os2 launch canhtay_kit gazebo.launch.py headless:=true' | awk '{print $1}'); do kill -INT -- -$g; done`

FAIL → dán output + 40 dòng cuối log, dừng báo.

---

### Task 4: Tài liệu + kiểm chứng độc lập của người điều phối

**Files:**
- Modify: `canhtay_nhom7/README.md`, `canhtay_nhom7/goi_gui_ban/gazebo_ros2/TOPIC_DIEU_KHIEN.md`, `canhtay_nhom7/goi_gui_ban/gazebo_ros2/topic/TOPIC_DIEU_KHIEN.md`, `canhtay_moi/goi_gui_ban/gazebo_ros2/topic/TOPIC_DIEU_KHIEN.md`, `canhtay_moi/ros2/canhtay_kit/README.md`

**Interfaces:** Consumes: số liệu thật từ Task 2 Step 7 / Task 3 Step 7 (dòng `SO LIEU dung san`).

- [ ] **Step 1: Mục mới cho tài liệu gửi bạn** — chèn **ngay trước** `## 2. Đọc góc khớp — \`/joint_states\`` ở **cả hai** file TOPIC của nhom7 (hai file vốn giống hệt, sửa xong `cmp` vẫn phải giống), và **ngay trước** `## 2. Topic đọc góc khớp hiện tại` ở file TOPIC của canhtay_moi:

```markdown
### Lệnh vượt giới hạn / đâm thớt–sàn (từ 27/09/2026)

- Góc **vượt giới hạn** của khớp → khớp chỉ tới **đúng giới hạn**, không báo lỗi.
- Lệnh làm tay **đâm xuống thớt/sàn** → tay đi theo đường thẳng trong không gian khớp và **dừng
  cách mặt ~2 mm**, không đi hết giá trị. `/joint_states` và toạ độ điểm cuối cho biết chỗ dừng thật.
- Sau hai trường hợp trên, lệnh mới vẫn nhận **bình thường** — không kẹt.
- Lệnh có `NaN`/`inf` bị bỏ, tay đứng yên.

```

- [ ] **Step 2: `canhtay_nhom7/README.md`** — trong mục `### ROS 2 / Gazebo`, ngay sau gạch đầu dòng kết thúc bằng `lệnh thiếu tên bị từ chối cả lệnh.`, thêm (thay `<SO LIEU>` bằng dòng `SO LIEU dung san` thật ở Task 2 Step 7):

```markdown
- **Cổng lệnh** (`cong_lenh`, 27/09/2026): mọi lệnh vào `/arm_controller/joint_trajectory` đi qua
  node này trước khi tới `arm_controller` (controller nghe topic ẩn `/arm_controller/_lenh_da_loc`).
  Góc vượt ±90° → **kẹp về đúng giới hạn**; lệnh làm tay đâm thớt/sàn → **dừng cách mặt 2 mm** trên
  đường đi; đang nằm sát sàn mà lệnh có đích an toàn thì luôn chạy hết. Kiểm trên Gazebo thật:
  `ros2 run canhtay_nhom7 kiem_cong_lenh` (<SO LIEU>).
- Vì sao cần: DART 6.13 (Jazzy) **bỏ lệnh servo khi khớp nằm trên giới hạn** → trọng lực đè khớp
  dính luôn (khớp 4 lên +90° rồi kẹt; khớp 2, 3, 5 cũng vậy). Nên Gazebo nhận URDF **nới giới hạn 5°**
  (chỉ lúc spawn, `noi_rong_gioi_han`), lệnh bị kẹp ở ±90° nên không bao giờ chạm chặn vật lý. Mesh đâm
  thớt làm bộ giải Dantzig **abort Gazebo** (exit 134) → world dùng bộ giải **PGS** làm lớp dự phòng.
```

- [ ] **Step 3: `canhtay_moi/ros2/canhtay_kit/README.md`**

Bảng `## File trong gói`: sửa hàng `worlds/ban_ve.sdf` thành `| \`worlds/ban_ve.sdf\` | thế giới Gazebo: sàn + thớt gỗ; bộ giải **PGS** (Dantzig abort khi mesh đâm thớt) |` và thêm ba hàng:

```markdown
| `canhtay_kit/cong_lenh.py` | **cổng lệnh**: kẹp góc vào giới hạn URDF, cắt lệnh đâm thớt/sàn (dừng cách mặt 2 mm) — **bản sao y hệt** bên `canhtay_nhom7` |
| `canhtay_kit/kiem_cong_lenh.py` | kiểm cổng lệnh trên Gazebo thật: `ros2 run canhtay_kit kiem_cong_lenh` |
| `test/test_cong_lenh.py` | FK của cổng = `dong_hoc.tcp_urdf`; khoảng hở ~0 ở đúng tư thế Gazebo dừng thật |
```

Cuối mục `## Cái bẫy đã gỡ` thêm:

```markdown
**Khớp chạm giới hạn là kẹt luôn (DART 6.13).** Ngày 27/09/2026: lệnh đúng giới hạn → khớp dừng
ở giới hạn + 1e-13 rad và **mọi lệnh sau đứng im** — DART bỏ lệnh servo khi khớp nằm trên giới hạn,
trọng lực đè khớp dính luôn. Lùi lệnh vào 1e-3 rad vẫn không chắc (tay nặng vọt qua đích 0.06°).
Sửa: `gazebo.launch.py` spawn vào Gazebo URDF **nới giới hạn 5°**; node `cong_lenh` kẹp lệnh ở
giới hạn thật → khớp không bao giờ chạm chặn vật lý.

**Đâm thớt/sàn làm Gazebo tắt.** Không phải tự tắt — bộ giải Dantzig của DART **abort**
(`dLCP::transfer_i_from_C_to_N`, exit 134) vì mesh 40k–150k tam giác cho quá nhiều điểm tiếp xúc.
Sửa hai lớp: `cong_lenh` cắt lệnh ở chỗ còn cách mặt 2 mm; world dùng bộ giải **PGS** (không abort)
phòng khi vẫn chạm, ví dụ ai gọi action `follow_joint_trajectory` (không đi qua cổng).
```

- [ ] **Step 4: Người điều phối tự chạy lại (không tin báo cáo subagent)**

1. `cmp` hai bản `cong_lenh.py`, hai bản `kiem_cong_lenh.py`, hai world, hai file TOPIC nhom7 → không khác.
2. Test: nhom7 `32 passed`; kit `103 passed, 1 failed` (đúng test có sẵn).
3. Chạy lại **Task 2 Step 7** và **Task 3 Step 7** → `TAT CA DAT.` cả hai, log không có `Aborted`.
4. Soát comment/tài liệu có số liệu lạc hậu (bài học từ plan trước).

- [ ] **Step 5: Cập nhật memory** — thêm file memory `dart-ket-gioi-han-khop.md` (type project): DART 6.13 của Jazzy bỏ servo khi khớp nằm trên giới hạn → kẹt; Dantzig abort khi mesh đâm thớt; cách chống = cổng lệnh + nới giới hạn 5° lúc spawn + PGS; hai file cổng là bản sao y hệt. Thêm dòng trỏ vào `MEMORY.md`; ghi thêm vào `canhtay-nhom7-ban-h.md` rằng cổng lệnh đã có.

---

## Verification (end-to-end)

- Unit: `python3 -m pytest -q test` trong `canhtay_nhom7/ros2/canhtay_nhom7` (32 passed) và `canhtay_moi/ros2/canhtay_kit` (103 passed + 1 fail có sẵn).
- Gazebo headless, domain 87: `kiem_cong_lenh` hai gói + `kiem_gazebo` nhom7 → `TAT CA DAT.`; log Gazebo 0 dòng `Aborted`.
- Tay (user, có cửa sổ): `ros2 launch canhtay_kit gazebo.launch.py` → bảng chỉnh khớp bấm `+10` khớp 2 tới 130° → tay dừng trên thớt, cột "Gazebo đo về" ~43.6°; bấm **VE BASE** → về ngay. `ros2 launch canhtay_nhom7 gazebo.launch.py` → `ros2 topic pub --once` khớp 4 = 2.5 rad → dừng 90°, lệnh 0 → về 0.

## Ngoài phạm vi / rủi ro còn lại

- Action `/arm_controller/follow_joint_trajectory` **không qua cổng** (không ai trong nhóm dùng; PGS + giới hạn nới 5° vẫn chống crash/kẹt phần lớn).
- Lệnh gửi **trước khi DDS nối xong** (`ros2 topic pub --once` ngay khi mở) vẫn có thể mất — chuyện của DDS, không phải kẹt. `kiem_cong_lenh` chờ có subscriber rồi mới gửi.
- Bảng chỉnh khớp giữ góc **đã đặt** (có thể dưới sàn) chứ không phải góc bị cắt — cột "Gazebo đo về" cho số thật.
- Phát hiện kèm, **không sửa trong plan này**: `canhtay_moi/goi_gui_ban/gazebo_ros2/topic/TOPIC_DIEU_KHIEN.md` còn ghi controller 4 khớp, trong khi `arm_controller` hiện đòi đủ 6 tên (`allow_partial_joints_goal: false`) → bạn gửi 4 tên sẽ bị từ chối. Cần user quyết riêng.

## Điều chỉnh sau kiểm chứng (27/09/2026)

- **Lún dần khi gửi lại lệnh đâm sàn.** Người điều phối kiểm lại trên Gazebo thật: gửi lại cùng lệnh
  đâm sàn thì mỗi lần tay lún thêm 0.5 mm (2.00 → 1.50 → 1.00 mm). Mô phỏng offline cho thấy lún
  không có giới hạn: 30 lần là −12.5 mm; bấm `+10` khớp 2 liên tục 30 lần là −9.5 mm. Nguyên nhân:
  ngưỡng trong `phan_an_toan` khi đang sát sàn là `ho_dau - DUNG_SAI_SAN`, tính lại từ vị trí mới
  sau mỗi lệnh.
  Sửa thành sàn **tuyệt đối** `nguong = min(ho_dau, BIEN_SAN - DUNG_SAI_SAN)` → gửi bao nhiêu lần
  cũng dừng ở 1.50 mm. Thêm test `test_gui_lai_lenh_dam_san_30_lan_khong_lun_dan`,
  `test_bam_tang_khop_2_lien_tuc_khong_lun_dan` (nhom7) và
  `test_bam_tang_khop_2_lien_tuc_van_dung_tren_thot` (kit); chạy trên code cũ đều đỏ. Mốc test
  sau sửa: nhom7 **34 passed**; kit **104 passed** + 1 lỗi có sẵn.
- Dòng Review Focus "gửi lại lệnh đâm sàn thì chỉ lún thêm tối đa 0.5 mm" giờ là: tay không bao giờ
  xuống thấp hơn `BIEN_SAN - DUNG_SAI_SAN` = 1.5 mm (hoặc thấp hơn chỗ đang nằm, nếu đã bị đẩy thấp hơn mức đó).
- **Tụt 0.01 mm mỗi lần gửi lại khi đang tì sàn.** Sau lần sửa trên, Gazebo vẫn cho thấy khoảng hở
  giảm dần 1.50 → 1.49 → 1.48 mm khi bấm liên tục. Nguyên nhân: khi không đi thêm được chút nào
  (`s = 0`), cổng vẫn gửi lệnh "đứng tại chỗ" về đúng góc ĐO ĐƯỢC. Góc này đã võng vì trọng lực khoảng
  0.006°, nên mỗi lệnh lại kéo tay xuống thêm một chút. Sửa: `s <= 0` → bỏ điểm đó
  (`ra.points[:k]`; nếu là điểm đầu thì `loc_lenh` trả `None`, không gửi gì), để JTC giữ đích cũ. Test
  mới: `test_ti_san_lenh_chi_ep_xuong_bi_bo_tay_dung_yen` và
  `test_quy_dao_nhieu_diem_diem_sau_chi_ep_xuong_bi_bo` (không trùng `time_from_start`, bỏ velocities
  ở điểm cuối). `test_dang_cham_san_ve_base…` giờ đòi lệnh bị bỏ (`None`). Mốc sau sửa: nhom7
  **36 passed**; kit **104 passed** + 1 lỗi có sẵn.
- **Mất lệnh đầu tiên khi cổng vừa bật.** Hai lần chạy nhanh đều mất lệnh đầu của `kiem_cong_lenh`.
  Thí nghiệm bật lại cổng 8 lần, gửi lệnh đầu 2 s sau khi cổng nghe: mất 1/8. Nguyên nhân: cổng
  nhận lệnh trước khi publisher `TOPIC_RA` của nó nối DDS tới `arm_controller`, nên bản chuyển tiếp
  bị rơi (VOLATILE). Sửa: `CongLenh` chỉ tạo subscription `TOPIC_VAO` sau khi
  `pub.get_subscription_count() > 0`. Việc chờ dùng timer theo đồng hồ STEADY — `/clock` có lúc
  không về (đã gặp 27/09/2026), timer theo sim time sẽ không bao giờ chạy, và cổng sẽ kẹt. Người
  gửi (`ros2 topic pub --once`, `kiem_*`) tự đợi tới khi có subscriber. Test
  `test_node_chi_nhan_lenh_khi_da_noi_toi_controller` (domain 97, LOCALHOST). Mốc: nhom7
  **37 passed**; kit **104 passed** + 1 lỗi có sẵn.
- **Kết nối từ xa (ket_noi_tu_xa/README.md) không bị ảnh hưởng.** Thử với 2 Gazebo chạy đúng như
  README (domain thử 77/78, có `mo_cho_ban.sh`). Máy bạn giả là container Humble và Jazzy, chặn
  multicast bằng `iptables` INPUT/OUTPUT 224.0.0.0/4; đối chứng: node không có `mo_cho_ban.sh` thì
  container thấy 0. Kết quả: cả 4 cặp thấy 3/3 topic, không thấy topic ẩn; kẹp giới hạn, cắt lệnh
  đâm sàn, lệnh mới sau khi chạm sàn đều ĐẠT. `cong_lenh` nhận `FASTRTPS_DEFAULT_PROFILES_FILE`
  từ `mo_cho_ban.sh`. Chú ý: chặn multicast bằng profile XML (đổi nhóm multicast, `initialPeers`
  localhost) hay tắt cờ IFF_MULTICAST của eth0 đều KHÔNG chặn được — đối chứng vẫn thấy node lạ.
