# File giải thích truyền gì vào Gazebo, bằng cách nào, đọc về và vẽ matplotlib ra sao (canhtay_nhom7) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> **Repo này:** user chỉ cho **1 subagent / plan** (memory `mot-subagent-cho-moi-plan`). Subagent trả báo cáo bằng text (harness chặn subagent ghi file báo cáo). Sau đó controller tự chạy lại test độc lập.
> Plan nằm ở `docs/superpowers/plans/` (khi commit phải `git add -f`). Độc lập với plan `2026-10-07-giai-thich-dong-hoc-nguoc.md` (file .md khác, test khác); chạy trước hay sau đều được — chỉ số test mốc khác (xem Global Constraints).

**Goal:** Tạo `canhtay_nhom7/dong_hoc_nguoc/TRUYEN_NHAN_GAZEBO.md`: giải thích chi tiết (1) `dong_hoc_nguoc.py` truyền **giá trị gì** vào Gazebo và **bằng cách nào** (bản tin, topic, DDS, `cong_lenh`, `joint_trajectory_controller`, `gz_ros2_control`), (2) giá trị đo được **đọc về** ra sao (PosePublisher → bridge → `tcp_gazebo` → `/tcp_pose` → `GhiTcp` → `GhiMau`) và (3) **vẽ lên matplotlib** thế nào (`XemSaiSo`: hẹn giờ, `cap_nhat`, sai số, bấm chuột). Mọi bước trỏ thẳng vào dòng code, mọi con số là số code tính ra hoặc số đo có ghi nguồn.

**Architecture:** Một file Markdown (công thức LaTeX `$$`, như file giải thích IK user đã chọn) + `test_truyen_nhan_gazebo.py` giữ file đúng với code bằng 3 cơ chế: liên kết `[`ten`](tep#Ln)` trỏ đúng dòng; khối trích ` ```python tep#La-Lb ` giống hệt nguồn; khối `>>>` là doctest thật (dựng bản tin thật, chạy `cong_lenh.loc_lenh`, `tcp_gazebo` trên bản tin dựng tay, `GhiMau`, cửa sổ `XemSaiSo` backend Agg — không cần Gazebo chạy). Nhúng 2 ảnh Gazebo thật đã có trong `kiem_chung/`.

**Tech Stack:** Markdown + LaTeX (GitHub / VS Code preview), Python 3.12, numpy, matplotlib 3.10 (Agg), doctest, pytest, ROS 2 Jazzy (`rclpy`, `trajectory_msgs`, `geometry_msgs`, `tf2_msgs`, `rclpy.serialization`, `xacro`). Không thêm thư viện.

**Spec:** yêu cầu của user ngày 07/10/2026 (nguyên văn ở Context). Không có file spec riêng.

---

## Context

User yêu cầu (07/10/2026), nguyên văn:
> "t muốn m tạo 1 plan tạo ra 1 file .md mới giải thích về việc truyền giá trị gì và vào gazebo bằng cách nào thông qua code động học ngược, ngoài ra đọc giá trị về như nào để vẽ lên matplotlib, hãy giải thích chi tiết và liên hệ trực tiếp với code trong chương trình giúp t"

User dặn kèm: viết xong plan thì chép vào repo rồi **dừng**, chưa thực thi.

Hiện trạng: README `dong_hoc_nguoc/` mục 1–2 và 8 nói cách chạy, `xem_sai_so.py` có docstring "LUONG DU LIEU" 6 dòng; chưa có chỗ nào đi hết đường dữ liệu qua **hai tiến trình** (script ↔ Gazebo), các topic, kiểu bản tin, đơn vị, luồng (thread), và dẫn tới từng dòng code. File giải thích IK (plan `2026-10-07-giai-thich-dong-hoc-nguoc.md`) lo phần toán; file này lo phần **dữ liệu đi / về**, chỉ nhắc lại toán khi cần.

Code mà file giải thích (trạng thái 07/10/2026; các số dòng trong plan đo trên đúng trạng thái này):
- `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py` (593 dòng), `xem_sai_so.py` (459 dòng), `kiem_gazebo_tdbao.py` (131 dòng);
- `canhtay_nhom7/ros2/canhtay_nhom7/`: `canhtay_nhom7/cong_lenh.py`, `canhtay_nhom7/tcp_gazebo.py`, `launch/gazebo.launch.py`, `config/controllers.yaml`, `urdf/ros2_control.xacro`, `urdf/tcp_gazebo.xacro`, `urdf/canhtay.urdf.xacro`, `worlds/ban_ve.sdf`.

Số đo 07/10/2026 (chạy trong bộ nhớ, không ghi file): bản tin 404 điểm, 55 044 byte khi tuần tự hoá (35 652 nếu bỏ velocities); điểm 0 lúc 3 s, điểm cuối lúc 78.726585222 s với vận tốc 0; `cong_lenh.loc_lenh` không kẹp điểm nào, velocities giữ nguyên; `tcp_gazebo` chọn đúng `canhtay_nhom7/tcp` trong `TFMessage`; `GhiMau` + `XemSaiSo` (Agg) cho đúng chữ khi bấm. Số đo Gazebo thật lấy từ `kiem_chung/` (06/10/2026).

## Global Constraints

- **Chỉ tạo/sửa trong `canhtay_nhom7/dong_hoc_nguoc/`:** tạo `TRUYEN_NHAN_GAZEBO.md`, `test_truyen_nhan_gazebo.py`; sửa `README.md` (mục 1 + số test). **KHÔNG sửa** bất kỳ file `.py` / `.xacro` / `.yaml` / `.sdf` nào mà file .md trỏ tới, và không ghi đè `kiem_chung/`.
- Mốc số dòng (kiểm ở Step 0): `dong_hoc_nguoc.py` 593 dòng, `xem_sai_so.py` 459 dòng; `grep -n "^def tao_lenh\|^def gui" dong_hoc_nguoc.py` = 481, 500; `grep -n "    def cap_nhat\|^class GhiTcp" xem_sai_so.py` = 150, 292. Khác thì DỪNG, báo controller.
- Chữ trong file .md và README: tiếng Việt **có dấu**; comment / docstring trong `.py`: **không dấu**.
- Số test: mốc **80** (nếu plan giải thích IK chưa chạy) hoặc **85** (nếu đã chạy) → thêm **4** test → **84** hoặc **89**. Ghi số thật đếm được.
- Lệnh test dùng chung **[TESTIK]** (bỏ 3 biến RMW, `ROS_DOMAIN_ID=97`, `MPLBACKEND=Agg`). Không chạy Gazebo trong plan này.
- Chỉ commit khi user đồng ý.

## Review Focus

1. **Số dòng trong liên kết / đoạn trích lệch khi code đổi** → file nói sai. Ghim: `test_lien_ket_tro_dung_dong_code`, `test_trich_code_giong_het_nguon`.
2. **Số trong file không phải số code tính ra.** Ghim: mọi số của bản tin, `cong_lenh`, `tcp_gazebo`, `GhiMau`, cửa sổ nằm trong khối `>>>` → `test_vi_du_trong_file_chay_ra_dung_so` chạy doctest cả file. Số chỉ có từ Gazebo thật (86 800 mẫu, 20 137 mẫu, 0.007 mm, ~1000 mẫu/s) ghi rõ file nguồn + ngày.
3. **Doctest phụ thuộc thư mục đang đứng** (đường tới gói `ros2/canhtay_nhom7`). Ghim: doctest dựng đường dẫn từ `dh.__file__`, không dùng đường tương đối; [TESTIK] và lệnh trong file đều chạy được.
4. **Doctest làm bẩn tiến trình pytest** (`sys.path`, figure matplotlib, rclpy chưa shutdown). Ghim: ví dụ xoá đường dẫn khỏi `sys.path` ngay sau import, gọi `x.dong()`, không `rclpy.init()` ở đâu cả; [TESTIK] `.` chạy cả thư mục vẫn xanh.
5. **LaTeX vỡ khi hiển thị.** Ghim: `test_latex_khong_vo_va_hinh_co_that` (`$$` chẵn, không `$` trong dòng bảng, 2 ảnh nhúng có thật).

---

## File Structure

```
canhtay_nhom7/dong_hoc_nguoc/
  TRUYEN_NHAN_GAZEBO.md        TAO  file giai thich du lieu di / ve + ve matplotlib
  test_truyen_nhan_gazebo.py   TAO  4 test: lien ket, trich code, doctest, LaTeX + anh
  README.md                    SUA  muc 1: 1 dong gioi thieu + 2 hang bang file; so test
```

**[TESTIK]** (`<DICH>` = 1 file test hoặc `.`):
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg \
  bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest <DICH> -q -p no:cacheprovider 2>&1 | tail -15"
```

---

### Task 1: `test_truyen_nhan_gazebo.py` + `TRUYEN_NHAN_GAZEBO.md` + README

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/test_truyen_nhan_gazebo.py`
- Create: `canhtay_nhom7/dong_hoc_nguoc/TRUYEN_NHAN_GAZEBO.md`
- Modify: `canhtay_nhom7/dong_hoc_nguoc/README.md`

**Interfaces:**
- Consumes (đã có, không sửa): `dh.lap_quy_dao`, `dh.tao_lenh`, `dh.gui`, `dh.main`; `xs.GhiMau`, `xs.GhiTcp`, `xs.XemSaiSo`, `xs.chu_trang_thai`; `cong_lenh.MoHinh`, `cong_lenh.loc_lenh`, `cong_lenh.TOPIC_VAO/TOPIC_RA`; `tcp_gazebo.tim_link`, `tcp_gazebo.TcpGazebo._nhan`; ảnh `kiem_chung/xem_sai_so_gazebo.png`, `kiem_chung/xem_sai_so_bam.png`.
- Produces: file `.md` + 4 test.

- [ ] **Step 0: Kiểm mốc**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && wc -l dong_hoc_nguoc.py xem_sai_so.py kiem_gazebo_tdbao.py && \
  grep -n "^def tao_lenh\|^def gui" dong_hoc_nguoc.py && grep -n "    def cap_nhat\|^class GhiTcp" xem_sai_so.py && \
  ls -la kiem_chung/xem_sai_so_gazebo.png kiem_chung/xem_sai_so_bam.png
```
Expected: 593 / 459 / 131 dòng; `481:def tao_lenh`, `500:def gui`; `150:class GhiTcp`, `292:    def cap_nhat`; 2 ảnh có (> 200 KB). Khác thì DỪNG, báo controller. Rồi [TESTIK] với `.`: ghi lại số passed (80 hoặc 85).

- [ ] **Step 1: Viết test** — tạo `test_truyen_nhan_gazebo.py`:

```python
"""TRUYEN_NHAN_GAZEBO.md phai DUNG voi code (07/10/2026):
  (1) moi lien ket [`ten`](tep#Ln) tro toi dong co `ten`;
  (2) moi khoi trich ```python|yaml|xml tep#La-Lb``` giong HET dong a..b cua tep;
  (3) moi vi du >>> chay ra dung ket qua ghi trong file (doctest ca file, khong can Gazebo chay);
  (4) LaTeX khong vo; anh duoc nhung co that.
Doi code ma quen sua file .md -> test do."""
import doctest
import os
import re

THU_MUC = os.path.dirname(os.path.abspath(__file__))
MD = os.path.join(THU_MUC, 'TRUYEN_NHAN_GAZEBO.md')
ANH_NHUNG = ['kiem_chung/xem_sai_so_gazebo.png', 'kiem_chung/xem_sai_so_bam.png']
LIEN_KET = re.compile(r'\[`([A-Za-z_][\w.]*)(?:\(\))?`\]\(([\w./-]+\.(?:py|yaml|xacro|sdf))#L(\d+)\)')
TRICH = re.compile(r'^```(?:python|yaml|xml) ([\w./-]+)#L(\d+)-L(\d+)\n(.*?)^```$', re.M | re.S)
ANH = re.compile(r'!\[[^\]]*\]\(([\w./-]+\.png)\)')


def _doc():
    with open(MD, encoding='utf-8') as f:
        return f.read()


def _dong(tep):
    with open(os.path.join(THU_MUC, tep), encoding='utf-8') as f:
        return f.read().splitlines()


def test_lien_ket_tro_dung_dong_code():
    lk = LIEN_KET.findall(_doc())
    assert len(lk) >= 35
    for ten, tep, so in lk:
        dong = _dong(tep)
        assert ten.split('.')[-1] in dong[int(so) - 1], '[%s](%s#L%s) -> %r' % (ten, tep, so, dong[int(so) - 1])


def test_trich_code_giong_het_nguon():
    kh = TRICH.findall(_doc())
    assert len(kh) >= 21
    for tep, a, b, than in kh:
        assert than.rstrip('\n').split('\n') == _dong(tep)[int(a) - 1:int(b)], '%s#L%s-L%s' % (tep, a, b)


def test_vi_du_trong_file_chay_ra_dung_so():
    kq = doctest.testfile(MD, module_relative=False, optionflags=doctest.NORMALIZE_WHITESPACE, encoding='utf-8')
    assert kq.failed == 0 and kq.attempted >= 75


def test_latex_khong_vo_va_hinh_co_that():
    doc = _doc()
    assert doc.count('$$') % 2 == 0
    assert not [d for d in doc.splitlines() if d.startswith('|') and '$' in d]   # $ trong bang de vo
    assert ANH.findall(doc) == ANH_NHUNG
    for a in ANH_NHUNG:
        assert os.path.getsize(os.path.join(THU_MUC, a)) > 20000
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: [TESTIK] với `test_truyen_nhan_gazebo.py`. Expected: `4 failed` (`FileNotFoundError: ... TRUYEN_NHAN_GAZEBO.md`).

- [ ] **Step 3: Tạo `TRUYEN_NHAN_GAZEBO.md`** với **đúng** nội dung dưới đây (giữa 2 dòng ```` ````markdown ```` và ```` ```` ````, không lấy 2 dòng đó). Giữ nguyên dòng trống trước mỗi ` ``` ` đóng khối có `>>>` (doctest cần nó), và dòng `<BLANKLINE>` (doctest dùng để khớp 1 dòng trống in ra).

````markdown
# Truyền gì vào Gazebo, bằng cách nào, đọc về và vẽ lên matplotlib ra sao — giải thích chi tiết, gắn với code

File này đi theo **dữ liệu**: từ lúc [`dong_hoc_nguoc.py`](dong_hoc_nguoc.py) tính xong góc khớp, tới lúc cánh tay trong Gazebo quay, rồi vị trí đầu bút được đo lại và vẽ thành đường đỏ trong cửa sổ matplotlib của [`xem_sai_so.py`](xem_sai_so.py). Mỗi bước chỉ ra **dòng code** làm việc đó. Phần toán (DH, IK, phương trình đường cong, spline) có file giải thích riêng; ở đây chỉ nhắc khi cần.

**Trả lời ngắn.**
- **Gửi vào Gazebo:** chỉ **góc khớp và vận tốc khớp theo thời gian** — 404 điểm, mỗi điểm 6 góc (rad), 6 vận tốc (rad/s) và một mốc thời gian — trong **một** bản tin `trajectory_msgs/JointTrajectory` (55 044 byte), gửi **một lần** lên topic `/arm_controller/joint_trajectory`. Không có toạ độ mm nào được gửi: Gazebo không biết chữ "TDBAO" là gì.
- **Đọc về:** vị trí đầu bút do **chính Gazebo đo** (plugin PosePublisher, mỗi bước mô phỏng 1 ms), đi qua cầu nối `ros_gz_bridge` và node `tcp_gazebo` thành topic `/tcp_pose` (mét, khung `base_link`). `xem_sai_so.py` nghe topic này ở một luồng nền, đổi sang mm, lọc bớt, rồi cứ 250 ms vẽ lại đường đỏ.

**Cách đọc và cách kiểm file này** (giống file giải thích IK):
- Liên kết như [`tao_lenh()`](dong_hoc_nguoc.py#L481) mở đúng dòng code.
- Khối có tiêu đề kiểu `dong_hoc_nguoc.py#L481-L497` là **trích nguyên văn** các dòng đó (đường dẫn tính từ thư mục `dong_hoc_nguoc/`).
- Khối có dòng `>>>` là lệnh Python thật kèm kết quả; các khối chạy nối tiếp như **một** phiên Python. Không cần Gazebo chạy: các ví dụ dựng bản tin thật rồi đưa thẳng vào đúng hàm mà node trong Gazebo dùng.
- `test_truyen_nhan_gazebo.py` kiểm cả ba. Tự chạy lại mọi ví dụ (khoảng 20 s):

```bash
cd ~/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc
source /opt/ros/jazzy/setup.bash
MPLBACKEND=Agg python3 -m doctest -o NORMALIZE_WHITESPACE TRUYEN_NHAN_GAZEBO.md && echo "moi vi du dung"
```

## 0. Sơ đồ đường đi của dữ liệu

```
 TIẾN TRÌNH A: python3 dong_hoc_nguoc.py --ve        TIẾN TRÌNH B: ros2 launch canhtay_nhom7 gazebo.launch.py
 ─────────────────────────────────────────────        ───────────────────────────────────────────────────────
 lap_quy_dao() -> QuyDao: Q (rad), Qd (rad/s), t (s)
 tao_lenh()    -> 1 bản tin JointTrajectory, 404 điểm
 gui() ──── /arm_controller/joint_trajectory ──────▶  node cong_lenh: kẹp positions vào giới hạn URDF
                                                         │ /arm_controller/_lenh_da_loc
                                                         ▼
                                                      arm_controller (joint_trajectory_controller):
                                                      spline bậc 3, lấy mẫu mỗi 10 ms -> góc đặt
                                                         │ command interface "position" (ros2_control)
                                                         ▼
                                                      gz_ros2_control -> khớp trong Gazebo (DART, bước 1 ms)
                                                         │
                                                      plugin PosePublisher: vị trí mọi link, mỗi bước
                                                         │ gz topic /model/canhtay_nhom7/pose (gz.msgs.Pose_V)
                                                         ▼
                                                      ros_gz_bridge -> ROS topic cùng tên (tf2_msgs/TFMessage)
                                                         ▼
                                                      node tcp_gazebo: chọn link "tcp"
 GhiTcp (luồng nền) ◀─── /tcp_pose (PointStamped, mét) ──┘
   │ đổi mét -> mm, lọc 0.05 mm, chia "trước" / "theo"
   ▼
 GhiMau (có khoá) ◀── hẹn giờ 250 ms: XemSaiSo.cap_nhat() -> set_data() -> draw_idle() -> cửa sổ
```

| Topic | Kiểu bản tin | Đơn vị | Ai phát | Ai nghe | Bao nhiêu |
|---|---|---|---|---|---|
| `/arm_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | rad, rad/s, s | `dong_hoc_nguoc.py` (`gui`) | `cong_lenh` | 1 bản tin, 55 044 byte |
| `/arm_controller/_lenh_da_loc` | như trên | như trên | `cong_lenh` | `arm_controller` | 1 bản tin |
| `/model/canhtay_nhom7/pose` | `tf2_msgs/TFMessage` (cầu từ `gz.msgs.Pose_V`) | mét | Gazebo qua `ros_gz_bridge` | `tcp_gazebo` | mỗi bước mô phỏng (1 ms) |
| `/tcp_pose` | `geometry_msgs/PointStamped` | mét, khung `base_link` | `tcp_gazebo` | `xem_sai_so.py`, `kiem_gazebo_tdbao.py` | khoảng 1000 bản tin/s |
| `/clock` | `rosgraph_msgs/Clock` | giờ mô phỏng | `ros_gz_bridge` | các node trong launch (`use_sim_time`) | mỗi bước |
| `/joint_states` | `sensor_msgs/JointState` | rad | `joint_state_broadcaster` | không dùng để vẽ | 100 lần/s |

---

## 1. Vài khái niệm ROS 2 đủ dùng

- **Node:** một "chương trình con" trong ROS 2. Tiến trình A tạo node `dong_hoc_nguoc_tdbao` (để gửi) và node `xem_sai_so` (để nghe); tiến trình B có nhiều node: `cong_lenh`, `tcp_gazebo`, `controller_manager` (chứa `arm_controller`), `ros_gz_bridge`, `robot_state_publisher`.
- **Topic + bản tin:** kênh có tên, mỗi topic chỉ chở một **kiểu** bản tin cố định (vd `JointTrajectory`). Node **phát** (publisher) hoặc **nghe** (subscription); hai bên không cần biết nhau, chỉ cần cùng tên topic và cùng kiểu.
- **DDS:** lớp mạng bên dưới. Node tự tìm nhau (*discovery*) trong cùng **`ROS_DOMAIN_ID`** (nhom7 dùng 2). Hai tiến trình khác `ROS_DOMAIN_ID`, hoặc dùng hai bản DDS khác nhau (`RMW_IMPLEMENTATION` khác nhau), sẽ không thấy nhau — nên mọi lệnh trong repo đều `unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE` để dùng Fast DDS mặc định của Jazzy (`ket_noi_tu_xa/README.md` có ca gặp thật).
- **QoS depth:** số bản tin xếp hàng chờ xử lý. Mặc định code dùng QoS "reliable": bản tin bị mất sẽ được gửi lại.
- **Discovery tốn thời gian:** vừa tạo publisher thì DDS chưa nối tới bên nghe; gửi ngay lúc đó là mất (bản tin không được giữ lại cho ai tới sau). Vì vậy `gui()` phải **chờ có người nghe** rồi mới gửi (mục 3.1).

---

## 2. Gửi đi những giá trị gì

### 2.1 Từ `QuyDao` thành một bản tin

[`lap_quy_dao()`](dong_hoc_nguoc.py#L395) trả về [`QuyDao`](dong_hoc_nguoc.py#L349) gồm nút `P` (mm), thời điểm `t` (s), góc khớp `Q` (rad) và vận tốc khớp `Qd` (rad/s). [`tao_lenh()`](dong_hoc_nguoc.py#L481) chỉ lấy **`Q`, `t`, `Qd`**:

```python dong_hoc_nguoc.py#L481-L497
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

- `joint_names` = [`KHOP`](dong_hoc_nguoc.py#L69): đủ 6 tên (controller từ chối lệnh thiếu tên).
- Mỗi điểm: 4 góc của IK + `0.0, 0.0` cho khớp 5, 6; tương tự với vận tốc.
- `time_from_start`: thời điểm tính từ lúc controller bắt đầu chạy quỹ đạo, tách thành giây + nano giây.
- `header.stamp` để 0: `joint_trajectory_controller` hiểu là "bắt đầu ngay khi nhận".

```pycon
>>> import matplotlib
>>> matplotlib.use('Agg')                        # cửa sổ ở mục 6 vẽ vào bộ nhớ, không mở màn hình
>>> import os
>>> import sys
>>> import types
>>> import numpy as np
>>> import dong_hoc_nguoc as dh
>>> import xem_sai_so as xs
>>> np.set_printoptions(precision=4, suppress=True)
>>> qd = dh.lap_quy_dao()                        # 3–20 s tuỳ máy
>>> qd.P.shape, qd.Q.shape, qd.Qd.shape, qd.t.shape
((404, 3), (404, 4), (404, 4), (404,))
>>> lenh = dh.tao_lenh(qd.Q, qd.t, qd.Qd)
>>> type(lenh).__name__, lenh.get_fields_and_field_types()
('JointTrajectory', {'header': 'std_msgs/Header', 'joint_names': 'sequence<string>', 'points': 'sequence<trajectory_msgs/JointTrajectoryPoint>'})
>>> lenh.points[0].get_fields_and_field_types()
{'positions': 'sequence<double>', 'velocities': 'sequence<double>', 'accelerations': 'sequence<double>', 'effort': 'sequence<double>', 'time_from_start': 'builtin_interfaces/Duration'}
>>> lenh.header.stamp.sec, lenh.header.stamp.nanosec, lenh.header.frame_id
(0, 0, '')
>>> lenh.joint_names, len(lenh.points)
(['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'], 404)

```

Ba điểm tiêu biểu — điểm 0 (trên cao điểm đầu chữ T, lúc 3 s), điểm 340 (giữa chữ O) và điểm cuối (vận tốc 0, lúc 78.73 s):

```pycon
>>> d0 = lenh.points[0]
>>> [round(x, 4) for x in d0.positions], list(d0.velocities), (d0.time_from_start.sec, d0.time_from_start.nanosec)
([-0.2236, 0.4792, 0.9839, 1.5322, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], (3, 0))
>>> len(d0.accelerations), len(d0.effort)        # 2 trường này để trống
(0, 0)
>>> d = lenh.points[340]
>>> [round(x, 4) for x in d.positions], [round(x, 4) for x in d.velocities], (d.time_from_start.sec, d.time_from_start.nanosec)
([-0.0419, 0.849, 0.8164, 0.7829, 0.0, 0.0], [0.0546, 0.0334, -0.0208, -0.0519, 0.0, 0.0], (65, 75956593))
>>> dc = lenh.points[-1]
>>> list(dc.velocities), (dc.time_from_start.sec, dc.time_from_start.nanosec)
([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], (78, 726585222))

```

Điểm cuối phải có vận tốc 0: `joint_trajectory_controller` của Jazzy mặc định `allow_nonzero_velocity_at_trajectory_end = false`, gặp quỹ đạo kết thúc với vận tốc khác 0 là từ chối cả lệnh.

### 2.2 Gazebo không nhận toạ độ mm

Toạ độ nút `P` (mm) **không** có trong bản tin; bản tin chỉ chở đúng `Q` và `Qd`. Muốn đầu bút tới đâu thì phải đổi ra góc khớp trước (IK) — đó là lý do cả chương trình tồn tại:

```pycon
>>> np.allclose([p.positions[:4] for p in lenh.points], qd.Q), np.allclose([p.velocities[:4] for p in lenh.points], qd.Qd)
(True, True)

```

Đơn vị: góc **rad**, vận tốc **rad/s**, thời gian **s** — đúng đơn vị SI mà ROS 2 và Gazebo dùng, nên không có bước đổi đơn vị nào trên đường đi. (Bảng in ra terminal ghi độ chỉ để đọc.)

### 2.3 Cỡ bản tin

Khi gửi, bản tin được **tuần tự hoá** (đổi thành dãy byte) theo chuẩn CDR của DDS:

```pycon
>>> from rclpy.serialization import serialize_message
>>> len(serialize_message(lenh)), len(serialize_message(dh.tao_lenh(qd.Q, qd.t)))   # byte: có / không có velocities
(55044, 35652)

```

55 044 byte = khoảng 136 byte mỗi điểm (12 số thực 8 byte + độ dài các mảng + thời gian). Bản tin lớn hơn một gói UDP nên DDS tự chia nhỏ; vì vậy `gui()` phải chờ xác nhận đã nhận đủ trước khi thoát (mục 3.1).

---

## 3. Gửi bằng cách nào

### 3.1 Hàm `gui()`

[`gui()`](dong_hoc_nguoc.py#L500):

```python dong_hoc_nguoc.py#L500-L524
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
```

Từng bước:
1. **`rclpy.init()` chỉ khi chưa init** (`tu_init`). Với `--ve`, cửa sổ đã init trước (mục 3.2), nên `gui()` dùng chung, và cũng **không** `shutdown` khi xong — node nghe `/tcp_pose` của cửa sổ còn phải chạy tiếp.
2. Tạo node `dong_hoc_nguoc_tdbao` và publisher tới `/arm_controller/joint_trajectory`, QoS depth 10.
3. **Chờ có người nghe:** `get_subscription_count()` = số subscription DDS đã nối tới publisher này. Trong Gazebo của nhom7, người nghe là node `cong_lenh` (mục 4.2). Quá `cho_s` = 10 s vẫn 0 → trả `False`; `main` in `KHONG GUI DUOC ... ROS_DOMAIN_ID = ...` và thoát mã 1.
4. **`publish(lenh)`** đúng một lần.
5. **`wait_for_all_acked`** (tối đa 10 s): chờ mọi bên nghe xác nhận đã nhận đủ mọi mảnh của bản tin 55 KB. Không chờ mà thoát ngay thì DDS có thể chưa gửi xong, bản tin mất.
6. Huỷ node. Cả quỹ đạo đã nằm trong controller, nên tiến trình A có thể thoát (không `--ve`) — tay vẫn viết hết 78.7 s.

### 3.2 Thứ tự trong `main`: mở tai nghe trước rồi mới gửi

[`main()`](dong_hoc_nguoc.py#L530), phần BUOC 5:

```python dong_hoc_nguoc.py#L571-L589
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

Với `--ve`, [`XemSaiSo`](xem_sai_so.py#L210) được tạo **trước** `gui()`: trong `__init__` nó tạo [`GhiTcp`](xem_sai_so.py#L150), bắt đầu nghe `/tcp_pose` ngay. Nếu gửi trước rồi mới nghe thì mất những mẫu đầu (tay bắt đầu chạy ngay khi controller nhận lệnh). `try / finally` bảo đảm `xem.dong()` luôn được gọi (dừng luồng nghe, đóng cửa sổ), kể cả khi gửi hỏng.

---

## 4. Trong Gazebo: lệnh đi tới khớp thế nào

### 4.1 Launch: ai chạy, nối với nhau ra sao

[`gazebo.launch.py`](../ros2/canhtay_nhom7/launch/gazebo.launch.py) chạy Gazebo với thế giới `ban_ve.sdf`, thả robot (URDF có `ros2_control` và PosePublisher), rồi lần lượt bật các node:

```python ../ros2/canhtay_nhom7/launch/gazebo.launch.py#L58-L71
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                             '/model/%s/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' % TEN],
                  output='screen')
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'], output='screen')
    # arm_controller nghe TOPIC_RA (topic an); TOPIC_VAO de cho cong_lenh nhan lenh cua moi nguoi
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller', '--controller-ros-args', '-r %s:=%s' % (TOPIC_VAO, TOPIC_RA)],
               output='screen')
    cong = Node(package=TEN, executable='cong_lenh', parameters=[{'use_sim_time': True}],
                output='screen')
    tcp = Node(package=TEN, executable='tcp_gazebo', parameters=[{'use_sim_time': True}],
               output='screen', condition=IfCondition(LaunchConfiguration('tcp_pose')))
```

- `bridge`: cầu `ros_gz_bridge` cho `/clock` và `/model/canhtay_nhom7/pose` (mục 5.2).
- `arm`: nạp `arm_controller` với tham số `-r /arm_controller/joint_trajectory:=/arm_controller/_lenh_da_loc` — **đổi tên** topic đầu vào của controller sang topic ẩn, để mọi lệnh phải đi qua `cong_lenh`.
- `cong`, `tcp`: hai node của gói, chạy giờ mô phỏng (`use_sim_time`).

Thứ tự bật: chỉ khi thả robot xong mới bật `joint_state_broadcaster`, và khi nó xong mới bật `arm_controller`, `cong_lenh`, `tcp_gazebo`:

```python ../ros2/canhtay_nhom7/launch/gazebo.launch.py#L85-L87
        dat_duong, gz, rsp, bridge, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, cong, tcp, ve])),
```

```pycon
>>> goi = os.path.join(os.path.dirname(os.path.abspath(dh.__file__)), '..', 'ros2', 'canhtay_nhom7')
>>> sys.path.insert(0, goi)
>>> from canhtay_nhom7 import cong_lenh as cl, tcp_gazebo as tg
>>> sys.path.remove(goi)
>>> cl.TOPIC_VAO, cl.TOPIC_RA
('/arm_controller/joint_trajectory', '/arm_controller/_lenh_da_loc')
>>> '-r %s:=%s' % (cl.TOPIC_VAO, cl.TOPIC_RA)    # đúng chuỗi launch truyền cho spawner
'-r /arm_controller/joint_trajectory:=/arm_controller/_lenh_da_loc'

```

### 4.2 Node `cong_lenh`

[`CongLenh`](../ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py#L120):

```python ../ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py#L120-L144
class CongLenh(Node):
    def __init__(self, mo_hinh, **kw):
        super().__init__('cong_lenh', **kw)
        self.mo_hinh, self.sub = mo_hinh, None
        self.pub = self.create_publisher(JointTrajectory, TOPIC_RA, 10)
        # Chi nghe TOPIC_VAO khi pub da NOI toi arm_controller: cong vua bat ma nhan lenh ngay thi
        # ban chuyen tiep roi mat vi DDS chua noi xong (mat lenh dau 1/8 lan, do 27/09/2026 o nhom7).
        # Dong ho STEADY: /clock (sim) co luc khong ve - timer theo sim time se khong chay, cong ket.
        self.cho_noi = self.create_timer(0.1, self._doi_controller,
                                         clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
        self.get_logger().info('%s -> %s | %d khop, chi kep gioi han (khong san) | doi arm_controller...'
                               % (TOPIC_VAO, TOPIC_RA, len(mo_hinh.gioi_han)))

    def _doi_controller(self):
        if self.sub is None and self.pub.get_subscription_count() > 0:
            self.cho_noi.cancel()
            self.sub = self.create_subscription(JointTrajectory, TOPIC_VAO, self._lenh, 10)
            self.get_logger().info('da noi arm_controller - nhan lenh o %s' % TOPIC_VAO)

    def _lenh(self, msg):
        ra, ghi = loc_lenh(self.mo_hinh, msg)
        for g in ghi:
            self.get_logger().warn(g)
        if ra is not None:
            self.pub.publish(ra)
```

- Publisher tới [`TOPIC_RA`](../ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py#L44) (đầu vào đã đổi tên của controller).
- Chỉ **tạo subscription** ở [`TOPIC_VAO`](../ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py#L43) khi publisher đã nối tới `arm_controller` (hẹn giờ 0.1 s theo đồng hồ thật). Vì vậy `gui()` (mục 3.1) chỉ thấy người nghe khi cả chuỗi phía sau đã sẵn sàng: lệnh không bị rơi giữa đường.
- Mỗi lệnh: [`loc_lenh()`](../ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py#L84) rồi phát tiếp.

```python ../ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py#L84-L98
def loc_lenh(mo_hinh, msg):
    """(lenh gui tiep | None, [ghi chu]). None = bo lenh (co NaN/inf). Lenh goc KHONG bi sua."""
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
    return ra, ghi
```

`loc_lenh` sao chép bản tin (`deepcopy`), **chỉ kẹp `positions`** vào giới hạn URDF (±90°); `velocities` và `time_from_start` đi qua nguyên. IK đã giữ mọi khớp trong ±88°, nên với bản tin của chúng ta không điểm nào bị kẹp. Chạy đúng hàm đó trên bản tin thật, với giới hạn đọc từ URDF thật:

```pycon
>>> import xacro
>>> mh = cl.MoHinh(xacro.process_file(os.path.join(goi, 'urdf', 'canhtay.urdf.xacro')).toxml())
>>> {k: tuple(round(float(np.degrees(x)), 1) for x in v) for k, v in sorted(mh.gioi_han.items())}
{'joint_1': (-90.0, 90.0), 'joint_2': (-90.0, 90.0), 'joint_3': (-90.0, 90.0), 'joint_4': (-90.0, 90.0), 'joint_5': (-90.0, 90.0), 'joint_6': (-90.0, 90.0)}
>>> ra, ghi = cl.loc_lenh(mh, lenh)
>>> ghi, ra is lenh                              # không khớp nào bị kẹp; ra là bản sao
([], False)
>>> all(list(a.velocities) == list(b.velocities) and list(a.positions) == list(b.positions)
...     for a, b in zip(ra.points, lenh.points))
True

```

### 4.3 `joint_trajectory_controller` (`arm_controller`)

```yaml ../ros2/canhtay_nhom7/config/controllers.yaml#L1-L22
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
```

Khi nhận bản tin, controller:
1. kiểm đủ 6 tên khớp (`allow_partial_joints_goal: false`), điểm cuối vận tốc 0;
2. coi thời điểm nhận là mốc 0 (`header.stamp` = 0), mỗi điểm phải tới lúc `time_from_start`;
3. cứ mỗi chu kỳ `update_rate: 100` (10 ms) lấy giá trị **spline bậc 3** giữa 2 điểm đang kẹp thời điểm hiện tại — có cả positions và velocities nên là spline bậc 3, không phải nối thẳng (file giải thích IK, mục 3.1) — ra **góc đặt** cho từng khớp;
4. ghi góc đặt vào **command interface `position`** của mỗi khớp (`command_interfaces: [position]`).

Đồng hồ là **giờ mô phỏng**: controller chạy bên trong Gazebo. Gazebo chạy đúng tốc độ thật (RTF ≈ 1) thì 78.7 s quỹ đạo ≈ 78.7 s ngoài đời; máy chậm (RTF 0.5) thì tay viết chậm theo nhưng vẫn đúng hình.

### 4.4 `ros2_control` và `gz_ros2_control`: từ góc đặt tới khớp

```xml ../ros2/canhtay_nhom7/urdf/ros2_control.xacro#L6-L29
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
```

- Phần cứng của `ros2_control` ở đây là `gz_ros2_control/GazeboSimSystem`: thay vì servo thật, nó đọc / ghi khớp của Gazebo.
- Mỗi khớp có command interface `position` (góc đặt từ controller) và state interface `position`, `velocity` (đọc từ Gazebo).
- Plugin `GazeboSimROS2ControlPlugin` nạp `controllers.yaml` khi Gazebo thả robot. Với `position_proportional_gain: 1.0` (dòng 5 của `controllers.yaml`), `gz_ros2_control` điều khiển vị trí bằng khâu P ra vận tốc khớp, rồi bộ vật lý DART đẩy khớp đi.

Bộ vật lý bước **1 ms** (1000 bước mỗi giây mô phỏng):

```xml ../ros2/canhtay_nhom7/worlds/ban_ve.sdf#L8-L10
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
```

(Gazebo nhận bản URDF nới rộng giới hạn thêm 5° — `noi_rong_gioi_han` trong `cong_lenh.py` — để khớp không chạm chặn vật lý của DART; lệnh vẫn bị kẹp ở giới hạn thật bởi `cong_lenh`.)

---

## 5. Đọc giá trị về

### 5.1 Gazebo tự đo đầu bút

Đầu bút là một link riêng tên `tcp` trong URDF, đặt đúng chỗ hai ngón kìm chạm nhau:

```xml ../ros2/canhtay_nhom7/urdf/canhtay.urdf.xacro#L90-L102
  <!-- diem cuoi: noi hai ngon kim cham nhau (dung_nhom7_h.diem_tcp). revolute 0..0 chu
       khong fixed: fixed bi Gazebo gop (lump) vao link_6, PosePublisher khong thay. -->
  <link name="tcp">
    <visual><geometry><sphere radius="0.006"/></geometry>
      <material name="do_tcp"><color rgba="1 0 0 1"/></material></visual>
    <inertial><mass value="0.000001"/>
      <inertia ixx="1e-12" ixy="0" ixz="0" iyy="1e-12" iyz="0" izz="1e-12"/></inertial>
  </link>
  <joint name="tcp_joint" type="revolute">
    <parent link="link_6"/><child link="tcp"/>
    <origin xyz="-0.001221 0.015821 0.085175" rpy="0 0 0"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="0" effort="0" velocity="0"/>
  </joint>
```

Khớp `tcp_joint` là `revolute` với giới hạn 0..0 chứ không `fixed`: khớp `fixed` bị Gazebo gộp link `tcp` vào `link_6`, và plugin sẽ không thấy link `tcp` nữa.

Plugin `PosePublisher` (chỉ nạp khi chạy Gazebo, `use_gazebo:=true`) phát **vị trí mọi link** sau mỗi bước mô phỏng lên gz topic `/model/canhtay_nhom7/pose`, kiểu `gz.msgs.Pose_V`:

```xml ../ros2/canhtay_nhom7/urdf/tcp_gazebo.xacro#L5-L13
  <gazebo>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_link_pose>true</publish_link_pose>
      <publish_collision_pose>false</publish_collision_pose>
      <publish_visual_pose>false</publish_visual_pose>
      <publish_nested_model_pose>false</publish_nested_model_pose>
      <use_pose_vector_msg>true</use_pose_vector_msg>
    </plugin>
  </gazebo>
```

Đây là số đo **của Gazebo**, không đi qua bảng DH hay IK của chúng ta — nên so với đường mong muốn là phép kiểm độc lập.

### 5.2 Cầu nối `ros_gz_bridge`

Topic của Gazebo (thư viện gz-transport) không phải topic ROS 2. `bridge` trong launch (mục 4.1, dòng 58–61) dịch hai topic, cú pháp `TÊN@KIỂU_ROS[KIỂU_GZ`: dấu `[` nghĩa là chỉ một chiều Gazebo → ROS.
- `/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock`: giờ mô phỏng cho các node `use_sim_time`.
- `/model/canhtay_nhom7/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V`: danh sách vị trí link thành `TFMessage`, mỗi link một `TransformStamped`, tên link nằm ở `child_frame_id` (dạng `canhtay_nhom7/tcp`), toạ độ tính bằng **mét** so với gốc model (trùng `base_link`).

### 5.3 Node `tcp_gazebo`: chọn đúng link `tcp`

```python ../ros2/canhtay_nhom7/canhtay_nhom7/tcp_gazebo.py#L17-L52
TOPIC_GAZEBO = '/model/canhtay_nhom7/pose'
TEN_LINK = 'tcp'
KHUNG = 'base_link'     # PosePublisher phat pose link so voi model; model gan cung tai goc = base_link


def tim_link(tf_msg, ten=TEN_LINK):
    """TransformStamped cua link `ten`, hoac None. Ten co the kem tien to model: bridge Jazzy
    (gz.msgs.Pose_V -> TFMessage) that su ghi child_frame_id = 'canhtay_nhom7/tcp' (dau '/',
    frame_id = 'canhtay_nhom7') - do bang ros2 topic echo 26/09/2026; van nhan ca dang 'model::tcp'."""
    for t in tf_msg.transforms:
        if re.split(r'::|/', t.child_frame_id)[-1] == ten:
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
```

[`tim_link()`](../ros2/canhtay_nhom7/canhtay_nhom7/tcp_gazebo.py#L22) cắt `child_frame_id` theo `/` hoặc `::`, lấy phần cuối so với [`TEN_LINK`](../ros2/canhtay_nhom7/canhtay_nhom7/tcp_gazebo.py#L18) = `tcp`. `_nhan` chép toạ độ (vẫn **mét**) sang `PointStamped`, gắn `frame_id` = [`KHUNG`](../ros2/canhtay_nhom7/canhtay_nhom7/tcp_gazebo.py#L19) = `base_link`, giữ mốc thời gian mô phỏng, phát `/tcp_pose`. Chạy đúng hàm đó trên một `TFMessage` dựng tay (đầu bút ở nút 340: (0.2536975, 0.0078182, 0) m):

```pycon
>>> from tf2_msgs.msg import TFMessage
>>> from geometry_msgs.msg import TransformStamped
>>> tf = TFMessage()
>>> for ten, x, y in (('canhtay_nhom7/base_link', 0.0, 0.0), ('canhtay_nhom7/link_6', 0.2, 0.0),
...                   ('canhtay_nhom7/tcp', 0.2536975, 0.0078182)):
...     t = TransformStamped()
...     t.child_frame_id = ten
...     t.transform.translation.x, t.transform.translation.y = x, y
...     tf.transforms.append(t)
>>> tg.TOPIC_GAZEBO, tg.TEN_LINK, tg.KHUNG
('/model/canhtay_nhom7/pose', 'tcp', 'base_link')
>>> tg.tim_link(tf).child_frame_id
'canhtay_nhom7/tcp'
>>> ra_tcp = []                                   # thay publisher bằng 1 list để xem node phát gì
>>> tg.TcpGazebo._nhan(types.SimpleNamespace(pub=types.SimpleNamespace(publish=ra_tcp.append)), tf)
>>> ra_tcp[0].header.frame_id, (ra_tcp[0].point.x, ra_tcp[0].point.y, ra_tcp[0].point.z)
('base_link', (0.2536975, 0.0078182, 0.0))

```

**Bao nhiêu mẫu mỗi giây.** Bước mô phỏng 1 ms và plugin phát sau mỗi bước, nên `/tcp_pose` có khoảng **1000 bản tin/s**. Đối chiếu số đo Gazebo ngày 06/10/2026: `kiem_gazebo_tdbao.py` lưu 76 660 mẫu (`kiem_chung/tdbao_tcp.npy`) từ lúc bút chạm mặt lần đầu (≈ 4 s sau khi gửi) tới lúc tay đứng yên 2 s ở điểm cuối (≈ 80.7 s) — ước tính ≈ 76.7 s, tức ≈ 1000 mẫu/s.

### 5.4 `GhiTcp`: nghe `/tcp_pose` ở luồng nền

[`GhiTcp`](xem_sai_so.py#L150):

```python xem_sai_so.py#L154-L171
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
```

- **Node `xem_sai_so`**, subscription `/tcp_pose` với QoS depth **1000**: bản tin tới 1000 lần/s; nếu luồng Python bận vài trăm ms thì hàng chờ phải đủ chứa, không thì mất mẫu.
- **Luồng nền:** `SingleThreadedExecutor.spin` chạy trong một `threading.Thread` riêng (`daemon=True`). Luồng chính phải dành cho matplotlib: `plt.show()` chặn luồng chính tới khi đóng cửa sổ (mục 6.2).
- **[`_nhan()`](xem_sai_so.py#L169)**, gọi mỗi lần có bản tin: bỏ bản tin không phải khung `base_link`; đổi **mét → mm** (× 1000); đưa vào `GhiMau` kèm `time.monotonic()` (đồng hồ thật của máy, chỉ dùng để đếm "đứng yên 2 s").

```pycon
>>> g = xs.GhiMau(qd.P)
>>> xs.GhiTcp._nhan(types.SimpleNamespace(ghi=g), ra_tcp[0])      # đúng hàm callback, bỏ qua phần DDS
>>> g.lay()['hien_tai'].round(4)                                  # đã đổi sang mm
array([253.6975,   7.8182,   0.    ])
>>> khac = ra_tcp[0].__class__()
>>> khac.header.frame_id = 'odom'
>>> xs.GhiTcp._nhan(types.SimpleNamespace(ghi=g), khac)           # khung khác: bỏ
>>> g.lay()['hien_tai'].round(4), len(g.lay()['truoc'])
(array([253.6975,   7.8182,   0.    ]), 1)

```

[`GhiTcp.dong()`](xem_sai_so.py#L173) dừng executor rồi **chờ luồng nền thoát** trước khi huỷ node: `Executor.shutdown()` của rclpy Jazzy trả về ngay trong khi luồng spin còn ở trong code C++; không chờ thì Python thoát giữa chừng và tiến trình chết mã 134 (gặp thật 06/10/2026, 1/6 lần):

```python xem_sai_so.py#L173-L183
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
```

### 5.5 `GhiMau`: kho mẫu có khoá, lọc, chia giai đoạn

[`GhiMau.them()`](xem_sai_so.py#L118) chạy trong **luồng nền** (mỗi bản tin một lần), [`GhiMau.lay()`](xem_sai_so.py#L141) chạy trong **luồng chính** (hẹn giờ vẽ). Hai luồng dùng chung danh sách mẫu nên mọi truy cập đi qua `self._khoa` (`threading.Lock`); `lay()` trả **bản sao** numpy để luồng vẽ không đọc trúng danh sách đang bị ghi.

```python xem_sai_so.py#L118-L139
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
```

Ba việc:
1. **"trước" / "theo".** Lúc gửi lệnh, tay đang ở tư thế cũ và đi tới nút 0; đoạn đó không nằm trên đường mong muốn nên không được tính sai số. Mẫu là "trước" cho tới khi tay đã tới gần nút 0 (≤ [`BAT_DAU_MM`](xem_sai_so.py#L42) = 2 mm) **và** bắt đầu rời xa nó (đã qua điểm gần nhất); từ đó là "theo".
2. **Lọc:** mẫu cách mẫu đã ghi trước < [`BUOC_MAU_MM`](xem_sai_so.py#L41) = 0.05 mm thì bỏ. Tay viết 15 mm/s, 1000 mẫu/s → mỗi mẫu cách nhau 0.015 mm, nên khi viết giữ khoảng 1 mẫu trong 4; lúc tay đứng yên gần như bỏ hết. Lần chạy 06/10/2026: cửa sổ giữ 20 137 mẫu "theo" (`kiem_chung/xem_sai_so.log`), trong khi `kiem_gazebo_tdbao.py` nghe cùng lúc nhận 86 800 mẫu (`kiem_chung/kiem.log`).
3. **Viết xong:** đã "theo" và đầu bút ở cách nút cuối ≤ [`XONG_MM`](xem_sai_so.py#L43) = 1 mm liên tục ≥ 2 s (đếm cả mẫu bị lọc).

```pycon
>>> g = xs.GhiMau(qd.P)
>>> qd.P[0]                                       # nút 0: trên cao điểm đầu chữ T
array([149.1233, -15.0131,  15.    ])
>>> [g.them(qd.P[0] + [0.0, 0.0, dz], 0.1 * i) for i, dz in enumerate((5.0, 1.0, 0.3, 0.0, -1.0, -2.0, -2.01))]
[True, True, True, True, True, True, False]
>>> d = g.lay()
>>> len(d['truoc']), d['theo'][:, 2].round(3), d['xong']   # tới nút 0 từ trên: 4 mẫu "trước"; đi xuống: "theo"
(4, array([14., 13.]), False)
>>> g.them(qd.P[-1], 100.0), g.them(qd.P[-1] + [0.01, 0.0, 0.0], 101.0), g.lay()['xong'], g.them(qd.P[-1], 102.1), g.lay()['xong']
(True, False, False, False, True)

```

Mẫu thứ 7 (cách mẫu trước 0.01 mm) bị lọc. Ở nút cuối: mẫu lúc 101.0 s bị lọc nhưng vẫn được đếm giờ; tới 102.1 s (đứng yên 2.1 s) thì `xong` = `True`.

**Cách đọc thứ hai: `kiem_gazebo_tdbao.py`.** Script kiểm tự động nghe cùng topic nhưng đơn giản hơn: không luồng nền, tự gọi `spin_once` trong vòng lặp của luồng chính, giữ **mọi** mẫu (không lọc), rồi lưu `kiem_chung/tdbao_tcp.npy` và vẽ `tdbao_gazebo.png` bằng matplotlib ([`ghi()`](kiem_gazebo_tdbao.py#L28)):

```python kiem_gazebo_tdbao.py#L35-L56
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
```

---

## 6. Vẽ lên matplotlib

### 6.1 Hai màu, hai nguồn

[`XemSaiSo.__init__`](xem_sai_so.py#L215) vẽ **đường xanh một lần** từ phương trình (không phải từ Gazebo): `qd.mau_day(BUOC_VE_MM)` lấy điểm dày ≤ 0.25 mm trên các mảnh. **Đường đỏ tạo rỗng** và được đổ dữ liệu sau:

```python xem_sai_so.py#L246-L261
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
```

### 6.2 Hẹn giờ 250 ms

[`XemSaiSo.chay()`](xem_sai_so.py#L420):

```python xem_sai_so.py#L420-L439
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
```

- Có ROS: `fig.canvas.new_timer(interval=250)` — hẹn giờ của chính vòng lặp sự kiện matplotlib (Qt), nên `cap_nhat` chạy **trong luồng chính**, cùng luồng vẽ (matplotlib không an toàn khi gọi từ luồng khác). 4 lần mỗi giây là đủ mượt cho mắt và nhẹ hơn nhiều so với vẽ lại 1000 lần/s.
- `plt.show()` chặn tới khi người dùng đóng cửa sổ; trong lúc đó luồng nền vẫn nhận mẫu.
- `--luu-anh`: không mở cửa sổ (backend Agg), vòng `while` chờ `ghi.xong` (tối đa 600 s), vẽ lần cuối, lưu PNG, in dòng trạng thái.

### 6.3 `cap_nhat()`: từ mẫu tới nét đỏ

[`cap_nhat()`](xem_sai_so.py#L292):

```python xem_sai_so.py#L292-L306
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
```

1. **Lấy bản sao** mẫu (`self.ghi.lay()`).
2. **Sai số chỉ tính cho mẫu mới** (`self._da_tinh` nhớ đã tính tới đâu): mỗi mẫu $X$ đo khoảng cách 3D tới đường xanh dày (polyline $A_k \to B_k$) bằng [`kc_toi_duong()`](xem_sai_so.py#L71):

$$
u = \operatorname{clip}\!\left(\frac{(X - A)\cdot(B - A)}{\lVert B - A \rVert^2},\ 0,\ 1\right),
\qquad
C = A + u\,(B - A),
\qquad
\text{sai số}(X) = \min_k \lVert X - C_k \rVert .
$$

   Tính lại toàn bộ 20 000 mẫu mỗi 250 ms sẽ chậm dần; chỉ tính phần mới thì mỗi lần chỉ vài trăm mẫu.
3. **Tách nét** bằng [`tach_cham()`](xem_sai_so.py#L79): mẫu $z$ < [`NHAC_Z_MM`](xem_sai_so.py#L40) = 5 mm vẽ nét liền, còn lại nét đứt; chỗ ngắt điền `NaN` để matplotlib ngắt đường mà vẫn là một `Line2D`.
4. `set_data(...)` thay dữ liệu cho các đường đã có (không tạo đường mới), cập nhật vòng tròn "đầu tay hiện tại" và dòng trạng thái ([`chu_trang_thai()`](xem_sai_so.py#L194)).
5. `draw_idle()`: xin vẽ lại khi vòng lặp sự kiện rảnh.

Chạy thử với cửa sổ Agg (`ros=False`: không tạo `GhiTcp`) và 41 mẫu giả nằm dưới đoạn #340 đúng 0.05 mm:

```pycon
>>> x = xs.XemSaiSo(qd, ros=False)
>>> x.X.shape, len(x.l_g_viet.get_xdata())        # đường xanh dày 1746 điểm; đường đỏ còn rỗng
((1746, 3), 0)
>>> m = qd.manh[qd.doan_manh[339]]
>>> s0, s1 = qd.doan_s[339]
>>> _ = x.ghi.them(qd.P[0], 0.0)                  # tay tới nút 0 ...
>>> for k, s in enumerate(np.linspace(s0, s1, 41)):              # ... rồi chạy dọc đoạn #340, thấp hơn 0.05 mm
...     _ = x.ghi.them(m.diem(s)[0] + [0.0, 0.0, -0.05], 1.0 + 0.01 * k)
>>> x.cap_nhat()
>>> len(x.sai_so), round(float(x.sai_so.min()), 4), round(float(x.sai_so.max()), 4), x._da_tinh
(41, 0.05, 0.05, 41)
>>> x.cap_nhat()                                  # không có mẫu mới: không tính lại
>>> x._da_tinh, np.count_nonzero(~np.isnan(x.l_g_viet.get_xdata())), len(x.l_g_truoc.get_xdata())
(41, 41, 1)
>>> xs.chu_trang_thai(x.ghi.lay(), x.sai_so, True)
'đang viết · 41 mẫu Gazebo · sai số tới đường mong muốn: TB 0.050 mm, lớn nhất 0.050 mm (lúc z < 5 mm: lớn nhất 0.050 mm)'

```

### 6.4 Bấm chuột vào nét đỏ

[`chon()`](xem_sai_so.py#L318) nhận toạ độ **pixel** của cú bấm. Nó đổi mọi mẫu đỏ sang pixel (`ax.transData.transform`), lấy mẫu gần nhất; nếu cách ≤ [`CHAM_PX`](xem_sai_so.py#L44) = 8 px thì chọn mẫu đó (ưu tiên đỏ), không thì xét đường xanh:

```python xem_sai_so.py#L318-L334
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
```

[`_chon_gazebo()`](xem_sai_so.py#L349) tìm điểm gần nhất trên đường xanh dày (3D), suy ra đoạn $j$ và tham số $s$ trên phương trình mảnh, rồi in đoạn A → B, góc / vận tốc khớp đã **gửi** tại A, B, phương trình mảnh và sai số. Bấm vào mẫu thứ 21:

```pycon
>>> x.fig.canvas.draw()
>>> mau = x.ghi.lay()['theo'][20]
>>> chu = x.chon(*x.ax.transData.transform([mau[:2]])[0])
Đoạn #340: điểm 339 → 340 · vòng 9 · viết · t = 64.79 → 65.08 s
  A = ( 252.425,    3.801,    0.000) mm   q_A = [  -3.32,   48.26,   47.01,   45.45] độ
  B = ( 253.698,    7.818,    0.000) mm   q_B = [  -2.40,   48.64,   46.78,   44.86] độ
  góc khớp xoay A → B: Δq = [  +0.92,   +0.38,   -0.24,   -0.59] độ   (khớp 1..4; khớp 5 = khớp 6 = 0)
  vận tốc khớp gửi kèm: ω_A = [   3.39,    0.82,   -0.51,   -1.28] độ/s   ω_B = [   3.13,    1.92,   -1.19,   -2.97] độ/s
Mảnh #102 (cong bậc 2, dài 12.68 mm; đoạn này s = 0.301 → 0.639): C(s) = (1 − s)²·P₀ + 2s(1 − s)·P₁ + s²·P₂
  P₀ = (252.062, -0.403, 0.000)   P₁ = (252.062, 7.069, 0.000)   P₂ = (256.070, 11.293, 0.000)
Gazebo (mẫu bấm) = (252.947, 5.902, -0.050) mm
  điểm gần nhất trên đường mong muốn = (252.947, 5.902, 0.000) mm   (s = 0.470)
  sai số = 0.050 mm  (dx -0.000, dy -0.000, dz -0.050 mm)
<BLANKLINE>
>>> x.dong()

```

Đoạn chữ này vừa hiện ở ô chữ dưới cửa sổ, vừa in ra terminal (để chép lại).

### 6.5 Kết quả thật trên Gazebo (06/10/2026)

Hai ảnh dưới do chính `xem_sai_so.py` vẽ trong lần chạy Gazebo thật (`--ve --luu-anh`, domain 81, RTF 1.00): 20 137 mẫu "theo", sai số tới đường mong muốn TB 0.002 mm, lớn nhất 0.007 mm.

![Cửa sổ xem_sai_so sau khi tay viết xong trên Gazebo](kiem_chung/xem_sai_so_gazebo.png)

![Bấm vào một mẫu đỏ trên chữ O](kiem_chung/xem_sai_so_bam.png)

---

## 7. Tự xem dữ liệu khi Gazebo đang chạy

Mở thêm terminal, cùng `ROS_DOMAIN_ID` với Gazebo (nhom7: 2), đã `unset` 3 biến DDS và `source /opt/ros/jazzy/setup.bash`:

| Lệnh | Thấy gì |
|---|---|
| `ros2 topic list` | các topic ở bảng mục 0 |
| `ros2 topic info /arm_controller/joint_trajectory` | kiểu `trajectory_msgs/msg/JointTrajectory`, 1 subscription (`cong_lenh`) |
| `ros2 topic hz /tcp_pose` | tần số `/tcp_pose` (khoảng 1000/s khi Gazebo chạy đúng tốc độ thật) |
| `ros2 topic echo --once /tcp_pose` | 1 bản tin `PointStamped`: `frame_id: base_link`, toạ độ mét |
| `ros2 topic echo --once /arm_controller/_lenh_da_loc --field points` | bật **trước** khi chạy `dong_hoc_nguoc.py`; in danh sách điểm `cong_lenh` chuyển cho controller (có `velocities`) |
| `gz topic -l` | topic phía Gazebo, có `/model/canhtay_nhom7/pose` (cần cùng `GZ_PARTITION` nếu launch đặt biến này) |

---

## 8. Tóm tắt

| Chiều | Giá trị | Ở đâu trong code |
|---|---|---|
| đi | 404 điểm × (6 góc rad, 6 vận tốc rad/s, thời điểm) trong 1 `JointTrajectory`, 55 044 byte | `tao_lenh` |
| đi | gửi 1 lần lên `/arm_controller/joint_trajectory`, chờ có người nghe, chờ xác nhận | `gui` |
| đi | `cong_lenh` kẹp positions (không điểm nào bị kẹp), chuyển sang `/arm_controller/_lenh_da_loc` | `loc_lenh`, `gazebo.launch.py` |
| đi | `arm_controller`: spline bậc 3, mỗi 10 ms ra góc đặt → `gz_ros2_control` → khớp Gazebo (bước 1 ms) | `controllers.yaml`, `ros2_control.xacro` |
| về | PosePublisher: vị trí link `tcp` mỗi bước → bridge → `tcp_gazebo` → `/tcp_pose` (mét, `base_link`), ~1000/s | `tcp_gazebo.xacro`, `tcp_gazebo.py` |
| về | `GhiTcp` (luồng nền): lọc khung, mét → mm → `GhiMau` (khoá, lọc 0.05 mm, trước / theo, xong) | `GhiTcp._nhan`, `GhiMau.them` |
| vẽ | hẹn giờ 250 ms (luồng chính): sai số mẫu mới, tách nét liền / đứt, `set_data`, `draw_idle` | `XemSaiSo.chay`, `XemSaiSo.cap_nhat` |
| vẽ | bấm chuột: pixel → mẫu đỏ gần nhất → đoạn, tham số s, góc / vận tốc đã gửi, sai số | `XemSaiSo.chon` |
````

- [ ] **Step 4: Chạy test file**

Run: [TESTIK] với `test_truyen_nhan_gazebo.py`. Expected: `4 passed`.

Nếu `test_vi_du_trong_file_chay_ra_dung_so` hỏng: đọc output doctest (`Expected:` / `Got:`). Chỉ lệch chữ số cuối do làm tròn → chép đúng số `Got` vào file .md, ghi vào báo cáo; lệch lớn (khác số điểm, khác góc) → DỪNG, báo controller.

- [ ] **Step 5: Chạy doctest trực tiếp đúng như file hướng dẫn**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
  -u FASTRTPS_DEFAULT_PROFILES_FILE MPLBACKEND=Agg bash -c "source /opt/ros/jazzy/setup.bash && \
  python3 -m doctest -o NORMALIZE_WHITESPACE TRUYEN_NHAN_GAZEBO.md && echo 'moi vi du dung'" 2>&1 | grep -v 'Axes3D\|Ignoring fixed'
```
Expected: đúng một dòng `moi vi du dung`. Thêm (Review Focus 3): chạy từ thư mục khác cũng phải ra `moi vi du dung` — `PYTHONPATH` phải **nối thêm** sau khi source ROS, không ghi đè (ghi đè là mất `rclpy`):
```bash
cd /tmp && env -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE MPLBACKEND=Agg bash -c \
  "source /opt/ros/jazzy/setup.bash && export PYTHONPATH=/home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc:\$PYTHONPATH && \
  python3 -m doctest -o NORMALIZE_WHITESPACE /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc/TRUYEN_NHAN_GAZEBO.md && echo 'moi vi du dung'" 2>&1 | grep -v 'Axes3D\|Ignoring fixed'
```

- [ ] **Step 6: Sửa README.md**

(a) Mục 1, ngay sau dòng `Nếu ai gửi lệnh khác vào topic trong lúc tay đang viết, lệnh đó sẽ đè lên quỹ đạo này.` (nếu plan giải thích IK đã chạy thì sau dòng `**Muốn hiểu từng phép tính** ...` nó thêm), thêm 1 dòng trống rồi:
```markdown
**Muốn biết gửi gì vào Gazebo, gửi bằng cách nào, và `/tcp_pose` được đọc về rồi vẽ lên matplotlib ra sao** (topic, kiểu bản tin, đơn vị, luồng, từng dòng code): đọc [`TRUYEN_NHAN_GAZEBO.md`](TRUYEN_NHAN_GAZEBO.md).
```
(b) Bảng file mục 1: thêm 2 hàng ngay sau hàng `| \`test_kiem_gazebo_tdbao.py\` | ...` (hoặc sau hàng `test_giai_thich.py` nếu có):
```markdown
| `TRUYEN_NHAN_GAZEBO.md` | giải thích đường đi của dữ liệu: bản tin `JointTrajectory` gửi vào Gazebo (giá trị, cách gửi, `cong_lenh`, controller), `/tcp_pose` đọc về (PosePublisher, bridge, `tcp_gazebo`, `GhiTcp`, `GhiMau`) và vẽ lên matplotlib (`XemSaiSo`), mỗi bước trỏ tới dòng code, ví dụ chạy được (doctest) |
| `test_truyen_nhan_gazebo.py` | 4 test pytest giữ `TRUYEN_NHAN_GAZEBO.md` đúng với code (liên kết dòng, đoạn trích, doctest, LaTeX + ảnh) |
```
(c) Dòng `Chạy test (cả thư mục, N test; ...)`: đổi N thành số thật ở Step 7.

- [ ] **Step 7: Chạy lại toàn bộ (bằng chứng cuối)**

- [TESTIK] với `.`: `84 passed` (mốc 80) hoặc `89 passed` (mốc 85); số này phải khớp README (c).
- `git -C /home/ncd/learnspaces/robot status --short canhtay_nhom7/ | grep -v dong_hoc_nguoc`: giống trước khi bắt đầu.
- `wc -l dong_hoc_nguoc.py xem_sai_so.py kiem_gazebo_tdbao.py` vẫn 593 / 459 / 131; md5 2 ảnh trong `kiem_chung/` không đổi.

- [ ] **Step 8: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/TRUYEN_NHAN_GAZEBO.md canhtay_nhom7/dong_hoc_nguoc/test_truyen_nhan_gazebo.py \
  canhtay_nhom7/dong_hoc_nguoc/README.md
git commit -m "dong_hoc_nguoc: file giai thich du lieu gui vao Gazebo, doc ve /tcp_pose va ve matplotlib"
```

---

## Verification (tóm tắt end-to-end)

1. **[TESTIK] `.`:** 84 (hoặc 89) passed — test cũ không đổi + 4 test mới: liên kết ≥ 35 trỏ đúng dòng, ≥ 21 đoạn trích giống hệt nguồn, doctest ≥ 75 ví dụ ra đúng số (bản tin thật, `cong_lenh`, `tcp_gazebo`, `GhiTcp`, `GhiMau`, cửa sổ Agg), LaTeX chẵn + 2 ảnh có thật.
2. **`python3 -m doctest -o NORMALIZE_WHITESPACE TRUYEN_NHAN_GAZEBO.md`** in `moi vi du dung`, kể cả chạy từ thư mục khác.
3. **User tự đọc** trên GitHub hoặc VS Code (Ctrl+Shift+V) và thử các lệnh mục 7 khi Gazebo đang chạy.
