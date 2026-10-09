# File giải thích động học ngược + cách tay viết "TDBAO", gắn từng bước với code (canhtay_nhom7) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
> **Repo này:** user chỉ cho **1 subagent / plan** (memory `mot-subagent-cho-moi-plan`), chạy tuần tự Task 1→2. Subagent trả báo cáo bằng text (harness chặn subagent ghi file báo cáo). Sau đó controller tự chạy lại test và xem 4 hình độc lập.
> Bản trong repo: `docs/superpowers/plans/2026-10-07-giai-thich-dong-hoc-nguoc.md` (khi commit phải `git add -f`). Thực thi SAU plan `2026-10-06-net-cong-phuong-trinh.md` (đã xong, 80 test, chưa commit).

**Goal:** Tạo `canhtay_nhom7/dong_hoc_nguoc/GIAI_THICH_DONG_HOC_NGUOC.md`: giải thích chi tiết, chính xác (1) kiến thức động học ngược (bảng DH, FK, Jacobi, IK bằng bình phương tối thiểu, bậc tự do thừa) và (2) cách chương trình lấy toạ độ chữ "TDBAO" từ font Arial, biến thành phương trình đường cong, rồi tính góc khớp + vận tốc khớp để tay đi đúng đường cong và gửi sang Gazebo. Mọi bước trỏ thẳng vào dòng code, mọi con số là số code tính ra.

**Architecture:**
- `GIAI_THICH_DONG_HOC_NGUOC.md`: 6 phần (bức tranh tổng; Phần 1 IK; Phần 2 toạ độ chữ; Phần 3 từ toạ độ ra góc khớp theo đường cong; Phần 4 gửi đi + Gazebo; Phần 5 bảng tóm tắt 1 nút). Công thức viết **LaTeX `$$`** (user chọn 07/10/2026). Một ví dụ xuyên suốt: **nút 340** trên mảnh #102 (chữ O).
- Ba cơ chế giữ file đúng với code, kiểm bằng `test_giai_thich.py`:
  - liên kết `[`ten()`](dong_hoc_nguoc.py#L133)` phải trỏ tới dòng có `ten`;
  - khối trích ` ```python dong_hoc_nguoc.py#L133-L147 ` phải giống hệt các dòng đó;
  - khối ` ```pycon ` (`>>>`) là doctest thật: `python3 -m doctest` chạy cả file ra đúng số ghi trong file.
- `ve_hinh_giai_thich.py`: vẽ 4 hình (user chọn "có, 4–5 hình") từ đúng dữ liệu `lap_quy_dao()`, lưu `hinh_giai_thich/h1..h4*.png`.

**Tech Stack:** Markdown + LaTeX (GitHub / VS Code preview), Python 3.12, numpy, matplotlib 3.10 (Agg), doctest, pytest, ROS 2 Jazzy (chỉ để `tao_lenh` import `trajectory_msgs`). Không thêm thư viện.

**Spec:** yêu cầu của user ngày 07/10/2026 (nguyên văn ở Context) + 2 câu trả lời đã chốt. Không có file spec riêng.

---

## Context

User yêu cầu (07/10/2026), nguyên văn:
> "tạo 1 file .md giải thích chi tiết, cụ thể là về kiến thức động học ngược (tính toán như nào) rồi liên hệ trực tiếp với code trong chương trình, phải thật cụ thể và chính xác. Ngoài ra viết chi tiết về cách mà bây đang làm, bây đang lấy tọa độ điểm để viết được chữ "TDBAO" như nào, từ đâu? rồi từ tọa độ điểm đó sử dụng tính toán như nào để ra được góc khớp di chuyển hình cong như vậy (nhớ hãy liên hệ trực tiếp với code trong chương trình."

Hiện trạng: `README.md` của `dong_hoc_nguoc/` (319 dòng) mô tả **cách chạy và kết quả**, chỉ lướt qua toán (mục 3: 1 đoạn về IK; mục 9: cách 1). Chưa có chỗ nào dẫn từng công thức tới từng dòng code, chưa có ví dụ số đi hết chuỗi font → góc khớp → bản tin.

Code mà file giải thích (trạng thái sau plan đường cong, 06/10/2026, 593 dòng): `canhtay_nhom7/dong_hoc_nguoc/dong_hoc_nguoc.py`, cộng `ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py`, `ros2/canhtay_nhom7/launch/gazebo.launch.py`, `ros2/canhtay_nhom7/config/controllers.yaml`. Các số trong plan này đo 07/10/2026 trên đúng code đó (chạy trong bộ nhớ, không ghi file).

## Đã chốt với user (07/10/2026)

- Công thức: **LaTeX `$$`** (hiển thị trên GitHub và preview Markdown của VS Code).
- Hình minh hoạ: **có, 4 hình**, vẽ bằng script từ đúng dữ liệu chương trình.
- Sau khi viết plan: chép vào repo `docs/superpowers/plans/` rồi **dừng**, chưa thực thi.

## Global Constraints

- **Chỉ tạo/sửa trong `canhtay_nhom7/dong_hoc_nguoc/`:** tạo `GIAI_THICH_DONG_HOC_NGUOC.md`, `ve_hinh_giai_thich.py`, `test_giai_thich.py`, `hinh_giai_thich/` (4 PNG); sửa `README.md` (mục 1 + số test). **KHÔNG sửa `dong_hoc_nguoc.py`, `xem_sai_so.py`, `kiem_gazebo_tdbao.py` hay gói ROS** — file .md trỏ tới số dòng của chúng.
- md5 mốc (sau plan đường cong + 1 sửa chữ của controller 06/10/2026): kiểm ở Task 1 Step 0; khác thì DỪNG, báo controller (số dòng trong plan có thể lệch).
- Chữ trong file .md, README và trên hình: tiếng Việt **có dấu**. Comment / docstring trong `.py`: **không dấu**, như các file sẵn có.
- Màu hình: XANH `#1f6fd1` = đường mong muốn / nút (giống `xem_sai_so.py`); CAM `#eb6834` = góc nhọn, dây cung, hướng bút; 4 khớp `#2a78d6 #eb6834 #1baf7a #eda100` theo thứ tự cố định (đã chạy `validate_palette.js`: PASS, WARN contrast → mỗi hình có nhãn chữ trực tiếp, không chỉ dựa vào màu).
- Ví dụ xuyên suốt: **nút 340** (`NUT_VD = 340`), đoạn #340 = nút 339 → 340, trên mảnh #102.
- Số test: mốc **80** → sau Task 1 vẫn 80 passed + 5 test mới fail/error → sau Task 2 **85 passed**.
- Lệnh test dùng chung **[TESTIK]** (bỏ 3 biến RMW, `ROS_DOMAIN_ID=97`, `MPLBACKEND=Agg`); không chạy Gazebo trong plan này.
- Chỉ commit khi user đồng ý.

## Review Focus

1. **Số dòng trong liên kết / đoạn trích lệch khi code đổi** → file nói sai mà không ai biết. Ghim: `test_lien_ket_tro_dung_dong_code`, `test_trich_code_giong_het_nguon` (Task 1, chạy xanh ở Task 2).
2. **Con số trong file không phải số code tính ra** (gõ tay, làm tròn sai, lấy từ lần chạy cũ). Ghim: mọi số của ví dụ nằm trong khối `pycon`, `test_vi_du_trong_file_chay_ra_dung_so` chạy doctest cả file; số không thể doctest (bảng 8 lần thử hạ bút, 8/35 lần gọi FK, kết quả Gazebo) ghi rõ nguồn + ngày đo.
3. **LaTeX vỡ khi hiển thị** (`$$` lẻ, `|` trong công thức nằm trong bảng). Ghim: test đếm `$$` chẵn và không có `$` nào trong dòng bảng (`test_latex_khong_vo`), dùng `\lVert \rVert` thay `\|`.
4. **Hình có chữ đè nhau / hình không khớp số trong bài.** Ghim: Task 1 Step 6 xem từng hình bằng Read theo checklist; số trên hình (nút 340, 404 nút, 30 góc, s, lệch dây cung 0.137 mm) do script tính, không gõ tay.
5. **Doctest chậm / phụ thuộc ROS:** `lap_quy_dao()` mất 3–20 s (máy bận thì lâu hơn), `tao_lenh` cần `trajectory_msgs` → lệnh chạy doctest trong file và [TESTIK] đều `source /opt/ros/jazzy/setup.bash`.

---

## File Structure

```
canhtay_nhom7/dong_hoc_nguoc/
  GIAI_THICH_DONG_HOC_NGUOC.md   TAO  file giai thich (Task 2)
  ve_hinh_giai_thich.py          TAO  ve 4 hinh tu lap_quy_dao() (Task 1)
  hinh_giai_thich/               TAO  h1_tu_the_tay.png h2_duong_but_nut.png h3_manh_102.png h4_van_toc_khop.png
  test_giai_thich.py             TAO  5 test: lien ket, trich code, doctest, LaTeX + hinh, ve lai hinh
  README.md                      SUA  muc 1: them 3 hang file + link; "80 test" -> "85 test"
```

**[TESTIK]** (`<DICH>` = 1 file test hoặc `.`):
```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u AMENT_PREFIX_PATH -u PYTHONPATH \
  -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg \
  bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest <DICH> -q -p no:cacheprovider 2>&1 | tail -15"
```

---

### Task 1: `test_giai_thich.py` + `ve_hinh_giai_thich.py` + 4 hình

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/test_giai_thich.py`
- Create: `canhtay_nhom7/dong_hoc_nguoc/ve_hinh_giai_thich.py`
- Create: `canhtay_nhom7/dong_hoc_nguoc/hinh_giai_thich/` (4 PNG, do script sinh)

**Interfaces:**
- Consumes (đã có, không sửa): `dh.lap_quy_dao() -> QuyDao` (`P, t, Q, Qd, manh, doan_manh, doan_s`, `nhan()`, `mau_day()`), `dh.khung_dh`, `dh.manh_chu`, `dh.net_chu`, `dh.dinh_goc_nhon`, hằng `Z_VIET, Z_NHAC, PHA_VIET`.
- Produces: `ve_hinh_giai_thich.TEN` (list 4 tên file), `ve_tat_ca(qd, thu_muc=THU_MUC) -> list[str]` (đường dẫn theo thứ tự `TEN`), `main(argv=None)`; `test_giai_thich.HINH` (= `TEN`).

- [ ] **Step 0: Kiểm mốc**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && md5sum dong_hoc_nguoc.py xem_sai_so.py kiem_gazebo_tdbao.py \
  ../ros2/canhtay_nhom7/canhtay_nhom7/cong_lenh.py ../ros2/canhtay_nhom7/launch/gazebo.launch.py ../ros2/canhtay_nhom7/config/controllers.yaml
```
Ghi lại 6 md5 vào báo cáo (plan không chép md5 vì `xem_sai_so.py` có 1 sửa chữ sau plan đường cong). Kiểm số dòng thay cho md5: `wc -l dong_hoc_nguoc.py` = **593**, `grep -n "^def dong_hoc_nguoc\|^def lap_quy_dao\|^def tao_lenh" dong_hoc_nguoc.py` = **133, 395, 481**. Khác thì DỪNG, báo controller. Rồi [TESTIK] với `.`: `80 passed`.

- [ ] **Step 1: Viết test** — tạo `test_giai_thich.py`:

```python
"""GIAI_THICH_DONG_HOC_NGUOC.md phai DUNG voi code (07/10/2026):
  (1) moi lien ket [`ten`](tep#Ln) tro toi dong co `ten`;
  (2) moi khoi trich ```python tep#La-Lb``` (hoac yaml) giong HET dong a..b cua tep;
  (3) moi vi du >>> chay ra dung ket qua ghi trong file (doctest ca file: cac khoi pycon noi tiep nhu 1 phien);
  (4) LaTeX khong vo; 4 hinh duoc nhung co that va ve_hinh_giai_thich.py ve lai duoc.
Doi code ma quen sua file .md -> test do."""
import doctest
import os
import re

import dong_hoc_nguoc as dh

THU_MUC = os.path.dirname(os.path.abspath(__file__))
MD = os.path.join(THU_MUC, 'GIAI_THICH_DONG_HOC_NGUOC.md')
HINH = ['h1_tu_the_tay.png', 'h2_duong_but_nut.png', 'h3_manh_102.png', 'h4_van_toc_khop.png']
LIEN_KET = re.compile(r'\[`([A-Za-z_][\w.]*)(?:\(\))?`\]\(([\w./-]+\.(?:py|yaml|xacro))#L(\d+)\)')
TRICH = re.compile(r'^```(?:python|yaml) ([\w./-]+)#L(\d+)-L(\d+)\n(.*?)^```$', re.M | re.S)
ANH = re.compile(r'!\[[^\]]*\]\(([\w./-]+\.png)\)')


def _doc():
    with open(MD, encoding='utf-8') as f:
        return f.read()


def _dong(tep):
    with open(os.path.join(THU_MUC, tep), encoding='utf-8') as f:
        return f.read().splitlines()


def test_lien_ket_tro_dung_dong_code():
    lk = LIEN_KET.findall(_doc())
    assert len(lk) >= 74
    for ten, tep, so in lk:
        dong = _dong(tep)
        assert ten.split('.')[-1] in dong[int(so) - 1], '[%s](%s#L%s) -> %r' % (ten, tep, so, dong[int(so) - 1])


def test_trich_code_giong_het_nguon():
    kh = TRICH.findall(_doc())
    assert len(kh) >= 19
    for tep, a, b, than in kh:
        assert than.rstrip('\n').split('\n') == _dong(tep)[int(a) - 1:int(b)], '%s#L%s-L%s' % (tep, a, b)


def test_vi_du_trong_file_chay_ra_dung_so():
    kq = doctest.testfile(MD, module_relative=False, optionflags=doctest.NORMALIZE_WHITESPACE, encoding='utf-8')
    assert kq.failed == 0 and kq.attempted >= 115


def test_latex_khong_vo_va_hinh_co_that():
    doc = _doc()
    assert doc.count('$$') % 2 == 0
    assert not [d for d in doc.splitlines() if d.startswith('|') and '$' in d]   # $ trong bang de vo
    anh = ANH.findall(doc)
    assert [os.path.basename(a) for a in anh] == HINH
    for a in anh:
        assert os.path.getsize(os.path.join(THU_MUC, a)) > 20000


def test_ve_hinh_ve_lai_du_4_hinh(tmp_path):
    import ve_hinh_giai_thich as vh
    ra = vh.ve_tat_ca(dh.lap_quy_dao(), str(tmp_path))
    assert [os.path.basename(f) for f in ra] == HINH == vh.TEN
    assert all(os.path.getsize(f) > 20000 for f in ra)
```

- [ ] **Step 2: Chạy, xác nhận fail**

Run: [TESTIK] với `test_giai_thich.py`. Expected: `5 failed` (4 test `FileNotFoundError: ... GIAI_THICH_DONG_HOC_NGUOC.md`; `test_ve_hinh_ve_lai_du_4_hinh`: `ModuleNotFoundError: No module named 've_hinh_giai_thich'`).

- [ ] **Step 3: Viết `ve_hinh_giai_thich.py`**

```python
"""
ve_hinh_giai_thich.py - ve 4 hinh cho GIAI_THICH_DONG_HOC_NGUOC.md tu DUNG du lieu cua dong_hoc_nguoc.py
(khong so nao go tay; doi code roi chay lai thi hinh doi theo):
  h1_tu_the_tay.png      tu the tay tai nut 340 theo bang DH (goc khung o0..o6): nhin ngang + nhin tu tren
  h2_duong_but_nut.png   duong but TDBAO lay tu phuong trinh + nut dua vao IK + goc nhon
  h3_manh_102.png        manh chua doan vi du (nut 339 -> 340, chu O): P0 P1 P2, nut, tiep tuyen, day cung
  h4_van_toc_khop.png    van toc khop 1..4 luc viet vong 9: spline bac 3 (gui kem velocities) vs noi thang
Chay:
    python3 ve_hinh_giai_thich.py              # ghi vao hinh_giai_thich/ (tinh quy dao mat ~3-20 s)
"""
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                          # noqa: E402
import numpy as np                                       # noqa: E402
from matplotlib.lines import Line2D                      # noqa: E402

import dong_hoc_nguoc as dh                              # noqa: E402

XANH = '#1f6fd1'                                         # duong mong muon + nut (giong xem_sai_so.py)
CAM = '#eb6834'                                          # goc nhon / day cung / huong but
XAM = '0.55'
MAU_KHOP = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100']  # khop 1..4, thu tu co dinh (kiem CVD 07/10/2026)
NUT_VD = 340                                             # vi du xuyen suot file .md: doan #340 = nut 339 -> 340
TEN = ['h1_tu_the_tay.png', 'h2_duong_but_nut.png', 'h3_manh_102.png', 'h4_van_toc_khop.png']
THU_MUC = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'hinh_giai_thich')


def ve_h1(qd, ra):
    """Hinh 1: tu the tay tai nut NUT_VD - goc 7 khung DH (o0..o6 = khung_dh) noi lai; truc z4 = huong but."""
    q = qd.Q[NUT_VD]
    K = dh.khung_dh([*q, 0.0, 0.0])
    O = np.array([T[:3, 3] for T in K])
    z4 = K[4][:3, 2]
    u = O[6, :2] / np.linalg.norm(O[6, :2])                  # huong ngang tu truc khop 1 toi dau but
    r = O[:, :2] @ u                                          # nhin ngang: toa do doc huong u
    ten = ['o₀ = base (trục khớp 1)', 'o₁ (trục khớp 2)', 'o₂ (trục khớp 3)', 'o₃ (trục khớp 4)',
           'o₄ (trục khớp 5)', 'o₅ (trục khớp 6)', 'o₆ = đầu bút']
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 5.8), gridspec_kw={'width_ratios': [1.25, 1]})
    a1.axhspan(-20, 0, color='0.93', zorder=0)
    a1.axhline(0, color='0.6', lw=1, zorder=1)
    a1.text(5, -12, 'mặt bàn z = 0', color='0.4', fontsize=9)
    a1.plot(r, O[:, 2], '-', color='0.25', lw=2.5, zorder=2)
    a1.plot(r[:-1], O[:-1, 2], 'o', mfc='white', mec='0.25', ms=8, mew=1.5, zorder=3)
    a1.plot(r[-1], O[-1, 2], 'o', color=XANH, ms=9, zorder=4)
    for i in range(7):
        a1.annotate(ten[i], (r[i], O[i, 2]), xytext=(9, 5), textcoords='offset points', fontsize=8.5)
    a1.annotate('', (r[4] + 50 * (z4[:2] @ u), O[4, 2] + 50 * z4[2]), (r[4], O[4, 2]),
                arrowprops=dict(arrowstyle='->', color=CAM, lw=1.8))
    a1.text(r[4] - 6, O[4, 2] - 40, 'z₄ = hướng bút\nnghiêng %.1f° so với\nphương thẳng đứng'
            % np.degrees(np.arccos(-z4[2])), color=CAM, fontsize=9, ha='right')
    a1.set_aspect('equal')
    a1.set_xlim(-20, 300)
    a1.set_ylim(-20, 175)
    a1.set_xlabel('khoảng cách ngang từ trục khớp 1 (mm)')
    a1.set_ylabel('z (mm)')
    a1.grid(True, alpha=0.3)
    a1.set_title('Nhìn ngang', fontsize=10)
    for v in dh.net_chu():
        a2.plot(v[:, 0], v[:, 1], color='0.8', lw=1)
    a2.plot(O[:, 0], O[:, 1], '-', color='0.25', lw=2.5)
    a2.plot(O[:-1, 0], O[:-1, 1], 'o', mfc='white', mec='0.25', ms=7, mew=1.5)
    a2.plot(O[-1, 0], O[-1, 1], 'o', color=XANH, ms=9)
    a2.set_aspect('equal')
    a2.set_xlim(-20, 300)
    a2.set_ylim(-60, 60)
    a2.set_xlabel('x (mm)')
    a2.set_ylabel('y (mm)')
    a2.grid(True, alpha=0.3)
    a2.set_title('Nhìn từ trên xuống (xám: viền chữ)', fontsize=10)
    fig.suptitle('Hình 1 – Tư thế tay tại nút %d: q = [%.2f, %.2f, %.2f, %.2f]° (khớp 5 = khớp 6 = 0), '
                 'đầu bút (%.2f, %.2f, %.2f) mm' % (NUT_VD, *np.degrees(q), *O[6]))
    fig.tight_layout()
    fig.savefig(ra, dpi=150)
    plt.close(fig)


def ve_h2(qd, ra):
    """Hinh 2: nhin tu tren - net viet (z = 0) ve tu phuong trinh, doan di tren cao, nut, goc nhon."""
    X = qd.mau_day(0.25)[0]
    viet = np.abs(X[:, 2] - dh.Z_VIET) < 1e-9
    cao = np.abs(X[:, 2] - dh.Z_NHAC) < 1e-9
    goc = dh.dinh_goc_nhon(dh.manh_chu())
    k = int(qd.doan_manh[NUT_VD - 1])
    fig, ax = plt.subplots(figsize=(11, 4.8))
    ax.plot(np.where(cao, X[:, 0], np.nan), np.where(cao, X[:, 1], np.nan), color=XAM, lw=1, ls='--',
            label='đi trên cao (z = %g mm)' % dh.Z_NHAC)
    ax.plot(np.where(viet, X[:, 0], np.nan), np.where(viet, X[:, 1], np.nan), color=XANH, lw=1.6,
            label='nét viết (z = 0), vẽ từ phương trình')
    ax.plot(qd.P[:, 0], qd.P[:, 1], 'o', color=XANH, ms=3, label='%d nút đưa vào IK' % len(qd.P))
    ax.plot(goc[:, 0], goc[:, 1], 'o', mfc='none', mec=CAM, ms=9, mew=1.5,
            label='%d góc nhọn (tay dừng, v = 0)' % len(goc))
    c = qd.manh[k].diem(0.5)[0]
    ax.annotate('mảnh #%d (hình 3)' % (k + 1), c[:2], xytext=(c[0] - 6, c[1] + 18), fontsize=9,
                arrowprops=dict(arrowstyle='->', color='0.25'))
    ax.set_aspect('equal')
    ax.set_xlim(132, 288)
    ax.set_ylim(-24, 30)
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('y (mm)')
    ax.grid(True, alpha=0.3)
    ax.set_title('Hình 2 – Đường bút "TDBAO" nhìn từ trên xuống: %d mảnh, %d nút' % (len(qd.manh), len(qd.P)))
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.17), ncol=4, frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(ra, dpi=150)
    plt.close(fig)


def ve_h3(qd, ra):
    """Hinh 3: manh chua doan vi du - diem dieu khien, C(s), cac nut tren manh (kem s), tiep tuyen tai nut
    NUT_VD, day cung nut NUT_VD - 1 -> NUT_VD (neu noi thang nhu cach cu)."""
    k = int(qd.doan_manh[NUT_VD - 1])
    m = qd.manh[k]
    doan = np.flatnonzero(qd.doan_manh == k)
    nut = np.concatenate([[doan[0]], doan + 1])               # nut dau manh + nut cuoi tung doan
    s_nut = np.concatenate([[qd.doan_s[doan[0], 0]], qd.doan_s[doan, 1]])
    C = m.diem(np.linspace(0.0, 1.0, 400))
    a, b = qd.P[NUT_VD - 1], qd.P[NUT_VD]
    lech_day = np.linalg.norm(m.diem(np.linspace(0.0, 1.0, 200001)) - (a + b) / 2, axis=1).min()
    h = m.tiep(qd.doan_s[NUT_VD - 1, 1])[0]
    h = h / np.linalg.norm(h)
    fig, ax = plt.subplots(figsize=(7.6, 7.2))
    ax.plot(m.C[:, 0], m.C[:, 1], '--', color=XAM, lw=1)
    ax.plot(m.C[:, 0], m.C[:, 1], 's', color=XAM, ms=7, label='điểm điều khiển P₀, P₁, P₂ (lấy từ font)')
    for i, c in enumerate(m.C):
        ax.annotate('P%s' % '₀₁₂'[i], c[:2], xytext=(-10, -4), textcoords='offset points', ha='right',
                    color='0.3', fontsize=11)
    ax.plot(C[:, 0], C[:, 1], color=XANH, lw=2.2, label='C(s) = (1 − s)²P₀ + 2s(1 − s)P₁ + s²P₂')
    ax.plot([a[0], b[0]], [a[1], b[1]], color=CAM, lw=1.4,
            label='dây cung nút %d → %d: giữa dây cách C(s) %.3f mm' % (NUT_VD - 1, NUT_VD, lech_day))
    ax.plot(qd.P[nut, 0], qd.P[nut, 1], 'o', color=XANH, ms=7, zorder=4, label='nút (nằm đúng trên C(s))')
    for i, s in zip(nut, s_nut):
        ax.annotate('nút %d  (s = %.3f)' % (i, s), qd.P[i, :2], xytext=(12, -2), textcoords='offset points',
                    va='center', fontsize=9)
    ax.annotate('', b[:2] + 2.0 * h[:2], b[:2], arrowprops=dict(arrowstyle='->', color='0.15', lw=1.6))
    ax.annotate('h (tiếp tuyến)', b[:2] + 2.0 * h[:2], xytext=(-10, 4), textcoords='offset points', ha='right',
                fontsize=9)
    ax.set_aspect('equal')
    ax.margins(0.12)
    ax.set_xlabel('x (mm)')
    ax.set_ylabel('y (mm)')
    ax.grid(True, alpha=0.3)
    ax.set_title('Hình 3 – Mảnh #%d (vòng %d, viền ngoài chữ O): cong bậc 2, dài %.2f mm' % (k + 1, m.vong, m.dai))
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.1), frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(ra, dpi=150)
    plt.close(fig)


def _toc_do_hermite(q0, v0, q1, v1, T, tau):
    """dq/dt cua spline hermite_khop: dao ham 4 ham co so theo tau roi chia T -> (m x so khop)."""
    tau = np.atleast_1d(np.asarray(tau, float))[:, None]
    return ((6 * tau ** 2 - 6 * tau) * q0 / T + (3 * tau ** 2 - 4 * tau + 1) * v0
            + (-6 * tau ** 2 + 6 * tau) * q1 / T + (3 * tau ** 2 - 2 * tau) * v1)


def ve_h4(qd, ra):
    """Hinh 4: van toc khop 1..4 (do/s) theo t luc viet vong chua NUT_VD: spline bac 3 controller chay khi co
    velocities (lien, di qua dung van toc gui kem) vs noi thang khi chi co positions (nhay bac o moi nut)."""
    vong, pha = qd.nhan()
    v = vong[NUT_VD]
    nut = [i for i in range(1, len(qd.P)) if vong[i] == v and pha[i] == dh.PHA_VIET]
    doan = range(nut[0] - 1, nut[-1])                        # doan j: nut j -> nut j + 1
    tau = np.linspace(0.0, 1.0, 60)
    fig, axs = plt.subplots(4, 1, figsize=(11, 9), sharex=True)
    for i, ax in enumerate(axs):
        for j in doan:
            T = qd.t[j + 1] - qd.t[j]
            w = np.degrees(_toc_do_hermite(qd.Q[j], qd.Qd[j], qd.Q[j + 1], qd.Qd[j + 1], T, tau)[:, i])
            ax.plot(qd.t[j] + tau * T, w, color=MAU_KHOP[i], lw=1.8)
            ax.plot(qd.t[j:j + 2], [np.degrees((qd.Q[j + 1, i] - qd.Q[j, i]) / T)] * 2, color=XAM, lw=1)
        ax.plot(qd.t[nut[0] - 1:nut[-1] + 1], np.degrees(qd.Qd[nut[0] - 1:nut[-1] + 1, i]), 'o',
                color=MAU_KHOP[i], ms=4)
        ax.axvline(qd.t[NUT_VD], color='0.3', lw=0.8, ls=':')
        ax.set_ylabel('khớp %d (độ/s)' % (i + 1))
        ax.grid(True, alpha=0.3)
    axs[0].annotate('nút %d' % NUT_VD, (qd.t[NUT_VD], 1.0), xycoords=('data', 'axes fraction'),
                    xytext=(4, -12), textcoords='offset points', fontsize=9)
    axs[-1].set_xlabel('t (s)')
    fig.legend(handles=[Line2D([], [], color='0.2', lw=1.8, label='spline bậc 3 (positions + velocities): liền'),
                        Line2D([], [], color=XAM, lw=1, label='nối thẳng (chỉ positions): nhảy bậc ở mỗi nút'),
                        Line2D([], [], color='0.2', marker='o', ls='', ms=4, label='vận tốc gửi kèm tại nút')],
               loc='upper center', ncol=3, frameon=False, fontsize=9, bbox_to_anchor=(0.5, 0.96))
    fig.suptitle('Hình 4 – Vận tốc khớp lúc viết vòng %d (viền ngoài chữ O), nút %d → %d'
                 % (v, nut[0] - 1, nut[-1]))
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(ra, dpi=150)
    plt.close(fig)


def ve_tat_ca(qd, thu_muc=THU_MUC):
    """Ve 4 hinh vao thu_muc -> list duong dan (dung thu tu TEN)."""
    os.makedirs(thu_muc, exist_ok=True)
    ra = [os.path.join(thu_muc, t) for t in TEN]
    for ham, f in zip((ve_h1, ve_h2, ve_h3, ve_h4), ra):
        ham(qd, f)
    return ra


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    for f in ve_tat_ca(dh.lap_quy_dao(), argv[0] if argv else THU_MUC):
        print(f)
    return 0


if __name__ == '__main__':
    sys.exit(main())
```

- [ ] **Step 4: Sinh 4 hình**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH python3 ve_hinh_giai_thich.py 2>&1 | grep -v Axes3D; ls -la hinh_giai_thich/
```
Expected: in 4 đường dẫn `.../hinh_giai_thich/h1_tu_the_tay.png` … `h4_van_toc_khop.png`; 4 file, mỗi file khoảng 100–170 KB (đo trong bộ nhớ 07/10/2026: 141 383 / 138 522 / 100 358 / 167 278 byte ở thứ tự cũ h3/h1/h2/h4 — chỉ để ước lượng).

- [ ] **Step 5: Chạy test**

Run: [TESTIK] với `test_giai_thich.py`. Expected: `4 failed, 1 passed` — `test_ve_hinh_ve_lai_du_4_hinh` pass; 4 test còn lại vẫn `FileNotFoundError` (file .md ở Task 2).

- [ ] **Step 6: Xem từng hình (Read), sửa vị trí chữ nếu đè**

Checklist — mỗi mục phải đúng, sai thì chỉ chỉnh `xytext` / `xlim` / `ylim` / `figsize` / `bbox_to_anchor` (không đổi dữ liệu, không đổi tên file, không đổi màu), chạy lại Step 4, xem lại:
- `h1_tu_the_tay.png`: trái — đường gấp khúc o₀ → o₆ từ gốc lên rồi xuống chạm vạch z = 0 ở khoảng cách ngang ≈ 254 mm; 7 nhãn o₀..o₆ không đè nhau và không đè đường; mũi tên cam từ o₄ chĩa xuống phía đầu bút, chữ "nghiêng 39.7°" không đè mũi tên. Phải — tay nhìn từ trên, đầu bút (chấm xanh) nằm trên viền chữ O. Tiêu đề đọc được đủ, không bị cắt.
- `h2_duong_but_nut.png`: chữ TDBAO đọc xuôi; nét xanh liền, đi trên cao nét đứt xám; chấm nút dày ở sát góc, thưa ở đoạn thẳng; 30 vòng cam ở góc nhọn; nhãn "mảnh #102 (hình 3)" chỉ vào cạnh trái chữ O, không đè chữ; chú giải 4 mục dưới hình, không đè nhãn trục x.
- `h3_manh_102.png`: đường cong xanh đi qua P₀ và P₂, không qua P₁; 6 nút 336..341 với nhãn `s = 0.000 … 1.000` không đè nhau, không đè nhãn P; mũi tên "h (tiếp tuyến)" ở nút 340; dây cung cam giữa nút 339 và 340; chú giải ghi `0.137 mm`.
- `h4_van_toc_khop.png`: 4 hàng khớp 1..4; đường màu liền (spline) đi qua các chấm; bậc thang xám nhảy ở mỗi nút; vạch chấm ở nút 340; ở đầu và cuối vòng (t ≈ 64.5 s và ≈ 70.8 s) chấm về 0; chú giải 3 mục trên cùng không đè tiêu đề.

Ghi vào báo cáo: mỗi hình thấy gì, đã chỉnh gì.

- [ ] **Step 7: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/test_giai_thich.py canhtay_nhom7/dong_hoc_nguoc/ve_hinh_giai_thich.py \
  canhtay_nhom7/dong_hoc_nguoc/hinh_giai_thich/
git commit -m "dong_hoc_nguoc: script ve 4 hinh giai thich + test giu file giai thich dung voi code"
```

---

### Task 2: `GIAI_THICH_DONG_HOC_NGUOC.md` + README

**Files:**
- Create: `canhtay_nhom7/dong_hoc_nguoc/GIAI_THICH_DONG_HOC_NGUOC.md`
- Modify: `canhtay_nhom7/dong_hoc_nguoc/README.md` (mục 1: dòng giới thiệu + 3 hàng bảng file; dòng `Chạy test (cả thư mục, 80 test; ...)`)

**Interfaces:**
- Consumes: 4 hình `hinh_giai_thich/*.png` (Task 1), `test_giai_thich.py` (Task 1).
- Produces: file `.md` mà `doctest`, `test_lien_ket…`, `test_trich…`, `test_latex…` đọc.

- [ ] **Step 1: Tạo `GIAI_THICH_DONG_HOC_NGUOC.md`** với **đúng** nội dung dưới đây (giữa 2 dòng ```` ````markdown ```` và ```` ```` ````, không lấy 2 dòng đó). Lưu ý giữ nguyên: dòng trống trước mỗi ` ``` ` đóng khối `pycon` (doctest cần nó để biết kết quả hết ở đâu); khối trích code không có dòng trống thừa.

````markdown
# Động học ngược canhtay_nhom7 và cách tay viết chữ "TDBAO" — giải thích chi tiết, gắn với code

File này giải thích **từng phép tính** mà [`dong_hoc_nguoc.py`](dong_hoc_nguoc.py) làm để cánh tay canhtay_nhom7 viết chữ "TDBAO" lên mặt bàn, và chỉ ra **dòng code** làm phép tính đó. Thứ tự:

1. **Phần 1 — Động học ngược (IK):** bảng DH, động học thuận, Jacobi, IK giải bằng bình phương tối thiểu, bậc tự do thừa.
2. **Phần 2 — Toạ độ chữ "TDBAO" lấy từ đâu:** từ file font Arial ra 96 mảnh phương trình Bézier, rồi thành đường bút 3D.
3. **Phần 3 — Từ toạ độ ra góc khớp đi theo đường cong:** chọn nút trên phương trình, IK từng nút, vận tốc khớp, spline bậc 3 của controller, kiểm sai số.
4. **Phần 4 — Gửi sang Gazebo:** bản tin `JointTrajectory`, node `cong_lenh`, `joint_trajectory_controller`.
5. **Phần 5 — Bảng tóm tắt:** một nút đi hết cả chuỗi.

Một ví dụ chạy xuyên suốt: **nút 340**, nằm trên mảnh #102 (viền ngoài chữ O).

**Cách đọc và cách kiểm file này.**
- Liên kết như [`dong_hoc_nguoc()`](dong_hoc_nguoc.py#L133) mở đúng dòng code (GitHub và VS Code đều hiểu `#L133`).
- Khối code có tiêu đề kiểu `dong_hoc_nguoc.py#L133-L147` là **trích nguyên văn** các dòng đó.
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
| Bảng DH, ma trận 1 hàng | [`BANG_DH_DO`](dong_hoc_nguoc.py#L56), [`_A_dh()`](dong_hoc_nguoc.py#L98) | 56–63, 98–105 |
| Động học thuận, Jacobi | [`khung_dh()`](dong_hoc_nguoc.py#L108), [`diem_cuoi()`](dong_hoc_nguoc.py#L118), [`jacobi()`](dong_hoc_nguoc.py#L123) | 108–127 |
| Động học ngược 1 điểm | [`dong_hoc_nguoc()`](dong_hoc_nguoc.py#L133) | 133–147 |
| Phương trình Bézier | [`bezier()`](dong_hoc_nguoc.py#L161), [`dao_ham_bezier()`](dong_hoc_nguoc.py#L171), [`bang_do_dai()`](dong_hoc_nguoc.py#L177) | 161–181 |
| Viền chữ từ font | [`manh_chu()`](dong_hoc_nguoc.py#L195) | 195–220 |
| Góc nhọn | [`cho_gay()`](dong_hoc_nguoc.py#L238), [`dinh_goc_nhon()`](dong_hoc_nguoc.py#L245) | 229–247 |
| Đường bút 3D | [`Manh`](dong_hoc_nguoc.py#L250), [`duong_but()`](dong_hoc_nguoc.py#L282) | 250–300 |
| Spline của controller, kiểm lệch | [`hermite_khop()`](dong_hoc_nguoc.py#L325), [`lech_noi_suy()`](dong_hoc_nguoc.py#L333) | 325–339 |
| Vận tốc khớp | [`van_toc_khop()`](dong_hoc_nguoc.py#L342) | 342–346 |
| Chọn nút + IK + vận tốc | [`lap_quy_dao()`](dong_hoc_nguoc.py#L395) | 395–441 |
| Bản tin, gửi | [`tao_lenh()`](dong_hoc_nguoc.py#L481), [`gui()`](dong_hoc_nguoc.py#L500) | 481–524 |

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

### 1.2 Bảng DH và ma trận của một hàng

Quy ước Denavit–Hartenberg chuẩn (Standard DH) gắn khung toạ độ $i$ lên khâu $i$. Đi từ khung $i-1$ sang khung $i$ bằng 4 phép biến đổi cơ bản: quay quanh $z$ một góc $\theta_i$, tịnh tiến dọc $z$ một đoạn $d_i$, tịnh tiến dọc $x$ (mới) một đoạn $a_i$, quay quanh $x$ (mới) một góc $\alpha_i$:

$$
{}^{i-1}T_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i), \qquad \theta_i = q_i + \theta_i^{\text{offset}}.
$$

Nhân 4 ma trận thuần nhất 4×4 ra:

$$
{}^{i-1}T_i =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}.
$$

Khối 3×3 trên trái là ma trận quay (3 cột là 3 trục $x_i, y_i, z_i$ nhìn từ khung $i-1$); cột 4 là vị trí gốc khung $i$ nhìn từ khung $i-1$.

Bảng DH của canhtay_nhom7 là [`BANG_DH_DO`](dong_hoc_nguoc.py#L56). Mỗi hàng là $\theta^{\text{offset}}$ (độ), $d$ (mm), $a$ (mm), $\alpha$ (độ):

```python dong_hoc_nguoc.py#L56-L63
BANG_DH_DO = np.array([
    [0.000000, 92.5970, 10.6250, -90.0],
    [-89.796704, 0.0, 77.7865, 0.0],
    [-0.203296, 0.0, 101.9860, 0.0],
    [90.000000, 15.5630, 27.2950, 90.0],
    [-91.910309, 70.6860, 13.0722, 90.0],
    [100.490408, 5.0468, 86.6229, 0.0],
])
```

Bảng suy từ URDF `ros2/canhtay_nhom7/urdf/canhtay.urdf.xacro`; cách suy và độ khớp (điểm cuối lệch URDF gốc ≤ 0.017 mm trên 3000 tư thế ngẫu nhiên) ở README mục 3.

Ma trận của một hàng là [`_A_dh()`](dong_hoc_nguoc.py#L98). So từng phần tử với công thức trên: `ct, st` là $\cos\theta_i, \sin\theta_i$; `ca, sa` là $\cos\alpha_i, \sin\alpha_i$; dòng 100 cộng offset, `t = _TH0[i] + q`. Chỉ số `i` trong code chạy 0..5, ứng với hàng 1..6 của bảng.

```python dong_hoc_nguoc.py#L98-L105
def _A_dh(i, q):
    """Ma tran 1 hang Standard DH: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    t = _TH0[i] + q
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(_AL[i]), np.sin(_AL[i])
    return np.array([[ct, -st * ca, st * sa, _A[i] * ct],
                     [st, ct * ca, -ct * sa, _A[i] * st],
                     [0.0, sa, ca, _D[i]],
                     [0.0, 0.0, 0.0, 1.0]])
```

Ví dụ hàng 1 với $q_1 = 0$: $\theta_1 = 0$, $\alpha_1 = -90°$. Khối quay đổi chỗ trục $y$ và $z$ (trục $z_1$ của khớp 2 nằm ngang), gốc khung 1 ở $(a_1, 0, d_1) = (10.625, 0, 92.597)$ mm:

```pycon
>>> import numpy as np
>>> import dong_hoc_nguoc as dh
>>> np.set_printoptions(precision=4, suppress=True)
>>> dh.BANG_DH_DO[0]                   # hàng 1: theta_offset (độ), d (mm), a (mm), alpha (độ)
array([  0.   ,  92.597,  10.625, -90.   ])
>>> dh._A_dh(0, 0.0).round(4) + 0.0    # + 0.0 để -0.0 in thành 0.0
array([[ 1.   ,  0.   ,  0.   , 10.625],
       [ 0.   ,  0.   ,  1.   ,  0.   ],
       [ 0.   , -1.   ,  0.   , 92.597],
       [ 0.   ,  0.   ,  0.   ,  1.   ]])

```

### 1.3 Động học thuận (FK)

Nhân nối tiếp 6 ma trận:

$$
{}^0T_k = {}^0T_1\,{}^1T_2 \cdots {}^{k-1}T_k \quad (k = 1..6), \qquad f(q) = \text{3 phần tử đầu của cột 4 của } {}^0T_6 .
$$

Gốc khung 6 đặt đúng chỗ hai ngón kìm chạm nhau (đầu bút), nên không cần thêm ma trận dụng cụ. [`khung_dh()`](dong_hoc_nguoc.py#L108) trả cả 7 ma trận ${}^0T_0 = I, {}^0T_1, \dots, {}^0T_6$ (Jacobi cần các khung giữa); [`diem_cuoi()`](dong_hoc_nguoc.py#L118) gán khớp 5 = khớp 6 = 0 rồi lấy cột 4 của khung cuối:

```python dong_hoc_nguoc.py#L108-L120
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
```

Hai tư thế để hình dung: $q = 0$ (tay dựng đứng, kìm chĩa lên) và tư thế tham chiếu $q_{\text{ref}} = (0°, 45°, 45°, 45°)$ ([`Q_THAM_CHIEU`](dong_hoc_nguoc.py#L71)), đầu bút ở gần mặt bàn:

```pycon
>>> dh.diem_cuoi(np.zeros(4)).round(3)
array([ 33.242,  18.429, 428.23 ])
>>> dh.diem_cuoi(dh.Q_THAM_CHIEU).round(3)
array([262.222,  18.429,  21.397])
>>> len(dh.khung_dh(np.zeros(6)))      # 7 khung: 0 (base_link) .. 6 (đầu bút)
7

```

### 1.4 Jacobi vị trí

Jacobi $J(q) = \partial f / \partial q$ là ma trận 3×4 (mm/rad): cột $i$ cho biết đầu bút đi theo hướng nào, nhanh bao nhiêu khi riêng khớp $i$ quay. Với vận tốc: $\dot p = J(q)\,\dot q$.

Với khớp quay có công thức hình học, không phải đạo hàm từng sin, cos. Khớp $i$ quay quanh trục $z_{i-1}$ (cột 3 của ${}^0T_{i-1}$), trục này đi qua điểm $o_{i-1}$ (cột 4 của ${}^0T_{i-1}$). Quay một góc nhỏ $dq_i$ thì mọi thứ phía sau khớp, kể cả đầu bút $p$, quay tròn quanh trục đó. Theo công thức vận tốc của vật quay $v = \omega \times r$:

$$
dp = \big(z_{i-1} \times (p - o_{i-1})\big)\,dq_i
\quad\Longrightarrow\quad
J_{:,i} = z_{i-1} \times (p - o_{i-1}), \qquad i = 1..4 .
$$

[`jacobi()`](dong_hoc_nguoc.py#L123) viết đúng như vậy; `K[i]` với `i = 0..3` là ${}^0T_0 .. {}^0T_3$, tức trục của khớp 1..4:

```python dong_hoc_nguoc.py#L123-L127
def jacobi(q4):
    """Jacobi vi tri 3x4 (mm/rad): cot i = z_i x (p - o_i), z_i = truc khop i+1 (khung i)."""
    K = khung_dh([*q4, 0.0, 0.0])
    p = K[6][:3, 3]
    return np.column_stack([np.cross(K[i][:3, 2], p - K[i][:3, 3]) for i in range(4)])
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
- 4 phần tử sau: góc khớp cách tư thế tham chiếu bao nhiêu (rad), nhân trọng số nhỏ $\lambda$ = [`LAM`](dong_hoc_nguoc.py#L72) = 0.01.
- Giới hạn ±88° là [`GIOI_HAN`](dong_hoc_nguoc.py#L70) (URDF cho ±90°; chừa 2° để node `cong_lenh` không phải kẹp).

Code ([`dong_hoc_nguoc()`](dong_hoc_nguoc.py#L133)):

```python dong_hoc_nguoc.py#L133-L147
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

Dòng 140 là $r(q)$. Dòng 141 là ma trận đạo hàm của $r$, đưa thẳng cho `least_squares` (không bắt scipy tự đạo hàm số) nên mỗi bước lặp chính xác và rẻ:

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

**Điểm xuất phát.** Tham số `q_dau` là nghiệm của nút trước: trong [`lap_quy_dao()`](dong_hoc_nguoc.py#L395), dòng 416 gọi `dong_hoc_nguoc(p1, Q[-1])`. Hai nút liền nhau cách ≤ 5 mm nên nghiệm cũ đã rất gần: ở nút 340, xuất phát từ nghiệm nút 339 thì `least_squares` chỉ tính hàm 8 lần, xuất phát từ $q_{\text{ref}}$ thì 35 lần (đo 07/10/2026), ra cùng một nghiệm. Quan trọng hơn tốc độ: xuất phát gần thì không nhảy sang nhánh nghiệm khác, nên góc khớp đổi liền giữa các nút (giữa 2 nút đổi tối đa 0.033 rad, README mục 3).

**Không tới được.** Dòng 143–146 tính lại $\lVert f(q) - p \rVert$; lớn hơn [`SAI_SO_MM`](dong_hoc_nguoc.py#L73) = 0.01 mm nghĩa là điểm nằm ngoài tầm tay → `ValueError`. `main` bắt lỗi này, in `KHONG GUI` và không gửi gì (không gửi nửa quỹ đạo).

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
>>> n.round(4), float(np.linalg.norm(J @ n)) < 1e-9
(array([ 0.    ,  0.3862, -0.7499,  0.5371]), True)

```

Đọc kết quả:
- Cột 1 của $J$ là $(-7.8, 253.7, 0)$: quay khớp 1 (đế, trục đứng) chỉ đẩy bút theo phương ngang, vuông góc với cánh tay, mức đẩy bằng khoảng cách ngang từ trục tới bút (≈ 253.8 mm/rad); thành phần $z$ bằng 0 vì quay quanh trục đứng không đổi độ cao.
- $J$ chỉ có 3 giá trị suy biến khác 0 nên có một hướng $n = (0,\ 0.386,\ -0.750,\ 0.537)$ với $J n = 0$: quay đồng thời khớp 2, 3, 4 theo tỉ lệ này thì **đầu bút đứng yên**, chỉ có thân tay gập lại và bút đổi độ nghiêng. Đó là bậc tự do thừa. Trong họ nghiệm này, IK chọn điểm gần $q_{\text{ref}}$ nhất.

Hướng bút là trục $z_4$ (trục khớp 5, cột 3 của ${}^0T_4$). IK không ràng buộc hướng bút, nên ở nút 340 bút nghiêng 39.7° so với phương thẳng đứng (README mục 5 giải thích vì sao không ép bút đứng thẳng):

```pycon
>>> K = dh.khung_dh([*q, 0.0, 0.0])
>>> np.array([T[:3, 3] for T in K]).round(3)     # gốc 7 khung o0..o6 (mm), o6 = đầu bút
array([[  0.   ,   0.   ,   0.   ],
       [ 10.616,  -0.445,  92.597],
       [ 69.133,  -2.896, 143.787],
       [170.575,  -7.145, 134.157],
       [150.251,   9.283, 116.713],
       [195.173,  -5.675,  62.624],
       [253.698,   7.818,   0.   ]])
>>> K[4][:3, 2].round(4)                         # trục z4 = hướng bút
array([ 0.6385, -0.0267, -0.7691])
>>> round(float(np.degrees(np.arccos(-K[4][2, 2]))), 1)     # góc giữa bút và phương thẳng đứng (độ)
39.7

```

![Hình 1 – tư thế tay tại nút 340](hinh_giai_thich/h1_tu_the_tay.png)

*Hình 1.* Gốc 7 khung DH (`khung_dh`) nối lại thành "xương" cánh tay tại nút 340. Trái: nhìn ngang; phải: nhìn từ trên xuống, đầu bút nằm trên viền chữ O.

---

## 2. Toạ độ chữ "TDBAO" lấy từ đâu

### 2.1 Từ file font Arial ra các mảnh Bézier

Chữ không vẽ tay, không gõ toạ độ: chương trình lấy thẳng **viền chữ của font Arial**, file [`FONT_ARIAL`](dong_hoc_nguoc.py#L75) = `/usr/share/fonts/truetype/msttcorefonts/Arial.ttf`. Font TrueType lưu mỗi chữ cái bằng các **đường viền kín**; mỗi đường viền là một chuỗi **đoạn thẳng** và **đường cong Bézier bậc 2**.

matplotlib đọc font (qua thư viện FreeType) và trả viền của cả chuỗi "TDBAO" dưới dạng `TextPath`: danh sách đỉnh kèm mã lệnh vẽ. `iter_bezier()` cắt nó thành từng mảnh `(BezierSegment, mã)`:

| Mã | Tên trong matplotlib | Nghĩa | Số lần trong "TDBAO" | Code làm gì |
|---|---|---|---|---|
| 1 | `MOVETO` | bắt đầu một đường viền mới | 10 | mở vòng mới |
| 2 | `LINETO` | đoạn thẳng, 2 điểm điều khiển | 34 | giữ |
| 3 | `CURVE3` | cong bậc 2, 3 điểm điều khiển | 62 | giữ |
| 79 | `CLOSEPOLY` | đóng vòng về điểm đầu | 10 | bỏ (dài 0) |

`CLOSEPOLY` ở đây dài 0 vì đường viền nào của font cũng đã tự quay về đúng điểm đầu. Code ([`manh_chu()`](dong_hoc_nguoc.py#L195)):

```python dong_hoc_nguoc.py#L204-L220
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

1. **Cỡ chữ (dòng 208).** Với `size=1`, chữ T cao 0.71578125 đơn vị (tỉ lệ chiều cao chữ hoa / cỡ chữ của Arial). Muốn chữ hoa cao [`CAO_CHU_MM`](dong_hoc_nguoc.py#L77) = 30 mm thì cỡ chữ `em` = 30 / 0.71578125 = 41.9122. `TextPath` trả toạ độ theo đúng đơn vị của cỡ chữ, nên toạ độ ra chính là mm.
2. **Vị trí (dòng 218–220).** Lấy điểm dày 0.2 mm trên mọi mảnh để biết khung bao chữ, rồi cộng mọi điểm điều khiển với một vectơ `dich` để tâm khung bao rơi đúng [`TAM_CHU`](dong_hoc_nguoc.py#L78) = (210, 0) mm. Cộng vào điểm điều khiển là đủ: tổng các hệ số trong công thức Bézier (mục 2.3) bằng 1, nên điểm điều khiển dời bao nhiêu thì cả đường cong dời bấy nhiêu.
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

[`bezier()`](dong_hoc_nguoc.py#L161) viết đúng công thức tổng (`math.comb(n, k)` là $\binom{n}{k}$). [`dao_ham_bezier()`](dong_hoc_nguoc.py#L171) gọi lại `bezier` với điểm điều khiển `(len(C) - 1) * np.diff(C, axis=0)`, tức $n(C_{k+1} - C_k)$:

```python dong_hoc_nguoc.py#L161-L174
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

Tích phân này không có dạng gọn, nên [`bang_do_dai()`](dong_hoc_nguoc.py#L177) lập bảng tra: chia $s$ thành 4000 khoảng, cộng dồn chiều dài các dây cung. Mảnh dài nhất của "TDBAO" ≤ 31 mm, mỗi khoảng ≤ 0.008 mm, sai số độ dài dưới $10^{-6}$ mm. Đổi qua lại giữa $\ell$ và $s$ bằng nội suy tuyến tính trên bảng: [`Manh.s_tai()`](dong_hoc_nguoc.py#L273), [`Manh.l_tai()`](dong_hoc_nguoc.py#L277).

```python dong_hoc_nguoc.py#L177-L181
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

$\varphi$ > [`GOC_GAY_DO`](dong_hoc_nguoc.py#L80) = 10° là **góc nhọn**: tay phải dừng hẳn ở đỉnh (vận tốc 0) mới vẽ được góc sắc. Còn lại là chỗ nối trơn: tay chạy liền qua. Code: [`_huong()`](dong_hoc_nguoc.py#L229), [`cho_gay()`](dong_hoc_nguoc.py#L238), [`dinh_goc_nhon()`](dong_hoc_nguoc.py#L245):

```python dong_hoc_nguoc.py#L229-L242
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

Viền chữ mới là 2D. [`duong_but()`](dong_hoc_nguoc.py#L282) thêm $z$ và nối các vòng thành một đường bút liền. Với mỗi vòng $k$:
1. (từ vòng 2) **đi** trên cao $z$ = [`Z_NHAC`](dong_hoc_nguoc.py#L79) = 15 mm, đoạn thẳng từ trên điểm đầu vòng trước tới trên điểm đầu vòng này, tốc độ `V_DI` = 40 mm/s;
2. **hạ bút** thẳng đứng từ $z = 15$ xuống $z$ = `Z_VIET` = 0, tốc độ `V_HA` = 15 mm/s;
3. **viết**: từng mảnh viền, thêm cột $z = 0$ vào điểm điều khiển (`np.column_stack`), tốc độ [`V_VIET`](dong_hoc_nguoc.py#L88) = 15 mm/s;
4. **nhấc bút** thẳng đứng về $z = 15$.

Mỗi phần là một [`Manh`](dong_hoc_nguoc.py#L250): một đường Bézier 3D (đi / hạ / nhấc là Bézier bậc 1), kèm tốc độ `v` và hai cờ `dung_dau`, `dung_cuoi` (tay dừng ở đầu / cuối mảnh). Cờ dừng bật ở: hai đầu mảnh đi, hạ, nhấc; đầu và cuối mỗi vòng; mọi góc nhọn (`gay[i]` là chỗ nối **vào** mảnh i, `gay[(i + 1) % len(v)]` là chỗ nối **ra** khỏi mảnh i):

```python dong_hoc_nguoc.py#L288-L300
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

Kiểm: $\tau = 0$ cho $q_0$, $\tau = 1$ cho $q_1$; $\frac{dq}{dt} = \frac{1}{T}\frac{dq}{d\tau}$ bằng $\dot q_0$ tại $\tau = 0$ và $\dot q_1$ tại $\tau = 1$. [`hermite_khop()`](dong_hoc_nguoc.py#L325) viết đúng công thức này, để chương trình **mô phỏng trước** việc controller sẽ làm:

```python dong_hoc_nguoc.py#L325-L330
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

Lệch không bằng 0, nên code **kiểm từng đoạn** trước khi nhận nút. [`lech_noi_suy()`](dong_hoc_nguoc.py#L333) lấy 19 thời điểm giữa đoạn ($\tau = 1/20, \dots, 19/20$), tính FK của spline, đo khoảng cách tới đường cong rồi lấy lớn nhất. Đường cong ở đây thay bằng 400 điểm dày trên chính phương trình, khoảng $s_0 - 0.02$ tới $s_1 + 0.02$; khoảng cách từ điểm tới các đoạn nhỏ đó do [`chieu_len_doan()`](dong_hoc_nguoc.py#L310) tính:

```python dong_hoc_nguoc.py#L333-L339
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

Nút là điểm trên đường cong mà ta gửi đi (kèm $q$, $\dot q$, $t$). Nút càng dày spline càng bám, nhưng bản tin càng dài và tính càng lâu. [`lap_quy_dao()`](dong_hoc_nguoc.py#L395) đi lần lượt 125 mảnh. Với mỗi mảnh:
1. Chia đều theo độ dài cung, mỗi đoạn ≤ [`BUOC_NUT_MM`](dong_hoc_nguoc.py#L82) = 5 mm: số đoạn $n = \lceil \text{dai} / 5 \rceil$, nút ở $\ell = \text{dai} \cdot k / n$. Danh sách `cho` là **ngăn xếp** các độ dài cung đang chờ đặt nút (gần nhất nằm ở đỉnh, `cho[-1]`).
2. Với nút ứng viên ở $\ell_1$: $s_1$ = `m.s_tai(l1)` (nút cuối mảnh lấy đúng $s_1 = 1$); $p_1 = C(s_1)$; $q_1$ = IK($p_1$, xuất phát từ nghiệm nút trước); $\dot q_1 = 0$ nếu tay dừng ở đó, ngược lại $\dot q_1$ = `van_toc_khop` theo tiếp tuyến (mục 3.4); $T = (\ell_1 - \ell_0) / v$.
3. Mô phỏng spline từ nút trước tới nút này (`lech_noi_suy`). Lệch > [`DUNG_SAI_MM`](dong_hoc_nguoc.py#L83) = 0.005 mm (và đoạn còn dài hơn [`BUOC_NUT_MIN_MM`](dong_hoc_nguoc.py#L84) = 0.05 mm) thì **chia đôi**: đẩy điểm giữa $(\ell_0 + \ell_1)/2$ lên ngăn xếp rồi thử lại. Không thì **nhận** nút, lưu $p_1, t, q_1, \dot q_1$ và chuyển sang nút sau.

```python dong_hoc_nguoc.py#L401-L441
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

Vì đoạn nào cũng đã được kiểm, kết quả có bảo đảm: spline khớp mà controller chạy lệch đường cong không quá 0.005 mm trên **toàn** quỹ đạo, kể cả các đoạn hạ / nhấc bút (đo khoảng cách 3D). Kết quả gói trong [`QuyDao`](dong_hoc_nguoc.py#L349): `P` (nút, mm), `t` (s), `Q` (rad), `Qd` (rad/s), `doan_manh` (đoạn $j$ nằm trên mảnh nào), `doan_s` ($s$ hai đầu đoạn $j$).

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

Vì vậy [`van_toc_khop()`](dong_hoc_nguoc.py#L342) lấy đạo hàm **của chính hàm IK** dọc hướng đi, bằng sai phân trung tâm với bước $\varepsilon$ = 0.001 mm (đạo hàm theo quãng đường, nhân tốc độ $v$ thành đạo hàm theo thời gian):

$$
\dot q \approx v \, \frac{\mathrm{IK}(p + \varepsilon \hat h) - \mathrm{IK}(p - \varepsilon \hat h)}{2 \varepsilon} .
$$

```python dong_hoc_nguoc.py#L342-L346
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

Hai trường hợp riêng trong `lap_quy_dao` (dòng 417–426):
- tay **dừng** ở nút (góc nhọn, đầu / cuối vòng, hai đầu đi / hạ / nhấc, nút cuối quỹ đạo): $\dot q = 0$;
- nút ở **chỗ nối trơn** giữa 2 mảnh: hai tiếp tuyến gần trùng (lệch ≤ 0.48°); code lấy trung bình 2 vectơ đơn vị tiếp tuyến rồi chuẩn hoá lại.

Mỗi lần gọi `van_toc_khop` giải thêm 2 IK (tại $p \pm \varepsilon \hat h$, xuất phát từ $q$ của nút).

### 3.5 Thời gian

Nút 0 (đầu mảnh #1, trên cao điểm đầu chữ T) ở $t$ = [`T_DAU`](dong_hoc_nguoc.py#L92) = 3 s: controller tự đi từ tư thế đang đứng tới đó. Sau đó $t_{j+1} = t_j + (\ell_1 - \ell_0) / v$ (dòng 427 và 434): quãng đường trên đường cong chia tốc độ của mảnh. Ở đoạn có đầu dừng, tốc độ thật tăng dần từ 0, nhưng spline vẫn đi hết đoạn đúng trong $T$ (Hình 4).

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

[`tao_lenh()`](dong_hoc_nguoc.py#L481):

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

[`gui()`](dong_hoc_nguoc.py#L500) tạo một node ROS 2, publisher tới `/arm_controller/joint_trajectory`, chờ có người nghe (tối đa 10 s), gửi **một lần**, chờ DDS xác nhận đã nhận (`wait_for_all_acked`) rồi thoát. Cả quỹ đạo nằm trong một bản tin nên chương trình không cần chạy theo tay; controller tự chạy hết 78.7 s.

```python dong_hoc_nguoc.py#L512-L520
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
[`GIOI_HAN`](dong_hoc_nguoc.py#L70) ±88°,
[`Q_THAM_CHIEU`](dong_hoc_nguoc.py#L71) (0, 45, 45, 45)°,
[`LAM`](dong_hoc_nguoc.py#L72) 0.01,
[`SAI_SO_MM`](dong_hoc_nguoc.py#L73) 0.01 mm,
[`CAO_CHU_MM`](dong_hoc_nguoc.py#L77) 30 mm,
[`TAM_CHU`](dong_hoc_nguoc.py#L78) (210, 0) mm,
[`GOC_GAY_DO`](dong_hoc_nguoc.py#L80) 10°,
[`BUOC_NUT_MM`](dong_hoc_nguoc.py#L82) 5 mm,
[`DUNG_SAI_MM`](dong_hoc_nguoc.py#L83) 0.005 mm,
[`BUOC_NUT_MIN_MM`](dong_hoc_nguoc.py#L84) 0.05 mm,
[`V_VIET`](dong_hoc_nguoc.py#L88) 15 mm/s,
[`T_DAU`](dong_hoc_nguoc.py#L92) 3 s.

**Vẽ lại 4 hình** (sau khi đổi code): `python3 ve_hinh_giai_thich.py` (ghi vào `hinh_giai_thich/`).

**Kiểm file này còn đúng với code:**

```bash
env -u AMENT_PREFIX_PATH -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
    -u FASTRTPS_DEFAULT_PROFILES_FILE ROS_DOMAIN_ID=97 MPLBACKEND=Agg \
    bash -c "source /opt/ros/jazzy/setup.bash && python3 -m pytest test_giai_thich.py -q -p no:cacheprovider"
```
````

- [ ] **Step 2: Chạy test file giải thích**

Run: [TESTIK] với `test_giai_thich.py`. Expected: `5 passed` (khoảng 30–60 s: `lap_quy_dao()` chạy 2 lần).

Nếu `test_vi_du_trong_file_chay_ra_dung_so` hỏng: đọc output doctest (`Expected:` / `Got:`). Chỉ lệch ở chữ số cuối do làm tròn → **chép đúng số `Got`** vào file .md (số là của code, không phải của plan) và ghi vào báo cáo; lệch lớn (vd khác số nút, khác góc) → DỪNG, báo controller (code đã khác trạng thái plan đo).

- [ ] **Step 3: Chạy doctest trực tiếp đúng như file hướng dẫn**

```bash
cd /home/ncd/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc && env -u PYTHONPATH -u RMW_IMPLEMENTATION -u CYCLONEDDS_URI \
  -u FASTRTPS_DEFAULT_PROFILES_FILE bash -c "source /opt/ros/jazzy/setup.bash && \
  python3 -m doctest -o NORMALIZE_WHITESPACE GIAI_THICH_DONG_HOC_NGUOC.md && echo 'moi vi du dung'" 2>&1 | grep -v Axes3D
```
Expected: đúng một dòng `moi vi du dung`.

- [ ] **Step 4: Sửa README.md**

(a) Mục 1, ngay sau dòng `Nếu ai gửi lệnh khác vào topic trong lúc tay đang viết, lệnh đó sẽ đè lên quỹ đạo này.`, thêm 1 dòng trống rồi:
```markdown
**Muốn hiểu từng phép tính** (bảng DH, FK, Jacobi, IK, phương trình Bézier của font, chọn nút, vận tốc khớp, spline của controller) và **dòng code** làm phép tính đó: đọc [`GIAI_THICH_DONG_HOC_NGUOC.md`](GIAI_THICH_DONG_HOC_NGUOC.md).
```
(b) Bảng file mục 1: thêm 3 hàng ngay sau hàng `| \`test_kiem_gazebo_tdbao.py\` | ...`:
```markdown
| `GIAI_THICH_DONG_HOC_NGUOC.md` | giải thích chi tiết động học ngược + cách lấy toạ độ "TDBAO" từ font và tính góc khớp đi theo đường cong, mỗi bước trỏ tới dòng code, ví dụ số chạy được (doctest) |
| `ve_hinh_giai_thich.py` | vẽ 4 hình của file giải thích vào `hinh_giai_thich/` từ đúng dữ liệu `lap_quy_dao()` |
| `test_giai_thich.py` | 5 test pytest giữ file giải thích đúng với code (liên kết dòng, đoạn trích, doctest, LaTeX, hình) |
```
(c) Dòng `Chạy test (cả thư mục, 80 test; \`MPLBACKEND=Agg\` để test cửa sổ không cần màn hình):` → đổi `80 test` thành `85 test`.

- [ ] **Step 5: Chạy lại toàn bộ (bằng chứng cuối)**

- [TESTIK] với `.`: `85 passed`.
- `git -C /home/ncd/learnspaces/robot status --short canhtay_nhom7/ | grep -v dong_hoc_nguoc`: giống trước khi bắt đầu.
- `md5sum dong_hoc_nguoc.py xem_sai_so.py kiem_gazebo_tdbao.py` giống Task 1 Step 0.

- [ ] **Step 6: Commit (chỉ khi user đồng ý)**

```bash
git add -f canhtay_nhom7/dong_hoc_nguoc/GIAI_THICH_DONG_HOC_NGUOC.md canhtay_nhom7/dong_hoc_nguoc/README.md
git commit -m "dong_hoc_nguoc: file giai thich dong hoc nguoc + cach viet TDBAO, gan tung buoc voi code"
```

---

## Verification (tóm tắt end-to-end)

1. **[TESTIK] `.`: 85 passed** — 80 test cũ không đổi + 5 test mới: liên kết ≥ 74 trỏ đúng dòng, ≥ 19 đoạn trích giống hệt nguồn, doctest ≥ 115 ví dụ ra đúng số, LaTeX chẵn `$$` + không `$` trong bảng + 4 hình có thật, script vẽ lại đủ 4 hình.
2. **`python3 -m doctest -o NORMALIZE_WHITESPACE GIAI_THICH_DONG_HOC_NGUOC.md`** in `moi vi du dung` — đúng lệnh file hướng dẫn người đọc.
3. **4 hình** xem bằng Read theo checklist Task 1 Step 6 (controller xem lại độc lập).
4. **User tự đọc** file trên GitHub hoặc VS Code (Ctrl+Shift+V) để thấy công thức LaTeX và hình.
