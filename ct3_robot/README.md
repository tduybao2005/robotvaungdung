# CT3 — 2 cánh tay dựng từ STEP, gói gửi thầy host

Đầu vào: `CT3_Robot/CT3_Robot_1.STEP`, `CT3_Robot/CT3_Robot_2.STEP` (**chỉ đọc**, md5 ghim trong test).
Đầu ra gửi thầy: `ct3_robot/goi_gui_thay.zip`. Thầy chạy `bash cai_dat.sh` một lần, sau đó mỗi buổi chạy `bash host.sh 1` và `bash host.sh 2`.
Plan: `docs/superpowers/plans/2026-10-02-ct3-robot-gui-thay.md`.

## Sinh lại từ đầu (từ gốc repo)

```bash
cd /home/ncd/learnspaces/robot
CT3_MAIN=1 freecad.cmd ct3_robot/script/do_step_ct3.py 2>&1 | grep -E "^KHOP|^TCP|^KHOI|^STL|^DA GHI|xception"
KIEM_CT3=1 freecad.cmd ct3_robot/script/kiem_tra_do_step.py 2>&1 | grep -E "ok$|FAIL|ERROR|^TEST|xception"
python3 ct3_robot/script/tao_goi.py ros2
bash ct3_robot/script/build_test.sh 2>&1 | tail -3
bash ct3_robot/script/chay_chung_minh.sh 1 && bash ct3_robot/script/chay_chung_minh.sh 2
python3 ct3_robot/script/tao_goi.py sinh_vien
python3 ct3_robot/script/tao_goi.py thay
source /opt/ros/jazzy/setup.bash && python3 -m pytest ct3_robot/test -q
```

| File | Việc |
|---|---|
| `script/do_step_ct3.py` | FreeCAD: đọc STEP → `do_dac/<goi>.json` (trục khớp, điểm cuối, quán tính, hộp bao) + STL vào gói |
| `script/kiem_tra_do_step.py` | 8 test FreeCAD (số đo, kiểm chéo đĩa horn / lỗ ổ bi, md5) |
| `script/tao_goi.py` | URDF/ros2_control/controllers/khop.json + chép khuôn; gói sinh viên; zip |
| `script/build_test.sh` | colcon build + test 2 gói trong `~/.cache/ct3_robot/ros2_ws` |
| `script/chay_chung_minh.sh` | Gazebo thật, lưu output vào `do_dac/chung_minh/` |
| `khuon_ros2/` | nguồn chung 2 gói (`@GOI@`), kể cả cổng lệnh `cong_lenh.py` / `kiem_cong_lenh.py` / `kiem_gioi_han.py` (bản riêng CT3, phát triển từ nhom7, bỏ chặn sàn 02/10/2026) |
| `khuon_gui_ban/` | mẫu md gói sinh viên (`{{KHOA}}` điền từ `khop.json` + output thật) |
| `test/test_ct3.py` | test cấp repo (md5, sinh lại trùng, cổng CT3 giống nhau 2 gói + không chặn sàn, không lộ hình học, zip) |

## Bẫy đã gặp

1. **App::Part `Link_x` của CT3_Robot_1 lệch Placement tới 3.4 mm và nghiêng 0.18°.** `o.Shape` chỉ là toạ độ cục bộ, mọi hình phải đi qua `toan_cuc()`.
2. **FreeCAD snap không đọc được `/tmp`**: script phải nằm trong `/home`, hoặc đưa vào qua stdin.
3. **Điểm cuối robot 1** lấy **trung điểm** đoạn hai ngón kìm chạm nhau. Hai đầu đoạn cách tâm servo kìm chỉ chênh 0.02 mm, nên luật "đầu xa" của nhom7 dễ lật.
4. **Robot 2 không có servo**: trục khớp = cặp mặt trụ cùng bán kính, đồng trục giữa 2 khối liền kề. Gốc `base_link` = gốc STEP (tâm lỗ Ø10 ở đầu đế), **không** nằm trên trục khớp 1.
5. **Cổng lệnh CT3 là bản riêng** (`khuon_ros2/@GOI@/cong_lenh.py`), không còn chép từ nhom7.
   - 02/10/2026, gửi lại lệnh "mọi khớp −3 rad" làm CT3_Robot_2 đi **xuyên sàn**. Nguyên nhân: nhánh "đang sát sàn mà đích an toàn thì cho đi hết" của cổng nhom7. User bỏ hẳn sàn, nên CT3 chỉ còn kẹp ±90° và bỏ NaN.
   - `canhtay_nhom7` / `canhtay_kit` vẫn còn lỗi đó.
   - Sửa cổng thì sửa ở khuôn rồi chạy `tao_goi.py ros2`. Test `test_cong_lenh_ct3_giong_nhau_2_goi_va_khong_chan_san` chặn lệch.
6. **`chay_chung_minh.sh`**: phải `ros2 daemon start` ngay sau `daemon stop`, nếu không thì thiếu topic. Phải `echo --no-lost-messages`, nếu không thì YAML hỏng. **`host.sh`**: banner không được chứa cụm `activated arm_controller`.
