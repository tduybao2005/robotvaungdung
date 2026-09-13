# CAD khung cánh tay (FreeCAD)

Cài: `sudo snap install freecad --channel=latest/candidate` (FreeCAD 1.1.1, rev 2741). Lệnh headless: `freecad.cmd`, GUI: `freecad`.
Lưu ý: bản `latest/stable` rev 2337 đóng gói lỗi (GUI báo PySide6 lệch Qt, nhiều workbench không nạp; `MeshPart` thiếu `libcurl.so.4`)
→ nếu lỡ cài stable: `sudo snap refresh freecad --channel=latest/candidate`.

Luôn chạy từ gốc repo (`cd /home/ncd/learnspaces/robot`):
- Dựng + lưu `cad/khung_robot.FCStd`: `KHUNG_MAIN=1 freecad.cmd cad/khung_robot/lap_rap.py`
- Xuất STEP/STL vào `cad/xuat/`: `KHUNG_MAIN=1 freecad.cmd cad/khung_robot/xuat.py`
- Test: `freecad.cmd cad/khung_robot/kiem_tra_cad.py` (in `TAT CA TEST DAT.`, mã thoát 0)
- Xem: `freecad cad/khung_robot.FCStd` → Spreadsheet `goc_khop`, sửa ô q1…q6 (độ) rồi Recompute (Ctrl+R) để xoay khớp.

Ghi chú môi trường snap:
- Khi chạy `freecad.cmd <file.py>`, `__name__` của script là tên file (không phải `__main__`), nên `lap_rap.py`/`xuat.py`
  chỉ chạy `main()` khi có biến môi trường `KHUNG_MAIN=1` (để import từ test/xuat không sinh file ngoài ý muốn).
- Snap chỉ đọc/ghi trong `$HOME`; mọi đường dẫn tạm nằm trong repo (`cad/xuat/_test`), không dùng `/tmp`.
- Output của `freecad.cmd` có nhiều dòng banner; lọc bằng `2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"`.

Kích thước (mm) trong `cad/khung_robot/thong_so.py`, trùng `ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro` ×1000.
Hệ trục từng chi tiết trùng macro xacro; cây lắp ráp mô phỏng chuỗi DH (container `khop_i_goc` = offset cố định, `link_i` = quay Rz(q_i)).

## Xuất file
`KHUNG_MAIN=1 freecad.cmd cad/khung_robot/xuat.py` → `cad/xuat/step/<chi tiết>.step` (23 chi tiết) và `cad/xuat/stl/<link>.stl`
(10 link, mm, toạ độ trong frame của link đúng như URDF). Thư mục `cad/xuat/` không commit.
STL được lưới hoá bằng `Part.Shape.exportStl(đường_dẫn, 0.05)` (độ lệch 0.05 mm) — không phụ thuộc module `MeshPart`
(module này không import được trên snap rev 2337; rev 2741 đã ổn nhưng vẫn giữ cách này cho chắc).
Dùng STL trong URDF (việc sau này): `<mesh filename="…/base_link.stl" scale="0.001 0.001 0.001"/>` đặt trong link tương ứng
(`tool0.stl` đã gồm đế kìm, toạ độ frame tool0); riêng `finger_link*.stl` dựng trong frame F (trục bản lề = z) nên
khi gắn vào `finger_link` của URDF (trục bản lề = −x) cần `<origin rpy="0 -1.5708 0"/>`.

Lưu ý khi viết code mới: `Part::Feature.Shape` đã mang sẵn `Placement` cục bộ của object; muốn đưa về toạ độ toàn cục
hãy gán `shape.Placement = obj.getGlobalPlacement()` (không `transformShape` thêm lần nữa, sẽ bị nhân đôi).
