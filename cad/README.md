# CAD khung cánh tay (FreeCAD)

Cài: `sudo snap install freecad` (đã kiểm chứng với FreeCAD 1.1.1). Lệnh headless: `freecad.cmd`, GUI: `freecad`.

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
