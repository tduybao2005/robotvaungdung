# CAD khung cánh tay (FreeCAD)

> Đây là mô hình **tham số** dựng bằng tay theo số đo (dùng cho ROS2/RViz).
> Cánh tay **mới** dựng từ file CAD thật của kit nằm ở **`canhtay_moi/`** — xem
> `canhtay_moi/README.md`.

Cài: `sudo snap install freecad --channel=latest/candidate` (FreeCAD 1.1.1, rev 2741). Lệnh headless: `freecad.cmd`, GUI: `freecad`.
Lưu ý: bản `latest/stable` rev 2337 đóng gói lỗi (GUI báo PySide6 lệch Qt, nhiều workbench không nạp; `MeshPart` thiếu `libcurl.so.4`)
→ nếu lỡ cài stable: `sudo snap refresh freecad --channel=latest/candidate`.

Luôn chạy từ gốc repo (`cd /home/ncd/learnspaces/robot`):
- Dựng + lưu `cad/khung_robot.FCStd`: `KHUNG_MAIN=1 freecad.cmd cad/khung_robot/lap_rap.py`
- Xuất STEP/STL vào `cad/xuat/`: `KHUNG_MAIN=1 freecad.cmd cad/khung_robot/xuat.py`
- Test: `freecad.cmd cad/khung_robot/kiem_tra_cad.py` (15 test, in `TAT CA TEST DAT.`, mã thoát 0)
- Xem: `freecad cad/khung_robot.FCStd` → Spreadsheet `goc_khop`, sửa ô q1…q6 (độ) rồi Recompute (Ctrl+R) để xoay khớp
  (vd. q3 = 40, q6 = 57: khuỷu gập, kìm mở song song; q1 = 90 → tool0 tại (541.75, 0, 45.5)). File lưu từ `freecad.cmd` không có
  ViewObject: nếu mở GUI không thấy gì, bật hiển thị `base_link` (Space) hoặc dựng lại trong Python console:
  `import os; os.chdir('/home/ncd/learnspaces/robot'); exec(open('cad/khung_robot/lap_rap.py').read()); main()`.

Ghi chú môi trường snap:
- Khi chạy `freecad.cmd <file.py>`, `__name__` của script là tên file (không phải `__main__`), nên `lap_rap.py`/`xuat.py`
  chỉ chạy `main()` khi có biến môi trường `KHUNG_MAIN=1` (để import từ test/xuat không sinh file ngoài ý muốn).
- Snap chỉ đọc/ghi trong `$HOME`; mọi đường dẫn tạm nằm trong repo (`cad/xuat/_test`), không dùng `/tmp`.
- Output của `freecad.cmd` có nhiều dòng banner; lọc bằng `2>&1 | grep -E "OK|FAIL|TAT CA|Traceback"`.

Kích thước (mm) trong `cad/khung_robot/thong_so.py`, trùng `ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro` ×1000.
Hệ trục từng chi tiết trùng macro xacro; cây lắp ráp mô phỏng chuỗi DH (container `khop_i_goc` = offset cố định, `link_i` = quay Rz(q_i)).

## Khung v6 (thớt gỗ tròn, 17/09/2026)

Robot thật giờ bắt **thẳng lên thớt gỗ tròn**, không còn bàn + thanh nhôm 140 + tấm mica 5.
Mô hình đã theo đúng:

| Thay đổi | Cũ (v5) | Mới (v6) |
|---|---|---|
| Đế | cột nhôm 20×20×140 + mica 200×160×5 + mặt bàn | **thớt gỗ tròn `tho_go()` Ø350 × dày 40** (`THO_DK`/`THO_DAY`) |
| `Z_KHOP_1` (= `d1`) | 190.5 | **45.5** = `DE_DAY + TAM_DAY + SV_CAO` |
| `Z_DE` | 145.0 | **0.0** |
| Gốc `base_link` | mặt bàn | **MẶT TRÊN thớt gỗ** (thớt chiếm z ∈ [−40, 0]) |
| Số chi tiết xuất STEP/STL | 24 | **23** (bỏ `cot_nhom` + `mica`, thêm `tho_go`) |
| Mặt bàn trong world Gazebo | z = 0 | z = **−40** (= đáy thớt gỗ) |

⚠️ **Ø350 × 40 mới là SỐ TẠM** — chờ bạn đo thật rồi sửa, xem `docs/HUONG_DAN_XEM_VA_SUA_KICH_THUOC.md`.

⚠️ **Hệ quả vật lý phải biết**: bỏ 145 mm (cột nhôm 140 + mica 5) làm toàn bộ cánh tay **tụt xuống
145 mm**. Tại home (q = 0, tay nằm ngang dọc −Y) mọi mốc cũ đều trừ 145:

| Khối | z cũ | z mới |
|---|---|---|
| khớp 1 (`link_1`, `servo_1`) | 190.5 | **45.5** |
| khớp 2/3/4 (`link_4`…`link_6`) | 206 | **61** |
| khớp 5 (`link_8`, `link_9`), `tool0` | 182 | **37** |
| `tool0` khi q1 = 90 | (541.75, 0, 190.5) | (541.75, 0, **45.5**) |
| đáy thân `servo_6` | 147.25 (tâm) | **2.25** (tâm) → **đáy ở −18** |

→ Thân servo 6 cao 40.5 mm nên đáy nó ở **z ≈ −18 mm, tức THẤP HƠN mặt thớt 18 mm**. Nghĩa là trên
robot thật, với đế bắt thẳng lên thớt, **cánh tay KHÔNG duỗi ngang được ở q = 0** — kìm sẽ đụng mặt
thớt. Đây là ràng buộc thật của cơ cấu, không phải lỗi mô hình; con số −18 mm đã được **ghim thành
test** (`test_gripper_cham_mat_thot_tai_home`) để không ai quên. Muốn duỗi ngang được thì phải kê
lại một đoạn nâng. **Đã xác nhận với chủ robot (17/09/2026): đế bắt THẲNG lên thớt, không kê gì**
→ `d1 = 45.5` là đúng, và chức năng **vẽ đã chết về hình học**: đo bằng IK, vùng với tới tại
(0, −0.24) với bút thẳng đứng chỉ là z ∈ [−0.158, −0.072], không chứa mặt thớt (z = 0) lẫn mặt
bàn (z = −0.040). Muốn vẽ lại phải kê **130 mm** giữa thớt và tấm nhôm đen (`quy_dao.DOAN_NANG_CAN`).

## Khung v5 (theo SỐ ĐO THỰC TẾ, 9/2026 — bản cũ, giữ để tham chiếu)

Đo trên robot thật, thay toàn bộ số ước lượng của v4:

| Số đo | Hằng | Giá trị |
|---|---|---|
| Mặt bàn → tâm vòng trắng motor 2 = 20.6 cm | `Z_KHOP_1` | **190.5** (cột nhôm `Z_MICA` = **140**) — *v6 đã thay bằng 45.5, xem trên* |
| Tâm đầu motor 1 lệch ngang khỏi đường dọc cánh tay = 2.1 cm | `A3` | **21.0** (hàng 3 bảng DH) |
| Tâm đầu motor 2 → motor 3 = 10.4 cm | `DAI_DOT_23` | **104.0** |
| Tâm đầu motor 3 → motor 4 = 9.8 cm | `DAI_DOT_34` | **98.0** |
| Tâm vòng bi motor 4 → mặt chứa gripper = 2.4 cm | `A7` | **24.0** (không còn suy ra `(TAM_RONG+SV_RONG)/2`) |
| Điểm đó → đầu gripper = 16.8 cm | `D10` | **168.0** (dồn vào `KIM_TAI` = 53.25, **không** vào `KIM_LUI`) |
| Chữ U rộng ngoài 5.56 cm / trong 5.2 cm | `NUA_KHE_RONG` | **26.8** (trước là 24.75 **suy ra**; nay là **số đo**) |
| Bản miếng nhôm chữ U 2.5 cm | `TAM_RONG` | **25.0** (trước 30) |

Thay đổi lắp ráp: **motor 1 xoay dọc** (thân 40 mm dọc Y, đầu vẫn hướng lên); **motor 3 và 4
lắp ngược** (horn ↔ vòng bi đổi bên — `_h_bracket(..., lat_cha, lat_con)`); **2 chữ U bằng cả
độ sâu** (`U_NAP_X = U_LUNG_X = ±24.75`, côi đệm 8.25).

⚠️ Đánh đổi đã biết: nắp U cúp giờ chồng cánh U rộng của link con 2 mm mỗi bên; và thân servo 5
cao hơn mép dưới cánh U rộng 1 mm (vì `A7 = 24` thay vì 25). Cần kiểm lại trên robot thật.

## Khung v4 (bản cũ, giữ để tham chiếu)
- **DH v4**: `D2 = 15.5` (horn 1 + tấm ngang + nửa thân servo 2 nằm ngang), `A7 = +25` (**khớp 5 THẤP hơn khớp 4 25 mm**
  — `(TAM_RONG + SV_RONG)/2`, đỉnh thân servo 5 ngang mép dưới cánh U rộng), `D10 = 141.75` (`Z_HORN_5 + HORN_H + KIM_TAI + KIM_LUI`,
  **tool0 = tâm má kẹp**, đã bỏ bút); home: link_4 (0, 0, 215.5), link_6 (0, −400, 215.5), link_8/9 (0, −400, **190.5**),
  tool0 (0, **−541.75**, 190.5).
- **link_1**: horn 1 + `cup_2()` (tấm ngang + lưng + nắp có cửa sổ và 2 lỗ tai) ôm servo 2 **nằm ngang** (rpy (−π/2, 0, −π/2):
  trục ra +X, thân dọc −Y).
- **link_4, link_5 (H-bracket = 2 CHỮ U BẰNG NHAU)**: `u_rong(200)` (2 cánh bản 30 tại z = ±24.75 ôm horn/bạc đạn khớp cha,
  dài 98 + đầu bo tròn, đáy tại x = −100..−98) + `u_cup(200)` (**cùng bản 30, cùng dài 98, cùng đầu bo tròn**, nắp z = +21.25
  có cửa sổ 40×21 + 2 lỗ tai, lưng z = −21.25, đáy x = −102..−100 **đối xứng**) — 2 đáy áp nhau, 4 ốc `oc_day_*`.
  Nắp cao hơn tai servo con `COI_CAO = 4.75` → 2 `coi()` (trụ r3 cao 4.75, lỗ 1.6) kê dưới 2 ốc `oc_tai_*`.
- **Bạc đạn trắng** `bac_dan()` (r8, dày 3, màu `trang`) nằm NGOÀI cánh U rộng phía đối diện horn (z −28.75..−25.75) ở khớp 2/3/4, kèm ốc.
- **link_6**: `u_6a()` (U rộng ngắn 20, đáy có thêm 4 lỗ bắt tấm treo) + **`treo_5()`** (tấm 2 mm x −24..−22, y −37..15, z −38..18,
  cửa sổ 40×21 cho thân servo lọt qua, 2 lỗ tai + 4 lỗ bắt vào đáy `u_6a`) + servo 5 nằm ngang **TREO NGAY DƯỚI servo 4**
  (rpy (0, −π/2, 0): trục ra −Y, thân dọc X, thân y −35..−15 — chồng thân servo 4 19.25 mm theo Y; mặt trục tại
  `X_MAT_SERVO_5 = 31.25` = **50 %** của 62.5 cũ). **link_9**: chỉ horn 5 tại z = 31.25.
- **Gripper hình bình hành** (frame **G** = container `khung_kim`: gốc = tâm giữa 2 bánh răng = `tool0 + (KIM_CAO, 0, −KIM_LUI)`
  = tool0 + (9, 0, −80), x_G = hướng ra má kẹp, y_G = +X thế giới, z_G = lên; điểm G (xg, yg, zg) → tool0 (9 − zg, yg, −80 + xg)):
  `de_kim()` (đế + tai gập bắt 4 ốc vào horn 5 + chân đỡ tai servo 6, 1 khối), servo 6 treo dưới đế (trục lên), `tru_do()`.
  Mỗi ngón: `banh_rang_tay(phia)` (16 răng liền tay quay 30 mm, góc home 25°) trong `finger_link` (góc `q6` / `q6_guong`)
  → `khop_ngon_N_goc` tại P1 → `ngon_link_N` (`ngon_thanh(phia)`: thanh 58 mm nghiêng 18° vào trong + tai nối P1–P2 + má kẹp có răng,
  góc **= −góc finger** qua alias `q6_guong`/`q6`) ; `thanh_theo(phia)` trong `thanh_link_N` tại B2 = B1 + (−6, ±15) (góc = góc finger).
  ⇒ má kẹp luôn song song trục kẹp; `MA_DX = KIM_LUI − P1X` nên **tool0 rơi đúng trung điểm 2 má kẹp** khi q6 = 0;
  q6 = 57 mở tối đa (`kiem_tra_cad` kiểm P2 trùng từ 2 phía và hướng ngón không đổi).
  Lưu ý: trong CAD `ngon_link`/`thanh_link` dựng trong frame G (trục bản lề = z), còn URDF dùng frame tool0 (trục bản lề = −x).

## Xuất file
`KHUNG_MAIN=1 freecad.cmd cad/khung_robot/xuat.py` → `cad/xuat/step/<chi tiết>.step` (23 chi tiết: v4 bỏ `but` + `cup_5`,
thêm `treo_5` + `coi`; v6 bỏ `cot_nhom` + `mica`, thêm `tho_go`) và `cad/xuat/stl/<link>.stl` (13 link, mm, toạ độ trong frame của link đúng như URDF; `link_8` rỗng
nên không xuất). Script **không tự dọn** thư mục — xoá `cad/xuat/step`, `cad/xuat/stl` trước nếu muốn bỏ file của bản cũ.
Thư mục `cad/xuat/` không commit.
STL được lưới hoá bằng `Part.Shape.exportStl(đường_dẫn, 0.05)` (độ lệch 0.05 mm) — không phụ thuộc module `MeshPart`
(module này không import được trên snap rev 2337; rev 2741 đã ổn nhưng vẫn giữ cách này cho chắc).
Dùng STL trong URDF (việc sau này): `<mesh filename="…/base_link.stl" scale="0.001 0.001 0.001"/>` đặt trong link tương ứng
(`tool0.stl` gồm đế kìm, servo 6, toạ độ frame tool0 — không còn bút); riêng `finger_link*.stl`, `ngon_link*.stl`, `thanh_link*.stl` dựng
trong frame G (trục bản lề = z) nên khi gắn vào link tương ứng của URDF (trục bản lề = −x) cần `<origin rpy="0 -1.5708 0"/>`.

Lưu ý khi viết code mới: `Part::Feature.Shape` đã mang sẵn `Placement` cục bộ của object; muốn đưa về toạ độ toàn cục
hãy gán `shape.Placement = obj.getGlobalPlacement()` (không `transformShape` thêm lần nữa, sẽ bị nhân đôi).
Mỗi lần chạy `lap_rap.py` FreeCAD sinh `cad/khung_robot.<thời gian>.FCBak` — đã ignore trong `.gitignore`.
