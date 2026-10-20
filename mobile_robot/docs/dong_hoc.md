# Động học xe mecanum: kiểm tra `note.md` và công thức dùng trong code

Sách: Siegwart, Nourbakhsh, Scaramuzza, *Introduction to Autonomous Mobile Robots*, mục 3.2 (ràng buộc
bánh xe), phần ma trận quay R(θ) và phần bánh Thụy Điển (Swedish wheel). Code:
`ros2/xe_mecanum/xe_mecanum/dong_hoc.py`. Test: `ros2/xe_mecanum/test/test_dong_hoc.py`.
Số đo lấy từ `ros2/xe_mecanum/config/thong_so.yaml`.

## 1. Kiểm tra từng ý trong note.md

| Ý trong note.md | Kết luận | Giải thích |
|---|---|---|
| Vr = R(θ)·Vi, Vi = R(θ)⁻¹·Vr | Đúng | R(θ) = [[cos θ, sin θ, 0], [−sin θ, cos θ, 0], [0, 0, 1]]. R⁻¹ = Rᵀ. |
| θ̇ ở hai hệ như nhau | Đúng | Hàng 3 của R(θ) là [0 0 1]. |
| "θ̇ = 0" (phần định nghĩa) | Chỉ đúng khi xe không quay | θ̇ là vận tốc góc quanh z (rad/s). Xe quay tại chỗ thì ẋ = ẏ = 0 còn θ̇ ≠ 0. |
| Vi/Vr = f(l, r, θ, [φ̇1..φ̇4]) | Gần đúng, thiếu | f còn phụ thuộc α, β, γ của từng bánh. Vr không cần θ; θ chỉ dùng khi đổi sang Vi. |
| l = khoảng cách tâm robot → tâm bánh | Đúng | Đo trên mặt Oxy: l = √(49² + 85.25²) = **98.33 mm**, cả 4 bánh như nhau. Sau khi thay α, β, γ, l chỉ còn xuất hiện qua l·cos(β+γ)/cos γ = l_x + l_y = **134.25 mm**. |
| r = bán kính bánh | Đúng | r = **24 mm**: bán kính ngoài của bánh, chỗ con lăn chạm sàn. Không phải bán kính con lăn. |
| α = góc giữa x_R và l; bánh trái α dương, bánh phải α âm | Đúng | Xem bảng mục 2. |
| β = góc giữa trục bánh và l | Đúng, nhưng phải nói rõ chiều | Phải lấy trục hướng **ra ngoài** xe thì chiều dương mới khớp note.md. Ví dụ xe 2 bánh trong sách lấy β = π cho bánh phải, vì sách cho cả hai bánh quay dương là lăn tới. Theo note.md, bánh phải quay dương lại là lăn lùi. |
| "ẏ_R bắt buộc = 0 vì robot chỉ di chuyển theo trục x" | **Sai với mecanum** | Đây là ràng buộc trượt của bánh thường (xe 2 bánh vi sai). Bánh Swedish có con lăn quay tự do nên không có ràng buộc này, và xe đi ngang được. Ví dụ φ̇ = [−4, −4, 4, 4] rad/s cho ẏ_R = +0.096 m/s, ẋ_R = 0. |
| ẏ_I vẫn có giá trị | Đúng | ẏ_I = ẋ_R·sin θ + ẏ_R·cos θ, nên khác 0 kể cả khi ẏ_R = 0, miễn θ ≠ 0. |
| Dùng "Swedish wheel" | Đúng | Mecanum là bánh Swedish 45°: γ = ±45°. |

## 2. Góc và độ dài từng bánh

Bánh 1 trước-trái, 2 trước-phải, 3 sau-phải, 4 sau-trái (nhìn từ trên, theo chiều kim đồng hồ).
Tâm bánh (x, y) = (±49, ±85.25) mm.

| Bánh | α | β | γ | l |
|---|---|---|---|---|
| 1 | +60.11° | +29.89° | −45° | 98.33 mm |
| 2 | −60.11° | −29.89° | +45° | 98.33 mm |
| 3 | −119.89° | +29.89° | −45° | 98.33 mm |
| 4 | +119.89° | −29.89° | +45° | 98.33 mm |

- **β**: góc từ l tới trục bánh hướng **ra ngoài**. Bánh trái trục +y, bánh phải trục −y.
- **γ**: góc từ hướng lăn của bánh khi quay dương tới trục con lăn **đang chạm sàn**.
  - Bánh 1, 3 (loại A): con lăn chạm sàn dọc (1, −1).
  - Bánh 2, 4 (loại B): dọc (1, 1).

## 3. Công thức

Ràng buộc lăn của bánh Swedish i (sách, mục 3.2), với R(θ)·ξ̇_I = Vr:

    [sin(α+β+γ)   −cos(α+β+γ)   −l·cos(β+γ)] · Vr = r·φ̇_i·cos γ

Thay số của bảng trên, với r = 0.024 m và k = l_x + l_y = 0.13425 m:

**Động học ngược** (Vr → φ̇), φ̇ = J·Vr:

    φ̇1 = ( ẋ_R − ẏ_R − k·θ̇) / r
    φ̇2 = (−ẋ_R − ẏ_R − k·θ̇) / r
    φ̇3 = (−ẋ_R + ẏ_R − k·θ̇) / r
    φ̇4 = ( ẋ_R + ẏ_R − k·θ̇) / r

**Động học thuận** (φ̇ → Vr), Vr = J⁺·φ̇:

    ẋ_R = r/4 · ( φ̇1 − φ̇2 − φ̇3 + φ̇4)
    ẏ_R = r/4 · (−φ̇1 − φ̇2 + φ̇3 + φ̇4)
    θ̇   = −r/(4k) · (φ̇1 + φ̇2 + φ̇3 + φ̇4)

**Sang toàn cục**: Vi = R(θ)ᵀ·Vr, tức ẋ_I = ẋ_R·cos θ − ẏ_R·sin θ, ẏ_I = ẋ_R·sin θ + ẏ_R·cos θ.

Đối chiếu: đây chính là công thức trong Lynch & Park, *Modern Robotics* mục 13.2, chỉ đổi dấu bánh 2, 3
(bánh phải) theo note.md.

| φ̇ (rad/s) | Vr = (ẋ_R m/s, ẏ_R m/s, θ̇ rad/s) | Xe làm gì |
|---|---|---|
| [4, −4, −4, 4] | (0.096, 0, 0) | tiến |
| [−4, −4, 4, 4] | (0, 0.096, 0) | đi ngang sang trái |
| [−4, −4, −4, −4] | (0, 0, +0.715) | quay tại chỗ ngược chiều kim đồng hồ |
| [4, 4, 4, 4] | (0, 0, −0.715) | quay tại chỗ cùng chiều kim đồng hồ |
| [0, −5, 0, 5] | (0.06, 0.06, 0) | đi chéo, chỉ bánh 2 và 4 quay |

## 4. Vì sao phải đúng chữ X

Con lăn chỉ lăn tự do theo phương vuông góc với trục của nó, nên bánh "bám" sàn theo **trục con lăn
đang chạm sàn**. Nhìn từ trên xuống, con lăn ở đỉnh 4 bánh tạo thành **chữ X**: con lăn đỉnh mỗi bánh
chĩa về phía tâm xe. Đó là bộ `loai_banh: [A, B, A, B]`, cho hệ số quay k = l_x + l_y = 134.25 mm.
Nếu xe thật lắp ngược (ra chữ O) thì phải sửa thành `[B, A, B, A]`; khi đó hệ số quay chỉ còn
|l_y − l_x| = 36.25 mm, xe quay yếu đi gần 4 lần. Code tự tính lại J theo `loai_banh`.

## 5. Dùng trong Gazebo

Mỗi xe có node `nut_xe` (topic trong namespace `/<tenxe>`, tên ở `config/topic.yaml`). Theo góp ý của thầy
(14/10/2026), xe chỉ nhận một lệnh:

| Gửi lệnh | Node làm gì |
|---|---|
| `cmd_vel` [u1..u4], u trong -1..1 (xung PWM; ngoài khoảng thì bỏ cả lệnh) | gửi mô-men τ = u × τ_kẹt xuống 4 bánh; khớp có giảm chấn τ_kẹt / φ̇_max → không tải φ̇ = u × φ̇_max (φ̇_max = 41.67 rad/s, τ_kẹt = 1 N·m, SỐ TẠM) |

Bánh là motor DC (17/10/2026), không bị ép tốc độ: lệnh 4 bánh không khớp nhau (ví dụ chỉ bánh 1) thì xe chạy
theo động học thuận Vr = J⁺·φ̇ (mục 3) và mỗi bánh quay theo J·J⁺·φ̇. Lý do: ở trạng thái đều, tổng lực các
motor lên thân bằng 0, tức Jᵀ(u·φ̇_max − J·Vr) = 0, nên Vr = (JᵀJ)⁻¹Jᵀ·u·φ̇_max = J⁺·φ̇_lệnh. Điều này đúng khi
bánh chưa trượt (xung nhỏ).

Lệnh vận tốc xe cục bộ / toàn cục (động học ngược ở mục 3: φ̇ = J·Vr, Vr = R(θ)·Vi) tạm bỏ khỏi Gazebo, sẽ làm
lại sau; code động học ngược vẫn còn trong `dong_hoc.py` và có test.

Gazebo trả về `phi` (tốc độ 4 khớp đo được, chuẩn hóa -1..1 như `cmd_vel`), `vel_robot` (`[ẋ_R, ẏ_R, θ̇]` thật theo hệ xe), `vel_global`
(R(θ)ᵀ·vel_robot) và `odom` (x, y, θ thật).

`vel_robot` và `vel_global` là vận tốc Gazebo **đo** (m/s, m/s, rad/s), không tính từ động học (user 16/10/2026).
Bạn bè tự đổi ra % xung để chấm sai số động học thuận của mình: mỗi trục chia cho vận tốc của trục đó khi chạy 100%
(`dong_hoc.py`, `vr_100`): ẋ, ẏ = r·φ̇_max = 0.024 × 41.67 = **1.00008 m/s**; θ̇ = r·φ̇_max/(l_x + l_y) =
1.00008/0.13425 = **7.4494 rad/s**. Đáp án theo % (`vr_phan_tram_tu_xung`): ẋ_R = (u1 − u2 − u3 + u4)/4,
ẏ_R = (−u1 − u2 + u3 + u4)/4, θ̇ = −(u1 + u2 + u3 + u4)/4. Ví dụ tiến 50% `[0.5, -0.5, -0.5, 0.5]` → `vel_robot` ≈
`[0.50004, 0, 0]` m/s → `[0.5, 0, 0]`; 4 bánh cùng `-1` → θ̇ ≈ 7.4494 rad/s → 1 (quay ngược kim đồng hồ 100%).
Xe thật không có cảm biến nên `xe_that` tính `vel_robot` từ xung theo đúng các công thức này (cùng m/s, rad/s).
