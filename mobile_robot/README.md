# Xe mecanum (`mobile_robot/`)

Xe 4 bánh mecanum, gồm:
- mô hình FreeCAD: `cad/`;
- động học bánh Swedish: `dong_hoc.md`;
- gói ROS 2 `xe_mecanum` (`ros2/xe_mecanum/`) cho Gazebo Harmonic: một thế giới, sinh sẵn 3 xe, thêm xe
  khi đang chạy, bạn bè nối vào qua Tailscale (`huong_dan_ket_noi.md`).

Spec: `note.md` (quy ước, động học), `kich_thuoc.md` (số đo), `yeucauGazebo.md` (yêu cầu Gazebo + nối từ xa).
Plan: `docs/superpowers/plans/2026-10-13-xe-mecanum-freecad-gazebo.md`.

## Quy ước (note.md + chốt 13/10/2026)

```text
          x (trước)
          ^
   1 ┌─────────┐ 2        1 trước-trái   2 trước-phải
     │         │          4 sau-trái     3 sau-phải
 y <─┤    ·    │
     │         │          gốc base_link: trên mặt sàn, ngay dưới tâm xe; z lên
   4 └─────────┘ 3
```

- Tư thế xe [x, y, θ]: θ ngược chiều kim đồng hồ (nhìn từ trên) là dương.
- Khớp bánh dương = bánh quay ngược chiều kim đồng hồ khi nhìn **từ ngoài vào bánh**. Hệ quả:
  - xe tiến: bánh trái dương, bánh phải âm;
  - cả 4 bánh dương: xe quay tại chỗ **cùng** chiều kim đồng hồ.
- Con lăn: nhìn từ trên xuống, con lăn ở đỉnh 4 bánh tạo **chữ X** (`loai_banh: [A, B, A, B]`).
  Đối chiếu xe thật với `cad/anh/tren.png`.

## Động học (chi tiết và phần kiểm note.md: `dong_hoc.md`)

r = 24 mm, k = l_x + l_y = 134.25 mm:

    φ̇1 = ( ẋ_R − ẏ_R − k·θ̇)/r     φ̇2 = (−ẋ_R − ẏ_R − k·θ̇)/r
    φ̇3 = (−ẋ_R + ẏ_R − k·θ̇)/r     φ̇4 = ( ẋ_R + ẏ_R − k·θ̇)/r
    Vr = R(θ)·Vi,   Vi = R(θ)ᵀ·Vr

## Số đo: một nguồn duy nhất

`ros2/xe_mecanum/config/thong_so.yaml` (mm, gram). Sửa số **chỉ ở đây**, rồi chạy lại FreeCAD và `colcon build`.
`kiem_cheo` báo ngay khi một số thành phần lệch với số tổng đo trên xe (195 / 146 / 49 mm).

| Đã đo (kich_thuoc.md) | SỐ TẠM, cần đo/cân lại |
|---|---|
| bánh Ø48 × dày 24.5; mica 177 × 128.5 × 5, mép dưới cao 44; đầu motor lòi ra 8.75; khe 2 bánh 50 | khối lượng cả xe 400 g (mỗi bánh 25 g); bo 4 góc mica R10; motor JGA25-370 (hộp số Ø25×21, thân Ø24.4×31, trục Ø4); ke L (dày 2, rộng 30, chân 25/35); 9 con lăn Ø9; mô-men 1 N·m, 30 rad/s |

## FreeCAD (chạy từ gốc repo `/home/ncd/learnspaces/robot`)

- Dựng + xuất STL: `XE_MAIN=1 freecad.cmd mobile_robot/cad/dung_xe.py`
- Test: `freecad.cmd mobile_robot/cad/kiem_tra_xe.py` → `TAT CA TEST DAT.`
- Tô màu + chụp ảnh: `XE_MAIN=1 DISPLAY=:1 freecad mobile_robot/cad/chup_xe.py` → `cad/anh/*.png`
- Xem: `freecad mobile_robot/cad/xe_mecanum.FCStd`

![iso](cad/anh/iso.png) ![trên](cad/anh/tren.png)

## Gazebo

```bash
cd mobile_robot/ros2 && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
ros2 launch xe_mecanum gazebo.launch.py                          # thế giới + robot1..3 (config/doi_xe.yaml)
ros2 launch xe_mecanum the_gioi.launch.py                        # hoặc: chỉ thế giới (sàn + trọng lực) ...
ros2 launch xe_mecanum sinh_xe.launch.py ten:=robot4 x:=0.6      # ... rồi sinh từng xe (terminal khác)
```

| Xe | Vị trí sinh (x, y, θ) |
|---|---|
| `robot1` | (0, 0, 0°) |
| `robot2` | (0, 0.6, 90°) |
| `robot3` | (0, −0.6, 180°) |

Topic của mỗi xe (tên đổi được trong `config/topic.yaml`), ví dụ `robot1`:

| Topic | Kiểu | Chiều | Ý nghĩa |
|---|---|---|---|
| `/robot1/cmd_phi` | `std_msgs/Float64MultiArray` | gửi | `[φ1, φ2, φ3, φ4]` rad/s |
| `/robot1/cmd_vel_robot` | `geometry_msgs/Twist` | gửi | Vr: linear.x = ẋ_R, linear.y = ẏ_R, angular.z = θ̇ |
| `/robot1/cmd_vel_global` | `geometry_msgs/Twist` | gửi | Vi: linear.x = ẋ_I, linear.y = ẏ_I, angular.z = θ̇ |
| `/robot1/phi` | `std_msgs/Float64MultiArray` | nhận | tốc độ 4 bánh thật |
| `/robot1/vel_robot` | `geometry_msgs/Twist` | nhận | vận tốc thật, hệ xe |
| `/robot1/vel_global` | `geometry_msgs/Twist` | nhận | vận tốc thật, hệ toàn cục |
| `/robot1/odom` | `nav_msgs/Odometry` | nhận | tư thế thật (x, y, θ) |
| `/robot1/joint_states` | `sensor_msgs/JointState` | nhận | góc + vận tốc 4 khớp bánh |

Lệnh mới nhất (loại nào cũng vậy) được giữ tới khi có lệnh khác; muốn dừng thì gửi `cmd_phi` toàn 0.
Lệnh sai số phần tử hoặc có NaN bị bỏ.

Cây TF: `world → robotN/odom → robotN/base_link → robotN/banh_1..4`. Trong RViz đặt Fixed Frame = `world`.

Ma sát mecanum: bánh va chạm bằng quả cầu.
- `mu = 1` dọc trục con lăn chạm sàn (`fdir1`), `mu2 = 0` theo phương con lăn lăn tự do.
- `fdir1` được gắn `gz:expressed_in="base_link"` lúc spawn (`xe_mecanum/sdf_gazebo.py`). Thiếu nó thì xe
  không đi ngang được; lượt đối chứng bên dưới chứng minh điều đó.

## Nối từ xa

`huong_dan_ket_noi.md`: Tailscale, `chay_host.sh`, `~/.bashrc` cho máy host và máy bạn bè, `ROS_DOMAIN_ID=5`.

## Kiểm chứng

- FreeCAD: `freecad.cmd mobile_robot/cad/kiem_tra_xe.py` → 8 test đạt.
- Unit test: `cd ros2/xe_mecanum && python3 -m pytest test -v` (sau khi build + source) → 52 passed.
- Gazebo thật, mỗi xe một lượt, 2 xe kia phải đứng yên:
  `ros2 run xe_mecanum kiem_gazebo --ten robot2 --xe-dung-yen robot1 robot3`
  Kết quả lượt `robot2` (xe xoay 90°), nguyên văn từ `kiem_chung/ket_qua.txt`:

```text
KICH BAN chi_banh_1: phi do = [+4.000, +0.000, -0.000, +0.000] rad/s, goc khop 1 +0.00 -> +4.08 rad -> DAT
KICH BAN tien: phi [+4.000, -4.000, -4.000, +4.000] | he xe: do dx=+0.1939 dy=-0.0000 m dth=-0.00 do, mong dx=+0.1942 dy=-0.0000 m dth=+0.00 do | vel_global=[+0.000, +0.096, +0.000]/[-0.000, +0.096, +0.000], vel_robot=[+0.096, -0.000, +0.000]/[+0.096, -0.000, +0.000], phi=[+4.000, -4.000, -4.000, +4.000]/[+4.000, -4.000, -4.000, +4.000] -> DAT
KICH BAN sang_trai: phi [-4.000, -4.000, +4.000, +4.000] | he xe: do dx=+0.0000 dy=+0.1939 m dth=-0.03 do, mong dx=+0.0000 dy=+0.1943 m dth=+0.00 do | vel_global=[-0.096, +0.000, +0.000]/[-0.096, +0.000, +0.000], vel_robot=[-0.000, +0.096, +0.000]/[+0.000, +0.096, +0.000], phi=[-4.000, -4.000, +4.000, +4.000]/[-4.000, -4.000, +4.000, +4.000] -> DAT
KICH BAN quay_nguoc_kim: phi [-4.000, -4.000, -4.000, -4.000] | he xe: do dx=+0.0000 dy=+0.0000 m dth=+82.76 do, mong dx=+0.0000 dy=+0.0000 m dth=+82.93 do | vel_global=[-0.000, +0.000, +0.715]/[-0.000, +0.000, +0.715], vel_robot=[+0.000, -0.000, +0.715]/[+0.000, +0.000, +0.715], phi=[-4.000, -4.000, -4.000, -4.000]/[-4.000, -4.000, -4.000, -4.000] -> DAT
KICH BAN ca_4_duong: phi [+4.000, +4.000, +4.000, +4.000] | he xe: do dx=-0.0000 dy=+0.0000 m dth=-82.76 do, mong dx=+0.0000 dy=-0.0000 m dth=-82.93 do | vel_global=[+0.000, -0.000, -0.715]/[+0.000, +0.000, -0.715], vel_robot=[-0.000, -0.000, -0.715]/[+0.000, -0.000, -0.715], phi=[+4.000, +4.000, +4.000, +4.000]/[+4.000, +4.000, +4.000, +4.000] -> DAT
KICH BAN vr_cheo: vel_robot [+0.060, +0.060, +0.000] | he xe: do dx=+0.1225 dy=+0.1225 m dth=-0.00 do, mong dx=+0.1214 dy=+0.1214 m dth=+0.00 do | vel_global=[-0.060, +0.060, +0.000]/[-0.060, +0.060, +0.000], vel_robot=[+0.060, +0.060, +0.000]/[+0.060, +0.060, +0.000], phi=[-0.000, -5.000, -0.000, +5.000]/[-0.000, -5.000, -0.000, +5.000] -> DAT
KICH BAN vi_theo_x: vel_global [+0.060, +0.000, +0.000] | he the_gioi: do dx=+0.1212 dy=+0.0000 m dth=+0.00 do, mong dx=+0.1214 dy=+0.0000 m dth=+0.00 do | vel_global=[+0.060, -0.000, +0.000]/[+0.060, +0.000, +0.000], vel_robot=[+0.000, -0.060, +0.000]/[+0.000, -0.060, +0.000], phi=[+2.502, +2.498, -2.502, -2.498]/[+2.502, +2.498, -2.502, -2.498] -> DAT
KICH BAN vi_di_thang_vua_quay: vel_global [+0.060, +0.000, +0.400] | he the_gioi: do dx=+0.1212 dy=+0.0014 m dth=+46.21 do, mong dx=+0.1214 dy=+0.0000 m dth=+46.36 do | vel_global=[+0.060, +0.001, +0.400]/[+0.060, +0.000, +0.400] -> DAT
KICH BAN robot1_dung_yen: troi 0.0000 m, quay 0.00 do -> DAT
KICH BAN robot3_dung_yen: troi 0.0000 m, quay 0.00 do -> DAT
RTF trung binh: 1.00
KET QUA: DAT 10/10
```

  Tổng kết cả 3 lượt (`robot1`, `robot2`, `robot3`), nguyên văn:

```text
RTF trung binh: 1.01
KET QUA: DAT 10/10
RTF trung binh: 1.00
KET QUA: DAT 10/10
RTF trung binh: 1.00
KET QUA: DAT 10/10
```
- Đối chứng `ma_sat_theo_than:=false`, nguyên văn từ `kiem_chung/ket_qua_doi_chung.txt` (phải KHÔNG ĐẠT):

```text
KICH BAN chi_banh_1: phi do = [+4.000, -0.000, +0.000, +0.000] rad/s, goc khop 1 +0.00 -> +4.00 rad -> DAT
KICH BAN tien: phi [+4.000, -4.000, -4.000, +4.000] | he xe: do dx=+0.1964 dy=+0.0010 m dth=+1.37 do, mong dx=+0.1939 dy=-0.0000 m dth=+0.00 do | vel_global=[+0.096, -0.002, +0.000]/[+0.096, -0.002, +0.000], vel_robot=[+0.096, -0.000, +0.000]/[+0.096, -0.000, +0.000], phi=[+4.000, -4.000, -4.000, +4.000]/[+4.000, -4.000, -4.000, +4.000] -> DAT
KICH BAN sang_trai: phi [-4.000, -4.000, +4.000, +4.000] | he xe: do dx=+0.0013 dy=+0.0092 m dth=-9.43 do, mong dx=+0.0000 dy=+0.1941 m dth=+0.00 do | vel_global=[+0.012, +0.014, +0.005]/[+0.000, +0.096, +0.000], vel_robot=[+0.011, +0.012, +0.005]/[+0.000, +0.096, +0.000], phi=[-4.000, -4.000, +4.000, +4.000]/[-4.000, -4.000, +4.000, +4.000] -> KHONG DAT
KICH BAN quay_nguoc_kim: phi [-4.000, -4.000, -4.000, -4.000] | he xe: do dx=-0.0209 dy=-0.0176 m dth=+76.82 do, mong dx=+0.0000 dy=+0.0000 m dth=+82.43 do | vel_global=[+0.012, -0.009, +0.577]/[+0.000, +0.000, +0.715], vel_robot=[+0.001, -0.009, +0.577]/[+0.000, +0.000, +0.715], phi=[-4.000, -4.000, -4.000, -4.000]/[-4.000, -4.000, -4.000, -4.000] -> KHONG DAT
KICH BAN ca_4_duong: phi [+4.000, +4.000, +4.000, +4.000] | he xe: do dx=+0.0263 dy=+0.0217 m dth=-88.35 do, mong dx=+0.0000 dy=-0.0000 m dth=-82.48 do | vel_global=[-0.008, +0.006, -0.620]/[+0.000, -0.000, -0.715], vel_robot=[-0.010, +0.011, -0.620]/[+0.000, -0.000, -0.715], phi=[+4.000, +4.000, +4.000, +4.000]/[+4.000, +4.000, +4.000, +4.000] -> KHONG DAT
KICH BAN vr_cheo: vel_robot [+0.060, +0.060, +0.000] | he xe: do dx=+0.0891 dy=+0.0028 m dth=-25.19 do, mong dx=+0.1207 dy=+0.1207 m dth=+0.00 do | vel_global=[+0.042, -0.028, -0.296]/[+0.078, +0.035, +0.000], vel_robot=[+0.047, +0.007, -0.296]/[+0.060, +0.060, +0.000], phi=[+0.000, -5.000, -0.000, +5.000]/[-0.000, -5.000, -0.000, +5.000] -> KHONG DAT
KICH BAN vi_theo_x: vel_global [+0.060, +0.000, +0.000] | he the_gioi: do dx=+0.0069 dy=-0.0637 m dth=-16.89 do, mong dx=+0.1207 dy=+0.0000 m dth=+0.00 do | vel_global=[+0.019, -0.039, +0.094]/[+0.060, +0.000, +0.000], vel_robot=[+0.043, +0.001, +0.094]/[+0.042, +0.043, +0.000], phi=[-1.311, -3.283, +1.311, +3.283]/[-0.072, -3.535, +0.072, +3.535] -> KHONG DAT
KICH BAN vi_di_thang_vua_quay: vel_global [+0.060, +0.000, +0.400] | he the_gioi: do dx=+0.0902 dy=-0.0612 m dth=+41.90 do, mong dx=+0.1207 dy=+0.0000 m dth=+46.11 do | vel_global=[+0.024, -0.016, +0.266]/[+0.060, +0.000, +0.400] -> KHONG DAT
RTF trung binh: 1.00
KET QUA: KHONG DAT 2/8
```
- Máy "bạn bè" giả (chỉ có ROS gốc + `ROS_DOMAIN_ID`) thấy đủ 27 topic và điều khiển được `robot1`
  khi host chạy `chay_host.sh`.

## Việc còn chờ

1. Đo/cân lại các SỐ TẠM, sửa `thong_so.yaml`.
2. Xác nhận chữ X trên xe thật bằng `cad/anh/tren.png`.
3. Thử với một bạn thật qua Tailscale theo `huong_dan_ket_noi.md`.
4. Domain riêng (Headscale/Cloudflare): hỏi lại thầy "cloudfire" là gì, rồi làm plan riêng.
