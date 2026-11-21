# Xe mecanum (`mobile_robot/`)

Xe 4 bánh mecanum (motor JGA25-370, mica 2 tầng, RPLIDAR C1): mô hình FreeCAD, mô phỏng Gazebo Harmonic + ROS 2
Jazzy (nhiều xe, bạn bè nối từ xa) và node xe thật trên Raspberry Pi 4. Mô phỏng và xe thật dùng chung topic,
thứ tự bánh và đơn vị.

## Thư mục

| Đường dẫn | Nội dung |
|---|---|
| `yeu_cau/` | đề bài, ghi chú của user: `kich_thuoc.md` (số đo), `note.md` (quy ước, động học), `yeucauGazebo.md`, `chuthich.md` |
| `tinh_toan/` | tính tay: `donghocthuan.py`, `donghocnguoc.py`; `ve_goc_banh.py` vẽ α, β, γ, l → `anh_goc_banh/` |
| `docs/` | `mo_phong.md` (Gazebo: mở thế giới, sinh xe, topic, **lidar: vẽ bản đồ + chỉ điểm**), `xe_that.md` (Pi: cài, dây L298N, chạy, cầu `phi_d`), `chay_ban_do_nav2.md` (xe thật: từng lệnh vẽ bản đồ → bấm RViz cho xe tự đi), `noi_tu_xa.md` (Tailscale), `dong_hoc.md` (kiểm note.md) |
| `cad/` | FreeCAD: `dung_xe.py` dựng + xuất STL, `kiem_tra_xe.py` test, `chup_xe.py` ảnh, `xe_mecanum.FCStd` |
| `../mobile_robot_v1/` | xe lắp thật (mica cắt laser 21/10/2026): file thiết kế + code tính toán, tách riêng |
| `ros2/xe_mecanum/` | gói mô phỏng: `config/thong_so.yaml` (**nguồn số duy nhất**), `config/topic.yaml`, `urdf/`, `worlds/` (`world.sdf` sàn trống, `phong_thu.sdf` phòng có tường), node, test; lidar: `launch/ban_do.launch.py`, `launch/dan_duong.launch.py`, `config/slam.yaml`, `config/nav2.yaml`, `rviz/xe.rviz`, `ban_do/` (bản đồ lớp `phong_lop`), `test/du_lieu/` (bản đồ mẫu Gazebo `phong_thu`) |
| `ros2/ben_ngoai.repos` | gói có sẵn không có trên apt (rf2o), tải bằng `vcs import` vào `ros2/ben_ngoai/` (không commit) |
| `ros2/xe_that/` | gói xe thật: `xe_that/nut_xe_that.py`, `test.py` (code mẫu của thầy) |
| `kiem_chung/` | kết quả kiểm trên Gazebo thật, `do_them.py` (đo thêm), `kiem_lidar.py` (lidar, SLAM, Nav2) |
| `chay_host.sh`, `moi_truong_host.sh` | mở thế giới cho bạn bè qua Tailscale (`docs/noi_tu_xa.md`) |
| `dong_goi.sh` | đóng gói `~/Desktop/mobile_ws` gửi thầy |
| `goi_gui_ban/topic/`, `topic.zip` | gói gửi bạn bè: tên topic + lệnh `ros2 topic pub/echo` (`README.md`) + `msg/` (cấu trúc gói tin) |
| `a.md` | đăng nhập Pi, chỉ nằm trên máy này (`.gitignore`) |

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


## Động học (chi tiết và phần kiểm note.md: `docs/dong_hoc.md`)

r = 24 mm, k = l_x + l_y = 134.25 mm:

    φ̇1 = ( ẋ_R − ẏ_R − k·θ̇)/r     φ̇2 = (−ẋ_R − ẏ_R − k·θ̇)/r
    φ̇3 = (−ẋ_R + ẏ_R − k·θ̇)/r     φ̇4 = ( ẋ_R + ẏ_R − k·θ̇)/r
    Vr = R(θ)·Vi,   Vi = R(θ)ᵀ·Vr

## Số đo: một nguồn duy nhất

`ros2/xe_mecanum/config/thong_so.yaml` (mm, gram). Sửa số **chỉ ở đây**, rồi chạy lại FreeCAD, `python3 -m
xe_mecanum.sdf_gazebo` và `colcon build`. `kiem_cheo` báo ngay khi một số thành phần lệch với số tổng đo trên xe
(195 / 146 / 49 mm).

| Đã đo (kich_thuoc.md) | SỐ TẠM, cần đo/cân lại |
|---|---|
| bánh Ø48 × dày 24.5; mica 177 × 128.5 × 5, mép dưới cao 44; đầu motor lòi ra 8.75; khe 2 bánh 50; mica trên lùi vào 21 (x) / 18.5 (y) mỗi bên, mặt trên cách mặt trên mica dưới 47 (4 ống đồng), dày 5; RPLIDAR C1 53 × 53 cao 42, mép trước trùng mép trước mica trên (phía bánh 1, 2), giữa theo y | mặt quét lidar cao 32 mm trên mica trên, nhiễu quét 10 mm; khối lượng xe dưới 400 g (mỗi bánh 25 g) **cộng thêm** mica trên 73 g + 4 ống đồng × 6 g + lidar 110 g = 607 g; ống đồng lục giác 5 cách mép mica trên 6; hình lidar (đế vuông 26 + đầu tròn Ø47); bo 4 góc mica R10; motor JGA25-370 (hộp số Ø25×21, thân Ø24.4×31, trục Ø4); ke L (dày 2, rộng 30, chân 25/35); 9 con lăn Ø9; mô-men 1 N·m; tốc độ bánh khi xung PWM = 1: 41.67 rad/s (= 1 m/s ÷ r), cần đo rpm motor thật |

Số **chép tay** ở nơi khác (không tự đổi theo `thong_so.yaml`; soát 20/10/2026: đều khớp):

| Chỗ | Số | Kiểm bằng |
|---|---|---|
| `ros2/xe_that/xe_that/nut_xe_that.py` | `V_100 = 0.024 × 41.67`, `W_100 = V_100 / (0.049 + 0.08525)` | `test_xe_that.py` so với `DongHoc.vr_100` |
| `ros2/xe_that/test.py` (thầy) | r = 0.024, tâm bánh (0.049, 0.08525) | `test_xe_that.py` so động học ngược với Gazebo |
| `tinh_toan/donghocthuan.py`, `donghocnguoc.py` | r = 0.024, tâm bánh (0.098/2, 0.1705/2) | không có test; 20/10/2026 khớp `dong_hoc.py` (`kiem_chung/ket_qua_tang_tren.txt`) |

## Build và kiểm

```bash
sudo apt install -y ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-teleop-twist-keyboard
cd mobile_robot/ros2 && mkdir -p ben_ngoai && vcs import ben_ngoai < ben_ngoai.repos      # rf2o, 1 lan
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
(cd xe_mecanum && ROS_DOMAIN_ID=213 python3 -m pytest test -q)     # 131 passed (domain rieng: khong lan vao 5 / 6)
(cd xe_that && python3 -m pytest test -q)        # 7 passed
```

FreeCAD, chạy từ gốc repo `/home/ncd/learnspaces/robot`:

```bash
XE_MAIN=1 freecad.cmd mobile_robot/cad/dung_xe.py          # dựng + xuất STL vào ros2/xe_mecanum/meshes/
freecad.cmd mobile_robot/cad/kiem_tra_xe.py                # TAT CA TEST DAT. (13 test)
XE_MAIN=1 DISPLAY=:1 freecad mobile_robot/cad/chup_xe.py   # tô màu + chụp cad/anh/*.png
freecad mobile_robot/cad/xe_mecanum.FCStd                  # xem
```

![iso](cad/anh/iso.png) ![trên](cad/anh/tren.png)

Gazebo thật: `docs/mo_phong.md` mục "Kiểm trên Gazebo thật".

## Kết quả kiểm (20/10/2026, có tầng trên + lidar)

- **Lidar + SLAM + Nav2, chỉ bằng lidar** (`kiem_chung/ket_qua_lidar.txt`, phòng `phong_thu`): quét khớp hình học
  phòng (98–99 % tia lệch < 3 cm); rf2o trôi 3.4 % quãng đường; bản đồ slam_toolbox 99.4 % ô có vật cách mặt vật thật
  < 5 cm, phủ 91 % mặt nhìn thấy được; Nav2 đi tới 4 / 4 điểm (có điểm sau vách ngăn), dừng cách đích thật 3–7 cm,
  AMCL lệch thật ≤ 3 cm. `kiem_gazebo` sau khi thêm lidar vẫn DAT 8/8 ×3 xe.

- `kiem_gazebo` DAT 8/8 cho `xe1`, `xe2` (θ 90°), `xe3` (θ 180°), xe khác đứng yên: `kiem_chung/ket_qua.txt`.
  Đối chứng ma sát theo bánh (`ma_sat_theo_than=False`) KHONG DAT 1/6: `kiem_chung/ket_qua_doi_chung.txt`.
- Tầng trên, so xe mới với SDF cũ (`kiem_chung/ket_qua_tang_tren.txt`): vận tốc theo xung 0.2 / 0.5 / 1 khớp J⁺
  0.00 % (tiến, ngang); quay xung 1 chậm 0.31 % (trọng tâm lệch trước 7.4 mm); `phi_d` rad/s qua
  `tinh_toan/donghocthuan.py` khớp Gazebo ≤ 0.0009 m/s; 1 bánh xung ≤ 0.2 khớp J⁺ ≤ 0.6 % (≥ 0.4 thì trượt, như bản
  cũ); phanh / đảo chiều xung 1 chúi tối đa 1.18°, không lật; thanh ngang ở độ cao lidar / ống đồng chặn xe mới đúng
  vị trí tính trước (0.9225 / 2.926 m), xe cũ chui qua.
- 17/10/2026, máy "bạn bè" giả (`env -i`, chỉ ROS gốc + `ROS_DOMAIN_ID`): đủ topic mỗi xe; `cmd_vel`
  `[0.5, -0.5, -0.5, 0.5]` cho `phi` `[0.5, -0.5, -0.5, 0.5]`, `vel_robot` ≈ `[0.5, 0, 0]`; `[1.5, ...]` bị bỏ, `/rosout`
  báo lỗi; Ctrl+C host không sót tiến trình. Gói `mobile_ws` chạy được ở máy khác cùng LAN.

## Việc còn chờ

1. Lidar xe thật: cắm RPLIDAR C1 vào Pi, build `sllidar_ros2` trên Pi (frame `xe_that/lidar_quet`), vẽ bản đồ phòng
   thật bằng `ban_do.launch.py ten:=xe_that sim:=false` (domain 6).
2. Hai xe cùng tới một điểm (user chọn 20/10/2026): dựng tường Gazebo theo bản đồ phòng thật, mỗi xe tự định vị và
   tự đi; một lần bấm trên RViz gửi cho cả hai.
3. RViz (`rviz/xe.rviz`) mới kiểm bằng test YAML, chưa xem bằng mắt (máy không có Xvfb để chạy ẩn).
4. Đo/cân lại các SỐ TẠM, sửa `thong_so.yaml`.
5. Xác nhận chữ X trên xe thật bằng `cad/anh/tren.png`.
6. Thử với một bạn thật qua Tailscale (`docs/noi_tu_xa.md`); thử cầu `phi_d` với xe thật.
7. Gói `mobile_ws` gửi thầy chưa có tầng trên, lidar: xoá bản cũ rồi chạy lại `dong_goi.sh`.
8. Domain riêng (Headscale/Cloudflare): hỏi lại thầy "cloudfire" là gì.
