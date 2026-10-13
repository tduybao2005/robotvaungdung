# Nối từ xa vào thế giới xe mecanum (Tailscale)

Máy host là máy của bạn: chạy Gazebo với thế giới và 3 xe `robot1`, `robot2`, `robot3`. Bạn bè ở xa vào
chung mạng ảo **Tailscale** (miễn phí, không thuê VPS), rồi dùng `ros2 topic` điều khiển xe của mình.
Cách này dùng lại `ket_noi_tu_xa/mo_cho_ban.sh`, chạy được với các cánh tay từ 27/09/2026.

| Thế giới | `ROS_DOMAIN_ID` |
|---|---|
| xe mecanum (`robot1..3`) | **5** |
| (đã có) `canhtay_kit_v2` / `canhtay_nhom7` / CT3 | 1 / 2 / 3, 4 |

Phần dùng **domain riêng** chưa làm, xem cuối trang.

## Máy host (máy bạn)

**Làm một lần:**
1. Tailscale đã cài và đăng nhập (máy `ncd`, IP `100.114.191.108`). Để mời bạn bè:
   - vào trang quản trị Tailscale → **Users → Invite external users**;
   - máy mới vào thì duyệt ở trang **Machines**;
   - không dùng nút "Share" máy, vì ROS 2 cần gửi gói hai chiều (xem `ket_noi_tu_xa/README.md`).
2. Build gói:
   `cd ~/learnspaces/robot/mobile_robot/ros2 && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install`
3. Thêm vào `~/.bashrc`. Dùng hàm gõ tay thay vì đặt cố định `ROS_DOMAIN_ID=5`, vì máy này còn chạy cánh
   tay ở ID 1 và 2:
   ```bash
   source /opt/ros/jazzy/setup.bash
   # go 'xe_mecanum' de terminal nay vao the gioi xe mecanum (ROS_DOMAIN_ID 5)
   xe_mecanum() {
       unset ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_STATIC_PEERS
       export ROS_DOMAIN_ID=5 GZ_PARTITION=xe_mecanum_5 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
       source ~/learnspaces/robot/mobile_robot/ros2/install/setup.bash
   }
   ```
   Không đưa `mo_cho_ban.sh` vào `.bashrc`. Script đọc danh sách máy trong tailnet đúng lúc chạy, nên mỗi
   khi có máy mới vào thì phải chạy lại; `chay_host.sh` đã tự gọi nó.

**Mỗi lần mở cho bạn bè**, và mỗi khi có máy mới vào tailnet (Ctrl+C rồi chạy lại):
```bash
~/learnspaces/robot/mobile_robot/chay_host.sh                 # có cửa sổ Gazebo
~/learnspaces/robot/mobile_robot/chay_host.sh headless:=true  # chỉ server
```
- Dòng `[mo_cho_ban] ROS_DOMAIN_ID=5: gui discovery toi 100.x.x.x ...` phải có IP của máy bạn bè.
- Đợi terminal in đủ 3 dòng `Entity creation successful` rồi báo bạn bè vào.
- Thêm xe khi đang chạy, ở terminal khác: `xe_mecanum`, rồi
  `ros2 launch xe_mecanum sinh_xe.launch.py ten:=robot4 x:=0.6`.

## Máy bạn bè

Cần Ubuntu và ROS 2 **Humble** hoặc **Jazzy**. Không cần build gói nào, vì mọi topic dùng message chuẩn.

**Làm một lần:**
1. Cài Tailscale: `curl -fsSL https://tailscale.com/install.sh | sh`. Nhận lời mời rồi `sudo tailscale up`,
   đăng nhập đúng tài khoản được mời, đợi chủ máy duyệt. Kiểm tra: `tailscale ping 100.114.191.108`
   phải ra `pong`.
   - Windows chạy ROS trong WSL2 hoặc máy ảo: cài Tailscale **bên trong Ubuntu đó**, không chỉ trên Windows.
2. Thêm vào `~/.bashrc`:
   ```bash
   source /opt/ros/jazzy/setup.bash        # hoac /opt/ros/humble/setup.bash
   export ROS_DOMAIN_ID=5                  # the gioi xe mecanum tren may host
   # DE TRONG (khong dat) cac bien: RMW_IMPLEMENTATION, CYCLONEDDS_URI, ROS_LOCALHOST_ONLY,
   # ROS_AUTOMATIC_DISCOVERY_RANGE (LOCALHOST/OFF la khong thay may host)
   ```
3. Nhắn chủ máy chạy lại `chay_host.sh`, để máy host biết IP của bạn.

**Dùng:** mở terminal mới, gõ `ros2 topic list`. Lần đầu có thể trống; gõ lại sau vài giây sẽ thấy
`/robot1/...`. Mỗi người nhận một xe:
```bash
ros2 topic pub -r 10 /robot1/cmd_vel_robot geometry_msgs/msg/Twist "{linear: {x: 0.05, y: 0.0}, angular: {z: 0.0}}"
ros2 topic pub --once /robot1/cmd_phi std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"   # dung
ros2 topic echo /robot1/vel_global
```
Bảng topic đầy đủ ở `README.md`, mục Gazebo.

## Không thấy topic

Kiểm theo đúng thứ tự trong `ket_noi_tu_xa/README.md`, mục "Không thấy topic hoặc bị treo". Thay ID 2
bằng 5, và thay "chạy lại terminal Gazebo" bằng "chạy lại `chay_host.sh`".

## Domain riêng (chưa làm)

- **Headscale** (Tailscale tự host) trên máy host cần:
  - IP công khai, không bị CGNAT;
  - mở cổng router 443/TCP và 3478/UDP;
  - bản ghi DNS **không** bật proxy Cloudflare.

  Headscale không chạy sau Cloudflare Tunnel hay proxy Cloudflare (tài liệu Headscale, mục reverse proxy).
- Thầy có nhắc "cloudfire", có thể là Cloudflare. Hỏi lại thầy trước khi làm plan riêng cho phần này.
