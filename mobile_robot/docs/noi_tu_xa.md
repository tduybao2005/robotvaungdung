# Nối từ xa vào thế giới xe mecanum (Tailscale)

Máy host là máy của bạn: chạy Gazebo với **thế giới trống** (chỉ có sàn). Bạn bè ở xa vào
chung mạng ảo **Tailscale** (miễn phí, không thuê VPS), rồi dùng `ros2 topic` điều khiển xe của mình.
Cách này dùng lại `ket_noi_tu_xa/mo_cho_ban.sh`, chạy được với các cánh tay từ 27/09/2026.

| Thế giới | `ROS_DOMAIN_ID` |
|---|---|
| xe mecanum | **5** |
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
- **Chỉ máy host sinh xe** (bạn bè không sinh được), terminal khác: lệnh có sẵn của `ros_gz_sim` (xem
  `mo_phong.md`), vd `... entity_name:=an x:=1.0 y:=0.0 Y:=1.5708`. Báo tên xe cho bạn.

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

**Dùng:** nhờ chủ máy host sinh xe cho mình (vd tên `an`). Mở terminal mới, gõ `ros2 topic list`; lần đầu có
thể trống, gõ lại sau vài giây sẽ thấy `/an/cmd_vel`, `/an/pose`... Điều khiển (4 bánh, mỗi số trong -1..1):
```bash
ros2 topic pub --once /an/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.5, -0.5, -0.5, 0.5]}"   # tien
ros2 topic pub --once /an/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"     # dung
ros2 topic echo /an/pose --field data
```
Lệnh đầy đủ và bảng topic ở `mo_phong.md`.

## Sinh xe (chỉ máy host)

Bạn bè **không** sinh/xóa xe được: không còn topic `/sinh_xe`, `/xoa_xe`, và Gazebo của host chỉ nghe localhost
(`GZ_IP=127.0.0.1`). Chủ máy host sinh xe bằng lệnh có sẵn của `ros_gz_sim` (mục Máy host) rồi báo tên xe cho từng bạn.
Tên xe: chữ cái đầu rồi chữ/số/`_` (vd `an`, `binh2`).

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
