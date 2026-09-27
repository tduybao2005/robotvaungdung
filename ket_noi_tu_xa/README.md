# Cho bạn bè nối vào 2 cánh tay từ xa (Tailscale) hoặc cùng LAN

| Cánh tay | `ROS_DOMAIN_ID` |
|---|---|
| `canhtay_moi` (gói `canhtay_kit`) | **1** |
| `canhtay_nhom7` | **2** |

**Bạn bè chỉ cần vào tailnet rồi `export ROS_DOMAIN_ID=...`**, không cài script, không sửa `.bashrc`.

Cách hoạt động:
- Cùng LAN: các máy tự thấy nhau bằng multicast, như mặc định của ROS 2.
- Qua Tailscale: Tailscale không chuyển multicast, nên máy bạn bè không tự thấy máy robot. Vì vậy
  Gazebo trên máy robot chạy kèm `mo_cho_ban.sh`. Script lấy IP mọi máy trong tailnet
  (`tailscale status`), rồi các node của máy robot tự gửi thông báo tìm nhau (discovery) thẳng tới
  từng IP đó, 3 giây một lần.

**Không ảnh hưởng LAN:** máy robot vẫn phát multicast y như cũ, chỉ gửi thêm tới các IP Tailscale.
Máy bạn bè không bị đổi gì, nên dùng Tailscale của người khác hay mạng LAN khác vẫn như bình thường.

## Phía máy robot (máy của bạn)

**Làm một lần:**
1. Tailscale đã cài và đăng nhập sẵn (máy `ncd`, IP `100.114.191.108`).
2. Mời bạn bè vào tailnet: trang quản trị Tailscale → **Users → Invite external users**, nhập email.
   Máy mới vào thì duyệt ở trang **Machines**.
   - Không dùng nút "Share" máy: máy được chia sẻ không tự gửi gói sang máy người nhận được, mà ROS 2
     cần gửi hai chiều.

**Mỗi lần cho bạn bè vào**, và **mỗi khi có máy mới vào tailnet**: mở 2 terminal mới, mỗi terminal dán
một khối. Đang chạy rồi thì Ctrl+C rồi chạy lại.

```bash
# Terminal 1 - canhtay_moi (ROS_DOMAIN_ID=1)
export ROS_DOMAIN_ID=1 GZ_PARTITION=canhtay_moi
source /opt/ros/jazzy/setup.bash && source /home/ncd/learnspaces/robot/ros2_ws/install/setup.bash
source /home/ncd/learnspaces/robot/ket_noi_tu_xa/mo_cho_ban.sh
ros2 launch canhtay_kit gazebo.launch.py bang:=false
```

```bash
# Terminal 2 - canhtay_nhom7 (ROS_DOMAIN_ID=2)
export ROS_DOMAIN_ID=2 GZ_PARTITION=canhtay_nhom7
source /opt/ros/jazzy/setup.bash && source /home/ncd/learnspaces/robot/canhtay_nhom7/ros2/install/setup.bash
source /home/ncd/learnspaces/robot/ket_noi_tu_xa/mo_cho_ban.sh
ros2 launch canhtay_nhom7 gazebo.launch.py
```

- Dòng `[mo_cho_ban] ROS_DOMAIN_ID=...: gui discovery toi 100.x.x.x ...` phải có IP Tailscale của máy
  bạn bè. Script chỉ đọc danh sách máy lúc khởi động, nên máy nào vào tailnet sau đó thì phải chạy lại
  terminal.
- Đợi khoảng 10–15 giây, tới khi terminal in `Configured and activated arm_controller`, rồi báo bạn bè
  vào. Tắt: Ctrl+C trong từng terminal.
- **Phải có `GZ_PARTITION` khác nhau**: thiếu nó thì 2 Gazebo trên cùng máy thả nhầm robot vào thế
  giới của nhau (terminal kia báo đỏ `Could not contact service /controller_manager/...`).
- `bang:=false`: không mở bảng chỉnh khớp của `canhtay_moi`, để không ai ở máy robot vô tình gửi lệnh
  đè lên lệnh của bạn bè.
- Dùng terminal mới, chưa gõ `ros2-multi-on`.

Không muốn tự mở terminal thì dùng script, đã kèm sẵn `mo_cho_ban.sh`:
- `./chay_may_robot.sh mo_terminal`: tự mở 2 cửa sổ.
- `./chay_may_robot.sh bat` / `trang_thai` / `tat`: chạy nền, log ở `/tmp/canhtay_may_robot/`.

Đừng vừa chạy script vừa mở terminal tay cùng một ID.

## Phía máy bạn bè

Cần ROS 2 **Humble** hoặc **Jazzy**.

**Làm một lần:**
1. Cài ROS 2 và Tailscale. Nhận lời mời rồi `sudo tailscale up`, đăng nhập đúng tài khoản được mời,
   chọn tailnet `t.dbao.ron@gmail.com`, đợi chủ máy duyệt. Kiểm tra:
   `tailscale ping 100.114.191.108` phải ra `pong from ncd`.
2. Nhắn chủ máy chạy lại 2 terminal Gazebo (để máy robot biết IP của mình).

**Mỗi terminal:**
```bash
source /opt/ros/humble/setup.bash       # hoac jazzy; bo qua neu .bashrc da co dong nay
export ROS_DOMAIN_ID=2                  # 2 = canhtay_nhom7, 1 = canhtay_moi
ros2 topic list
```

Lần gõ đầu có thể chưa thấy gì, vì daemon nền của `ros2` vừa bật và máy robot 3 giây mới gửi một lần.
Gõ lại sau vài giây là thấy `/arm_controller/joint_trajectory`, `/joint_states`, `/tcp_pose`. Sau đó:

```bash
ros2 topic echo /tcp_pose
ros2 topic echo /joint_states
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.3, 0.2, -0.3, -0.5, 0.0, 0.0], time_from_start: {sec: 2}}]}"
```

Mọi lệnh điều khiển gửi đủ 6 tên khớp, khớp 5 và 6 luôn 0. Thêm lệnh: `canhtay_nhom7/command_check_topic.md`.
Nhiều người cùng một ID là **cùng điều khiển một cánh tay**, lệnh người sau đè lệnh người trước.

## Không thấy topic hoặc bị treo, kiểm theo thứ tự

1. Gõ lại `ros2 topic list` sau 3–5 giây.
2. `tailscale ping 100.114.191.108` không trả lời: máy chưa vào đúng tailnet `t.dbao.ron@gmail.com`,
   hoặc chủ máy chưa duyệt.
3. Máy robot chưa chạy lại terminal Gazebo sau khi máy bạn vào tailnet: dòng `[mo_cho_ban]` trong
   terminal Gazebo phải có IP của máy bạn (`tailscale ip -4` trên máy bạn).
4. Máy bạn phải dùng DDS mặc định (Fast DDS). Gõ `env | grep -E "RMW|CYCLONE|ROS_LOCALHOST|DISCOVERY_RANGE|STATIC_PEERS|FASTRTPS"`,
   các biến sau phải trống:
   - `RMW_IMPLEMENTATION` (hoặc bằng `rmw_fastrtps_cpp`)
   - `CYCLONEDDS_URI`
   - `ROS_LOCALHOST_ONLY=1`
   - `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` hoặc `OFF`

   Có dòng nào thì `unset` nó trong terminal, hoặc comment dòng đó trong `~/.bashrc`. Ai từng dán
   `source ~/ket_noi_robot.sh ...` (cách cũ) vào `.bashrc` thì xoá dòng đó.
5. `ros2 topic list` bị treo: daemon nền của `ros2` còn sót, sinh ra từ cấu hình khác (vd CycloneDDS
   cũ) hoặc từ trước khi bật Tailscale. Chạy `pkill -9 -f ros2cli.daemon` rồi gõ lại. Gặp thật
   27/09/2026: daemon CycloneDDS cũ làm `ros2 topic list` treo, và cả `ros2 daemon stop` cũng treo.
6. Ping được mà vẫn không thấy: chạy `sudo ufw allow in on tailscale0` trên máy robot, và trên máy bạn
   nếu có bật ufw. Lệnh này chỉ mở phía Tailscale, không đụng LAN.
7. Máy bạn dùng WSL2 trên Windows: chế độ mạng mặc định (NAT) chặn gói từ máy robot đi vào. Cần WSL2
   chế độ "mirrored" hoặc Ubuntu cài thẳng.

Humble nối với máy robot Jazzy thỉnh thoảng in `sequence size exceeds remaining buffer`. Cảnh báo này
vô hại, dữ liệu vẫn về đủ.

## Đã kiểm thử (27/09/2026)

- **Container Humble và Jazzy giả máy ở xa**, chặn multicast trong container để giống Tailscale.
  Bên container chỉ `export ROS_DOMAIN_ID` rồi `ros2 topic list`:
  - Máy robot không có `mo_cho_ban.sh`: không thấy gì.
  - Có `mo_cho_ban.sh`: thấy topic. Humble lần gõ đầu trống, lần hai thấy. `ros2 topic echo` không ghi
    kiểu vẫn ra dữ liệu.
  - Bên container chạy trước 6 node, node thứ 7 vẫn thấy.
- **Gazebo `canhtay_nhom7` thật** (domain thử 78), thử từ container và từ máy thật của một bạn:
  - Thấy đủ 3 topic.
  - `/tcp_pose` = (0.03324, 0.01843, 0.42823).
  - Gửi lệnh thì khớp 1 tới 0.3 rad, khớp 4 tới −0.5 rad; đọc lại `/joint_states` đúng.
- **Máy thật của một bạn** (Humble, VirtualBox, trong tailnet), ép Fast DDS phía bạn chỉ dùng
  `tailscale0`: không có `mo_cho_ban.sh` thì không nhận, có thì nhận được dữ liệu. Máy này cùng LAN
  với máy robot nên phải ép như vậy, không thì nó thấy qua LAN.
- **LAN không đổi:**
  - Một máy LAN giả không tự phát multicast và không có trong danh sách IP vẫn thấy máy robot. Nghĩa là
    máy robot vẫn phát multicast như cũ.
  - Terminal khác trên máy robot không source script vẫn thấy.
