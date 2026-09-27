# Kết nối ROS2 giữa 2 máy khác mạng (multi-machine discovery)

## NGUYÊN NHÂN GỐC (chốt) — đọc mục này trước tiên

`~/.bashrc` có dòng (thêm 20/09/2026 để tránh bị máy lạ cùng subnet đá
`/joint_states` giật khớp):

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Biến này **khoá cứng discovery chỉ trong 1 máy**, chặn đứng mọi kết nối ra
ngoài — bất kể `ROS_DOMAIN_ID` có khớp, RMW gì, mạng gì. Đây là lý do chính
khiến cả buổi test domain ID/ufw/multicast/subnet đều không thấy nhau, dù các
vấn đề phụ dưới đây cũng có thật (subnet đổi liên tục, AP isolation, multicast
DDS bị lọc riêng ở vài mạng) — chỉ là chúng không phải nguyên nhân *chính*.

**Cách dùng từ giờ**: giữ nguyên `LOCALHOST` làm mặc định an toàn hàng ngày
(dev 1 máy, tránh nhiễu từ máy lạ), chỉ bật "chế độ nhiều máy" khi thật sự cần
nối với máy khác, bằng 2 lệnh đã thêm vào `.bashrc`:

```bash
ros2-multi-on    # bật: CycloneDDS + peer list qua IP Tailscale (~/.config/ros2_multi/peers.xml)
ros2-multi-off   # tắt: quay lại FastRTPS + khoá 1 máy như cũ
```

Thêm máy mới cần nối (ví dụ máy thầy) → lấy IP Tailscale bằng `tailscale
status`, thêm 1 dòng `<Peer address="..."/>` vào
`~/.config/ros2_multi/peers.xml`, rồi `ros2-multi-on` lại.

**Nhớ**: RMW chỉ áp dụng lúc node khởi động — sau khi đổi chế độ phải tắt/mở
lại node (turtlesim, gazebo...) thì mới nhận cấu hình mới.

## Vì sao phải dùng Tailscale + peer list tường minh (không dựa multicast tự động)

`ROS_DOMAIN_ID` khớp nhau vẫn không thấy topic của nhau nếu hai máy nằm ở
**hai subnet khác nhau** (WiFi mesh hay đổi dải IP mỗi lần cấp lại DHCP, hoặc
một máy dùng WiFi một máy dùng dây LAN dải khác). RMW mặc định (FastRTPS)
discover nhau bằng **UDP multicast** (TTL=1) — không bao giờ vượt qua được
router sang subnet khác, dù domain ID đúng, dù ping được (ping là unicast, đi
qua router bình thường; multicast thì không).

Ngay cả khi cùng subnet, multicast vẫn không đáng tin cậy tuỳ mạng:
- Có mạng bật **AP/client isolation** (đã gặp ở `IUH - Wi-MESH`) → ARP giữa 2
  máy cùng AP còn fail (`Destination Host Unreachable`), chặn từ tầng L2.
- Có mạng không isolate, multicast test thô (`ros2 multicast send/receive`,
  group `225.0.0.0`) vẫn thông, nhưng **multicast group riêng của DDS**
  (`239.255.0.1`) lại bị switch/IGMP snooping lọc riêng — discovery thật vẫn
  fail dù test thô pass.

Fix: chuyển RMW sang **CycloneDDS**, cấu hình **unicast peer list** trỏ thẳng
IP **Tailscale** của nhau (Tailscale cho IP cố định, không phụ thuộc mạng
LAN/WiFi hiện tại đổi subnet liên tục, và bỏ qua hẳn mọi vấn đề multicast ở
trên vì không dựa vào multicast nữa).

## Các lệnh chẩn đoán đã dùng (để tra cứu khi gặp lại)

```bash
# domain id / RMW / localhost-only đang set gì (chạy đúng trong terminal sẽ dùng ros2)
printenv ROS_DOMAIN_ID
printenv ROS_LOCALHOST_ONLY
printenv RMW_IMPLEMENTATION

# ufw có đang chặn không
sudo ufw status verbose

# test multicast thô (khác port với DDS discovery thật, chỉ dùng loại trừ tầng mạng)
ros2 multicast receive      # máy A
ros2 multicast send         # máy B

# IP / subnet hiện tại của interface đang dùng
ip -4 addr show wlp2s0 | grep inet

# route thật sự đi hướng nào tới máy kia (lộ subnet khác nhau)
ip route get <ip_may_kia>

# liệt kê container + network mode (loại trừ do Docker cô lập network)
docker ps
docker inspect <container_id> --format='{{.HostConfig.NetworkMode}}'

# xem có bao nhiêu interface ảo (docker bridge/veth) đang làm phình gói discovery
ip -br link show

# daemon ros2 đang chạy domain/rmw nào
ps aux | grep ros2-daemon
ros2 daemon stop && ros2 daemon start

# ping qua Tailscale để xác nhận unicast route được
ip -4 addr show tailscale0 | grep inet     # lấy IP tailscale máy mình
ping -c 3 <ip_tailscale_may_kia>
```

## Cài CycloneDDS (chạy tay, cần sudo password — không chạy qua SSH non-interactive được)

```bash
# máy Jazzy
sudo apt install ros-jazzy-rmw-cyclonedds-cpp

# máy Humble
sudo apt install ros-humble-rmw-cyclonedds-cpp
```

## File cấu hình peer (mỗi máy 1 file, IP trỏ NGƯỢC sang máy kia)

`cyclonedds_peer.xml`:

```xml
<CycloneDDS>
  <Domain>
    <General>
      <Interfaces>
        <NetworkInterface name="tailscale0"/>
      </Interfaces>
    </General>
    <Discovery>
      <Peers>
        <Peer address="IP_TAILSCALE_MAY_KIA"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
```

(`NetworkInterfaceAddress` cũng chạy được nhưng bị báo deprecated — dùng
`<Interfaces><NetworkInterface name="..."/></Interfaces>` cho sạch log.)

## Set env + restart daemon (chạy trên từng máy, sau khi đã có file xml ở trên)

**Máy Jazzy (ví dụ IP tailscale máy kia = 100.90.117.125):**

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=20
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file:///duong/dan/toi/cyclonedds_peer.xml"
ros2 daemon stop
ros2 daemon start
```

**Máy Humble (ví dụ IP tailscale máy kia = 100.114.191.108):**

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file:///duong/dan/toi/cyclonedds_peer.xml"
ros2 daemon stop
ros2 daemon start
```

## Test xác nhận (đã chạy thật, thành công)

```bash
# máy Jazzy — chạy node test
ros2 run turtlesim turtlesim_node

# máy Humble — thấy topic chéo máy
ros2 topic list
# → /parameter_events /rosout /turtle1/cmd_vel /turtle1/color_sensor /turtle1/pose

# máy Humble — nhận dữ liệu thật (không chỉ discovery)
ros2 topic echo /turtle1/pose --once
# → x: 5.544..., y: 5.544..., theta: 0.0 ...
```

## Ghi chú

- `ros2 node list` qua daemon đôi khi lỗi `empty node name returned by the
  RMW layer` ngay sau khi vừa đổi RMW/domain — bug vặt của `ros2cli` daemon,
  không phải lỗi mạng. `ros2 topic list` / `ros2 topic echo` vẫn hoạt động
  đúng, cứ dùng hai lệnh đó để xác nhận thay vì `node list`.
- Set các biến `ROS_DOMAIN_ID` / `RMW_IMPLEMENTATION` / `CYCLONEDDS_URI`
  trong `.bashrc` nếu muốn khỏi phải export lại mỗi lần mở terminal mới.
- Cách này cần cả hai máy **cùng một Tailscale network (tailnet)**. Nếu máy
  còn lại (ví dụ máy thầy) chưa có Tailscale, phải cài + mời vào chung tailnet
  trước, hoặc thay `Peer address` bằng một IP nào khác mà hai máy unicast
  reach được ổn định.
