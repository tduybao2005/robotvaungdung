# Lệnh chạy xe: quét bản đồ, lái phím, đặt đích

| Xe | Pi | Domain | Project trên laptop | Bản đồ |
|---|---|---|---|---|
| nhà | `rospi` | 6 | `mobile_robot` | `phong_nha_moi` |
| xe1 | `rospi` | 58 | `mobile_robot_truong` | `phong_xe1` |
| xe7 | `rospi2` | 60 | `mobile_robot_truong` | `phong_lop` |

Mỗi terminal laptop chạy đúng một dòng. Terminal chạy lệnh `ros2` phải mở **sau** khi đổi mạng. Namespace xe luôn là
`xe_that`.

```bash
cd ~/learnspaces/robot/mobile_robot && source ros2/install/setup.bash && export ROS_DOMAIN_ID=6 XE=nha BAN_DO=phong_nha_moi
cd ~/learnspaces/robot/mobile_robot_truong && source ros2/install/setup.bash && export ROS_DOMAIN_ID=58 XE=xe1 BAN_DO=phong_xe1
cd ~/learnspaces/robot/mobile_robot_truong && source ros2/install/setup.bash && export ROS_DOMAIN_ID=60 XE=xe7 BAN_DO=phong_lop
```

Xe mới chép code: kê bánh lên, thử từng phím rồi mới xuống sàn.

## 0. Kiểm USB 4G (Wi-Fi vẫn bật)

Cắm cáp, bật chia sẻ Internet qua USB trên điện thoại.

```bash
ip -br link | grep -E '^(enx|usb)'                                  # lấy tên giao diện, MAC có thể đổi
ping -c 3 -I <giao diện> 1.1.1.1
curl --interface <giao diện> -sI https://www.google.com | head -1
```

## 1. Lúc còn SSH được: chép code + khai hotspot cho Pi

```bash
./dong_bo_pi.py $XE --hotspot               # không thấy tên .local thì: ./dong_bo_pi.py $XE <IP Pi> --hotspot
ssh pi@rospi.local                          # xe7: pi@rospi2.local
sudo -v
sudo setsid ~/vao_hotspot.sh > /tmp/vao_hotspot.log 2>&1 < /dev/null &
exit
```

`dong_bo_pi.py` từ chối nếu sai máy (sai hostname hoặc domain), chưa ghi gì. `vao_hotspot.sh` chờ tối đa 5 phút.

Không SSH được để khai hotspot: tháo thẻ nhớ, cắm laptop, thêm file netplan vào partition `writable`, rồi cắm lại Pi:

```bash
F=/media/$USER/writable/etc/netplan/61-xe-lab.yaml
sudo tee $F > /dev/null <<'EOF'
network:
  version: 2
  wifis:
    wlan0:
      dhcp4: true
      access-points:
        "xe_lab":
          password: "<mật khẩu hotspot>"
EOF
sudo chmod 600 $F
```

Bật hotspot (bước 2) rồi mới cấp nguồn Pi. Pi tự chọn một trong các Wi-Fi đã khai: `./hotspot_laptop.sh ip` có Pi thì
chạy `./dong_bo_pi.py $XE <IP Pi>` qua hotspot; không có thì Pi đã vào Wi-Fi cũ, tắt hotspot rồi SSH qua Wi-Fi cũ.

## 2. Bật hotspot

```bash
./hotspot_laptop.sh bat                     # lần đầu hỏi mật khẩu, nhập giống bước 1
./hotspot_laptop.sh ip                      # chờ Pi hiện ra, IP dạng 10.42.0.x
ssh -o HostKeyAlias=rospi.local pi@<IP Pi>  # xe7: HostKeyAlias=rospi2.local
ros2 daemon stop
```

Sau 5 phút Pi không vào: `./hotspot_laptop.sh tat`, chờ Pi về mạng cũ (rút nguồn nếu cần), SSH lại, chạy lại
`vao_hotspot.sh`, rồi `./hotspot_laptop.sh bat 2g`. Máy bạn không thấy mạng 5 GHz cũng dùng `bat 2g`. Vẫn không được
thì bỏ hotspot, rút nguồn Pi bật lại rồi dùng Wi-Fi lớp, các bước sau giữ nguyên.

## 3. Bật lidar + motor

```bash
~/chay_xe.sh                                # trên Pi; chạy nền, ssh đứt vẫn chạy. Log: ~/chay_xe.log
ros2 launch xe_that chay_xe.launch.py       # hoặc: trên Pi, chạy trong terminal ssh, Ctrl+C là tắt
ros2 topic hz /xe_that/scan_pi              # trên laptop, gần 10 Hz thì Ctrl+C
```

Cả hai cách cùng bật lidar (giữ cả vòng) + motor (mất lệnh 0.5 s thì dừng). Đang chạy cách này mà bật cách kia thì
launch từ chối. Wi-Fi của Pi đang tiết kiệm pin thì launch cảnh báo; tắt vĩnh viễn một lần từ laptop:
`./dong_bo_pi.py $XE --tat-tiet-kiem-wifi`, rồi khởi động lại Pi.

## 4. Quét bản đồ

```bash
ros2 launch xe_mecanum ban_do.launch.py ten:=xe_that sim:=false
```

## 5. Mở app (terminal khác)

```bash
ros2 run xe_mecanum app_xe --ros-args -p ten:=xe_that
```

| Phím / chuột | Tác dụng |
|---|---|
| ↑ ↓ hoặc W S | tiến, lùi (giữ để chạy, nhả là dừng) |
| ← → hoặc A D | xoay đầu |
| `+` `-` hoặc thanh tốc độ | tốc độ động cơ 15–50 %, mặc định 20 % |
| Space | dừng + huỷ đích |
| Esc | huỷ chọn đích |
| Chuột trái | đặt đích: giữ, kéo theo hướng rồi thả; hoặc bấm điểm rồi bấm hướng |
| Kéo chuột phải / giữa, lăn | di bản đồ, zoom |

Rời cửa sổ app (Alt+Tab) là xe dừng. Bấm phím chạy khi đang có đích thì đích bị huỷ. Đi chậm, xoay nhấp từng đoạn ngắn
kẻo tường thành 2 nét.

## 6. Lưu bản đồ (terminal khác, trước khi tắt lệnh quét)

```bash
ros2 run nav2_map_server map_saver_cli -f ros2/xe_mecanum/ban_do/$BAN_DO
```

Quét lại phòng lớp thì đổi `BAN_DO` sang tên mới, kẻo đè `phong_lop`.

## 7. Dẫn đường

Ctrl+C lệnh quét trước, app giữ nguyên. Xe đặt ở đâu cũng được, tự tìm vị trí (log `TIM THAY XE`). Bản đồ lớp là
`phong_lop`.

```bash
ros2 launch xe_mecanum dan_duong.launch.py ten:=xe_that sim:=false ban_do:=$PWD/ros2/xe_mecanum/ban_do/$BAN_DO.yaml
```

Kéo chuột trên app để đặt đích, ô đích phải là ô trắng. Nav2 luôn chạy xung 0.2, thanh tốc độ chỉ tác động lên lái phím.

## 8. Tắt

```bash
~/chay_xe.sh tat                            # trên Pi (bật bằng ros2 launch thì Ctrl+C)
./hotspot_laptop.sh tat                     # laptop, Wi-Fi tự về mạng cũ
```

Khởi động lại Pi là Pi về Wi-Fi cũ.

## Bạn bè

Vào `xe_lab` rồi mới chạy code (node khởi động trước khi đổi mạng thì không thấy xe).

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=58     # xe7: 60
ros2 daemon stop                                                # bỏ daemon còn nhớ mạng cũ
ros2 topic echo /xe_that/pose_ban_do --field data               # [x, y, theta] m, m, rad trên bản đồ, 10 Hz
```

- Lidar đứt thì `pose_ban_do` ngừng phát. Không còn nhận được tọa độ thì gửi 0.
- Gửi `/xe_that/cmd_vel` (`Float64MultiArray [u1..u4]`, −1..1) đều từ 5 Hz trở lên: motor mất lệnh 0.5 s là dừng.
- Hoặc gửi `/xe_that/vrobot` (`Float64MultiArray [x_dot, y_dot, theta_dot]`), cần laptop đang chạy `dan_duong` /
  `dieu_khien`. Gói gửi bạn bè: `topic_xe_that.zip` (`./dong_goi_thay.sh` trong `mobile_robot_truong`).
- Máy vào hotspot không ra được web, thoát `xe_lab` là có lại internet.
