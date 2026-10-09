# Chạy 2 terminal: Gazebo + IK vẽ chữ trên matplotlib

Terminal 1 mở Gazebo có cánh tay canhtay_nhom7. Terminal 2 chạy `dong_hoc_nguoc.py --ve`: tay trong Gazebo viết "TDBAO" từng mảnh, và **sau mỗi lần tay dừng** cửa sổ matplotlib 3D vẽ thêm đúng đoạn vừa đi.

Hai terminal phải có **cùng `ROS_DOMAIN_ID`** (canhtay_nhom7 dùng 2).

## Lần đầu: build gói ROS

Chỉ cần làm một lần, hoặc làm lại khi gói `ros2/canhtay_nhom7` thay đổi:

```bash
cd ~/learnspaces/robot/canhtay_nhom7/ros2
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

## Terminal 1: Gazebo

```bash
cd ~/learnspaces/robot/canhtay_nhom7/ros2
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=2 GZ_PARTITION=canhtay_nhom7_2
ros2 launch canhtay_nhom7 gazebo.launch.py
```

Đợi tới khi log in `Configured and activated arm_controller` và cửa sổ Gazebo hiện cánh tay. Launch tự cho Gazebo chạy (`-r`); nếu ai bấm tạm dừng thì bấm lại nút ▶ ở góc dưới trái.

Nếu Gazebo domain 2 đã được bật sẵn bằng `ket_noi_tu_xa/chay_may_robot.sh` thì bỏ qua terminal này.

## Terminal 2: IK + cửa sổ 3D

```bash
cd ~/learnspaces/robot/canhtay_nhom7/dong_hoc_nguoc
unset RMW_IMPLEMENTATION CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=2
python3 dong_hoc_nguoc.py --ve
```

Khi chạy, chương trình làm theo thứ tự:
1. In tóm tắt: các hằng số IK, 126 lệnh, 2588 điểm IK, góc khớp nhỏ nhất và lớn nhất.
2. Mở cửa sổ 3D.
3. Lệnh 0: đưa tay về trên điểm đầu chữ T (3 s).
4. Lệnh 1..125: mỗi mảnh gửi 1 lệnh, tay đi rồi dừng. Sau đó terminal in 3 dòng (đích, góc khớp, điểm Gazebo + sai số) và cửa sổ vẽ thêm vệt đỏ của mảnh đó.
5. Xong, in dòng `XONG: ...`. Cửa sổ vẫn mở để xoay xem; đóng cửa sổ thì chương trình thoát.

Cả lượt chạy mất khoảng 2.5 phút: tay di chuyển 79 s, phần còn lại là chờ tay dừng và vẽ.

**Chuột trong cửa sổ 3D:** kéo trái để xoay, kéo phải để phóng to/thu nhỏ, kéo giữa để dịch. Trong lúc tay chạy vẫn xoay được.

**Bấm vào điểm ở khung phải** (bấm rồi nhả chuột trái, không kéo) vào một chấm xanh hoặc đỏ. Mỗi chấm là chỗ tay dừng ở cuối một lệnh. Điểm được bấm sẽ được khoanh tròn đen. Ô chữ góc phải dưới hiện thông tin của điểm đó, và terminal cũng in ra y như vậy để chép lại:

```
lenh  15/125  vong  2  viet  cong bac 2   14 diem IK  t = 0.358 s
  mong muon (khai bao) ( 224.561,   27.227,   0.000) mm
  /tcp_pose doc ve     ( 224.560,   27.227,  -0.001) mm   sai so 0.0017 mm
  goc gui Gazebo  [  2.240,  46.732,  42.459,  61.808] do
                  [ 0.0391,  0.8156,  0.7411,  1.0787] rad   (q5 = q6 = 0)
```

- `lenh k/125`: lệnh thứ mấy, thuộc vòng nào, kiểu đoạn gì (viết / hạ / nhấc / đi);
- `mong muon (khai bao)`: toạ độ điểm cuối lệnh, lấy từ bảng `toa_do_tdbao.py`;
- `/tcp_pose doc ve`: toạ độ Gazebo đo được lúc tay đã dừng ở đó, kèm sai số. Nếu tay chưa chạy tới thì ghi `chua chay toi`;
- `goc gui Gazebo`: 4 góc khớp IK nằm ở điểm cuối bản tin `JointTrajectory` của lệnh đó, ghi cả độ lẫn rad (rad là số thật gửi đi), khớp 5 = khớp 6 = 0.

Một số chỗ có 2 lệnh dừng trùng điểm, ví dụ điểm hạ bút cũng là điểm cuối vòng viết. Khi đó ô chữ liệt kê cả 2 lệnh. Bấm ra chỗ trống thì bỏ chọn.

Cửa sổ chỉ tự nhảy lên trên cùng 2 lần: lúc mới mở và lúc chạy xong. Trong lúc tay chạy, chuyển sang terminal hay Gazebo thì cửa sổ nằm yên phía sau, không giành focus.

Muốn chạy lại thì gõ lại lệnh `python3 dong_hoc_nguoc.py --ve`. Tay đang ở cuối chữ cũng được, vì lệnh 0 tự đưa tay về điểm đầu.

Dừng giữa chừng: bấm Ctrl+C ở terminal 2. Tay chạy nốt mảnh đang đi rồi đứng yên.

## Kiểm nhanh khi không thấy gì

Mở thêm một terminal với cùng `source` và `export ROS_DOMAIN_ID=2`, rồi chạy:

```bash
ros2 topic hz /tcp_pose                              # phai ~1000 Hz
ros2 topic info /arm_controller/joint_trajectory     # Subscription count: 1 (node cong_lenh)
```

| Thấy | Nguyên nhân thường gặp |
|---|---|
| `KHONG GUI DUOC: khong ai nghe /arm_controller/joint_trajectory ...` | Gazebo chưa chạy xong, hoặc 2 terminal khác `ROS_DOMAIN_ID` |
| `KHONG GUI DUOC: chua nhan /tcp_pose ...` | Gazebo đang tạm dừng (bấm ▶), hoặc launch với `tcp_pose:=false` |
| `ros2 topic list` chỉ có `/parameter_events`, `/rosout` | còn `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` trong `.bashrc`: chạy `unset RMW_IMPLEMENTATION CYCLONEDDS_URI` rồi `ros2 daemon stop` |
| `DUNG GIUA CHUNG: lenh k: ... tay van chua dung` | Gazebo bị tắt hoặc treo giữa lúc chạy |
| Cửa sổ 3D không xoay được, có cảnh báo `Unable to import Axes3D` | máy có 2 bản matplotlib; `xem_3d.py` đã tự xử lý (hàm `nap_3d`). Vẫn lỗi thì chạy `python3 -c "import xem_3d"` để xem thông báo |
