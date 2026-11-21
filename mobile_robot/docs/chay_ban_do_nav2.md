# Xe thật: vẽ bản đồ → dùng bản đồ mới → bấm RViz cho xe tự đi

Từng bước gõ lệnh (Pi nhà `rospi.local`, laptop cùng Wi-Fi, domain 6). Giải thích chi tiết: `xe_that.md` mục 6, 7.

Pi: `~/.bashrc` đã source ROS + domain 6, ssh vào là chạy được. Laptop: **mỗi terminal mới** gõ trước:

```bash
source ~/learnspaces/robot/mobile_robot/ros2/install/setup.bash && export ROS_DOMAIN_ID=6
```

## 1. Vẽ bản đồ (đẩy xe bằng tay)

**Pi, 1 terminal:** bật lidar, bỏ 90° phía sau xe (người đẩy đứng đó).

```bash
ssh pi@rospi.local
ros2 launch xe_that lidar.launch.py
```

⚠️ **Đừng chạy node motor** (`xe_that.launch.py`) lúc đẩy tay. Có 12V và node đang chạy thì L298N phanh bánh, đẩy rất nặng.

**Laptop, terminal 1:** RViz tự mở, bản đồ hiện dần.

```bash
ros2 launch xe_mecanum ban_do.launch.py ten:=xe_that sim:=false
```

**Đẩy xe:**

- **Không cần đi tới mọi chỗ** (C1 thấy xa tới 12 m). Cần đủ 3 điều:
  1. **Mọi mặt tường và đồ vật đều được "nhìn" ít nhất một lần.** Lidar không nhìn xuyên vật, nên sau tủ, gầm giường,
     góc khuất là vùng **xám** trên RViz. Đẩy xe vòng qua cho tới khi những vùng đó biến mất.
  2. **Mỗi hướng đều được quét.** Lúc vẽ, xe bỏ 90° phía sau, dây sau lidar còn che thêm, nên ở chỗ xuất phát xoay
     xe chậm một vòng.
  3. **Quay về chỗ xuất phát** và đi trùng một đoạn đầu để bản đồ khép vòng (slam_toolbox tự nắn lại chỗ lệch).
- Đường đẩy gợi ý cho phòng nhỏ: một vòng quanh giữa phòng, cách tường và đồ vật khoảng 0.5 m, rồi về chỗ cũ.
- **Đẩy chậm, quay thật chậm.** Không có encoder, vị trí xe chỉ tính từ lidar (rf2o). Đẩy hoặc quay nhanh làm tường
  bị **vẽ thành 2 nét**. Xe đứng yên thì bản đồ không cập nhật: phải đi 10 cm hoặc quay khoảng 11° mới thêm một lan quét.
- Lidar chỉ quét **một mặt phẳng ở độ cao ~13 cm**. Nó thấy chân bàn, chân ghế, chân giường, nhưng không thấy mặt bàn.
- Đồ hay bị dời (ghế, túi, dép) nên cất trước khi vẽ. Người cũng nên đứng sau xe, nếu không sẽ bị vẽ vào bản đồ.
- **Xong khi** trên RViz tường là các nét liền, gọn, và trong phòng không còn vùng xám.

**Laptop, terminal 2:** lưu khi bản đồ trên RViz đã đủ.

```bash
ros2 run nav2_map_server map_saver_cli -f ~/learnspaces/robot/mobile_robot/ros2/xe_mecanum/ban_do/phong_moi
```

- Lệnh tạo ra 2 file `phong_moi.yaml` và `phong_moi.pgm`.
- Nên đặt tên mới. Ghi `phong_lop` thì đè mất bản đồ lớp.

Lưu xong thì **Ctrl+C** laptop terminal 1, rồi Ctrl+C lidar trên Pi.

## 2. Dùng bản đồ mới

**Không cần build lại.** Bản đồ được chọn ở **đoạn cuối lệnh laptop terminal 1 của mục 3** (`dan_duong.launch.py`):

```bash
ros2 launch xe_mecanum dan_duong.launch.py ten:=xe_that sim:=false ban_do:=$HOME/learnspaces/robot/mobile_robot/ros2/xe_mecanum/ban_do/phong_moi.yaml
```

Phần `ban_do:=…` ở cuối lệnh là đường dẫn tới file `.yaml` vừa lưu ở mục 1. Lưu tên khác (ví dụ `phong_bep`) thì sửa đuôi thành `.../ban_do/phong_bep.yaml`. Muốn xem trước bản đồ (đen là tường,
trắng là chỗ trống, xám là chưa quét):

```bash
eog ~/learnspaces/robot/mobile_robot/ros2/xe_mecanum/ban_do/phong_moi.pgm
```

## 3. Đặt xe xuống, bấm trên RViz cho xe tự đi

**Pi, terminal 1:** lidar giữ cả vòng, vì lúc này không còn người đứng sau.

```bash
ssh pi@rospi.local
ros2 launch xe_that lidar.launch.py goc_bo_sau_do:=0
```

**Pi, terminal 2:** cắm pin 12V trước, rồi mở thêm một ssh.
`het_han:=0.5` nghĩa là mất lệnh 0.5 s (ví dụ Wi-Fi rớt) thì xe tự dừng.

```bash
ssh pi@rospi.local
ros2 launch xe_that xe_that.launch.py het_han:=0.5
```

**Laptop, terminal 1:**

```bash
ros2 launch xe_mecanum dan_duong.launch.py ten:=xe_that sim:=false ban_do:=$HOME/learnspaces/robot/mobile_robot/ros2/xe_mecanum/ban_do/phong_moi.yaml
```

**Thao tác trên RViz:**

1. **Đứng cách xe hơn 1 m** và chờ terminal laptop in `TIM THAY XE: x … y … huong …`, thường 2–5 s. Người đứng sát
   xe làm lidar thấy sai, dễ ra cảnh báo `MO HO`.
2. **Kiểm 2 giây, bình thường KHÔNG phải bấm gì:** node `tu_dinh_vi` đã tự làm đúng việc của nút 2D Pose Estimate
   (gửi vị trí + hướng tìm được cho AMCL). Chỉ nhìn xem các chấm lidar có nằm trùng lên tường đen của bản đồ không.
   - Trùng: sang bước 3.
   - Chỉ khi lệch hẳn, hoặc log báo `MO HO` (phòng có chỗ khác khớp gần bằng, node có thể chọn nhầm): bấm nút
     **2D Pose Estimate** trên thanh công cụ. Nhấn chuột trái vào chỗ xe đang đứng thật, **giữ chuột kéo về phía mũi
     xe**, rồi thả.
3. **Chọn đích:** bấm nút **Nav2 Goal**. Nhấn chuột trái vào điểm đích, giữ chuột kéo theo hướng muốn mũi xe quay tới
   lúc đến nơi, rồi thả. Xe tự tìm đường và chạy ở xung 0.2.
   - Đích phải nằm ở **ô trắng, cách tường khoảng 25 cm trở lên**. Bấm sát tường hoặc lên vật cản thì Nav2 báo
     "Failed to make progress".
   - **Lần đầu chọn đích gần, khoảng 0.5 m**, và để tay sẵn ở terminal motor trên Pi (Nav2 lái motor thật chưa có số đo).
4. **Hủy giữa chừng:** bấm **Cancel** ở bảng *Navigation 2* trong RViz, hoặc Ctrl+C terminal motor trên Pi. Ctrl+C là
   dừng chắc nhất.

**Tắt theo thứ tự:** motor trên Pi trước để xe đứng yên, rồi lidar, rồi laptop.

**Ghi số đo lần đầu:** dán băng keo đánh dấu chỗ đích. Đo xe dừng lệch bao nhiêu cm, mũi lệch bao nhiêu độ, có lắc
qua lại quanh đích không.
