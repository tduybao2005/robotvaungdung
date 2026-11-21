# Command

Ban tren may minh (laptop). Ban goc tren may host: `ubuntu@192.168.76.227:~/Desktop/mobile_ws/command.md`
(phan host + Pi giong het, ban nay them muc **Test tien / lui / tung banh** o cuoi).

```bash
ssh ubuntu@192.168.76.227      # may host lab X76Robotic (Gazebo xe1 + xe7, cau_phi_d)
ssh pi@rospi.local             # xe1 that, domain 58
ssh pi@rospi2.local            # xe7 that, domain 60
```

Domain (doi 03/11/2026). Domain 5 cu bi ~9 may trong lop dung chung (co may phat lien tuc [0,0,0,0] vao
/xe1/cmd_vel lam xe that giat) -> KHONG dung 5 / 6 nua.

| Xe | Mo phong (host) | Xe that (Pi) |
|---|---|---|
| xe1 | domain 57, Gazebo partition mac dinh | rospi.local - domain 58 |
| xe7 | domain 59, GZ_PARTITION=xe7_59 | rospi2.local - domain 60 |

Hai Gazebo cung chay tren may host nay -> Gazebo xe7 BAT BUOC co GZ_PARTITION rieng (thieu thi 2 Gazebo nghe chung,
lenh sinh / xoa xe7 co the roi vao world cua xe1).

# Xe 1 (xe1 - rospi, domain 57 / 58)

Moi terminal tren may host:

```bash
source /opt/ros/jazzy/setup.bash && source ~/Desktop/mobile_ws/install/setup.bash && export ROS_DOMAIN_ID=57
```

## Pi rospi (xe that) - domain 58

`~/.bashrc` tren Pi da `export ROS_DOMAIN_ID=58`, khong can export them.

```bash
ssh pi@rospi.local
ros2 node list                          # da co /xe_that/nut_xe_that thi node dang chay nen, KHONG launch them
ros2 launch xe_that xe_that.launch.py
```

## May host - domain 57

Terminal A - the gioi Gazebo:

```bash
ros2 launch xe_mecanum the_gioi.launch.py
```

Terminal B - sinh / xoa xe (chay xong la thoat):

```bash
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=san_phang entity_name:=xe1 file:=$(ros2 pkg prefix --share xe_mecanum)/urdf/xe_mecanum.sdf
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=san_phang entity_name:=xe1 file:=$(ros2 pkg prefix --share xe_mecanum)/urdf/xe_mecanum.sdf x:=0.0 y:=0.0 Y:=0.0
ros2 launch ros_gz_sim gz_remove_model.launch.py world:=san_phang entity_name:=xe1
```

Terminal C - cau ghep xe1 mo phong (domain 57) voi xe that (domain 58):

```bash
ros2 run xe_mecanum cau_phi_d --xe-mo-phong xe1 --domain-mo-phong 57 --domain-xe-that 58
```

## May gui lenh xe1 (laptop, ban be)

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=57 XE=xe1        # mo phong, qua cau toi xe that
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=58 XE=xe_that    # gui thang vao xe that
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.2, -0.2, -0.2, 0.2]}"   # tien 0.2
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"     # dung
```

# Xe 7 (xe7 - rospi2, domain 59 / 60)

Moi terminal xe7 tren may host (CO GZ_PARTITION):

```bash
source /opt/ros/jazzy/setup.bash && source ~/Desktop/mobile_ws/install/setup.bash && export ROS_DOMAIN_ID=59 GZ_PARTITION=xe7_59
```

## Pi rospi2 (xe that) - domain 60

`~/.bashrc` tren rospi2 da `export ROS_DOMAIN_ID=60`. Cung chuong trinh voi rospi (ban Pi truong), RIENG banh 1 va
banh 3 dao 2 chan trong `nut_xe_that.py` (bang GPIO o muc Test; ban truoc khi dao: `nut_xe_that.py.bak_truoc_doi_chan`).

```bash
ssh pi@rospi2.local
ros2 node list                          # da co /xe_that/nut_xe_that thi node dang chay, KHONG launch them
ros2 launch xe_that xe_that.launch.py
```

## May host - domain 59

Terminal D - the gioi Gazebo xe7:

```bash
ros2 launch xe_mecanum the_gioi.launch.py
```

Terminal E - sinh / xoa xe7 (chay xong la thoat):

```bash
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=san_phang entity_name:=xe7 file:=$(ros2 pkg prefix --share xe_mecanum)/urdf/xe_mecanum.sdf
ros2 launch ros_gz_sim gz_remove_model.launch.py world:=san_phang entity_name:=xe7
```

Terminal F - cau ghep xe7 mo phong (domain 59) voi xe that rospi2 (domain 60):

```bash
ros2 run xe_mecanum cau_phi_d --xe-mo-phong xe7 --domain-mo-phong 59 --domain-xe-that 60
```

## May gui lenh xe7 (laptop, ban be)

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=59 XE=xe7        # mo phong, qua cau toi rospi2
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=60 XE=xe_that    # gui thang vao rospi2
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.2, -0.2, -0.2, 0.2]}"   # tien 0.2
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"     # dung
```

# Test tien / lui / tung banh (ca 2 xe)

## 1. Chon xe (1 dong, trong terminal gui lenh)

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=57 XE=xe1        # xe1 mo phong -> qua cau toi rospi
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=58 XE=xe_that    # thang vao rospi (xe1 that)
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=59 XE=xe7        # xe7 mo phong -> qua cau toi rospi2
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=60 XE=xe_that    # thang vao rospi2 (xe7 that)
```

## 2. Luu y

- `-r 10 -t 20` = gui 10 tin/giay, 20 tin = 2 s; `-t 50` = 5 s. Thu tu banh trong `data`: 1 truoc-trai, 2 truoc-phai,
  3 sau-phai, 4 sau-trai; moi so trong -1..1.
- Xe GIU lenh cuoi toi khi co lenh moi -> moi khoi duoi day co dong `[0.0, 0.0, 0.0, 0.0]` (dung) ngay sau: dan CA
  KHOI (2 dong) vao terminal. Moi lan `ros2 topic pub` khoi dong mat ~1.3 s (do 03/11/2026), nen xe chay lau hon so
  giay ghi ~1.3 s.
- Xe that: thu o 0.2 (0.1 motor khong quay noi), cho trong phia truoc ~1 m hoac ke banh len.
- Dung ngay: `ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"`

## 3. Ca xe

```bash
# tien ~2 s
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.2, -0.2, -0.2, 0.2]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# lui ~2 s
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [-0.2, 0.2, 0.2, -0.2]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# tien ~5 s
ros2 topic pub -r 10 -t 50 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.2, -0.2, -0.2, 0.2]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# lui ~5 s
ros2 topic pub -r 10 -t 50 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [-0.2, 0.2, 0.2, -0.2]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung
```

## 4. Tung banh

Banh trai tien = so duong, banh phai tien = so am (quy uoc Gazebo: phi > 0 = banh quay nguoc kim dong ho nhin tu ngoai
vao banh).

```bash
# banh 1 truoc-trai TIEN
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.2, 0.0, 0.0, 0.0]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# banh 1 truoc-trai LUI
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [-0.2, 0.0, 0.0, 0.0]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# banh 2 truoc-phai TIEN
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, -0.2, 0.0, 0.0]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# banh 2 truoc-phai LUI
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.2, 0.0, 0.0]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# banh 3 sau-phai TIEN
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, -0.2, 0.0]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# banh 3 sau-phai LUI
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.2, 0.0]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# banh 4 sau-trai TIEN
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.2]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung

# banh 4 sau-trai LUI
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, -0.2]}"
ros2 topic pub -r 10 -t 10 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"      # dung
```

Chan GPIO len o moi lenh (day Pi truong, `note.md`) - banh quay sai chieu thi kiem day o chan nay. rospi2 DAO chan
banh 1 va 3 trong code (03/11/2026: cung code + cung GPIO ma lenh tien lam 2 banh nay quay lui -> lech o day motor):

| Banh | rospi (xe1) tien / lui | rospi2 (xe7) tien / lui |
|---|---|---|
| 1 truoc-trai | GPIO 27 / 17 | GPIO **17 / 27** |
| 2 truoc-phai | GPIO 6 / 5 | GPIO 6 / 5 |
| 3 sau-phai | GPIO 23 / 24 | GPIO **24 / 23** |
| 4 sau-trai | GPIO 16 / 26 | GPIO 16 / 26 |

## 5. Doc lai

```bash
ros2 topic echo --once /$XE/phi --field data          # xung dang cap 4 banh
ros2 topic echo --once /$XE/vel_robot --field data    # [x_dot, y_dot, theta_dot] m/s, m/s, rad/s
```
