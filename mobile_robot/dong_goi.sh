#!/usr/bin/env bash
# DONG GOI mo phong Gazebo xe mecanum + script tu dong thanh MOT thu muc workspace (mac dinh ~/Desktop/mobile_ws)
# de chep sang may host khac (khong can repo, khong can FreeCAD). Tren may dich chi can ROS 2 Jazzy + ros-gz + colcon.
#
#   ./mobile_robot/dong_goi.sh                    # tao ~/Desktop/mobile_ws
#   ./mobile_robot/dong_goi.sh /duong/dan/khac    # thu muc khac
# Sau do: chep thu muc sang may host, roi tren may do:  cd mobile_ws && colcon build   (lenh chay: command.md)
set -e
GOC=$(cd "$(dirname "$0")/.." && pwd)
DICH=${1:-$HOME/Desktop/mobile_ws}
M=$GOC/mobile_robot
[ -d "$DICH" ] && { echo "$DICH da co - xoa hoac chon ten khac, KHONG ghi de"; exit 1; }
mkdir -p "$DICH/src"
tar -C "$M/ros2" --exclude=__pycache__ --exclude=.pytest_cache -cf - xe_mecanum | tar -C "$DICH/src" -xf -
# CHI 1 file lenh (user 17/10/2026): Pi + 3 terminal may host; khong de README/huong dan nao khac trong goi
# (tranh lo so lieu xe, IP, duong dan may minh).
cat > "$DICH/command.md" <<'EOT'
# Command

Moi terminal tren may host:

```bash
source /opt/ros/jazzy/setup.bash && source ~/Desktop/mobile_ws/install/setup.bash && export ROS_DOMAIN_ID=5
```

## Pi (xe that)

```bash
ssh pi@rospi.local
ros2 launch xe_that xe_that.launch.py
```

## May host

Terminal A - the gioi Gazebo:

```bash
ros2 launch xe_mecanum the_gioi.launch.py
```

Terminal B - sinh / xoa xe (chay xong la thoat):

```bash
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=san_phang entity_name:=xe1 file:=$(ros2 pkg prefix --share xe_mecanum)/urdf/xe_mecanum.sdf
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=san_phang entity_name:=xe2 file:=$(ros2 pkg prefix --share xe_mecanum)/urdf/xe_mecanum.sdf x:=0.6 y:=0.0 Y:=1.5708
ros2 launch ros_gz_sim gz_remove_model.launch.py world:=san_phang entity_name:=xe1
```

Terminal C - cau ghep xe1 mo phong voi xe that:

```bash
ros2 run xe_mecanum cau_phi_d --xe-mo-phong xe1
```
EOT
echo "da dong goi: $DICH"; (cd "$DICH" && find . -maxdepth 2 | sort | head -30; du -sh .)
