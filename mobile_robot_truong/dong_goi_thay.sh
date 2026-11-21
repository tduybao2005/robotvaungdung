#!/usr/bin/env bash
# DONG GOI gui thay + ban be (07/11/2026). Chay tu mobile_robot_truong (chan GPIO xe1 / xe7, ./tao_ban_truong.py):
#   ./dong_goi_thay.sh                              # ~/Desktop/xe_mecanum_ws(.zip) + ~/Desktop/topic_xe_that(.zip)
#   ./dong_goi_thay.sh /duong/dan/xe_mecanum_ws     # thu muc khac; goi ban be nam canh: <cha>/topic_xe_that
# Goi thay: src/ (xe_mecanum, xe_that, rf2o_laser_odometry) + install/ dung san (colcon build, KHONG symlink) + DUNG
# mot command.md, khong .sh / README / mat khau nao khac. Thay giai nen vao ~/Desktop: duong dan trong install/ viet
# theo $HOME/Desktop/xe_mecanum_ws. Goi ban be: chep goi_gui_ban/topic_xe_that (README cau truc topic + 3 msg).
# Mot trong cac dich da co thi dung, KHONG ghi de.
set -euo pipefail
GOC=$(cd "$(dirname "$0")" && pwd)
DICH=$(realpath -m "${1:-$HOME/Desktop/xe_mecanum_ws}")
CHA=$(dirname "$DICH")
TEN=$(basename "$DICH")
BAN=$CHA/topic_xe_that
CHUAN='$HOME/Desktop/xe_mecanum_ws'          # chu $HOME de nguyen: script setup cua colcon tu mo ra luc source

grep -q "^CHO_PHEP = ('xe1', 'xe7')$" "$GOC/dong_bo_pi.py" || {
    echo "DỪNG: chạy từ mobile_robot_truong (bản này không có chân GPIO xe1 / xe7)"; exit 1; }
for x in "$DICH" "$CHA/$TEN.zip" "$BAN" "$BAN.zip"; do
    [ ! -e "$x" ] || { echo "DỪNG: $x đã có - xoá hoặc chọn chỗ khác, KHÔNG ghi đè"; exit 1; }
done

echo "== chép src vào $DICH"
mkdir -p "$DICH/src"
BO=(--exclude=__pycache__ --exclude=.pytest_cache --exclude=.git)
# bo test/ nhu dong_bo_pi.py chep len Pi: test can ca repo, va co chu password / SSHPASS (kiem hotspot, ssh)
tar -C "$GOC/ros2" "${BO[@]}" --exclude=xe_mecanum/test --exclude=xe_that/test -cf - xe_mecanum xe_that |
    tar -C "$DICH/src" -xf -
tar -C "$GOC/ros2/ben_ngoai" "${BO[@]}" -cf - rf2o_laser_odometry | tar -C "$DICH/src" -xf -

echo "== colcon build (chi /opt/ros/jazzy, khong workspace nao khac)"
# -ffile-prefix-map: __FILE__ trong log rclcpp cua rf2o ghi src/... thay vi duong dan may nay (khong sed duoc file nhi
# phan: chuoi ngan hon lam hong file)
(cd "$DICH" && env -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u COLCON_PREFIX_PATH -u PYTHONPATH \
    bash -c 'source /opt/ros/jazzy/setup.bash && colcon build --event-handlers console_cohesion- \
             --cmake-args "-DCMAKE_CXX_FLAGS=-ffile-prefix-map=$1/=" "-DCMAKE_C_FLAGS=-ffile-prefix-map=$1/="' _ "$DICH")
rm -rf "$DICH/build" "$DICH/log"
# .pyc ghi duong dan luc build; may thay tu dich lai khi chay
find "$DICH/install" -name __pycache__ -type d -prune -exec rm -rf {} +

echo "== doi duong dan build $DICH -> $CHUAN (chi file chu)"
{ grep -rlIF "$DICH" "$DICH/install" || true; } | while IFS= read -r f; do
    sed -i "s|$DICH|$CHUAN|g" "$f"
    echo "   ${f#"$DICH"/}"
done
if grep -rlF "$HOME/" "$DICH/install"; then
    echo "DỪNG: install/ còn đường dẫn của máy này (liệt kê ở trên)"; exit 1
fi

cat > "$DICH/command.md" <<'EOT'
# Lệnh chạy xe

Laptop và Pi cùng vào Wi-Fi `X7.6 Robotic Vision`.

## Pi

```bash
ssh pi@rospi2.local                          # xe7; xe1: ssh pi@rospi.local
ros2 launch xe_that chay_xe.launch.py        # điều khiển trên RViz: chạy kèm launch laptop bên dưới
ros2 launch xe_that vrobot.launch.py         # phần của các bạn: KHÔNG Nav2, laptop không chạy gì
```

- Chạy 1 trong 2 launch (launch sau tự dừng và báo), Ctrl+C là tắt.

## Laptop

Giải nén `xe_mecanum_ws.zip` vào `~/Desktop`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/Desktop/xe_mecanum_ws/install/setup.bash
ros2 launch xe_mecanum dieu_khien.launch.py              # xe7
ros2 launch xe_mecanum dieu_khien.launch.py xe:=xe1      # xe1
```

- Chạy 1 dòng, đúng xe đang bật launch trên Pi.
- Đợi log `TIM THAY XE` rồi đặt đích bằng nút **2D Goal Pose** trên RViz: bấm điểm rồi kéo chọn hướng. Đích phải là ô
  trắng.
- Chữ x, y, theta nổi trên xe trong RViz là tọa độ hiện tại của xe.
- Cửa sổ matplotlib: bấm chuột trái lên bản đồ ra tọa độ (x, y).
- Launch báo thiếu gói thì chạy đúng dòng `sudo apt install …` nó in ra, rồi chạy lại launch.
EOT

echo "== goi ban be $BAN"
cp -r "$GOC/goi_gui_ban/topic_xe_that" "$BAN"

# LICENSE GPL cua rf2o phai giu nguyen khi phat lai, co cau "no special password or key"
if grep -rIil "sshpass\|password\|mật khẩu" "$DICH" "$BAN" | grep -vxF "$DICH/src/rf2o_laser_odometry/LICENSE"; then
    echo "DỪNG: có chữ mật khẩu trong gói (liệt kê ở trên)"; exit 1
fi
(cd "$CHA" && zip -qr "$TEN.zip" "$TEN" && zip -qr topic_xe_that.zip topic_xe_that)
echo "== xong: $CHA/$TEN.zip ($(du -sh "$CHA/$TEN.zip" | cut -f1)), $BAN.zip"
unzip -Z1 "$CHA/$TEN.zip" | cut -d/ -f2 | sort -u
unzip -Z1 "$BAN.zip"
