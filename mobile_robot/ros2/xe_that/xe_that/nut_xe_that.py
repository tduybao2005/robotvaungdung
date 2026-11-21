"""Node xe mecanum THAT (Pi 4 + 2 mach L298N), viet GAN GIONG ros2/xe_that/test.py (code mau cua thay) nhat co the:
chan, banh(), control() y nhu test.py; phi_d KHONG viet san ma lay tu gia tri publish vao /<ten>/cmd_vel, roi vong
lap while goi control(phi_d[0], phi_d[1], phi_d[2], phi_d[3]) nhu test.py.

Topic giong Gazebo (xe_mecanum/config/topic.yaml - test kiem):
  NHAN  cmd_vel   Float64MultiArray [phi1..phi4] xung 4 banh -1..1 (1 = 100% PWM); thu tu 1 truoc-trai, 2 truoc-phai,
                  3 sau-phai, 4 sau-trai. Sai so phan tu / NaN / co so ngoai -1..1 -> BO ca lenh, bao loi, giu lenh cu.
  PHAT  phi       [phi1..phi4] xung dang cap cho 4 banh
        vel_robot [x_dot_R, y_dot_R, theta_dot] m/s, m/s, rad/s - CUNG DON VI Gazebo phat (ban be doi ra % xung
                  giong het: 100% = [1.00008 m/s, 1.00008 m/s, 7.4494 rad/s]). Xe that khong co cam bien nen tinh
                  tu phi_d bang dong hoc thuan (test so voi xe_mecanum/dong_hoc.py vr_tu_phi). Pi KHONG can goi Gazebo.
Lenh duoc GIU toi khi co lenh moi. Tat node (Ctrl+C) -> dung motor.
"""
import math
import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64MultiArray


class PWMGia:
    """gia_lap:=true - thay PWMLED, khong cham GPIO (chay thu tren may khong co Pi)."""

    def __init__(self, pin, frequency=100):
        self.pin, self.frequency, self.value = pin, frequency, 0.0

    def close(self):
        self.value = 0.0


if os.environ.get('XE_GIA_LAP') == 'true':
    PWMLED = PWMGia
else:
    from gpiozero import PWMLED

# in1..in4 = banh 1..4 THEO THU TU GAZEBO (1 truoc-trai, 2 truoc-phai, 3 sau-phai, 4 sau-trai) de control() cua
# thay dung chieu (bang day: mobile_robot/docs/xe_that.md muc 2). User thu motor 17/10/2026: cau H SAU chay 2 banh TRUOC, cau H TRUOC chay 2 banh SAU.
in1_a = PWMLED(13)   # cau H sau in2   - banh 1 truoc-trai (phi > 0)
in1_b = PWMLED(12)   # cau H sau in1   - banh 1 truoc-trai

in2_a = PWMLED(26)   # cau H sau in4   - banh 2 truoc-phai
in2_b = PWMLED(16)   # cau H sau in3   - banh 2 truoc-phai (phi > 0)

in3_a = PWMLED(24)   # cau H truoc in1 - banh 3 sau-phai
in3_b = PWMLED(23)   # cau H truoc in2 - banh 3 sau-phai (phi > 0)

in4_a = PWMLED(27)   # cau H truoc in3 - banh 4 sau-trai (phi > 0)
in4_b = PWMLED(17)   # cau H truoc in4 - banh 4 sau-trai

LENH, PHI, VEL_ROBOT = 'cmd_vel', 'phi', 'vel_robot'     # ten topic giong Gazebo
# 100% xung -> van toc robot nhu Gazebo dang dat (xe_mecanum/config/thong_so.yaml: r = 0.024 m,
# phi_toi_da_rad_s = 41.67, l_x + l_y = 0.049 + 0.08525 m): x, y = 1.00008 m/s; theta = 7.4494 rad/s
V_100 = 0.024 * 41.67
W_100 = V_100 / (0.049 + 0.08525)
phi_d = [0.0, 0.0, 0.0, 0.0]                             # test.py viet san; o day = gia tri publish vao cmd_vel
nut = None
het_han_s = 0.0      # tham so: > 0 thi mat lenh qua het_han_s giay -> dung (Nav2 lai qua Wi-Fi); 0 = giu lenh mai
t_lenh = 0.0         # time.monotonic() luc nhan lenh hop le cuoi


def control(phi1, phi2, phi3, phi4):
    # nhu control() cua thay. Chan kia dang chay thi = 0 roi CHO 2 chu ky PWM (2 / frequency) moi nang chan nay:
    # lgpio chi tat PWM o CUOI chu ky (do tren Pi 16/10/2026: tre toi 1 chu ky = 10 ms o 100 Hz, khong lien quan
    # mang) -> khong cho thi IN1 va IN2 cung len; cho 2 chu ky: 0/300 lan con cao.
    # phi > 0 = banh quay NGUOC kim dong ho khi nhin tu NGOAI vao banh (nhu Gazebo): banh trai TIEN, banh phai LUI.
    # Chieu theo lan thu motor 17/10/2026: GPIO 12 -> truoc-trai lui, 26 -> truoc-phai tien, 24 -> sau-phai tien,
    # 17 -> sau-trai lui -> phi > 0 chay GPIO 13, 16, 23, 27 (lenh tien: 13, 26, 24, 27 = ca 4 banh tien).
    if phi1 >= 0:
        if in1_b.value:
            in1_b.value = 0
            time.sleep(2 / in1_b.frequency)
        in1_a.value = phi1
    else:
        if in1_a.value:
            in1_a.value = 0
            time.sleep(2 / in1_a.frequency)
        in1_b.value = abs(phi1)

    if phi2 >= 0:
        if in2_a.value:
            in2_a.value = 0
            time.sleep(2 / in2_a.frequency)
        in2_b.value = phi2
    else:
        if in2_b.value:
            in2_b.value = 0
            time.sleep(2 / in2_b.frequency)
        in2_a.value = abs(phi2)

    if phi3 >= 0:
        if in3_a.value:
            in3_a.value = 0
            time.sleep(2 / in3_a.frequency)
        in3_b.value = phi3
    else:
        if in3_b.value:
            in3_b.value = 0
            time.sleep(2 / in3_b.frequency)
        in3_a.value = abs(phi3)

    if phi4 >= 0:
        if in4_b.value:
            in4_b.value = 0
            time.sleep(2 / in4_b.frequency)
        in4_a.value = phi4
    else:
        if in4_a.value:
            in4_a.value = 0
            time.sleep(2 / in4_a.frequency)
        in4_b.value = abs(phi4)


def phi_hop_le(phi):
    """Dung 4 so, moi so huu han va trong -1..1."""
    return len(phi) == 4 and all(math.isfinite(p) and abs(p) <= 1 for p in phi)


def van_toc_robot(phi1, phi2, phi3, phi4):
    """V robot m/s, m/s, rad/s: [tien/lui, sang ngang (duong = trai), quay (duong = nguoc kim dong ho)]."""
    return [V_100 * (phi1 - phi2 - phi3 + phi4) / 4, V_100 * (-phi1 - phi2 + phi3 + phi4) / 4,
            -W_100 * (phi1 + phi2 + phi3 + phi4) / 4]


def nhan_phi(msg):
    """Gia tri publish vao cmd_vel -> phi_d. Ngoai -1..1 thi bo, bao loi, giu phi_d cu."""
    global phi_d, t_lenh
    phi = [float(v) for v in msg.data]
    if not phi_hop_le(phi):
        nut.get_logger().error('LOI %s %s: can dung 4 so, moi so trong -1..1; lenh KHONG duoc gui, xe giu lenh cu'
                               % (LENH, phi), throttle_duration_sec=1.0)
        return
    phi_d, t_lenh = phi, time.monotonic()


def kiem_het_han(bay_gio):
    """het_han_s > 0 va lenh cuoi cu hon het_han_s giay -> phi_d = 0 (Wi-Fi rot luc Nav2 dang lai thi xe dung)."""
    global phi_d
    if het_han_s > 0 and any(phi_d) and bay_gio - t_lenh > het_han_s:
        phi_d = [0.0] * 4
        nut.get_logger().warn('mat lenh %s qua %.1f s -> DUNG xe' % (LENH, het_han_s))


def main():
    global nut, het_han_s
    rclpy.init()
    nut = rclpy.create_node('nut_xe_that')
    het_han_s = float(nut.declare_parameter('het_han_s', 0.0).value)
    pub_phi = nut.create_publisher(Float64MultiArray, PHI, 10)
    pub_vr = nut.create_publisher(Float64MultiArray, VEL_ROBOT, 10)
    nut.create_subscription(Float64MultiArray, LENH, nhan_phi, 10)
    nut.get_logger().info('xe that san sang: %s | gia_lap=%s | het_han_s=%s' % (
        LENH, PWMLED is PWMGia, het_han_s if het_han_s > 0 else 'tat (giu lenh mai)'))
    try:
        while rclpy.ok():
            rclpy.spin_once(nut, timeout_sec=0.05)            # nhan gia tri publish -> phi_d
            kiem_het_han(time.monotonic())
            control(phi_d[0], phi_d[1], phi_d[2], phi_d[3])
            pub_phi.publish(Float64MultiArray(data=list(phi_d)))
            pub_vr.publish(Float64MultiArray(data=van_toc_robot(phi_d[0], phi_d[1], phi_d[2], phi_d[3])))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        control(0, 0, 0, 0)
        for p in (in1_a, in1_b, in2_a, in2_b, in3_a, in3_b, in4_a, in4_b):
            p.close()
        nut.destroy_node()
        rclpy.try_shutdown()
