import  numpy as np
import time
from gpiozero import PWMLED

# in1..in4 = banh 1..4 THEO THU TU GAZEBO (1 truoc-trai, 2 truoc-phai, 3 sau-phai, 4 sau-trai) de control() cua
# thay dung chieu (ketnoivatly.md). User thu motor 17/10/2026: cau H SAU chay 2 banh TRUOC, cau H TRUOC chay 2 banh SAU.
in1_a = PWMLED(13)   # cau H sau in2   - banh 1 truoc-trai (phi > 0)
in1_b = PWMLED(12)   # cau H sau in1   - banh 1 truoc-trai

in2_a = PWMLED(26)   # cau H sau in4   - banh 2 truoc-phai
in2_b = PWMLED(16)   # cau H sau in3   - banh 2 truoc-phai (phi > 0)

in3_a = PWMLED(24)   # cau H truoc in1 - banh 3 sau-phai
in3_b = PWMLED(23)   # cau H truoc in2 - banh 3 sau-phai (phi > 0)

in4_a = PWMLED(27)   # cau H truoc in3 - banh 4 sau-trai (phi > 0)
in4_b = PWMLED(17)   # cau H truoc in4 - banh 4 sau-trai

# ---- Tham so do (thay giau): tinh tu kich thuoc xe that do trong kich_thuoc.md (thong_so.yaml), cung cach voi
# Gazebo (ros2/xe_mecanum/xe_mecanum/dong_hoc.py, goc_banh). Thu tu banh NHU GAZEBO / cmd_vel:
# 1 truoc-trai, 2 truoc-phai, 3 sau-phai, 4 sau-trai.
r = 0.024                     # m, ban kinh banh (duong kinh 48 mm)
x_b, y_b = 0.049, 0.08525     # m, tam banh so voi tam xe (truc x ra truoc, y sang trai)
l = np.hypot(x_b, y_b)        # = 0.098329 m, tam xe -> tam banh
alpha = np.array([np.arctan2(y_b, x_b), np.arctan2(-y_b, x_b),            # +60.11, -60.11 do
                  np.arctan2(-y_b, -x_b), np.arctan2(y_b, -x_b)])         # -119.89, +119.89 do
beta = np.array([np.pi/2, -np.pi/2, -np.pi/2, np.pi/2]) - alpha           # +29.89, -29.89, +29.89, -29.89 do
gamma = np.radians([-45, 45, -45, 45])                                    # con lan 45 do, chu X nhin tu tren

J2 = np.array([[r, 0, 0, 0],
    [0, r, 0, 0],
    [0, 0, r, 0],
    [0, 0, 0, r]])
print(J2)
J1 = np.array([np.sin(alpha+beta+gamma), -np.cos(alpha+beta+gamma), -l*np.cos(beta+gamma)]).T * 1/np.cos(np.pi/4)
print(J1)

# ---- Dong hoc NGUOC (nhu code thay ban dau): nhap van toc Vg = [x_dot, y_dot, theta_dot] (m/s, m/s, rad/s - cung
# don vi vel_robot cua Gazebo; 100% xung = 1.00008 m/s theo x, y va 7.4494 rad/s theo theta) -> xung 4 banh phi_d.
# Chia PHI_MAX = 41.67 = 1/r lam tron, DUNG so Gazebo dung (thong_so.yaml phi_toi_da_rad_s);
# thay chia 40 = 1/0.025 vi banh thay r = 0.025. Khong nhan R(theta) nhu code thay -> Vg = Vr (theta = 0).
PHI_MAX = 41.67
Vg = np.array([[1], [0], [0]])                    # tien 100%

phi_d = (np.linalg.inv(J2) @ J1 @ Vg / PHI_MAX).ravel()
print(phi_d)
if np.any(np.abs(phi_d) > 1):
    raise SystemExit('LOI: phi %s co so ngoai -1..1, KHONG chay motor' % phi_d)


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


while True:
    control(phi_d[0], phi_d[1], phi_d[2], phi_d[3])
