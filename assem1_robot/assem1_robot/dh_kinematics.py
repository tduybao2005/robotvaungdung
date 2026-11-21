#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import math
import threading
import serial   # Thư viện giao tiếp Serial kết nối mạch Servo
import time

class DHKinematicsNode(Node):
    def __init__(self):
        super().__init__('dh_kinematics_node')
        
        # Publisher gửi tín hiệu góc quay sang RViz2
        self.publisher_ = self.create_publisher(JointState, '/joint_states', 10)
        
        # 5 góc biến khớp khởi tạo (đơn vị: ĐỘ / Degree)
        self.q1_deg = 0.0  # J1
        self.q2_deg = 0.0  # J3 thực tế
        self.q3_deg = 0.0  # J4 thực tế
        self.q4_deg = 0.0  # J5 thực tế
        self.q7_deg = 0.0  # J7 thực tế
        
        # --- CẤU HÌNH KẾT NỐI SERIAL (Tương thích Linux /dev/ttyACM0 hoặc /dev/ttyUSB0) ---
        PORT_NAME = '/dev/ttyACM0'
        BAUD_RATE = 115200

        try:
            self.ser = serial.Serial(port=PORT_NAME, baudrate=BAUD_RATE, timeout=1)
            time.sleep(2)  # Chờ mạch khởi động ổn định
            print(f"Đã mở cổng {PORT_NAME} thành công!")
            self.use_real_hardware = True
            
            # GỬI LỆNH ĐƯA ROBOT VỀ VỊ TRÍ BASE/HOME BAN ĐẦU NGAY KHỦI TẠO
            self.send_home_position()

        except Exception as e:
            self.ser = None
            print(f"Lỗi kết nối cổng {PORT_NAME}: {e}")
            self.use_real_hardware = False
            self.get_logger().warn("Không mở được cổng Serial. Chuyển sang chỉ chạy mô phỏng RViz2!")

        # Timer phát dữ liệu liên tục 20Hz lên RViz2
        self.timer = self.create_timer(0.05, self.publish_joint_states)

    def send_home_position(self):
        """ Xuất chuỗi xung cố định đưa robot thực tế về vị trí Base ban đầu """
        if self.use_real_hardware and self.ser is not None and self.ser.is_open:
            try:
                # Cấu hình giá trị Home cố định theo yêu cầu
                p1, p2, p3, p4, p5 = 1600, 1425, 590, 1505, 1540
                move_time = 1500  # Thời gian về vị trí home: 1.5 giây
                delay_time = 0

                cmd = f"#1P{p1}#2P{p2}#3P{p3}#4P{p4}#5P{p5}T{move_time}D{delay_time}\r\n"
                self.ser.write(cmd.encode('utf-8'))
                print(f"\n[KHỞI TẠO]: Đã gửi lệnh đưa Robot về vị trí Base: {cmd.strip()}")
            except Exception as e:
                print(f"[LỖI KHỞI TẠO HOME]: {e}")

    def get_dh_matrix(self, a, alpha, d, theta):
        """ Ma trận chuyển vị Denavit-Hartenberg chuẩn A_i """
        ct, st = np.cos(theta), np.sin(theta)
        ca, sa = np.cos(alpha), np.sin(alpha)
        return np.array([
            [ct, -st * ca,  st * sa, a * ct],
            [st,  ct * ca, -ct * sa, a * st],
            [0.0,      sa,       ca,      d],
            [0.0,     0.0,      0.0,    1.0]
], dtype=float)

    def forward_kinematics(self, q1_rad, q2_rad, q3_rad, q4_rad, q7_rad):
        """ BẢNG THAM SỐ DH 7 KHÂU: [a, alpha, d, theta_offset] """
        dh_params = np.array([
            [ 0.0,         0.0,  8.0,  0.0       ], # Dòng 1: J1 (Thực - biến q1)
            [-1.5,   np.pi/2.0,  0.0,  0.0       ], # Dòng 2: J2 (Ảo   - cố định)
            [10.0,         0.0,  0.0,  np.pi/2.0 ], # Dòng 3: J3 (Thực - biến q2)
            [ 9.8,         0.0,  0.0, -np.pi/2.0 ], # Dòng 4: J4 (Thực - biến q3)
            [ 2.0,         0.0,  0.0,  0.0       ], # Dòng 5: J5 (Thực - biến q4)
            [ 3.0,   np.pi/2.0,  0.0,  np.pi/2.0 ], # Dòng 6: J6 (Ảo   - cố định)
            [ 0.0,         0.0, 14.5,  0.0       ], # Dòng 7: J7 (Thực - biến q7)
        ], dtype=float)

        thetas = [
            q1_rad + dh_params[0][3],
            0.0    + dh_params[1][3],
            -q2_rad + dh_params[2][3],
            q3_rad + dh_params[3][3],
            q4_rad + dh_params[4][3],
            0.0    + dh_params[5][3],
            q7_rad + dh_params[6][3]
        ]

        # Nhân ma trận động học T_0_7 = A1 * A2 * A3 * A4 * A5 * A6 * A7
        T_0_7 = np.identity(4)
        for i in range(7):
            a, alpha, d, _ = dh_params[i]
            T_i = self.get_dh_matrix(a, alpha, d, thetas[i])
            T_0_7 = np.dot(T_0_7, T_i)

        return T_0_7

    def send_to_real_robot(self, q1, q2, q3, q4, q7):
        """ Quy đổi góc quay sang độ rộng xung PWM (μs) và phát chuỗi lệnh chuẩn xuống mạch 32 Servo """
        if self.use_real_hardware and self.ser is not None and self.ser.is_open:
            try:
                # Quy đổi từ góc nhập (-90 đến +90 deg) sang xung PWM (500us đến 2500us)
                p1 = int(1600 + (q1 / 90.0) * 1000)
                p2 = int(1425 + (q2 / 90.0) * 1000)
                p3 = int(590  + (q3 / 90.0) * 1000)
                p4 = int(1505 + (q4 / 90.0) * 1000)
                p5 = int(1540 + (q7 / 90.0) * 1000)

                # Giới hạn giá trị PWM trong khoảng an toàn 500us - 2500us
                p1 = max(500, min(2500, p1))
                p2 = max(500, min(2500, p2))
                p3 = max(500, min(2500, p3))
                p4 = max(500, min(2500, p4))
                p5 = max(500, min(2500, p5))

                move_time = 1000  # Thời gian chuyển động: 1000 ms
                delay_time = 0

                cmd = f"#1P{p1}#2P{p2}#3P{p3}#4P{p4}#5P{p5}T{move_time}D{delay_time}\r\n"
                self.ser.write(cmd.encode('utf-8'))
                print(f"[SERIAL OUT]: {cmd.strip()}")

            except Exception as e:
                print(f"[LỖI GỬI SERIAL]: {e}")

    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4', 'Joint_6']
# Đổi đơn vị sang Radian gửi sang RViz2
        msg.position = [
            math.radians(self.q1_deg),
            math.radians(self.q2_deg),
            math.radians(self.q3_deg),
            math.radians(self.q4_deg),
            math.radians(self.q7_deg)
        ]
        self.publisher_.publish(msg)

    def user_input_loop(self):
        while rclpy.ok():
            try:
                print("\n" + "="*55)
                print(" ĐIỀU KHIỂN SONG SONG: RVIZ2 + CỔNG SERIAL + TÍNH DH")
                print("="*55)
                
                inp = input("Nhập 5 góc (q1 q2 q3 q4 q7) cách nhau bởi khoảng trắng:\n> ")
                values = [float(x) for x in inp.strip().split()]
                
                if len(values) == 5:
                    self.q1_deg, self.q2_deg, self.q3_deg, self.q4_deg, self.q7_deg = values
                    
                    # 1. Tính toán vị trí End-Effector qua Bảng DH
                    q1_rad = math.radians(self.q1_deg)
                    q2_rad = math.radians(self.q2_deg)
                    q3_rad = math.radians(self.q3_deg)
                    q4_rad = math.radians(self.q4_deg)
                    q7_rad = math.radians(self.q7_deg)
                    
                    T_end = self.forward_kinematics(q1_rad, q2_rad, q3_rad, q4_rad, q7_rad)
                    pos = T_end[0:3, 3]
                    
                    # 2. Gửi góc sang Robot thực qua cổng Serial
                    self.send_to_real_robot(self.q1_deg, self.q2_deg, self.q3_deg, self.q4_deg, self.q7_deg)
                    
                    print(f"\n[OK] Đã cập nhật góc quay!")
                    print(f"-> Vị trí ngàm kẹp theo DH (X, Y, Z): [{pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}] cm")
                else:
                    print("[LỖI] Vui lòng nhập đủ 5 giá trị góc!")
            except Exception as e:
                print(f"[LỖI] Dữ liệu nhập không hợp lệ ({e})")

def main(args=None):
    rclpy.init(args=args)
    node = DHKinematicsNode()
    
    input_thread = threading.Thread(target=node.user_input_loop, daemon=True)
    input_thread.start()
    
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

