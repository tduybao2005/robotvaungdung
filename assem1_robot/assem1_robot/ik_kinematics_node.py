#!/usr/bin/env python3
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import JointState


class IKKinematicsNode(Node):

  def __init__(self):
    super().__init__('ik_kinematics_node')

    # Publisher gửi tín hiệu góc quay sang RViz2
    self.publisher_ = self.create_publisher(JointState, '/joint_states', 10)

    # 5 góc biến khớp khởi tạo (đơn vị: ĐỘ / Degree)
    self.q1_deg = 0.0  # J1
    self.q2_deg = 0.0  # J3 thực tế
    self.q3_deg = 0.0  # J4 thực tế
    self.q4_deg = 0.0  # J5 thực tế
    self.q7_deg = 0.0  # J7 thực tế

    # --- BẢNG THAM SỐ DH 7 KHÂU: [a, alpha, d, theta_offset] ---
    self.dh_params = np.array(
        [
            [0.0, 0.0, 8.0, 0.0],  # Dòng 1: J1 (Thực - biến q1)
            [-1.5, np.pi / 2.0, 0.0, 0.0],  # Dòng 2: J2 (Ảo   - cố định)
            [10.0, 0.0, 0.0, np.pi / 2.0],  # Dòng 3: J3 (Thực - biến q2)
            [9.8, 0.0, 0.0, -np.pi / 2.0],  # Dòng 4: J4 (Thực - biến q3)
            [2.0, 0.0, 0.0, 0.0],  # Dòng 5: J5 (Thực - biến q4)
            [3.0, np.pi / 2.0, 0.0, np.pi / 2.0],  # Dòng 6: J6 (Ảo   - cố định)
            [0.0, 0.0, 14.5, 0.0],  # Dòng 7: J7 (Thực - biến q7)
        ],
        dtype=float,
    )

    # --- CẤU HÌNH KẾT NỐI SERIAL ---
    PORT_NAME = '/dev/ttyACM0'
    BAUD_RATE = 115200

    try:
      self.ser = serial.Serial(port=PORT_NAME, baudrate=BAUD_RATE, timeout=1)
      time.sleep(2)  # Chờ mạch khởi động ổn định
      print(f'Đã mở cổng {PORT_NAME} thành công!')
      self.use_real_hardware = True

      # Gửi lệnh đưa robot về vị trí Base/Home ban đầu
      self.send_home_position()

    except Exception as e:
      self.ser = None
      print(f'Lỗi kết nối cổng {PORT_NAME}: {e}')
      self.use_real_hardware = False
      self.get_logger().warn(
          'Không mở được cổng Serial. Chuyển sang chỉ chạy mô phỏng RViz2!'
      )

    # Timer phát dữ liệu 20Hz lên RViz2
    self.timer = self.create_timer(0.05, self.publish_joint_states)

  def send_home_position(self):
    """Xuất chuỗi xung cố định đưa robot về vị trí Home ban đầu."""
    if self.use_real_hardware and self.ser is not None and self.ser.is_open:
      try:
        p1, p2, p3, p4, p5 = 1600, 1425, 590, 1505, 1540
        cmd = f'#1P{p1}#2P{p2}#3P{p3}#4P{p4}#5P{p5}T1500D0\r\n'
        self.ser.write(cmd.encode('utf-8'))
        print(
            f'\n[KHỞI TẠO]: Đã gửi lệnh đưa Robot về vị trí Home:'
            f' {cmd.strip()}'
        )
      except Exception as e:
        print(f'[LỖI KHỞI TẠO HOME]: {e}')

  def get_dh_matrix(self, a, alpha, d, theta):
    """Ma trận chuyển vị Denavit-Hartenberg A_i"""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )

  def forward_kinematics(self, q):
    """Động học thuận: Tính tọa độ [X, Y, Z] từ vector góc q = [q1, q2, q3, q4, q7] (rad)"""
    q1, q2, q3, q4, q7 = q
    thetas = [
        q1 + self.dh_params[0][3],
        0.0 + self.dh_params[1][3],
        -q2 + self.dh_params[2][3],
        q3 + self.dh_params[3][3],
        q4 + self.dh_params[4][3],
        0.0 + self.dh_params[5][3],
        q7 + self.dh_params[6][3],
    ]

    T_0_7 = np.identity(4)
    for i in range(7):
      a, alpha, d, _ = self.dh_params[i]
      T_i = self.get_dh_matrix(a, alpha, d, thetas[i])
      T_0_7 = np.dot(T_0_7, T_i)

    return T_0_7[0:3, 3]  # Trả về [X, Y, Z]

  def inverse_kinematics(
      self, target_pos, q_init=None, max_steps=500, tol=1e-3
  ):
    """Động học ngược giải bằng Jacobian Lặp (Ép giới hạn q3 >= -10 deg)"""
    if q_init is None:
      q = np.radians(
          [self.q1_deg, self.q2_deg, self.q3_deg, self.q4_deg, self.q7_deg]
      )
    else:
      q = np.array(q_init, dtype=float)

    delta_q_step = 1e-5

    # Giới hạn góc riêng cho từng khớp: q3 (chỉ số 2) không nhỏ hơn -10 deg (-0.1745 rad)
    min_limits = np.radians([-90.0, -90.0, -10.0, -90.0, -90.0])
    max_limits = np.radians([90.0, 90.0, 90.0, 90.0, 90.0])

    for step in range(max_steps):
      current_pos = self.forward_kinematics(q)
      error = target_pos - current_pos

      if np.linalg.norm(error) < tol:
        return np.degrees(q), True, step

      # Tính Jacobian 3x5
      J = np.zeros((3, 5))
      for i in range(5):
        q_temp = np.copy(q)
        q_temp[i] += delta_q_step
        pos_perturbed = self.forward_kinematics(q_temp)
        J[:, i] = (pos_perturbed - current_pos) / delta_q_step

      J_pinv = np.linalg.pinv(J)
      q_step = np.dot(J_pinv, error)
      q += q_step * 0.5  # Hệ số học hội tụ mượt

      # Khống chế giới hạn góc an toàn (q3 >= -10 deg)
      q = np.clip(q, min_limits, max_limits)

    return np.degrees(q), False, max_steps

  def send_to_real_robot(self, q1, q2, q3, q4, q7):
    """Quy đổi góc sang xung PWM và phát qua Serial"""
    if self.use_real_hardware and self.ser is not None and self.ser.is_open:
      try:
        p1 = int(1600 + (q1 / 90.0) * 1000)
        p2 = int(1425 + (q2 / 90.0) * 1000)
        p3 = int(590 + (q3 / 90.0) * 1000)
        p4 = int(1505 + (q4 / 90.0) * 1000)
        p5 = int(1540 + (q7 / 90.0) * 1000)

        p1 = max(500, min(2500, p1))
        p2 = max(500, min(2500, p2))
        p3 = max(479, min(2500, p3))  # Giới hạn Servo 3 >= 479us (-10 deg)
        p4 = max(500, min(2500, p4))
        p5 = max(500, min(2500, p5))

        cmd = f'#1P{p1}#2P{p2}#3P{p3}#4P{p4}#5P{p5}T1000D0\r\n'
        self.ser.write(cmd.encode('utf-8'))
        print(f'[SERIAL OUT]: {cmd.strip()}')

      except Exception as e:
        print(f'[LỖI GỬI SERIAL]: {e}')

  def publish_joint_states(self):
    """Xuất góc sang RViz2"""
    msg = JointState()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.name = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4', 'Joint_6']
    msg.position = [
        math.radians(self.q1_deg),
        math.radians(self.q2_deg),
        math.radians(self.q3_deg),
        math.radians(self.q4_deg),
        math.radians(self.q7_deg),
    ]
    self.publisher_.publish(msg)

  def user_input_loop(self):
    while rclpy.ok():
      try:
        print('\n' + '=' * 55)
        print(' ĐIỀU KHIỂN ĐỘNG HỌC NGƯỢC (IK): NHẬP (X Y Z cm)')
        print('=' * 55)

        inp = input(
            'Nhập tọa độ mục tiêu X Y Z (cm) [gõ "q" để thoát]:\n> '
        )
        if inp.strip().lower() == 'q':
          break

        values = [float(x) for x in inp.strip().split()]

        if len(values) == 3:
          target_xyz = np.array(values)

          # 1. Giải Động học ngược lấy góc
          q_deg, success, steps = self.inverse_kinematics(target_xyz)

          if success:
            self.q1_deg, self.q2_deg, self.q3_deg, self.q4_deg, self.q7_deg = (
                q_deg
            )

            # 2. Phát góc sang phần cứng qua Serial
            self.send_to_real_robot(
                self.q1_deg,
                self.q2_deg,
                self.q3_deg,
                self.q4_deg,
                self.q7_deg,
            )

            # 3. Tính lại Động học thuận để kiểm tra độ chính xác
            current_q_rad = np.radians(q_deg)
            check_xyz = self.forward_kinematics(current_q_rad)

            print(f'\n[THÀNH CÔNG] Tìm thấy góc sau {steps} bước lặp:')
            print(
                f' -> Góc khớp: q1={q_deg[0]:.1f}°, q2={q_deg[1]:.1f}°,'
                f' q3={q_deg[2]:.1f}°, q4={q_deg[3]:.1f}°, q7={q_deg[4]:.1f}°'
            )
            print(
                f' -> Vị trí thực đạt được (X, Y, Z): [{check_xyz[0]:.2f},'
                f' {check_xyz[1]:.2f}, {check_xyz[2]:.2f}] cm'
            )
          else:
            print(
                '\n[CẢNH BÁO] Tọa độ vượt quá tầm vươn hoặc vi phạm giới hạn'
                ' cơ khí!'
            )
        else:
          print('[LỖI] Vui lòng nhập đủ 3 tọa độ X Y Z!')
      except Exception as e:
        print(f'[LỖI] Dữ liệu nhập không hợp lệ ({e})')


def main(args=None):
  rclpy.init(args=args)
  node = IKKinematicsNode()

  input_thread = threading.Thread(target=node.user_input_loop, daemon=True)
  input_thread.start()

  rclpy.spin(node)
  node.destroy_node()
  rclpy.shutdown()


if __name__ == '__main__':
  main()
