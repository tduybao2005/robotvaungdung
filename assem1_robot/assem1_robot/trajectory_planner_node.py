#!/usr/bin/env python3
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import JointState


class TrajectoryPlannerNode(Node):

  def __init__(self):
    super().__init__('trajectory_planner_node')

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

    # Giới hạn góc an toàn: q3 (chỉ số 2) không nhỏ hơn -10 deg (-0.1745 rad)
    self.min_limits = np.radians([-90.0, -90.0, -10.0, -90.0, -90.0])
    self.max_limits = np.radians([90.0, 90.0, 90.0, 90.0, 90.0])

    # --- CẤU HÌNH KẾT NỐI SERIAL ---
    PORT_NAME = '/dev/ttyACM0'
    BAUD_RATE = 115200

    try:
      self.ser = serial.Serial(port=PORT_NAME, baudrate=BAUD_RATE, timeout=1)
      time.sleep(2)  # Chờ mạch ổn định
      print(f'Đã mở cổng {PORT_NAME} thành công!')
      self.use_real_hardware = True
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
    """Gửi vị trí Home mặc định ban đầu."""
    if self.use_real_hardware and self.ser is not None and self.ser.is_open:
      try:
        p1, p2, p3, p4, p5 = 1600, 1425, 590, 1505, 1540
        cmd = f'#1P{p1}#2P{p2}#3P{p3}#4P{p4}#5P{p5}T1500D0\r\n'
        self.ser.write(cmd.encode('utf-8'))
        print(f'\n[KHỞI TẠO]: Đã đưa Robot về vị trí Home: {cmd.strip()}')
      except Exception as e:
        print(f'[LỖI KHỞI TẠO HOME]: {e}')

  def get_dh_matrix(self, a, alpha, d, theta):
    """Ma trận chuyển vị DH A_i"""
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
    """Động học thuận: Tính tọa độ [X, Y, Z] từ vector góc q (rad)"""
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

    return T_0_7[0:3, 3]

  def inverse_kinematics(self, target_pos, q_init, max_steps=300, tol=1e-3):
    """Động học ngược Jacobian dựa trên nghiệm góc điểm trước đó (q_init)

    để đảm bảo sự thay đổi giữa các khớp là ít nhất.
    """
    q = np.array(q_init, dtype=float)
    delta_q_step = 1e-5

    for step in range(max_steps):
      current_pos = self.forward_kinematics(q)
      error = target_pos - current_pos

      if np.linalg.norm(error) < tol:
        return np.degrees(q), True

      # Tính Ma trận Jacobian 3x5
      J = np.zeros((3, 5))
      for i in range(5):
        q_temp = np.copy(q)
        q_temp[i] += delta_q_step
        pos_perturbed = self.forward_kinematics(q_temp)
        J[:, i] = (pos_perturbed - current_pos) / delta_q_step

      J_pinv = np.linalg.pinv(J)
      q_step = np.dot(J_pinv, error)

      # Cập nhật bước chuyển động mượt
      q += q_step * 0.4

      # Ép giới hạn góc cho phép (q3 >= -10 deg)
      q = np.clip(q, self.min_limits, self.max_limits)

    return np.degrees(q), False

  def send_to_real_robot(self, q_deg, move_time=100):
    """Quy đổi góc sang PWM và gửi tới Servo với thời gian chạy chỉ định"""
    q1, q2, q3, q4, q7 = q_deg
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

        cmd = f'#1P{p1}#2P{p2}#3P{p3}#4P{p4}#5P{p5}T{move_time}D0\r\n'
        self.ser.write(cmd.encode('utf-8'))
      except Exception as e:
        print(f'[LỖI GỬI SERIAL]: {e}')

  def publish_joint_states(self):
    """Gửi vị trí khớp sang RViz2"""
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

  def execute_trajectory(
      self, start_xyz, target_xyz, total_time=4.0, num_steps=100
  ):
    """Nội suy quỹ đạo đường thẳng S-Curve từ Start -> Target

    Tối ưu biến thiên góc giữa các bước nhỏ nhất.
    """
    print(f'\n[BẮT ĐẦU QUY HOẠCH QUỸ ĐẠO]')
    print(f' - Vị trí đầu  (Start) : {start_xyz} cm')
    print(f' - Vị trí đích (Target): {target_xyz} cm')
    print(f' - Tổng thời gian chạy : {total_time} giây ({num_steps} điểm)')

    # Lấy bộ góc hiện tại làm điểm xuất phát ban đầu (rad)
    q_current_rad = np.radians(
        [self.q1_deg, self.q2_deg, self.q3_deg, self.q4_deg, self.q7_deg]
    )

    dt = total_time / num_steps
    step_time_ms = int(dt * 1000)

    for i in range(num_steps + 1):
      # 1. Tính hệ số nội suy mượt s(t) theo Smoothstep S-curve (tăng tốc & giảm tốc nhẹ)
      t = i / float(num_steps)
      s = 3.0 * (t**2) - 2.0 * (t**3)

      # 2. Tọa độ điểm trung gian waypoint (X, Y, Z)
      waypoint = start_xyz + s * (target_xyz - start_xyz)

      # 3. Giải Động học ngược với q_init = q_current_rad (RÀNG BUỘC ĐỔI GÓC KHỚP ÍT NHẤT)
      q_deg, success = self.inverse_kinematics(
          waypoint, q_init=q_current_rad
      )

      if not success:
        print(
            f'\n[CẢNH BÁO] Quỹ đạo bị gián đoạn tại bước {i}/{num_steps} do'
            ' vướng giới hạn cơ khí!'
        )
        return False

      # Cập nhật nghiệm góc mới để dùng làm q_init cho điểm tiếp theo
      q_current_rad = np.radians(q_deg)
      self.q1_deg, self.q2_deg, self.q3_deg, self.q4_deg, self.q7_deg = q_deg

      # 4. Gửi lệnh chuyển động tới phần cứng và RViz2
      self.send_to_real_robot(q_deg, move_time=step_time_ms)

      # Chờ khoảng thời gian dt trước khi sang điểm tiếp theo
      time.sleep(dt)

    print('[HOÀN THÀNH] Robot đã di chuyển tới điểm đích an toàn!')
    return True

  def user_input_loop(self):
    while rclpy.ok():
      try:
        print('\n' + '=' * 60)
        print(' LẬP KẾ HOẠCH QUY HOẠCH QUỸ ĐẠO (TRAJECTORY PLANNING)')
        print('=' * 60)

        inp1 = input(
            '1. Nhập vị trí ĐẦU  X1 Y1 Z1 (cm) [gõ "q" để thoát]:\n> '
        )
        if inp1.strip().lower() == 'q':
          break
        start_coords = np.array([float(x) for x in inp1.strip().split()])

        inp2 = input('2. Nhập vị trí ĐÍCH X2 Y2 Z2 (cm):\n> ')
        target_coords = np.array([float(x) for x in inp2.strip().split()])

        if len(start_coords) == 3 and len(target_coords) == 3:
          # Đưa robot về điểm đầu trước
          q_start_deg, succ = self.inverse_kinematics(
              start_coords,
              q_init=np.radians([
                  self.q1_deg,
                  self.q2_deg,
                  self.q3_deg,
                  self.q4_deg,
                  self.q7_deg,
              ]),
          )
          if succ:
            self.q1_deg, self.q2_deg, self.q3_deg, self.q4_deg, self.q7_deg = (
                q_start_deg
            )
            self.send_to_real_robot(q_start_deg, move_time=1500)
            time.sleep(1.5)

            # Thực thi di chuyển theo quỹ đạo mượt từ Start -> Target
            self.execute_trajectory(
                start_coords, target_coords, total_time=4.0, num_steps=100
            )
          else:
            print('[LỖI] Vị trí bắt đầu nằm ngoài tầm hoạt động!')
        else:
          print('[LỖI] Vui lòng nhập đủ 3 tọa độ X Y Z cho mỗi điểm!')
      except Exception as e:
        print(f'[LỖI] Dữ liệu nhập không hợp lệ ({e})')


def main(args=None):
  rclpy.init(args=args)
  node = TrajectoryPlannerNode()

  input_thread = threading.Thread(target=node.user_input_loop, daemon=True)
  input_thread.start()

  rclpy.spin(node)
  node.destroy_node()
  rclpy.shutdown()


if __name__ == '__main__':
  main()
