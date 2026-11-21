#!/usr/bin/env python3
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import JointState


class JointSpaceTrajectoryNode(Node):

  def __init__(self):
    super().__init__('joint_space_trajectory_node')

    # Publisher gửi tín hiệu góc quay sang RViz2
    self.publisher_ = self.create_publisher(JointState, '/joint_states', 10)

    # 5 góc biến khớp hiện tại (đơn vị: ĐỘ)
    self.q1_deg = 0.0
    self.q2_deg = 0.0
    self.q3_deg = 0.0
    self.q4_deg = 0.0
    self.q7_deg = 0.0

    # Bảng tham số DH 7 khâu
    self.dh_params = np.array(
        [
            [0.0, 0.0, 8.0, 0.0],
            [-1.5, np.pi / 2.0, 0.0, 0.0],
            [10.0, 0.0, 0.0, np.pi / 2.0],
            [9.8, 0.0, 0.0, -np.pi / 2.0],
            [2.0, 0.0, 0.0, 0.0],
            [3.0, np.pi / 2.0, 0.0, np.pi / 2.0],
            [0.0, 0.0, 14.5, 0.0],
        ],
        dtype=float,
    )

    # Giới hạn góc an toàn (q3 >= -10 deg)
    self.min_limits = np.radians([-90.0, -90.0, -10.0, -90.0, -90.0])
    self.max_limits = np.radians([90.0, 90.0, 90.0, 90.0, 90.0])

    # --- CẤU HÌNH KẾT NỐI SERIAL ---
    PORT_NAME = '/dev/ttyACM0'
    BAUD_RATE = 115200

    try:
      self.ser = serial.Serial(port=PORT_NAME, baudrate=BAUD_RATE, timeout=1)
      time.sleep(2)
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

    self.timer = self.create_timer(0.05, self.publish_joint_states)

  def send_home_position(self):
    """Gửi vị trí Home ban đầu."""
    if self.use_real_hardware and self.ser is not None and self.ser.is_open:
      try:
        p1, p2, p3, p4, p5 = 1600, 1425, 590, 1505, 1540
        cmd = f'#1P{p1}#2P{p2}#3P{p3}#4P{p4}#5P{p5}T1500D0\r\n'
        self.ser.write(cmd.encode('utf-8'))
        print(f'\n[KHỞI TẠO]: Đã đưa Robot về vị trí Home: {cmd.strip()}')
      except Exception as e:
        print(f'[LỖI KHỞI TẠO HOME]: {e}')

  def get_dh_matrix(self, a, alpha, d, theta):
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

  def inverse_kinematics(self, target_pos, q_init, max_steps=500, tol=1e-3):
    """Giải IK tìm góc khớp cho điểm mong muốn."""
    q = np.array(q_init, dtype=float)
    delta_q_step = 1e-5

    for step in range(max_steps):
      current_pos = self.forward_kinematics(q)
      error = target_pos - current_pos

      if np.linalg.norm(error) < tol:
        return np.degrees(q), True

      J = np.zeros((3, 5))
      for i in range(5):
        q_temp = np.copy(q)
        q_temp[i] += delta_q_step
        pos_perturbed = self.forward_kinematics(q_temp)
        J[:, i] = (pos_perturbed - current_pos) / delta_q_step

      J_pinv = np.linalg.pinv(J)
      q_step = np.dot(J_pinv, error)
      q += q_step * 0.4
      q = np.clip(q, self.min_limits, self.max_limits)

    return np.degrees(q), False

  def send_to_real_robot(self, q_deg, move_time=40):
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
        p3 = max(479, min(2500, p3))  # q3 >= -10 deg
        p4 = max(500, min(2500, p4))
        p5 = max(500, min(2500, p5))

        cmd = f'#1P{p1}#2P{p2}#3P{p3}#4P{p4}#5P{p5}T{move_time}D0\r\n'
        self.ser.write(cmd.encode('utf-8'))
      except Exception as e:
        print(f'[LỖI GỬI SERIAL]: {e}')

  def publish_joint_states(self):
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

  def execute_joint_trajectory(
      self, q_start_deg, q_target_deg, total_time=4.0, num_steps=100
  ):
    """NỘI SUY TRỰC TIẾP TRONG KHÔNG GIAN GÓC KHỚP (Q-Space Interpolation)

    Chuyển động tối ưu hoàn toàn cho khớp quay.
    """
    print(f'\n[BẮT ĐẦU QUY HOẠCH QUỸ ĐẠO KHÔNG GIAN KHỚP]')
    print(f' - Góc xuất phát A: {np.round(q_start_deg, 2)}')
    print(f' - Góc đích đến B : {np.round(q_target_deg, 2)}')

    dt = total_time / num_steps
    step_time_ms = int(dt * 1000)

    for i in range(num_steps + 1):
      # 1. Hệ số S-Curve Smoothstep: s(t) = 3t^2 - 2t^3
      t = i / float(num_steps)
      s = 3.0 * (t**2) - 2.0 * (t**3)

      # 2. Nội suy góc khớp trực tiếp: Q(t) = Q_A + s*(Q_B - Q_A)
      q_step_deg = q_start_deg + s * (q_target_deg - q_start_deg)

      # Cập nhật biến hiển thị
      (
          self.q1_deg,
          self.q2_deg,
          self.q3_deg,
          self.q4_deg,
          self.q7_deg,
      ) = q_step_deg

      # 3. Gửi lệnh góc đến phần cứng Servo và RViz2
      self.send_to_real_robot(q_step_deg, move_time=step_time_ms)

      time.sleep(dt)

    print('[HOÀN THÀNH] Robot đã quay tới góc đích B thành công!')

  def user_input_loop(self):
    while rclpy.ok():
      try:
        print('\n' + '=' * 60)
        print(' QUY HOẠCH QUỸ ĐẠO KHÔNG GIAN KHỚP (JOINT SPACE MOVEJ)')
        print('=' * 60)

        inp1 = input(
            '1. Nhập vị trí ĐẦU  A (X1 Y1 Z1 cm) [gõ "q" để thoát]:\n> '
        )
        if inp1.strip().lower() == 'q':
          break
        start_xyz = np.array([float(x) for x in inp1.strip().split()])

        inp2 = input('2. Nhập vị trí ĐÍCH B (X2 Y2 Z2 cm):\n> ')
        target_xyz = np.array([float(x) for x in inp2.strip().split()])

        if len(start_xyz) == 3 and len(target_xyz) == 3:
          q_current_rad = np.radians([
              self.q1_deg,
              self.q2_deg,
              self.q3_deg,
              self.q4_deg,
              self.q7_deg,
          ])

          # --- BƯỚC 1: BƯỚC GIẢI IK DUY NHẤT LẦN 1 TẠI ĐIỂM A ---
          q_start_deg, succ_a = self.inverse_kinematics(
              start_xyz, q_init=q_current_rad
          )

          # --- BƯỚC 2: BƯỚC GIẢI IK DUY NHẤT LẦN 2 TẠI ĐIỂM B ---
          # Truyền q_start làm q_init để góc tại B gần với A nhất!
          q_target_deg, succ_b = self.inverse_kinematics(
              target_xyz, q_init=np.radians(q_start_deg)
          )

          if succ_a and succ_b:
            # Di chuyển tay robot đến vị trí điểm A ban đầu
            (
                self.q1_deg,
                self.q2_deg,
                self.q3_deg,
                self.q4_deg,
                self.q7_deg,
            ) = q_start_deg
            self.send_to_real_robot(q_start_deg, move_time=1500)
            time.sleep(1.5)

            # --- BƯỚC 3: NỘI SUY MƯỢT TRỰC TIẾP TỪ GÓC A SANG GÓC B ---
            self.execute_joint_trajectory(
                q_start_deg, q_target_deg, total_time=4.0, num_steps=100
            )
          else:
            print('[LỖI] Điểm A hoặc B nằm ngoài không gian hoạt động!')
        else:
          print('[LỖI] Vui lòng nhập đủ 3 tọa độ X Y Z!')
      except Exception as e:
        print(f'[LỖI] Dữ liệu nhập không hợp lệ ({e})')


def main(args=None):
  rclpy.init(args=args)
  node = JointSpaceTrajectoryNode()

  input_thread = threading.Thread(target=node.user_input_loop, daemon=True)
  input_thread.start()

  rclpy.spin(node)
  node.destroy_node()
  rclpy.shutdown()


if __name__ == '__main__':
  main()
