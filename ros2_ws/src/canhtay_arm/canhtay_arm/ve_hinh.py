"""
Ve mot trong 3 hinh tren mat ban trong Gazebo va DO SAI SO BAM:
  1. giai IK giai tich toan bo quy dao (HOME -> ve -> HOME) - tuc thoi, khong lap
  2. gui MOT JointTrajectory toi arm_controller
  3. vua chay vua ghi /joint_states, sau do tinh FK va so voi lenh -> in max / RMS

Chay:  ros2 run canhtay_arm ve_hinh --ros-args -p use_sim_time:=true -p hinh:=so_6
       hinh = so_6 | thang | tron
"""
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker
from trajectory_msgs.msg import JointTrajectory

from canhtay_arm.dong_hoc_v2 import fk, TEN_KHOP
from canhtay_arm import quy_dao as qd
from canhtay_arm.quy_dao_so_6 import diem_so_6
from canhtay_arm.ik_node import tao_trajectory


def duong_theo_ten(ten, z):
    """Tra ve duong ve (N,3) theo ten hinh."""
    if ten == 'so_6':
        return qd.noi_suy(diem_so_6(z=z))
    if ten == 'thang':
        return qd.duong_thang(z=z)
    if ten == 'tron':
        return qd.duong_tron(z=z)
    raise ValueError(f"hinh phai la so_6 | thang | tron, nhan duoc '{ten}'")


class VeHinh(Node):
    def __init__(self):
        super().__init__('ve_hinh')
        self.declare_parameter('hinh', 'so_6')
        self.declare_parameter('dt', 0.08)
        self.declare_parameter('z', qd.Z_VE)
        self.declare_parameter('n_chuyen', 40)
        self.declare_parameter('do_sai_so', True)
        self.mau = []                     # (t giay, q5) doc tu /joint_states
        self.pub_traj = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.pub_ref = self.create_publisher(Marker, '/quy_dao_tham_chieu', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint, 50)

    def cb_joint(self, msg):
        q = np.zeros(5)
        co = False
        for ten, goc in zip(msg.name, msg.position):
            if ten in TEN_KHOP:
                q[TEN_KHOP.index(ten)] = goc
                co = True
        if co:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.mau.append((t, q))

    def marker(self, duong):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.ns, m.id, m.type, m.action = 'tham_chieu', 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.005
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.55, 0.0, 1.0
        m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in duong]
        return m

    def chay(self):
        ten = self.get_parameter('hinh').value
        dt = self.get_parameter('dt').value
        z = self.get_parameter('z').value
        duong = duong_theo_ten(ten, z)
        ds_q, dang_ve, duong_ve = qd.tao_kich_ban(duong, n_chuyen=self.get_parameter('n_chuyen').value)
        moc = np.array([(i + 1) * dt for i in range(len(ds_q))])
        self.get_logger().info(f"hinh '{ten}': {len(duong_ve)} diem ve, {len(ds_q)} buoc, "
                               f"tong {moc[-1]:.1f} s (IK giai tich, sai so thuat toan ~1e-16 m)")

        rclpy.spin_once(self, timeout_sec=1.0)          # cho publisher ket noi controller
        self.pub_ref.publish(self.marker(duong_ve))
        self.mau.clear()
        t0 = self.gio()
        self.pub_traj.publish(tao_trajectory(ds_q, list(moc)))
        self.get_logger().info('Da gui quy dao, dang chay va ghi /joint_states ...')

        if not self.get_parameter('do_sai_so').value:
            self.cho(moc[-1] + 1.0, t0)
            return
        self.cho(moc[-1] + 1.5, t0)
        self.bao_cao(ds_q, moc, t0, ten)

    def gio(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cho(self, giay, t0):
        while rclpy.ok() and self.gio() - t0 < giay:
            rclpy.spin_once(self, timeout_sec=0.05)

    def bao_cao(self, ds_q, moc, t0, ten):
        """So FK(/joint_states thuc do) voi FK(lenh noi suy theo thoi gian)."""
        mau = [(t - t0, q) for t, q in self.mau if 0.0 <= t - t0 <= moc[-1]]
        if len(mau) < 10:
            self.get_logger().warn(f'Chi ghi duoc {len(mau)} mau /joint_states - '
                                   'Gazebo chua chay? (can -p use_sim_time:=true)')
            return
        sai, lech_khop = [], np.zeros(5)
        for t, q_do in mau:
            q_lenh = np.array([np.interp(t, moc, ds_q[:, j]) for j in range(5)])
            sai.append(np.linalg.norm(fk(q_do)[:3, 3] - fk(q_lenh)[:3, 3]))
            lech_khop = np.maximum(lech_khop, np.abs(q_do - q_lenh))
        sai = np.array(sai)
        self.get_logger().info(
            f"=== SAI SO BAM - hinh '{ten}' ({len(mau)} mau) ===\n"
            f"  vi tri tool0: max = {sai.max() * 1000:7.3f} mm | RMS = "
            f"{np.sqrt((sai ** 2).mean()) * 1000:7.3f} mm\n"
            f"  lech goc khop lon nhat (do): {np.degrees(lech_khop).round(2)}\n"
            f"  (sai so nay la cua BO DIEU KHIEN + vat ly Gazebo; sai so cua thuat toan IK ~1e-16 m)")


def main():
    rclpy.init()
    node = VeHinh()
    try:
        node.chay()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
