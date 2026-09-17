"""
Node dong hoc NGUOC: nhan diem muc tieu (x,y,z) trong base_link tren /target_point,
giai bang THUAT TOAN GIAI TICH (dong_hoc_nguoc.py - nghiem dong, khong lap), chon nghiem
gan tu the hien tai nhat, gui JointTrajectory 1 diem toi /arm_controller/joint_trajectory.
Thu:  ros2 topic pub --once /target_point geometry_msgs/msg/PointStamped "{point: {x: 0.0, y: -0.39, z: -0.137}}"
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_arm.dong_hoc_v2 import TEN_KHOP
from canhtay_arm.dong_hoc_nguoc import ik_tat_ca, ik, ly_do_khong_voi


class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')
        self.declare_parameter('thoi_gian', 2.0)
        self.q5 = np.zeros(5)
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint, 10)
        self.create_subscription(PointStamped, '/target_point', self.cb_target, 10)
        self.get_logger().info('ik_node (giai tich) san sang, cho /target_point ...')

    def cb_joint(self, msg):
        for ten, goc in zip(msg.name, msg.position):
            if ten in TEN_KHOP:
                self.q5[TEN_KHOP.index(ten)] = goc

    def cb_target(self, msg):
        p = np.array([msg.point.x, msg.point.y, msg.point.z])
        ds = ik_tat_ca(p, self.q5[4])
        if not ds:
            self.get_logger().error(f'Muc tieu {np.round(p, 4)} khong giai duoc: {ly_do_khong_voi(p)}')
            return
        q = ik(p, self.q5)
        self.get_logger().info(
            f'muc tieu {np.round(p, 4)} -> {len(ds)} nghiem hop le, chon q (do) = {np.degrees(q).round(1)}')
        self.pub.publish(tao_trajectory([q], [self.get_parameter('thoi_gian').value]))


def tao_trajectory(ds_q5, ds_thoi_gian):
    """Ghep danh sach q (5 phan tu) + moc thoi gian (giay) thanh 1 JointTrajectory."""
    traj = JointTrajectory()
    traj.joint_names = list(TEN_KHOP)
    for q5, t in zip(ds_q5, ds_thoi_gian):
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q5]
        pt.time_from_start = Duration(seconds=float(t)).to_msg()
        traj.points.append(pt)
    return traj


def main():
    rclpy.init()
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
