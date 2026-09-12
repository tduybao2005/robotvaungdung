"""
Node dong hoc NGUOC: nhan diem muc tieu (x,y,z) trong base_link tren /target_point,
giai ikine_LM (khop 2 khoa, chi rang buoc vi tri) tu tu the hien tai, gui JointTrajectory
1 diem toi /arm_controller/joint_trajectory.
Thu:  ros2 topic pub --once /target_point geometry_msgs/msg/PointStamped "{point: {x: 0.0, y: -0.35, z: 0.0}}"
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from canhtay_arm.dong_hoc_v2 import build_robot, giai_dong_hoc_nguoc, q_day_du, TEN_KHOP


class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')
        self.declare_parameter('thoi_gian', 2.0)
        self.robot = build_robot(khoa_khop_2=True)          # n = 4: J1, J3, J4, J5
        self.q5 = np.zeros(5)
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint, 10)
        self.create_subscription(PointStamped, '/target_point', self.cb_target, 10)
        self.get_logger().info('ik_node san sang, cho /target_point ...')

    def cb_joint(self, msg):
        for ten, goc in zip(msg.name, msg.position):
            if ten in TEN_KHOP:
                self.q5[TEN_KHOP.index(ten)] = goc

    def cb_target(self, msg):
        p = np.array([msg.point.x, msg.point.y, msg.point.z])
        q0 = np.delete(self.q5, 1)                          # bo khop 2 -> 4 phan tu
        try:
            q_ik = giai_dong_hoc_nguoc(self.robot, [p], q_bat_dau=q0)[0]
        except RuntimeError as e:
            self.get_logger().error(str(e))
            return
        q5 = q_day_du(q_ik, True)
        self.get_logger().info(f'muc tieu {p} -> q (do) = {np.degrees(q5).round(1)}')
        self.pub.publish(tao_trajectory([q5], [self.get_parameter('thoi_gian').value]))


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
