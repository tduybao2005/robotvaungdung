"""
Ve so 6 tren mat ban trong Gazebo: giai IK toan bo quy dao (HOME -> ve -> HOME),
gui MOT JointTrajectory, publish duong tham chieu mau cam de xem trong RViz.
Chay:  ros2 run canhtay_arm draw_six --ros-args -p use_sim_time:=true
"""
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker
from trajectory_msgs.msg import JointTrajectory

from canhtay_arm.dong_hoc_v2 import build_robot
from canhtay_arm.quy_dao_so_6 import tao_kich_ban, diem_so_6
from canhtay_arm.ik_node import tao_trajectory


class DrawSix(Node):
    def __init__(self):
        super().__init__('draw_six')
        self.declare_parameter('dt', 0.08)
        self.pub_traj = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.pub_ref = self.create_publisher(Marker, '/so_6_tham_chieu', 10)

    def chay(self):
        dt = self.get_parameter('dt').value
        robot = build_robot(khoa_khop_2=True)
        self.get_logger().info('Dang giai dong hoc nguoc ...')
        ds_q, ha_but, duong_ve = tao_kich_ban(robot, khoa_khop_2=True)
        self.get_logger().info(f'{len(ds_q)} buoc, {ha_but.sum()} buoc ha but, '
                               f'tong {len(ds_q) * dt:.1f} s')

        m = Marker()
        m.header.frame_id = 'base_link'
        m.ns, m.id, m.type, m.action = 'so_6', 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.005
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.55, 0.0, 1.0
        m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in diem_so_6()]

        moc = [(i + 1) * dt for i in range(len(ds_q))]
        traj = tao_trajectory(ds_q, moc)
        # cho publisher ket noi voi controller roi moi gui
        rclpy.spin_once(self, timeout_sec=1.0)
        self.pub_ref.publish(m)
        self.pub_traj.publish(traj)
        self.get_logger().info('Da gui quy dao. Xem Gazebo / RViz (Marker /tool_trace, /so_6_tham_chieu).')
        # giu node song them de marker duoc nhan
        rclpy.spin_once(self, timeout_sec=2.0)


def main():
    rclpy.init()
    node = DrawSix()
    node.chay()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
