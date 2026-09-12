"""
Node dong hoc THUAN: doc /joint_states -> nhan 10 ma tran DH (numpy) -> pose dau dung cu.
Publish /tool_pose, /tool_trace (vet but, chi khi dau but gan mat ban z < nguong_ha_but).
Moi 1 s doi chieu voi TF base_link->tool0 do robot_state_publisher tinh tu URDF:
sai lech ~1e-6 chung to URDF va bang DH la mot.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener, TransformException
from spatialmath.base import r2q

from canhtay_arm.dong_hoc_v2 import fk, TEN_KHOP


class FKNode(Node):
    def __init__(self):
        super().__init__('fk_node')
        self.declare_parameter('nguong_ha_but', 0.02)
        self.q = np.zeros(5)
        self.co_du_lieu = False
        self.vet = []
        self.pub_pose = self.create_publisher(PoseStamped, '/tool_pose', 10)
        self.pub_vet = self.create_publisher(Marker, '/tool_trace', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint, 10)
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_timer(1.0, self.doi_chieu_tf)

    def cb_joint(self, msg):
        for ten, goc in zip(msg.name, msg.position):
            if ten in TEN_KHOP:
                self.q[TEN_KHOP.index(ten)] = goc
        self.co_du_lieu = True
        T = fk(self.q)
        p, quat = T[:3, 3], r2q(T[:3, :3])          # quat = [w, x, y, z]

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = 'base_link'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, p)
        pose.pose.orientation.w, pose.pose.orientation.x, \
            pose.pose.orientation.y, pose.pose.orientation.z = map(float, quat)
        self.pub_pose.publish(pose)

        if p[2] < self.get_parameter('nguong_ha_but').value:
            self.vet.append(Point(x=float(p[0]), y=float(p[1]), z=float(p[2])))
            self.pub_vet.publish(self.marker_vet(msg.header.stamp))

    def marker_vet(self, stamp):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = 'vet_but', 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.005
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.45, 0.9, 1.0
        m.points = list(self.vet)
        return m

    def doi_chieu_tf(self):
        if not self.co_du_lieu:
            return
        try:
            tf = self.tf_buf.lookup_transform('base_link', 'tool0', rclpy.time.Time())
        except TransformException as e:
            self.get_logger().warn(f'Chua co TF base_link->tool0: {e}')
            return
        t = tf.transform.translation
        p_tf = np.array([t.x, t.y, t.z])
        p_fk = fk(self.q)[:3, 3]
        self.get_logger().info(
            f'dau but FK = {np.round(p_fk, 4)} | TF = {np.round(p_tf, 4)} | sai lech = {np.linalg.norm(p_fk - p_tf):.2e} m')


def main():
    rclpy.init()
    node = FKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
