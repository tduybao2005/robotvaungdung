"""
Node: toa do diem cuoi DOC THANG TU PLUGIN GAZEBO (gz-sim-pose-publisher-system), khong qua dong
hoc / DH nao. Plugin phat vi tri moi link (gz.msgs.Pose_V) len /model/canhtay_nhom7/pose;
gazebo.launch.py bac cau sang ROS 2 thanh tf2_msgs/msg/TFMessage - GIU TEN link trong
child_frame_id (khac PoseArray cua canhtay_moi: mat ten, phai doan poses[0]). Node chon dung
link 'tcp' (khai bao trong urdf/canhtay.urdf.xacro) roi phat /tcp_pose.

Chay: ros2 run canhtay_nhom7 tcp_gazebo   (gazebo.launch.py tu chay)
"""
import re

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

TOPIC_GAZEBO = '/model/canhtay_nhom7/pose'
TEN_LINK = 'tcp'
KHUNG = 'base_link'     # PosePublisher phat pose link so voi model; model gan cung tai goc = base_link


def tim_link(tf_msg, ten=TEN_LINK):
    """TransformStamped cua link `ten`, hoac None. Ten co the kem tien to model: bridge Jazzy
    (gz.msgs.Pose_V -> TFMessage) that su ghi child_frame_id = 'canhtay_nhom7/tcp' (dau '/',
    frame_id = 'canhtay_nhom7') - do bang ros2 topic echo 26/09/2026; van nhan ca dang 'model::tcp'."""
    for t in tf_msg.transforms:
        if re.split(r'::|/', t.child_frame_id)[-1] == ten:
            return t
    return None


class TcpGazebo(Node):
    def __init__(self):
        super().__init__('tcp_gazebo')
        self.pub = self.create_publisher(PointStamped, '/tcp_pose', 10)
        self.create_subscription(TFMessage, TOPIC_GAZEBO, self._nhan, 10)
        self._da_bao = False

    def _nhan(self, msg):
        t = tim_link(msg)
        if t is None:
            if not self._da_bao:
                self.get_logger().error('khong thay link %r trong %s, chi co: %s'
                                        % (TEN_LINK, TOPIC_GAZEBO, [x.child_frame_id for x in msg.transforms]))
                self._da_bao = True
            return
        p = PointStamped()
        p.header.stamp = t.header.stamp
        p.header.frame_id = KHUNG
        v = t.transform.translation
        p.point.x, p.point.y, p.point.z = v.x, v.y, v.z
        self.pub.publish(p)


def main():
    rclpy.init()
    node = TcpGazebo()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
