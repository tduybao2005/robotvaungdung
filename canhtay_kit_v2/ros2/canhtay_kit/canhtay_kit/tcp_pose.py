"""
Node nho: subscribe /joint_states, tinh toa do diem cuoi (dau ngon kim that) bang
dong_hoc.tcp(), publish len /tcp_pose (geometry_msgs/msg/PointStamped).

Cong thuc tinh DA CO SAN trong dong_hoc.py (BANG_DH, kiem chung doc lap voi
tcp_urdf() - xem test_dong_hoc.py). Node nay chi la "cau noi" dua ket qua ra topic
ROS2 - dung y het cach bang_khop.py hien no len GUI (dong "Gazebo do ve"), chi khac
la publish thay vi ve nhan tren man hinh.

LUU Y: day la duong tinh RIENG cua project (dong_hoc.py, co DH ben trong), dung de
doi chieu/kiem chung noi bo - KHONG phai topic goi cho ben ngoai. Topic Gazebo tu
sinh (khong qua tinh toan) la /model/canhtay_kit/pose, xem urdf/tcp_native.xacro.

Chay:  ros2 run canhtay_kit tcp_pose
Tham so ROS:
       khung_gazebo  (frame_id cua joint_state_broadcaster, mac dinh 'base_link' -
                      giong bang_khop.py, de bo qua ke la tren /joint_states)
"""
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState

from canhtay_kit import dong_hoc as dh

KHUNG_GAZEBO = 'base_link'


class TcpPose(Node):
    def __init__(self):
        super().__init__('tcp_pose')
        self.declare_parameter('khung_gazebo', KHUNG_GAZEBO)
        self.khung_gazebo = self.get_parameter('khung_gazebo').value
        self.pub = self.create_publisher(PointStamped, '/tcp_pose', 10)
        self.create_subscription(JointState, '/joint_states', self._nhan, 10)

    def _nhan(self, msg):
        """CHI nhan ban tin cua joint_state_broadcaster - xem bang_khop.py._nhan."""
        if msg.header.frame_id != self.khung_gazebo:
            return
        goc = dict(zip(msg.name, msg.position))
        try:
            q_urdf = [goc['joint_%d' % i] for i in range(1, dh.SO_KHOP + 1)]
        except KeyError:
            return          # ban tin chua du 6 khop, bo qua cho lan sau
        # Gazebo noi GOC URDF; dong_hoc.tcp() nhan GOC NGUOI DUNG -> quy doi truoc.
        x, y, z = dh.tcp(dh.tu_urdf(q_urdf))
        diem = PointStamped()
        diem.header.stamp = msg.header.stamp
        diem.header.frame_id = self.khung_gazebo
        diem.point.x, diem.point.y, diem.point.z = float(x), float(y), float(z)
        self.pub.publish(diem)


def main():
    rclpy.init()
    node = TcpPose()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
