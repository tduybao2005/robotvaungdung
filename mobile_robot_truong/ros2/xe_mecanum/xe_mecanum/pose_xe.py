"""Node POSE XE cua MOT xe, chay trong namespace /<ten> (xe_mecanum/sinh_xe.py bat cho moi xe).

Toa do xe THAT trong the gioi, doc thang tu Gazebo, khong qua dong hoc. Plugin goc gz-sim-pose-publisher-system
(urdf/xe.urdf.xacro, publish_model_pose) phat Pose cua MODEL <ten> so voi world len /model/<ten>/pose; sinh_xe.py
bac cau sang tf2_msgs/TFMessage. Day DUNG la so Gazebo hien khi bam <ten> tren Entity Tree (Component Inspector >
Pose): goc model = goc base_link = diem tren MAT SAN ngay duoi tam xe -> x, y = tam xe theo phuong ngang, z ~ 0.
Phat gon thanh /<ten>/pose (ten: config/topic.yaml, muc do.pose):
    Float64MultiArray [x, y, theta]   m, m, rad; theta trong (-pi, pi], nguoc kim dong ho la duong
Cung phat TF world -> <ten>/base_link (cho RViz; robot_state_publisher noi tiep <ten>/base_link -> <ten>/banh_N).
Tham so tf_that (mac dinh true): SLAM / Nav2 dinh vi CHI bang lidar (rf2o phat <ten>/odom -> <ten>/base_link) thi
base_link khong duoc co 2 khung cha -> ban_do.launch.py / dan_duong.launch.py dat tf_that = false luc dang chay
(ros2 param set /<ten>/pose_xe tf_that false). /<ten>/pose van phat so that de so sanh.

Chay tay: ros2 run xe_mecanum pose_xe --ros-args -r __ns:=/<ten> -p ten:=<ten>
"""
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

from xe_mecanum import dong_hoc as dh
from xe_mecanum.nut_xe import doc_topic


def topic_gazebo(ten):
    """Topic mac dinh cua PosePublisher gan vao model <ten>."""
    return '/model/%s/pose' % ten


def tim_model(tf_msg, ten):
    """TransformStamped cua model <ten> trong TFMessage cua PosePublisher, hoac None."""
    return next((t for t in tf_msg.transforms if t.child_frame_id.replace('::', '/') == ten), None)


def tu_the(tf_msg, ten):
    """TFMessage cua PosePublisher -> [x, y, theta] cua model <ten> so voi world; khong co model -> None."""
    xe = tim_model(tf_msg, ten)
    if xe is None:
        return None
    p, q = xe.transform.translation, xe.transform.rotation
    return [p.x, p.y, dh.goc_yaw(q.x, q.y, q.z, q.w)]


class PoseXe(Node):
    def __init__(self):
        super().__init__('pose_xe')
        self.ten = self.declare_parameter('ten', '').value
        if not self.ten:
            raise ValueError('pose_xe can tham so ten (ten xe, dat luc spawn)')
        self.pub = self.create_publisher(Float64MultiArray, doc_topic()['do']['pose'], 10)
        self.create_subscription(TFMessage, topic_gazebo(self.ten), self._nhan, 10)
        self.tf = TransformBroadcaster(self)
        self.tf_that = self.declare_parameter('tf_that', True).value
        self.add_on_set_parameters_callback(self._doi_tham_so)
        self._da_bao = False

    def _doi_tham_so(self, ds):
        for p in ds:
            if p.name == 'tf_that':
                self.tf_that = bool(p.value)
                self.get_logger().info('tf_that = %s: %s' % (self.tf_that, 'phat TF world -> %s/base_link' % self.ten
                                       if self.tf_that else 'KHONG phat TF (lidar dinh vi)'))
        return SetParametersResult(successful=True)

    def _nhan(self, msg):
        kq = tu_the(msg, self.ten)
        if kq is None:
            if not self._da_bao:
                self.get_logger().error('khong thay model %r trong %s, chi co: %s' % (
                    self.ten, topic_gazebo(self.ten), [t.child_frame_id for t in msg.transforms]))
                self._da_bao = True
            return
        self.pub.publish(Float64MultiArray(data=kq))
        if not self.tf_that:
            return
        t = tim_model(msg, self.ten)
        t.header.frame_id, t.child_frame_id = 'world', self.ten + '/base_link'
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    n = PoseXe()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()
