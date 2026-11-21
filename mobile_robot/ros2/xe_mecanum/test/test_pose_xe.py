"""Node pose_xe: TFMessage cua PosePublisher -> [x, y, theta] = Pose cua MODEL <ten> so voi world, dung so Gazebo
hien khi bam xe1 tren Entity Tree (Component Inspector > Pose). Goc model = goc base_link = diem tren MAT SAN ngay
duoi tam xe. Can source ROS (import message). Ten khung do ros_gz_bridge doi '::' thanh '/'."""
import math
import os

from geometry_msgs.msg import TransformStamped
import pytest
from tf2_msgs.msg import TFMessage

from xe_mecanum.nut_xe import doc_topic
from xe_mecanum.pose_xe import topic_gazebo, tu_the

TOPIC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'topic.yaml')


def _tf(cha, con, x, y, z, yaw):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = cha, con
    v = t.transform.translation
    v.x, v.y, v.z = x, y, z
    q = t.transform.rotation
    q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


@pytest.mark.parametrize('x, y, theta', [(0.0, 0.0, 0.0), (1.0, -2.0, math.pi / 2), (-3.5, 0.25, -2.5),
                                         (0.0, 0.0, math.pi)])
def test_chi_co_pose_model_la_du(x, y, theta):
    # PosePublisher publish_model_pose = true, publish_link_pose = false -> moi tin chi co 1 phan tu: model
    kq = tu_the(TFMessage(transforms=[_tf('san_phang', 'xe1', x, y, -1e-8, theta)]), 'xe1')
    assert kq[:2] == pytest.approx([x, y])
    assert math.cos(kq[2] - theta) == pytest.approx(1.0) and -math.pi < kq[2] <= math.pi


def test_lay_dung_model_khong_lay_link():
    m = TFMessage(transforms=[_tf('xe1', 'xe1/base_link', 0.5, 0.5, 0.0, 1.0),
                              _tf('san_phang', 'xe1', 2.0, 3.0, 0.0, 0.25)])
    assert tu_the(m, 'xe1') == pytest.approx([2.0, 3.0, 0.25])


def test_khong_co_model_thi_none():
    assert tu_the(TFMessage(transforms=[_tf('san_phang', 'xe2', 1.0, 0.0, 0.0, 0.0)]), 'xe1') is None


def test_topic_gazebo_mac_dinh_cua_pose_publisher():
    assert topic_gazebo('xe1') == '/model/xe1/pose'


def test_topic_pose_tuong_doi():
    assert doc_topic(TOPIC)['do']['pose'] == 'pose'


def test_tat_tf_that_khi_dinh_vi_bang_lidar():
    # SLAM / Nav2: rf2o phat <ten>/odom -> <ten>/base_link, ma base_link chi duoc 1 khung cha -> pose_xe thoi phat
    # world -> base_link khi tf_that = false (doi luc dang chay: ros2 param set). /<ten>/pose (so that) van phat.
    import types
    import rclpy
    from rclpy.parameter import Parameter
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')
    from xe_mecanum.pose_xe import PoseXe

    def tin():
        return TFMessage(transforms=[_tf('phong_thu', 'xe1', 1.0, 2.0, 0.0, 0.5)])
    rclpy.init(args=['--ros-args', '-p', 'ten:=xe1'], domain_id=213)    # khong lan vao domain 5 / 6
    try:
        n = PoseXe()
        gui, pose = [], []
        n.tf = types.SimpleNamespace(sendTransform=gui.append)
        n.pub = types.SimpleNamespace(publish=lambda m: pose.append(list(m.data)))
        assert n.get_parameter('tf_that').value is True
        n._nhan(tin())
        assert [(t.header.frame_id, t.child_frame_id) for t in gui] == [('world', 'xe1/base_link')]
        assert n.set_parameters([Parameter('tf_that', value=False)])[0].successful
        n._nhan(tin())
        assert len(gui) == 1 and pose == [pytest.approx([1.0, 2.0, 0.5])] * 2
        assert n.set_parameters([Parameter('tf_that', value=True)])[0].successful
        n._nhan(tin())
        assert len(gui) == 2
        n.destroy_node()
    finally:
        rclpy.try_shutdown()
