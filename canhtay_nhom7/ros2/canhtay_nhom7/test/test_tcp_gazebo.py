from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

from canhtay_nhom7.tcp_gazebo import tim_link


def _tf(*ten):
    m = TFMessage()
    for i, t in enumerate(ten):
        x = TransformStamped()
        x.child_frame_id = t
        x.transform.translation.x = float(i)
        m.transforms.append(x)
    return m


def test_tim_link_tcp_co_tien_to_model():
    # ten THAT bridge Jazzy phat (ros2 topic echo /model/canhtay_nhom7/pose, 26/09/2026): 'model/link'
    t = tim_link(_tf('canhtay_nhom7/link_6', 'canhtay_nhom7/tcp', 'canhtay_nhom7/link_5'))
    assert t is not None and t.transform.translation.x == 1.0
    t = tim_link(_tf('canhtay_nhom7::link_6', 'canhtay_nhom7::tcp'))     # dang scoped name cua gz
    assert t is not None and t.transform.translation.x == 1.0


def test_tim_link_tcp_khong_tien_to():
    assert tim_link(_tf('link_6', 'tcp')).transform.translation.x == 1.0


def test_khong_nham_ten_gan_giong():
    assert tim_link(_tf('tcp_joint', 'xtcp', 'canhtay_nhom7::tcp_x')) is None
    assert tim_link(_tf('canhtay_nhom7/tcp_joint', 'canhtay_nhom7/xtcp', 'canhtay_nhom7')) is None
