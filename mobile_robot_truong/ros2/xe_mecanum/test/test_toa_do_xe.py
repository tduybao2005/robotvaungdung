"""Node toa_do_xe: TF <ten>/map -> <ten>/base_link -> /<ten>/pose_ban_do [x, y, theta]. Ban be doc topic nay de dieu
khien nen TF cu phai ngung phat, khong lap so cu. Can source ROS."""
import math
import os

from geometry_msgs.msg import Transform
import pytest

from xe_mecanum.nut_xe import doc_topic
from xe_mecanum.toa_do_xe import chu_toa_do, nhan_toa_do, TF_CU_S, toa_do_tu_tf, TuoiTf

TOPIC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'topic.yaml')


def _tf(x, y, yaw):
    t = Transform()
    t.translation.x, t.translation.y = float(x), float(y)
    t.rotation.z, t.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


def test_yaw_0_90_180():
    assert toa_do_tu_tf(_tf(0, 0, 0))[2] == pytest.approx(0)
    assert toa_do_tu_tf(_tf(0, 0, math.pi / 2))[2] == pytest.approx(math.pi / 2)
    assert abs(toa_do_tu_tf(_tf(0, 0, math.pi))[2]) == pytest.approx(math.pi)
    assert toa_do_tu_tf(_tf(0, 0, -2.0))[2] == pytest.approx(-2.0)
    assert toa_do_tu_tf(_tf(0, 0, 1.5 * math.pi))[2] == pytest.approx(-math.pi / 2)     # trong -pi..pi


def test_giu_nguyen_x_y():
    ra = toa_do_tu_tf(_tf(1.25, -0.75, 0.3))
    assert isinstance(ra, list) and len(ra) == 3
    assert ra[:2] == pytest.approx([1.25, -0.75]) and ra[2] == pytest.approx(0.3)


def test_tf_cu_thi_ngung():
    # stamp theo dong ho Pi, bay_gio theo gio may laptop: chi so stamp voi chinh no, khong tru cho nhau
    t = TuoiTf()
    pi = 5_000_000_000_000
    assert t.moi(pi, 100.0)
    assert t.moi(pi, 100.0 + TF_CU_S - 0.01)
    assert not t.moi(pi, 100.0 + TF_CU_S + 0.01)
    assert not t.moi(pi, 200.0)
    assert t.moi(pi + 1, 200.1)                 # lidar chay lai
    assert t.moi(pi + 1, 200.5)
    assert not t.moi(pi + 1, 201.2)


def test_topic_khai_trong_yaml():
    assert doc_topic(TOPIC)['dan_duong']['pose_ban_do'] == 'pose_ban_do'


def test_chu_toa_do_giong_app():
    # app_xe.CuaSoXe._cap_nhat: thay chi lai bang RViz nen chu tren RViz phai y nhu app
    assert chu_toa_do([1.2345, -0.5, math.pi / 2]) == 'x 1.234 m\ny -0.500 m\ntheta 1.571 rad (90.0 do)'
    assert chu_toa_do(None) == 'x -\ny -\ntheta -'


def test_nhan_toa_do_theo_xe_tren_ban_do():
    from visualization_msgs.msg import Marker
    m = nhan_toa_do('xe_that/map', (1.5, -0.25), chu_toa_do([1.5, -0.25, 0.0]))
    assert m.header.frame_id == 'xe_that/map' and m.type == Marker.TEXT_VIEW_FACING and m.action == Marker.ADD
    assert (m.pose.position.x, m.pose.position.y) == (1.5, -0.25) and 0.2 < m.pose.position.z < 0.8
    assert m.text == 'x 1.500 m\ny -0.250 m\ntheta 0.000 rad (0.0 do)'
    assert 0.05 < m.scale.z < 0.3 and m.color.a == 1.0 and m.color.g > m.color.r and m.color.g > m.color.b
    assert m.ns and nhan_toa_do('xe_that/map', (0, 0), 'x').id == m.id      # cung ns + id: chu cu bi thay


def test_topic_nhan_toa_do_trong_yaml():
    assert doc_topic(TOPIC)['dan_duong']['nhan_toa_do'] == 'nhan_toa_do'


def test_rviz_hien_toa_do_xe():
    import yaml
    with open(os.path.join(os.path.dirname(TOPIC), '..', 'rviz', 'xe.rviz')) as f:
        r = yaml.safe_load(f)
    m = [d for d in r['Visualization Manager']['Displays'] if d.get('Name') == 'Toa do xe']
    assert len(m) == 1 and m[0]['Class'] == 'rviz_default_plugins/Marker' and m[0]['Enabled'] is True
    assert m[0]['Topic']['Value'] == '/TEN/nhan_toa_do'
