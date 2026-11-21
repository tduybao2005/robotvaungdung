"""Node lidar_xe: LaserScan cua Gazebo (frame '<ten>::base_link::lidar_c1') -> /<ten>/scan voi frame TF
<ten>/lidar_quet (robot_state_publisher co khung nay). Xe that (sllidar_ros2) phat thang frame do. Can source ROS."""
import os

import pytest
from sensor_msgs.msg import LaserScan

from xe_mecanum.lidar_xe import doi_khung, khung_quet
from xe_mecanum.nut_xe import doc_topic

TOPIC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'topic.yaml')


def test_khung_quet_theo_ten_xe():
    assert khung_quet('xe1') == 'xe1/lidar_quet'
    assert khung_quet('xe_that') == 'xe_that/lidar_quet'


def test_doi_khung_giu_nguyen_du_lieu_quet():
    m = LaserScan()
    m.header.frame_id = 'xe1::base_link::lidar_c1'
    m.header.stamp.sec, m.header.stamp.nanosec = 12, 345
    m.angle_min, m.angle_max, m.angle_increment = -3.14, 3.13, 0.0126
    m.range_min, m.range_max = 0.05, 12.0
    m.ranges = [0.9, float('inf'), 1.5]
    r = doi_khung(m, 'xe1/lidar_quet')
    assert r.header.frame_id == 'xe1/lidar_quet'
    assert (r.header.stamp.sec, r.header.stamp.nanosec) == (12, 345)
    assert list(r.ranges) == pytest.approx([0.9, float('inf'), 1.5])           # float32
    assert r.angle_min == m.angle_min and r.range_max == 12.0


def test_topic_quet_tuong_doi_trong_namespace_xe():
    t = doc_topic(TOPIC)['dan_duong']
    assert t['quet'] == 'scan'
