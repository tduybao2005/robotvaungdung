"""Node LIDAR XE cua MOT xe, chay trong namespace /<ten> (xe_mecanum/sinh_xe.py bat cho moi xe).

Gazebo gpu_lidar lidar_c1 (RPLIDAR C1, urdf/xe.urdf.xacro) phat LaserScan voi frame '<ten>::base_link::lidar_c1'
- ten noi bo cua Gazebo, khong co trong cay TF. Node nay chep nguyen lan quet tu /<ten>/scan_gz (ros_gz_bridge)
sang /<ten>/scan (ten: config/topic.yaml, muc dan_duong.quet), chi doi frame thanh <ten>/lidar_quet - khung
robot_state_publisher phat tu link lidar_quet. Xe that: Pi phat /xe_that/scan_pi (frame xe_that/lidar_quet san),
nav_xe.py chay node nay voi scan_gz:=scan_pi tren laptop de Pi chi gui MOT ban qua Wi-Fi. SLAM / Nav2 dung chung mot
cau hinh.

Chay tay: ros2 run xe_mecanum lidar_xe --ros-args -r __ns:=/<ten> -p ten:=<ten>
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from xe_mecanum.nut_xe import doc_topic


def khung_quet(ten):
    """Khung TF cua lan quet lidar xe <ten> (link lidar_quet + frame_prefix '<ten>/' cua robot_state_publisher)."""
    return ten + '/lidar_quet'


def doi_khung(msg, khung):
    """LaserScan -> chinh no voi header.frame_id = khung; du lieu quet, thoi diem giu nguyen."""
    msg.header.frame_id = khung
    return msg


class LidarXe(Node):
    def __init__(self):
        super().__init__('lidar_xe')
        ten = self.declare_parameter('ten', '').value
        if not ten:
            raise ValueError('lidar_xe can tham so ten (ten xe, dat luc spawn)')
        self.khung = khung_quet(ten)
        self.pub = self.create_publisher(LaserScan, doc_topic()['dan_duong']['quet'], qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_gz', lambda m: self.pub.publish(doi_khung(m, self.khung)),
                                 qos_profile_sensor_data)


def main():
    rclpy.init()
    n = LidarXe()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()
