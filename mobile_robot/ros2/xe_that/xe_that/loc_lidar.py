"""Node LOC LIDAR cua xe that, chay tren Pi trong namespace /<ten>, NGAY SAU driver RPLIDAR C1 (sllidar_ros2,
launch/lidar.launch.py):

  NHAN  scan_tho  sensor_msgs/LaserScan cua sllidar_node, frame <ten>/lidar_c1 (do 27/10/2026: 720 tia -pi..pi, 10 Hz)
  PHAT  scan      cung luoi goc, frame <ten>/lidar_quet (link URDF, nhu xe Gazebo) -> rf2o, slam_toolbox, Nav2 dung
                  chung cau hinh voi mo phong (xe_mecanum/config/topic.yaml dan_duong.quet)

3 buoc:
  1. xoay ve HE XE. sllidar phat goc ROS = pi - goc lidar (sllidar_node.cpp) nen +x cua scan_tho chi ve phia DAY CAP
     (datasheet C1 hinh 2-4: x cua lidar = phia doi dien day cap). lidar_quay_do = goc cua +x scan_tho trong he xe:
     180 = day cap chay ve SAU xe (27/10/2026: day, bo mach tren xe hien ra o +x scan_tho, cach 2.5-8 cm). Xoay bang
     dich mang, giu goc -pi..pi: rf2o gia su lan quet doi xung quanh truc x (CLaserOdometry2D.cpp: -0.5 * fovh).
  2. bo goc_bo_sau_do do phia SAU xe (user 27/10/2026: nguoi day xe di sau xe luc ve ban do); 0 = khong bo.
  3. bo tia gan hon bo_gan_m (va range_min cua driver): day, bo mach tren chinh xe. Nua SAU xe dung nguong rieng
     bo_gan_sau_m (user 06/11/2026: quet ca 360 do, day cap dinh nua sau -> chi bo tia gan, tia xa hon van lay;
     can goc_bo_sau_do:=0, neu khong goc do van bi bo het). Tia bi day chan han thi khong co gia tri xa de lay.
  4. bo_cuong_do (mac dinh true): bo intensities - khong node nao tren laptop dung, ma lan quet nhe con ~3 KB thay vi
     ~6 KB (Wi-Fi truong 29/10/2026: Pi bo ~30 000 khung vi gui lai qua so lan, lan quet 6 KB = 5 manh IP, rot 1 manh
     la mat ca lan quet -> laptop chi nhan ~4 lan/s, tre ~2 s).
Tia bo = NaN (REP 117: phep do khong hop le) - rf2o, slam_toolbox, AMCL, costmap Nav2 deu bo qua.
Tham so doi duoc khi dang chay, vd thoi day tay: ros2 param set /xe_that/loc_lidar goc_bo_sau_do 0.0

Chay tay: ros2 run xe_that loc_lidar --ros-args -r __ns:=/<ten> -p ten:=<ten>
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

NAN = float('nan')


def so_tia_xoay(quay_do, angle_increment):
    """Goc lap lidar (do) -> so tia dich mang: tia cu i thanh tia moi i + k."""
    return round(math.radians(quay_do) / angle_increment)


def xoay(ds, k):
    """Dich vong k tia: moi[j] = cu[j - k]."""
    n = len(ds)
    return [ds[(j - k) % n] for j in range(n)]


def trong_goc_sau(goc, bo_sau_do):
    """goc (rad, he xe) nam trong bo_sau_do do quanh huong SAU xe (pi)?"""
    return bo_sau_do > 0 and abs(math.remainder(goc - math.pi, 2 * math.pi)) <= math.radians(bo_sau_do) / 2


def loc_quet(ranges, angle_min, angle_increment, range_min, quay_do, bo_sau_do, bo_gan_m, bo_gan_sau_m=0.0):
    """ranges cua scan_tho -> ranges theo he xe (cung luoi goc angle_min + j * angle_increment), tia bo = NaN."""
    r = xoay(list(ranges), so_tia_xoay(quay_do, angle_increment))
    gan = max(range_min, bo_gan_m)
    for j, x in enumerate(r):
        a = angle_min + j * angle_increment
        if x < gan or trong_goc_sau(a, bo_sau_do) or (x < bo_gan_sau_m and trong_goc_sau(a, 180.0)):
            r[j] = NAN
    return r


class LocLidar(Node):
    def __init__(self):
        super().__init__('loc_lidar')
        ten = self.declare_parameter('ten', '').value
        if not ten:
            raise ValueError('loc_lidar can tham so ten (ten xe)')
        self.khung = ten + '/lidar_quet'
        self.declare_parameter('lidar_quay_do', 180.0)
        self.declare_parameter('goc_bo_sau_do', 90.0)
        self.declare_parameter('bo_gan_m', 0.10)
        self.declare_parameter('bo_gan_sau_m', 0.20)
        self.declare_parameter('bo_cuong_do', True)
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_tho', self._nhan, qos_profile_sensor_data)

    def _nhan(self, m):
        quay, sau, gan, gan_sau = (self.get_parameter(p).value
                                   for p in ('lidar_quay_do', 'goc_bo_sau_do', 'bo_gan_m', 'bo_gan_sau_m'))
        m.ranges = loc_quet(m.ranges, m.angle_min, m.angle_increment, m.range_min, quay, sau, gan, gan_sau)
        m.intensities = [] if self.get_parameter('bo_cuong_do').value else xoay(
            list(m.intensities), so_tia_xoay(quay, m.angle_increment))
        m.header.frame_id = self.khung
        self.pub.publish(m)


def main():
    rclpy.init()
    n = LocLidar()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()
