"""Lidar xe that (Pi): driver RPLIDAR C1 (sllidar_ros2 cua Slamtec, build tu nguon - docs/xe_that.md muc 6) +
node loc_lidar, namespace /<ten>:

    ros2 launch xe_that lidar.launch.py                       # ve ban do: day tay, bo 90 do phia sau xe
    ros2 launch xe_that lidar.launch.py goc_bo_sau_do:=0      # giu ca vong: nua sau chi bo tia < bo_gan_sau_m (0.20)

Topic: /<ten>/scan_tho (driver, frame <ten>/lidar_c1) -> /<ten>/scan_pi (he xe, frame <ten>/lidar_quet). Laptop
chep MOT ban /<ten>/scan_pi sang /<ten>/scan (lidar_xe trong xe_mecanum ban_do / dan_duong): moi node doc /scan qua
Wi-Fi la Pi gui them mot ban (Nav2 6 node -> Wi-Fi truong nghen, tre ~1.5 s, 29/10/2026). TF
<ten>/base_link -> <ten>/lidar_quet do may laptop phat (robot_state_publisher trong xe_mecanum ban_do / dan_duong).
Thong so driver chep tu sllidar_ros2/launch/sllidar_c1_launch.py (C1: 460800 baud, Standard 5 kHz, 10 Hz).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Fast DDS chi gui toi dia chi cung mang con voi Pi (bo dia chi Docker / Tailscale cua laptop): config/fastdds_pi.xml
FASTDDS = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'fastdds_pi.xml')


def generate_launch_description():
    ten = LaunchConfiguration('ten')

    def so(ten_ts):
        return ParameterValue(LaunchConfiguration(ten_ts), value_type=float)

    return LaunchDescription([
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.normpath(FASTDDS)),
        DeclareLaunchArgument('ten', default_value='xe_that', description='ten xe = namespace ROS'),
        DeclareLaunchArgument('cong', default_value='/dev/ttyUSB0', description='cong USB cua C1 (CP210x)'),
        DeclareLaunchArgument('lidar_quay_do', default_value='180',
                              description='goc cua +x scan_tho (phia day cap C1) trong he xe; 180 = day cap ra sau'),
        DeclareLaunchArgument('goc_bo_sau_do', default_value='90', description='bo bao nhieu do phia sau xe; 0 = khong bo'),
        DeclareLaunchArgument('bo_gan_m', default_value='0.10', description='bo tia gan hon (m): day, bo mach tren xe'),
        DeclareLaunchArgument('bo_gan_sau_m', default_value='0.20', description='nua SAU xe: bo tia gan hon (m), xa hon giu'),
        DeclareLaunchArgument('ra', default_value='scan_pi',
                              description='topic ra: scan_pi (laptop chep sang scan) | scan (Pi tu dinh vi, vrobot.launch.py)'),
        Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar_node', namespace=ten, output='screen',
             parameters=[{'channel_type': 'serial', 'serial_port': LaunchConfiguration('cong'),
                          'serial_baudrate': 460800, 'frame_id': [ten, '/lidar_c1'], 'inverted': False,
                          'angle_compensate': True, 'scan_mode': 'Standard'}],
             remappings=[('scan', 'scan_tho')]),
        Node(package='xe_that', executable='loc_lidar', namespace=ten, output='screen',
             parameters=[{'ten': ten, 'lidar_quay_do': so('lidar_quay_do'), 'goc_bo_sau_do': so('goc_bo_sau_do'),
                          'bo_gan_m': so('bo_gan_m'), 'bo_gan_sau_m': so('bo_gan_sau_m')}],
             remappings=[('scan', LaunchConfiguration('ra'))]),
    ])
