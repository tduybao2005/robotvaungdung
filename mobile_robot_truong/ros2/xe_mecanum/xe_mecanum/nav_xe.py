"""Node CHUNG cua launch/ban_do.launch.py (ve ban do) va launch/dan_duong.launch.py (chi diem cho xe di) cho MOT
xe <ten>, dinh vi CHI bang lidar (user 20/10/2026, khong encoder):
  rf2o_laser_odometry  (CO SAN, ros2/ben_ngoai.repos) /<ten>/scan -> TF <ten>/odom -> <ten>/base_link, /<ten>/odom_lidar
  doi_xung             /<ten>/cmd_vel_robot (Twist: Nav2) -> /<ten>/cmd_vel (xung 4 banh; xe that
                       chi chay dung xung 0.2: tham_so_doi_xung)
  toa_do_xe            TF <ten>/map -> <ten>/base_link -> /<ten>/pose_ban_do [x, y, theta] cho app_xe va ban be,
                       /<ten>/nhan_toa_do (chu x y theta noi tren xe trong RViz)
  mo phong (sim):      tat TF that world -> <ten>/base_link cua pose_xe (base_link chi duoc MOT khung cha)
  xe that:             robot_state_publisher (TF <ten>/base_link -> <ten>/lidar_quet tu URDF, nhu sinh_xe.py lam cho
                       xe Gazebo) + joint_state_publisher (banh dung 0, chi de RViz ve du xe - xe khong co encoder);
                       lidar_xe chep /<ten>/scan_pi (Pi phat, xe_that/launch/lidar.launch.py) sang /<ten>/scan: Pi chi
                       gui MOT ban qua Wi-Fi, cac node tren laptop doc ban chep (29/10/2026: 6 node doc thang
                       -> Pi gui 6 ban, Wi-Fi truong nghen, ping Pi ~1.5 s, rf2o chi nhan 0.5 lan quet/s)
  rviz2                rviz/xe.rviz voi TEN = ten (Fixed Frame <ten>/map)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

from xe_mecanum import hinh_hoc as hh
from xe_mecanum.cau_hinh import file_theo_xe, tham_so_rf2o

GOI = 'xe_mecanum'
# pose_xe chi co khi quan_ly_xe da bat node cho xe vua sinh -> thu lai toi 30 lan
TAT_TF_THAT = ('for i in $(seq 30); do ros2 param set /{ten}/pose_xe tf_that false && exit 0; sleep 1; done; '
               'echo "KHONG tat duoc TF that: chua co /{ten}/pose_xe (xe {ten} da sinh trong Gazebo chua?)"; exit 1')


def tham_so_doi_xung(sim, ts):
    """Xe that chi chay MOT muc xung (user 27/10/2026: "chi cho no chay voi toc do co 0.2"; xung 0.1 motor dung yen):
    xung_toi_thieu = xung_toi_da = gioi_han.xung_dan_duong. Mo phong: lenh nho giu nguyen."""
    return {} if sim else {'xung_toi_thieu': hh.xung_dan_duong(ts)}


def cac_node_lidar(ten, sim):
    """[tat TF that (mo phong) | URDF + lidar_xe xe that, rf2o, doi_xung, toa_do_xe] cho xe <ten>; sim = gio Gazebo."""
    share = get_package_share_directory(GOI)
    ts = hh.doc(os.path.join(share, 'config', 'thong_so.yaml'))
    gio = {'use_sim_time': sim}
    ds = [Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node', name='rf2o', namespace=ten,
               output='screen', parameters=[tham_so_rf2o(ten, ts), gio]),
          Node(package=GOI, executable='doi_xung', namespace=ten, output='screen',
               parameters=[tham_so_doi_xung(sim, ts), gio]),
          Node(package=GOI, executable='toa_do_xe', namespace=ten, output='screen',
               parameters=[{'ten': ten}, gio])]
    if sim:
        ds.insert(0, ExecuteProcess(cmd=['bash', '-c', TAT_TF_THAT.format(ten=ten)], name='tat_tf_that',
                                    output='screen'))
    else:
        import xacro                                    # Pi (vrobot.launch.py) khong co xacro
        urdf = xacro.process_file(os.path.join(share, 'urdf', 'xe.urdf.xacro')).toxml()
        ds[:0] = [Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ten,
                       output='screen', parameters=[{'robot_description': urdf, 'frame_prefix': ten + '/'}, gio]),
                  Node(package='joint_state_publisher', executable='joint_state_publisher', namespace=ten,
                       output='screen', parameters=[gio]),
                  Node(package=GOI, executable='lidar_xe', namespace=ten, output='screen',
                       parameters=[{'ten': ten}, gio], remappings=[('scan_gz', 'scan_pi')])]
    return ds


def node_rviz(ten, sim):
    rviz = file_theo_xe(os.path.join(get_package_share_directory(GOI), 'rviz', 'xe.rviz'), ten)
    return Node(package='rviz2', executable='rviz2', arguments=['-d', rviz], output='screen',
                parameters=[{'use_sim_time': sim}])
