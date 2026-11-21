"""Node ROS cua MOT xe (xe_mecanum/sinh_xe.py, cau_xe.launch.py): ten / topic. Can source ROS."""
from xe_mecanum.sinh_xe import cau_topic, doi_ten_topic, kiem_doi_xe


def test_kiem_doi_xe_bat_loi():
    ok = {'ten': 'xe1', 'x': 0.0, 'y': 0.0, 'theta': 0.0}
    assert kiem_doi_xe([ok]) == []
    assert any('trung' in s for s in kiem_doi_xe([ok, dict(ok, y=1.0)]))
    assert any('xe-2' in s for s in kiem_doi_xe([ok, dict(ok, ten='xe-2', y=1.0)]))
    assert any('cach' in s for s in kiem_doi_xe([ok, dict(ok, ten='xe2', y=0.3)]))


def test_cau_dung_topic_mac_dinh_cua_gazebo_theo_ten_model():
    # xe sinh bang lenh co san cua ros_gz_sim: plugin dung topic mac dinh co ten model (va ten world)
    ds = cau_topic('xe1', 'kho')
    assert '/model/xe1/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' in ds                    # PosePublisher
    assert '/model/xe1/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry' in ds               # OdometryPublisher
    assert '/world/kho/model/xe1/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model' in ds
    assert '/model/xe1/joint/khop_banh_1/cmd_force@std_msgs/msg/Float64]gz.msgs.Double' in ds
    assert '/world/kho/model/xe1/link/base_link/sensor/lidar_c1/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' in ds
    assert len(ds) == len(set(ds)) == 4 + 4


def test_doi_ten_sang_topic_quen_thuoc_cua_xe():
    # ten ROS giu nhu cu: /xe1/odom, /xe1/joint_states (nut_xe, kiem_gazebo, ban be dang dung)
    assert dict(doi_ten_topic('xe1', 'kho')) == {
        '/model/xe1/odometry': '/xe1/odom', '/world/kho/model/xe1/joint_state': '/xe1/joint_states',
        '/world/kho/model/xe1/link/base_link/sensor/lidar_c1/scan': '/xe1/scan_gz'}


def test_moi_xe_co_node_doi_khung_lidar():
    # LaserScan cua Gazebo mang frame 'xe1::base_link::lidar_c1' -> node lidar_xe doi sang khung TF xe1/lidar_quet
    import pytest
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')
    from xe_mecanum.sinh_xe import cac_node_xe
    assert sorted(n.node_executable for n in cac_node_xe('xe1', 'kho')) == [
        'lidar_xe', 'nut_xe', 'parameter_bridge', 'pose_xe', 'robot_state_publisher']
