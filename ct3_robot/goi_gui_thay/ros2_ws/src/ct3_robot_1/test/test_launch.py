"""gazebo.launch.py cua ct3_robot_1: headless:=true -> gz_args '-r -s <world>' (chi server, KHONG cua so);
headless:=false -> '-r <world>' (CO cua so Gazebo); khong ghi -> mac dinh false (co cua so).
host.sh chuyen nguyen 'headless:=true|false' cho launch nay (test_ct3.py kiem phan host.sh)."""
import os

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import get_launch_description_from_python_launch_file
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

GOI = 'ct3_robot_1'


def _ld():
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        share = get_package_share_directory(GOI)
    except PackageNotFoundError:
        pytest.skip('chua colcon build ' + GOI)
    return get_launch_description_from_python_launch_file(os.path.join(share, 'launch', 'gazebo.launch.py'))


@pytest.mark.parametrize('gia_tri, co_s', [('true', True), ('false', False)])
def test_headless_true_false_vao_gz_args(gia_tri, co_s):
    gz = [e for e in _ld().entities if isinstance(e, IncludeLaunchDescription)]
    assert len(gz) == 1
    ctx = LaunchContext()
    ctx.launch_configurations['headless'] = gia_tri
    tham = {perform_substitutions(ctx, normalize_to_list_of_substitutions(k)):
            perform_substitutions(ctx, normalize_to_list_of_substitutions(v)) for k, v in gz[0].launch_arguments}
    lenh = tham['gz_args'].split()
    assert lenh[0] == '-r' and ('-s' in lenh) is co_s and lenh[-1].endswith('worlds/ban_ve.sdf'), tham


def test_headless_mac_dinh_false_co_cua_so():
    da = [e for e in _ld().entities if isinstance(e, DeclareLaunchArgument) and e.name == 'headless']
    assert len(da) == 1
    assert perform_substitutions(LaunchContext(), da[0].default_value) == 'false'
