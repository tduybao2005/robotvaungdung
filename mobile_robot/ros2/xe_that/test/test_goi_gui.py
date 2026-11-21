"""Hai goi gui di (07/11/2026), dong_goi_thay.sh dung: goi thay ~/Desktop/xe_mecanum_ws = src/ + install/ + DUNG
mot command.md (khong muc ban be); goi ban be ~/Desktop/topic_xe_that = README.md (chi cau truc topic) + 3 file msg
std_msgs, nguon o goi_gui_ban/topic_xe_that. Khong mat khau nao trong ca hai."""
import importlib.util
import os
import re
import subprocess

import pytest

GOC = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..'))
BAN_BE = os.path.join(GOC, 'goi_gui_ban', 'topic_xe_that')
MSG = ('Float64MultiArray.msg', 'MultiArrayLayout.msg', 'MultiArrayDimension.msg')
CAM = re.compile(r'sshpass|password|mật khẩu|mat khau', re.I)


def _file(goc):
    return sorted(os.path.relpath(os.path.join(d, f), goc) for d, _, fs in os.walk(goc) for f in fs)


def _command_md():
    """Noi dung command.md trong heredoc cua dong_goi_thay.sh."""
    s = open(os.path.join(GOC, 'dong_goi_thay.sh')).read()
    m = re.search(r"cat > \"\$DICH/command.md\" <<'EOT'\n(.*?)\nEOT\n", s, re.S)
    assert m, 'dong_goi_thay.sh khong con heredoc command.md'
    return m.group(1)


def test_goi_ban_be_dung_4_file():
    assert _file(BAN_BE) == ['README.md'] + ['msg/std_msgs/' + f for f in sorted(MSG)]


def test_msg_chep_nguyen_tu_ros():
    goc = '/opt/ros/jazzy/share/std_msgs/msg'
    if not os.path.isdir(goc):
        pytest.skip('khong co ROS Jazzy')
    for f in MSG:
        with open(os.path.join(goc, f), 'rb') as a, open(os.path.join(BAN_BE, 'msg', 'std_msgs', f), 'rb') as b:
            assert a.read() == b.read()


def test_readme_ban_be_chi_co_cau_truc():
    r = open(os.path.join(BAN_BE, 'README.md')).read()
    for can in ('ROS_DOMAIN_ID', '| xe1 | 58 |', '| xe7 | 60 |', '/xe_that/vrobot', '/xe_that/pose_ban_do',
                'std_msgs/msg/Float64MultiArray', '[x_dot, y_dot, theta_dot]', '[x, y, theta]',
                '| data | min | max |', '| `x_dot` | `-1` | `1` |', '| `y_dot` | `-1` | `1` |',
                '| `theta_dot` | `-7.449` | `7.449` |',
                'Số nào nằm ngoài min / max thì lệnh đó bị bỏ và xe không chạy. Gửi lại số trong khoảng thì xe chạy bình thường.'):
        assert can in r
    # khong don vi, he truc, tan so, lenh mau, topic khac
    # 10/11/2026 user: them lai xe1 (58) canh xe7 (60); ghi min / max vrobot (doi_xung.VROBOT_TOI_DA: x_dot, y_dot -1 / 1; 17/11 theta_dot -7.449 / 7.449; vuot nguong thi xe khong chay)
    for khong in ('m/s', 'rad', 'Hz', 'ros2 ', 'cmd_vel', 'nhan_toa_do', 'goal', 'cos', 'sin', 'export'):
        assert khong not in r
    assert not CAM.search(r)


def test_command_md_thay_khong_co_ban_be():
    c = _command_md()
    for can in ('X7.6 Robotic Vision', 'ssh pi@rospi2.local', 'ros2 launch xe_that chay_xe.launch.py',
                'source /opt/ros/jazzy/setup.bash && source ~/Desktop/xe_mecanum_ws/install/setup.bash',
                'ros2 launch xe_mecanum dieu_khien.launch.py ', 'ros2 launch xe_that vrobot.launch.py ',
                'ssh pi@rospi.local', 'dieu_khien.launch.py xe:=xe1 ',           # 10/11/2026: them lai xe1
                'TIM THAY XE', '2D Goal Pose', 'sudo apt install',
                'matplotlib', 'theta'):
        assert can in c, can
    # 08/11/2026: co dong launch KHONG Nav2 (vrobot.launch.py) nhung khong ten topic / quy uoc cho cac ban
    for khong in ('/xe_that/vrobot', 'pose_ban_do', 'Bạn bè', 'ban be', 'ROS_DOMAIN_ID', 'Hz', 'm/s'):
        assert khong not in c, khong
    assert not CAM.search(c)


def _cho_phep():
    spec = importlib.util.spec_from_file_location('dong_bo_pi', os.path.join(GOC, 'dong_bo_pi.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m.CHO_PHEP


def test_dong_goi_tu_choi(tmp_path):
    # ban nha: tu choi ngay (goi thay phai co chan GPIO xe1 / xe7); ban truong: dich da co thi khong ghi de
    dich = tmp_path / 'xe_mecanum_ws'
    if _cho_phep() == ('xe1', 'xe7'):
        (tmp_path / 'topic_xe_that').mkdir()
    ra = subprocess.run(['bash', os.path.join(GOC, 'dong_goi_thay.sh'), str(dich)], stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT, text=True, timeout=60)
    assert ra.returncode != 0
    assert ('mobile_robot_truong' in ra.stdout) if _cho_phep() != ('xe1', 'xe7') else ('đã có' in ra.stdout)
    assert not dich.exists()
