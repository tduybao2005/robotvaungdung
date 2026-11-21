"""Node QUAN LY XE - chay CUNG the gioi tren MAY HOST (the_gioi.launch.py tu bat). Khong sinh/xoa xe: xe sinh/xoa
bang lenh CO SAN cua ros_gz_sim (user 17/10/2026), chay tren may host, xong la thoat:

    ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=<w> file:=<share>/urdf/xe_mecanum.sdf entity_name:=xe1
    ros2 launch ros_gz_sim gz_remove_model.launch.py world:=<w> entity_name:=xe1

Node nay cu CHU_KY giay doc danh sach model cua Gazebo (gz model --list): model MOI co du 4 khop khop_banh_1..4
-> bat node ROS cua xe do (cau_xe.launch.py: cau ros_gz, nut_xe, pose_xe, robot_state_publisher) -> co /xe1/cmd_vel,
/xe1/pose...; model bien mat -> tat cac node do. Ten world doc tu Gazebo dang chay -> doi world khong phai sua gi.
Gazebo cua host chi nghe localhost (GZ_IP=127.0.0.1, the_gioi.launch.py) nen may khac khong sinh/xoa duoc xe.
Tat node: dung MOI xe cung luc trong DUNG_CHO giay. Node chet dot ngot thi tien trinh xe van nhan SIGINT
(PR_SET_PDEATHSIG) va tu dung -> khong con node xe mo coi chay ngam trong domain.
"""
import ctypes
import os
import re
import signal
import subprocess
import tempfile
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from xe_mecanum.sinh_xe import TEN_HOP_LE

CHU_KY = 2.0                # s giua 2 lan doc danh sach model
DUNG_CHO = 4.0              # s cho moi xe dung khi tat; ros2 launch cua the gioi chi doi 5 s roi SIGTERM node nay
PR_SET_PDEATHSIG = 1        # linux/prctl.h
_LIBC = ctypes.CDLL(None, use_errno=True)


def _chet_theo_cha():
    """preexec_fn: cha (quan_ly_xe) chet kieu gi, ke ca SIGKILL, tien trinh con nhan SIGINT."""
    _LIBC.prctl(PR_SET_PDEATHSIG, signal.SIGINT)


def dung_nhom(procs, cho=DUNG_CHO):
    """Dung SONG SONG cac nhom tien trinh (moi xe mot nhom): SIGINT tat ca, cho chung toi da `cho` giay,
    roi SIGKILL ca nhom con sot. Tong thoi gian <= cho du nhieu hay it xe."""
    for p in procs:
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    het = time.monotonic() + cho
    for p in procs:
        try:
            p.wait(timeout=max(0.0, het - time.monotonic()))
        except subprocess.TimeoutExpired:
            pass
    for p in procs:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        p.poll()


def ten_model(ra):
    """Dau ra `gz model --list` -> tap ten model; dich vu Gazebo qua han (van exit 0, khong in danh sach) -> None
    = KHONG BIET, khong phai "het xe" (tin rong la tat roi bat lai node moi xe, gap 20/10/2026)."""
    if 'Available models:' in ra:
        return set(re.findall(r'^\s*-\s+(\S+)\s*$', ra, re.MULTILINE))
    if 'No models in world' in ra:
        return set()
    return None


def la_xe_mecanum(ra):
    """Dau ra `gz model -m <ten>` -> True neu model co du 4 khop banh cua xe mecanum; qua han (khong co Model:)
    -> None (hoi lai lan sau)."""
    if 'Model:' not in ra:
        return None
    return all(re.search(r'\bkhop_banh_%d\b' % i, ra) for i in range(1, 5))


def thay_doi(dang_noi, models, da_biet_khong_phai_xe=()):
    """(xe dang noi ROS, model dang co trong Gazebo) -> (can bat, can tat)."""
    return set(models) - set(dang_noi) - set(da_biet_khong_phai_xe), set(dang_noi) - set(models)


def tim_ten_the_gioi(ten_service):
    """Danh sach service cua Gazebo (gz service -l) -> ten world dang chay (co /world/<ten>/remove), hoac None."""
    for t in ten_service:
        m = re.fullmatch(r'/world/([^/]+)/remove', t.strip())
        if m:
            return m.group(1)
    return None


class QuanLyXe(Node):
    def __init__(self):
        super().__init__('quan_ly_xe')
        self.the_gioi = ''
        self.xe = {}                    # ten -> tien trinh cau_xe.launch.py
        self.khong_phai_xe = set()      # model da xem, khong phai xe mecanum (san, vat can...)
        self.create_timer(CHU_KY, self._kiem)
        self.get_logger().info('SAN SANG: sinh xe bang ros2 launch ros_gz_sim gz_spawn_model.launch.py '
                               'world:=<world> file:=.../xe_mecanum.sdf entity_name:=<ten>')

    def _gz(self, *doi_so):
        return subprocess.run(['gz', *doi_so], capture_output=True, text=True, timeout=10).stdout

    def _kiem(self):
        try:
            if not self.the_gioi:
                self.the_gioi = tim_ten_the_gioi(self._gz('service', '-l').splitlines()) or ''
                if not self.the_gioi:
                    return
                self.get_logger().info('world dang chay: %s' % self.the_gioi)
            models = ten_model(self._gz('model', '--list'))
        except subprocess.TimeoutExpired:
            return
        if models is None:
            return
        for ten, p in list(self.xe.items()):
            if p.poll() is not None:
                self.xe.pop(ten)
                self.get_logger().error('%s: node ROS thoat som, xem %s' % (ten, self._file_log(ten)))
        bat, tat = thay_doi(self.xe, models, self.khong_phai_xe)
        for ten in tat:
            dung_nhom([self.xe.pop(ten)])
            self.get_logger().info('%s: da xoa khoi Gazebo -> tat node ROS cua xe' % ten)
        for ten in bat:
            try:
                xe = bool(TEN_HOP_LE.fullmatch(ten)) and la_xe_mecanum(self._gz('model', '-m', ten))
            except subprocess.TimeoutExpired:
                continue
            if xe is None:
                continue
            if not xe:
                self.khong_phai_xe.add(ten)
                continue
            log = open(self._file_log(ten), 'w')
            self.xe[ten] = subprocess.Popen(
                ['ros2', 'launch', 'xe_mecanum', 'cau_xe.launch.py', 'ten:=' + ten, 'the_gioi:=' + self.the_gioi],
                stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True,
                preexec_fn=_chet_theo_cha)
            self.get_logger().info('%s: xe moi trong Gazebo -> bat node ROS (/%s/cmd_vel, /%s/pose ...)'
                                   % (ten, ten, ten))

    def _file_log(self, ten):
        return os.path.join(tempfile.gettempdir(), 'xe_mecanum_%s.log' % ten)

    def dong_het(self):
        dung_nhom(list(self.xe.values()))
        self.xe.clear()


def main():
    rclpy.init()
    n = QuanLyXe()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.dong_het()
        n.destroy_node()
        rclpy.try_shutdown()
