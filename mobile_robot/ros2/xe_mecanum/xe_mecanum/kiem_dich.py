"""Node KIEM DICH cua MOT xe (namespace /<ten>, dan_duong.launch.py): dich dat bang nut 2D Goal Pose tren RViz duoc
kiem lai GIONG app_xe (user 07/11/2026). Nav2 xet toi dich theo toa do lidar tre (xe7 07/11: lo 8-12 do) -> Nav2 bao
toi, cho toa do on dinh roi so voi dich; lech qua nguong thi gui lai dich, toi da app_tinh.SO_LAN_GUI_LAI lan
(app_tinh.KiemDich, dung chung voi app).

  NHAN  /goal_pose (RViz rviz_default_plugins/SetGoal, khung <ten>/map) - bt_navigator cung nghe topic nay
        /navigate_to_pose/_action/status  -> bam goal cua dich RViz: nhan sau dich, khong phai goal minh tu gui
        /<ten>/pose_ban_do [x, y, theta] (toa_do_xe)
  GUI   action /navigate_to_pose (CHI khi gui lai dich RViz, goal y nhu app_xe.CauRos.gui_dich)
Dich do app gui (thang action, khong qua /goal_pose) thi khong dung toi: app tu kiem dich cua no.

Chay tay: ros2 run xe_mecanum kiem_dich --ros-args -r __ns:=/<ten> -p ten:=<ten>
"""
import math
import os

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray
from unique_identifier_msgs.msg import UUID

from xe_mecanum import dong_hoc as dh
from xe_mecanum.app_tinh import CHO_ON_DINH_S, KiemDich, quat_tu_yaw
from xe_mecanum.nut_xe import doc_topic

CHU_KY = 0.1                    # s - 10 Hz xet toa do
TRE_GOAL_S = 0.05               # goal nhan som hon dich RViz toi muc nay van tinh (2 node nghe cung /goal_pose)
STATUS = '/navigate_to_pose/_action/status'


class TheoDoiDich:
    """Bam goal Nav2 cua dich RViz trong status cua action. dich_rviz(dich, t_dich) khi co /goal_pose; trang_thai(ds,
    bay_gio) moi lan status doi, ds = [(ma uuid bytes, t_nhan, status)]; gui_lai(ma) khi node vua gui lai dich voi
    uuid ma; xet(toa_do, t_toa_do, bay_gio) -> (x, y, yaw) can gui lai, hoac None. bao: dong log moi (node in roi xoa).
    Dang cho goal cua dich RViz: chon goal t_nhan >= t_dich - TRE_GOAL_S, khong phai goal minh gui, t_nhan lon nhat
    (xet ca luc dich_rviz: status co the toi truoc /goal_pose). Goal dang bam SUCCEEDED -> KiemDich.toi; CANCELED /
    ABORTED (huy, dich moi de len) -> thoi."""

    def __init__(self):
        self.kiem = KiemDich()
        self.ds, self.t_ds = [], None
        self.cua_minh = set()
        self.dang = self.cho = None
        self.bao = None

    def dich_rviz(self, dich, t_dich):
        self.kiem.gui(dich)
        self.dang, self.cho = None, t_dich
        self._chon()
        self._xet_status(self.t_ds if self.t_ds is not None else t_dich)

    def gui_lai(self, ma):
        self.cua_minh.add(ma)
        self.dang, self.cho = ma, None

    def trang_thai(self, ds, bay_gio):
        self.ds, self.t_ds = list(ds), bay_gio
        self._chon()
        self._xet_status(bay_gio)

    def _chon(self):
        if self.cho is None:
            return
        ung = [(t, ma) for ma, t, _ in self.ds if t >= self.cho - TRE_GOAL_S and ma not in self.cua_minh]
        if ung:
            self.dang, self.cho = max(ung)[1], None

    def _xet_status(self, bay_gio):
        if self.dang is None:
            return
        s = next((st for ma, _, st in self.ds if ma == self.dang), None)
        if s == GoalStatus.STATUS_SUCCEEDED:
            self.kiem.toi(bay_gio)
            self.dang = None
        elif s in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
            self.kiem.huy()
            self.dang = None
            self.bao = 'dich RViz bi huy / that bai: thoi kiem'

    def xet(self, toa_do, t_toa_do, bay_gio):
        t_toi = self.kiem.t_toi if self.kiem.dich is not None else None
        kq = self.kiem.xet(toa_do, t_toa_do, bay_gio)
        if isinstance(kq, tuple):
            self.bao = 'lech dich (%.3f, %.3f, %.3f) -> gui lai dich %.3f %.3f %.3f, con %d lan' % (
                *toa_do, *kq, self.kiem.con)
            return kq
        if kq is True and t_toi is not None:
            if toa_do is None or t_toa_do is None or t_toa_do < t_toi + CHO_ON_DINH_S:
                self.bao = 'Nav2 bao toi dich nhung khong co toa do moi: thoi kiem'
            else:
                x, y, yaw = self.kiem.dich
                self.bao = 'toi dich: lech %.1f cm, %.1f do' % (
                    100 * math.hypot(toa_do[0] - x, toa_do[1] - y),
                    math.degrees(abs(math.remainder(toa_do[2] - yaw, 2 * math.pi))))
        return None


class KiemDichNode(Node):
    def __init__(self):
        super().__init__('kiem_dich')
        self.ten = self.declare_parameter('ten', '').value
        if not self.ten:
            raise ValueError('kiem_dich can tham so ten (ten xe)')
        self.khung = self.ten + '/map'
        self.theo = TheoDoiDich()
        self.toa_do = self.t_toa_do = None
        tp = doc_topic()
        self.create_subscription(PoseStamped, '/goal_pose', self._nhan_dich, 10)
        self.create_subscription(GoalStatusArray, STATUS, self._nhan_status, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Float64MultiArray, '/%s/%s' % (self.ten, tp['dan_duong']['pose_ban_do']),
                                 self._nhan_toa_do, 10)
        self.hd = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_timer(CHU_KY, self._xet)
        self.get_logger().info('kiem lai dich 2D Goal Pose (/goal_pose, khung %s) nhu app' % self.khung)

    def _bay_gio(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _bao(self, muc='info'):
        if self.theo.bao:
            # MOI muc log mot dong goi rieng: rclpy cam cung mot cho goi doi muc (ValueError, node chet - xe7 08/11)
            if muc == 'warn':
                self.get_logger().warn(self.theo.bao)
            else:
                self.get_logger().info(self.theo.bao)
            self.theo.bao = None

    def _nhan_dich(self, m):
        if m.header.frame_id != self.khung:
            self.get_logger().warn('bo dich /goal_pose khung %r (can %s)' % (m.header.frame_id, self.khung))
            return
        q = m.pose.orientation
        dich = (m.pose.position.x, m.pose.position.y, dh.goc_yaw(q.x, q.y, q.z, q.w))
        bay_gio = self._bay_gio()
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.theo.dich_rviz(dich, min(t, bay_gio) if t > 0 else bay_gio)
        self.get_logger().info('dich RViz x %.3f y %.3f yaw %.3f: Nav2 bao toi thi kiem lai' % dich)
        self._bao()

    def _nhan_status(self, m):
        ds = [(bytes(s.goal_info.goal_id.uuid), s.goal_info.stamp.sec + s.goal_info.stamp.nanosec * 1e-9, s.status)
              for s in m.status_list]
        self.theo.trang_thai(ds, self._bay_gio())
        self._bao('warn')

    def _nhan_toa_do(self, m):
        self.toa_do, self.t_toa_do = list(m.data), self._bay_gio()

    def _xet(self):
        kq = self.theo.xet(self.toa_do, self.t_toa_do, self._bay_gio())
        self._bao('warn' if kq is not None else 'info')
        if kq is None:
            return
        if not self.hd.server_is_ready():
            self.get_logger().error('Nav2 khong san sang: khong gui lai duoc dich')
            return
        x, y, yaw = kq
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = self.khung
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = quat_tu_yaw(yaw)
        ma = os.urandom(16)
        self.theo.gui_lai(ma)
        self.hd.send_goal_async(g, goal_uuid=UUID(uuid=list(ma)))


def main():
    rclpy.init()
    n = KiemDichNode()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()
