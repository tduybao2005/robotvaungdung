"""
Ve mot trong 3 hinh tren mat ban trong Gazebo va DO SAI SO BAM:
  1. giai IK giai tich toan bo quy dao (HOME -> ve -> HOME) - tuc thoi, khong lap
  2. gui MOT JointTrajectory toi arm_controller
  3. vua chay vua ghi /joint_states, sau do tinh FK va so voi lenh -> in max / RMS

Chay:  ros2 run canhtay_arm ve_hinh --ros-args -p use_sim_time:=true -p hinh:=so_6
       hinh = so_6 | thang | tron
"""
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker
from trajectory_msgs.msg import JointTrajectory

from canhtay_arm.dong_hoc_v2 import fk, TEN_KHOP
from canhtay_arm import quy_dao as qd
from canhtay_arm.quy_dao_so_6 import diem_so_6
from canhtay_arm.ik_node import tao_trajectory


def duong_theo_ten(ten, z):
    """Tra ve duong ve (N,3) theo ten hinh."""
    if ten == 'so_6':
        return qd.noi_suy(diem_so_6(z=z))
    if ten == 'thang':
        return qd.duong_thang(z=z)
    if ten == 'tron':
        return qd.duong_tron(z=z)
    raise ValueError(f"hinh phai la so_6 | thang | tron, nhan duoc '{ten}'")


class VeHinh(Node):
    def __init__(self):
        super().__init__('ve_hinh')
        self.declare_parameter('hinh', 'so_6')
        self.declare_parameter('dt', 0.08)
        self.declare_parameter('z', qd.Z_VE)
        self.declare_parameter('n_chuyen', 40)
        self.declare_parameter('do_sai_so', True)
        self.mau = []                     # (t giay, q5) doc tu /joint_states
        self.pub_traj = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.pub_ref = self.create_publisher(Marker, '/quy_dao_tham_chieu', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_joint, 50)

    def cb_joint(self, msg):
        q = np.zeros(5)
        co = False
        for ten, goc in zip(msg.name, msg.position):
            if ten in TEN_KHOP:
                q[TEN_KHOP.index(ten)] = goc
                co = True
        if co:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.mau.append((t, q))

    def marker(self, duong):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.ns, m.id, m.type, m.action = 'tham_chieu', 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.005
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.55, 0.0, 1.0
        m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in duong]
        return m

    def chay(self):
        ten = self.get_parameter('hinh').value
        dt = self.get_parameter('dt').value
        z = self.get_parameter('z').value
        duong = duong_theo_ten(ten, z)
        do = self.get_parameter('do_sai_so').value
        # Phai co /joint_states TRUOC khi lay moc thoi gian VA truoc khi dung quy dao:
        #  - voi use_sim_time, dong ho ROS con bang 0 cho toi khi nhan /clock dau tien
        #  - quy dao phai bat dau tu TU THE DO DUOC, neu khong lan chay thu 2 se mo dau
        #    bang mot buoc nhay khong the thuc hien (tay dang o cho khac HOME)
        if not self.cho_san_sang():
            self.get_logger().warn(
                f'Chua san sang sau 15 s: {len(self.mau)} mau /joint_states, '
                f'{self.pub_traj.get_subscription_count()} thue bao arm_controller. '
                'Gazebo chua chay? Van gui quy dao nhung ket qua se khong dang tin.')
            do = False
        q_dau = self.mau[-1][1].copy() if self.mau else np.zeros(5)
        ds_q, dang_ve, duong_ve = qd.tao_kich_ban(duong, n_chuyen=self.get_parameter('n_chuyen').value,
                                                  q_dau=q_dau)
        moc = np.array([(i + 1) * dt for i in range(len(ds_q))])
        self.get_logger().info(f"hinh '{ten}': {len(duong_ve)} diem ve, {len(ds_q)} buoc, "
                               f"tong {moc[-1]:.1f} s (IK giai tich, sai so thuat toan ~1e-16 m); "
                               f"bat dau tu q = {np.degrees(q_dau).round(1)} do")
        self.pub_ref.publish(self.marker(duong_ve))
        t0 = self.mau[-1][0] if self.mau else 0.0
        self.pub_traj.publish(tao_trajectory(ds_q, list(moc)))
        self.get_logger().info('Da gui quy dao, dang chay va ghi /joint_states ...')
        self.cho_xong(moc[-1] + 1.5, t0)
        if do:
            self.bao_cao(ds_q, moc, t0, ten, dang_ve, duong_ve)

    def cho_san_sang(self, gioi_han=15.0):
        """
        Doi DU HAI dieu kien truoc khi gui quy dao:
          1. pub_traj da ket noi voi arm_controller - neu gui khi discovery chua xong thi
             message BI MAT im lang, tay khong nhuc nhich va so do sai hoan toan;
          2. da co /joint_states - vua de biet tu the xuat phat, vua vi voi use_sim_time
             dong ho ROS con bang 0 cho toi khi nhan /clock dau tien.
        """
        han = time.time() + gioi_han
        while rclpy.ok() and time.time() < han:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.mau and self.pub_traj.get_subscription_count() > 0:
                return True
        return False

    def cho_xong(self, keo_dai, t0):
        """Cho het quy dao: moc theo thoi gian SIM cua /joint_states, chan tren theo gio he thong."""
        han = time.time() + keo_dai + 15.0
        while rclpy.ok() and time.time() < han:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.mau and self.mau[-1][0] - t0 >= keo_dai:
                return

    def bao_cao(self, ds_q, moc, t0, ten, dang_ve, duong_ve):
        """
        Hai thuoc do khac nhau:
          1. SAI SO HINH HOC - net ve thuc te lech duong mau bao nhieu (khong phu thuoc
             thoi gian). Day la con so noi len do chinh xac cua hinh ve.
          2. SAI SO BAM sau khi BU TRE - so FK(do) voi FK(lenh) tai cung thoi diem, sau khi
             tim do tre tot nhat giua luc gui quy dao va luc controller bat dau chay no.
             Khong bu tre thi tre vai chuc ms x van toc khop se hien ra nhu "sai so".
        """
        mau = [(t - t0, q) for t, q in self.mau if 0.0 <= t - t0 <= moc[-1]]
        if len(mau) < 10:
            self.get_logger().warn(f'Chi ghi duoc {len(mau)} mau /joint_states - '
                                   'Gazebo chua chay? (can -p use_sim_time:=true)')
            return
        tt = np.array([t for t, _ in mau])
        Q = np.array([q for _, q in mau])
        P = np.array([fk(q)[:3, 3] for q in Q])

        # 1) sai so hinh hoc, chi xet cac mau nam trong CUA SO VE
        t_ve = (moc[dang_ve][0], moc[dang_ve][-1])
        trong = (tt >= t_ve[0]) & (tt <= t_ve[1])
        hh = qd.khoang_cach_toi_duong(P[trong], duong_ve) if trong.sum() else np.array([np.nan])

        # 2) sai so bam, quet do tre de tach phan "lech goc thoi gian" ra khoi sai so that
        def sai_so(tre, loc=None):
            t_ = tt if loc is None else tt[loc]
            p_ = P if loc is None else P[loc]
            ql = np.array([[np.interp(t + tre, moc, ds_q[:, j]) for j in range(5)] for t in t_])
            pl = np.array([fk(q)[:3, 3] for q in ql])
            return np.linalg.norm(p_ - pl, axis=1)
        # quet do tre tren CUA SO VE (cung tap mau voi sai so hinh hoc -> so sanh duoc)
        ds_tre = np.arange(-0.30, 0.301, 0.01)
        diem = [np.sqrt((sai_so(x, trong) ** 2).mean()) for x in ds_tre]
        tre = float(ds_tre[int(np.argmin(diem))])
        bam_ve, bam_ve0, bam_tat = sai_so(tre, trong), sai_so(0.0, trong), sai_so(tre)
        mm = lambda v: (v.max() * 1000, np.sqrt((v ** 2).mean()) * 1000)

        self.get_logger().info(
            f"=== SAI SO - hinh '{ten}' ({len(mau)} mau, {int(trong.sum())} mau trong cua so ve) ===\n"
            f"  1. HINH HOC, cua so ve (net ve lech duong mau, khong phu thuoc thoi gian):\n"
            f"       max = {mm(hh)[0]:7.3f} mm | RMS = {mm(hh)[1]:7.3f} mm\n"
            f"  2. BAM, cua so ve (bu tre {tre * 1000:+.0f} ms):\n"
            f"       max = {mm(bam_ve)[0]:7.3f} mm | RMS = {mm(bam_ve)[1]:7.3f} mm"
            f"   [khong bu tre: RMS = {mm(bam_ve0)[1]:.3f} mm]\n"
            f"  3. BAM, ca hanh trinh (ke ca doan di chuyen nhanh HOME <-> hinh):\n"
            f"       max = {mm(bam_tat)[0]:7.3f} mm | RMS = {mm(bam_tat)[1]:7.3f} mm\n"
            f"  (day la sai so cua BO DIEU KHIEN + vat ly Gazebo; thuat toan IK sai ~1e-16 m)")


def main():
    rclpy.init()
    node = VeHinh()
    try:
        node.chay()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
