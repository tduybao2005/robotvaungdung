"""Cau phi_d: publish lenh 4 banh MOT lan, ca xe mo phong lan xe that deu nhan.

Xe mo phong o ROS_DOMAIN_ID 5, xe that o domain 6 (docs/xe_that.md) - 2 domain khac nhau nen mot lenh
publish khong tu toi ca hai. Node nay mo 2 context rclpy (moi domain 1 context) trong MOT tien trinh:
nghe /<xe mo phong>/cmd_vel o domain nguon, chep NGUYEN gia tri sang /<xe that>/cmd_vel o domain dich.
Lenh [u1..u4] (xung PWM -1..1, thu tu banh 1..4) y nhau o hai ben, nen mo phong va xe that chay cung mot lenh.

Chi chep lenh HOP LE (4 so huu han, moi so trong -1..1 - cung dieu kien voi nut_xe va nut_xe_that); lenh hong
bi bo + bao loi, khong toi xe that. Lenh moi nhat duoc xe giu toi khi co lenh moi -> muon dung thi gui 0.

Chay: ros2 run xe_mecanum cau_phi_d --xe-mo-phong xe1   (docs/xe_that.md muc 5; --help xem tham so)
"""
import argparse

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float64MultiArray

from xe_mecanum.nut_xe import lenh_hop_le


def loc_phi_d(data):
    """Du lieu cmd_vel -> list 4 so float, hoac None neu hong (sai so phan tu, NaN/inf, ngoai -1..1)."""
    phi = [float(v) for v in data]
    return phi if lenh_hop_le(phi, 4, 1.0) else None


class CauPhiD:
    def __init__(self, domain_nguon, domain_dich, topic_nguon, topic_dich):
        self.topic_nguon, self.topic_dich = topic_nguon, topic_dich
        self.ctx_nguon, self.ctx_dich = Context(), Context()
        self.ctx_nguon.init(domain_id=domain_nguon)
        self.ctx_dich.init(domain_id=domain_dich)
        self.node_nguon = rclpy.create_node('cau_phi_d_nguon', context=self.ctx_nguon)
        self.node_dich = rclpy.create_node('cau_phi_d_dich', context=self.ctx_dich)
        self.pub = self.node_dich.create_publisher(Float64MultiArray, topic_dich, 10)
        self.node_nguon.create_subscription(Float64MultiArray, topic_nguon, self._nhan, 10)
        self.da_chep = self.da_bo = 0
        self.cuoi = None

    def _nhan(self, m):
        phi = loc_phi_d(m.data)
        log = self.node_nguon.get_logger()
        if phi is None:
            self.da_bo += 1
            log.error('LOI %s %s: can dung 4 so, moi so trong -1..1; KHONG chep sang %s'
                      % (self.topic_nguon, list(m.data), self.topic_dich))
            return
        if self.pub.get_subscription_count() == 0:
            log.warning('chua thay xe that nghe %s o domain dich (xe that bat chua? cung mang chua?)'
                        % self.topic_dich, throttle_duration_sec=2.0)
        self.pub.publish(Float64MultiArray(data=phi))
        self.da_chep += 1
        if phi != self.cuoi:                       # ros2 topic pub -r 10 lap lenh nhieu lan: chi ghi log khi lenh doi
            self.cuoi = phi
            log.info('chep %s -> %s: %s' % (self.topic_nguon, self.topic_dich, phi))

    def spin(self):
        exs = [SingleThreadedExecutor(context=c) for c in (self.ctx_nguon, self.ctx_dich)]
        exs[0].add_node(self.node_nguon)
        exs[1].add_node(self.node_dich)
        while self.ctx_nguon.ok() and self.ctx_dich.ok():
            for e in exs:
                e.spin_once(timeout_sec=0.01)

    def tat(self):
        self.node_nguon.destroy_node()
        self.node_dich.destroy_node()
        self.ctx_nguon.try_shutdown()
        self.ctx_dich.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description='Chep lenh cmd_vel (phi_d) tu xe mo phong sang xe that.')
    ap.add_argument('--xe-mo-phong', default='xe1', help='ten xe trong Gazebo (mac dinh xe1)')
    ap.add_argument('--xe-that', default='xe_that', help='namespace node xe that (mac dinh xe_that)')
    ap.add_argument('--domain-mo-phong', type=int, default=5)
    ap.add_argument('--domain-xe-that', type=int, default=6)
    a = ap.parse_args()
    cau = CauPhiD(a.domain_mo_phong, a.domain_xe_that,
                  '/%s/cmd_vel' % a.xe_mo_phong, '/%s/cmd_vel' % a.xe_that)
    print('cau phi_d: /%s/cmd_vel (domain %d) -> /%s/cmd_vel (domain %d)  Ctrl+C de tat'
          % (a.xe_mo_phong, a.domain_mo_phong, a.xe_that, a.domain_xe_that), flush=True)
    try:
        cau.spin()
    except KeyboardInterrupt:
        pass
    cau.tat()
