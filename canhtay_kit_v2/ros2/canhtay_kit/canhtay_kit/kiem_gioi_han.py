"""KIEM GIOI HAN KHOP + KHONG SAN (user 04/10/2026) tren Gazebo THAT cho canhtay_kit_v2 - chay SAU
gazebo.launch.py:

    ros2 run canhtay_kit kiem_gioi_han        (~12 phut)

A. 1 khop VUOT gioi han cung 1 khop trong tam: khop vuot dung DUNG gioi han, khop kia toi dung dich.
B. Moi khop vuot gioi han CUNG CHIEU (+3 rad, roi -3 rad): MOI khop dung DUNG gioi han URDF (kit lech
   khong doi xung, khop 5/6 +-180 do nen 3 rad con trong tam -> toi dung 3 rad).
C. Gui LAI lenh vuot do 3 lan: tay dung yen o gioi han, Gazebo van chay (/clock tang); roi 1 lenh
   binh thuong toi dung dich (khong ket), ve 0 duoc.
D. 1 lenh TRONG TAM dua dau tay xuong DUOI mat de (DUOI_DE_Q: goc nguoi dung [0, -100, 60, 0, 0, 0]
   do, BANG_DH cho z = -106.3 mm) -> cong khong sua lenh, tay di HET, diem cuoi GAZEBO z < -50 mm.
E. Kiem lai "xoay xong dung yen luon" (DART bo lenh servo khi khop nam dung gioi han): khop 2, 3, 4, 5
   lan luot GIU o tung gioi han 10 s duoi tai trong luc, roi ve 0 va 1 lenh tiep theo van chay. 2 vong.
Moi dong 'SO LIEU': DAP AN DOC LAP = BANG_DH do thang tren CAD (dong_hoc.tcp, khong qua URDF) theo goc
DO THAT tren /joint_states. So 2 thu voi dap an, moi thu lech <= 0.1 mm:
  - /tcp_pose (node tcp_pose cua kit = chinh BANG_DH -> gan nhu 0);
  - poses[0] cua /model/canhtay_kit/pose = link 'tcp' do GAZEBO tinh (so THAT cua mo phong).
In OK/FAIL, thoat 0 neu dat het. Dung chung Kiem/lenh voi kiem_cong_lenh.py.

Rieng cua canhtay_kit_v2 (canhtay_kit_v2/ghi_de/canhtay_kit/) - ban nhom7 dung khop.json lam dap an.
"""
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray

from . import cong_lenh as cl
from . import dong_hoc as dh
from .kiem_cong_lenh import CHO_DI, SAI_GOC, VE_0, Kiem, lenh

GOI = 'canhtay_kit'
LECH_TCP = 0.0001                 # m - /tcp_pose va diem cuoi Gazebo so voi dap an BANG_DH
DUOI_DE = -0.05                   # m - kich ban D: dau tay thap hon mat de it nhat 50 mm
# goc URDF, trong tam; goc nguoi dung [0, -100, 60, 0, 0, 0] do (qua DAU): BANG_DH cho z = -106.3 mm
DUOI_DE_Q = {'joint_1': 0.0, 'joint_2': math.radians(100), 'joint_3': math.radians(-60),
             'joint_4': 0.0, 'joint_5': 0.0, 'joint_6': 0.0}
GIU = 10.0                        # s - kich ban E: giu o gioi han duoi tai trong luc


def dap_an_tcp(q):
    """Diem cuoi (m, he base_link) theo BANG_DH do CAD (dong_hoc.tcp) tai goc URDF q {joint: rad}."""
    return dh.tcp(dh.tu_urdf(np.array([q['joint_%d' % i] for i in range(1, 7)])))


class KiemKit(Kiem):
    """Them diem cuoi THAT cua Gazebo: poses[0] cua PoseArray = link 'tcp' (thu tu tcp, link_6 ...)."""

    def __init__(self):
        super().__init__()
        self.gz = None
        self.create_subscription(PoseArray, '/model/canhtay_kit/pose', self._gz, 10)

    def _gz(self, m):
        if m.poses:
            p = m.poses[0].position
            self.gz = np.array([p.x, p.y, p.z])


def main():
    rclpy.init()
    n = KiemKit()
    mh = cl.MoHinh.tu_goi()
    ten = sorted(mh.gioi_han)
    loi = []

    def kiem(dat, chu):
        print('  %s %s' % ('OK  ' if dat else 'FAIL', chu))
        sys.stdout.flush()
        if not dat:
            loi.append(chu)

    def q_do():
        return {t: n.q[t] for t in ten}

    def gui(q):
        m = lenh(q)
        du_kien, ghi = cl.loc_lenh(mh, m)
        n.pub.publish(m)
        n.cho(CHO_DI)
        return du_kien, ghi

    def so_lieu(chu):
        """In q do, /tcp_pose, diem cuoi Gazebo, dap an BANG_DH, lech; kiem ca hai lech <= LECH_TCP.
        Tra ve diem cuoi GAZEBO (m) - so that cua mo phong."""
        n.cho(0.5)
        q, tcp, gz = q_do(), np.array(n.tcp, dtype=float), np.array(n.gz, dtype=float)
        da = dap_an_tcp(q)
        lech, lech_gz = (float(np.linalg.norm(x - da)) * 1000 for x in (tcp, gz))
        print('SO LIEU %s: q do = %s do  /tcp_pose = %s m  gazebo poses[0] = %s m  dap an = %s m  '
              'lech tcp_pose %.4f mm, gazebo %.4f mm'
              % (chu, [round(math.degrees(q[t]), 3) for t in ten], [round(float(v), 5) for v in tcp],
                 [round(float(v), 5) for v in gz], [round(float(v), 5) for v in da], lech, lech_gz))
        kiem(lech <= LECH_TCP * 1000, '%s: /tcp_pose trung dap an BANG_DH (lech %.4f mm <= %.1f mm)'
             % (chu, lech, LECH_TCP * 1000))
        kiem(lech_gz <= LECH_TCP * 1000, '%s: diem cuoi GAZEBO trung dap an BANG_DH (lech %.4f mm <= %.1f mm)'
             % (chu, lech_gz, LECH_TCP * 1000))
        return gz

    def ve_0(chu):
        n.pub.publish(lenh({t: 0.0 for t in ten}))
        n.cho(CHO_DI)
        xa = max(abs(n.q[t]) for t in ten)
        kiem(xa < VE_0, '%s -> ve 0 duoc, khong ket (xa nhat %.3f do)' % (chu, math.degrees(xa)))

    n.cho(90, lambda: all(t in n.q for t in ten) and n.sim is not None
          and n.tcp is not None and n.gz is not None and n.pub.get_subscription_count() > 0)
    kiem(all(t in n.q for t in ten) and n.pub.get_subscription_count() > 0 and n.tcp is not None
         and n.gz is not None, 'Gazebo + cong_lenh + /tcp_pose + PoseArray san sang (%d khop)' % len(ten))
    if loi:
        sys.exit(1)
    n.cho(2)
    so_lieu('base')

    # A
    q = {t: 0.0 for t in ten}
    q[ten[0]], q[ten[1]] = 3.0, 0.4
    hi0 = mh.gioi_han[ten[0]][1]
    gui(q)
    kiem(abs(n.q[ten[0]] - hi0) < SAI_GOC, 'A: %s = 3.0 rad (171.9 do) -> dung DUNG gioi han %.1f do (doc %.2f do)'
         % (ten[0], math.degrees(hi0), math.degrees(n.q[ten[0]])))
    kiem(abs(n.q[ten[1]] - 0.4) < SAI_GOC, 'A: %s = 0.4 rad trong tam -> toi dung dich (doc %.4f rad)'
         % (ten[1], n.q[ten[1]]))
    kiem(all(abs(n.q[t]) < SAI_GOC for t in ten[2:]), 'A: cac khop con lai giu 0')
    so_lieu('A')
    ve_0('A')

    # B + C
    for dau in (1.0, -1.0):
        chu = 'B moi khop = %+.1f rad' % (3.0 * dau)
        q = {t: 3.0 * dau for t in ten}
        du, ghi = gui(q)
        kiem(all(abs(n.q[t] - mh.kep(t, 3.0 * dau)) < SAI_GOC for t in ten),
             '%s: MOI khop dung DUNG gioi han URDF %s do (doc %s do)'
             % (chu, [round(math.degrees(mh.kep(t, 3.0 * dau)), 1) for t in ten],
                [round(math.degrees(n.q[t]), 2) for t in ten]))
        tcp = so_lieu(chu)
        print('SO LIEU %s: dau tay z = %.1f mm (%s mat de)' % (chu, tcp[2] * 1000, 'DUOI' if tcp[2] < 0 else 'tren'))
        sim0, q_bien = n.sim, q_do()
        for _ in range(3):
            gui(q)
        xe = max(abs(n.q[t] - q_bien[t]) for t in ten)
        kiem(xe < SAI_GOC, 'C: gui lai 3 lan -> tay dung yen o gioi han (xe dich %.3f do)' % math.degrees(xe))
        kiem(n.sim - sim0 > 5.0, 'C: Gazebo van chay (sim tang %.1f s)' % (n.sim - sim0))
        q = {t: 0.0 for t in ten}
        q[ten[0]] = 0.3
        du, _ = gui(q)
        kiem(du is not None and abs(n.q[ten[0]] - 0.3) < SAI_GOC and all(abs(n.q[t]) < SAI_GOC for t in ten[1:]),
             'C: lenh binh thuong ngay sau van chay (%s = %.4f rad)' % (ten[0], n.q[ten[0]]))
        ve_0(chu)

    # D
    dich = {t: DUOI_DE_Q[t] for t in ten}
    du, ghi = gui(dich)
    kiem(ghi == [] and list(du.points[0].positions) == [dich[t] for t in ten],
         'D: lenh trong tam dua dau tay duoi mat de -> cong KHONG sua lenh')
    lech = max(abs(n.q[t] - dich[t]) for t in ten)
    kiem(lech < SAI_GOC, 'D: tay di HET toi dich %s do (lech %.3f do)'
         % ([round(math.degrees(dich[t]), 1) for t in ten], math.degrees(lech)))
    tcp = so_lieu('D duoi mat de')
    kiem(tcp[2] < DUOI_DE, 'D: diem cuoi GAZEBO z = %.1f mm < %.0f mm (duoi mat de, khong bi chan)'
         % (tcp[2] * 1000, DUOI_DE * 1000))
    ve_0('D')

    # E - giu o gioi han duoi tai trong luc roi keo ve (vu "xoay xong dung yen luon" 27/09/2026)
    for vong in (1, 2):
        for t in ('joint_2', 'joint_3', 'joint_4', 'joint_5'):
            lo, hi = mh.gioi_han[t]
            nghieng = 'joint_3' if t != 'joint_3' else 'joint_2'
            lo_n, hi_n = mh.gioi_han[nghieng]
            for bien in (lo, hi):
                q = {k: 0.0 for k in ten}
                q[nghieng] = lo_n + 0.35 * (hi_n - lo_n)      # trong tam, de trong luc de khop t
                q[t] = bien
                gui(q)
                n.cho(GIU)
                kiem(abs(n.q[t] - bien) < SAI_GOC, 'E%d: %s giu %.1f do %.0f s (doc %.2f do)'
                     % (vong, t, math.degrees(bien), GIU, math.degrees(n.q[t])))
                so_lieu('E%d %s=%+.1f do' % (vong, t, math.degrees(bien)))
                ve_0('E%d %s=%+.1f do' % (vong, t, math.degrees(bien)))
                q1 = {k: 0.0 for k in ten}
                q1['joint_1'] = 0.3
                gui(q1)
                kiem(abs(n.q['joint_1'] - 0.3) < SAI_GOC, 'E%d: lenh tiep theo van chay sau %s' % (vong, t))
                ve_0('E%d sau %s' % (vong, t))
    print('TAT CA DAT.' if not loi else 'HONG: %s' % loi)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if loi else 0)


if __name__ == '__main__':
    main()
