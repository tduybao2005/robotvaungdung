"""KIEM GIOI HAN KHOP + KHONG SAN (user 04/10/2026) tren Gazebo THAT - chay SAU gazebo.launch.py:

    ros2 run canhtay_nhom7 kiem_gioi_han        (~12 phut)

A. 1 khop VUOT gioi han cung 1 khop trong tam: khop vuot dung DUNG gioi han, khop kia toi dung dich.
B. Moi khop vuot gioi han CUNG CHIEU (+3 rad, roi -3 rad): MOI khop dung DUNG gioi han URDF (khong
   con san cat giua duong).
C. Gui LAI lenh vuot do 3 lan: tay dung yen o gioi han, Gazebo van chay (/clock tang); roi 1 lenh
   binh thuong toi dung dich (khong ket), ve 0 duoc.
D. 1 lenh TRONG TAM dua dau tay xuong DUOI mat de (z < -50 mm; DUOI_DE_Q, khop.json cho z = -92.9 mm)
   -> cong khong sua lenh, tay di HET toi dich, /tcp_pose z < -50 mm.
E. Kiem lai "xoay xong dung yen luon" (27/09/2026: khop nam DUNG gioi han thi DART bo lenh servo,
   trong luc de khop dinh luon): khop 2, 3, 4, 5 lan luot GIU o tung gioi han 10 s duoi tai trong luc
   (1 khop khac nghieng trong tam), roi ve 0 va 1 lenh tiep theo van chay. 2 vong.
Moi dong 'SO LIEU' tcp: so /tcp_pose (plugin Gazebo, tcp_gazebo) voi DAP AN tinh DOC LAP tu so do STEP
trong config/khop.json (truc_mm + tcp_mm) theo goc DO THAT tren /joint_states (khong dung goc lenh):
xoay lan luot tu khop cuoi ve khop dau, x = p_i + R(a_i, q_i)(x - p_i), bat dau x = tcp_mm. Lech phai
<= 0.1 mm - toa do diem cuoi dung so voi base ke ca khi z am.
In OK/FAIL, thoat 0 neu dat het. Dung chung Kiem/lenh voi kiem_cong_lenh.py.

LAY TU kiem_gioi_han.py CT3 (ct3_robot/khuon_ros2/@GOI@/kiem_gioi_han.py, 02/10/2026), them kich ban E.
"""
import json
import math
import os
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory

from . import cong_lenh as cl
from .kiem_cong_lenh import CHO_DI, SAI_GOC, VE_0, Kiem, lenh

GOI = 'canhtay_nhom7'
LECH_TCP = 0.0001                 # m - /tcp_pose so voi dap an tu so do STEP
DUOI_DE = -0.05                   # m - kich ban D: dau tay thap hon mat de it nhat 50 mm
# trong tam, dau tay duoi mat de: khop.json cho z = -92.9 mm
DUOI_DE_Q = {'joint_1': 0.0, 'joint_2': math.radians(70), 'joint_3': math.radians(70),
             'joint_4': 0.0, 'joint_5': 0.0, 'joint_6': 0.0}
GIU = 10.0                        # s - kich ban E: giu o gioi han duoi tai trong luc


def _rodrigues(a, goc):
    a = np.asarray(a, dtype=float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(goc) * K + (1 - math.cos(goc)) * K @ K


def dap_an_tcp(kj, q):
    """Diem cuoi (m, he base_link) tinh DOC LAP tu so do STEP (khop.json) theo goc q {joint: rad}."""
    x = np.array(kj['tcp_mm'], dtype=float) / 1000.0
    for t in reversed(sorted(kj['truc_mm'])):
        p = np.array(kj['truc_mm'][t][:3], dtype=float) / 1000.0
        x = p + _rodrigues(kj['truc_mm'][t][3:], q[t]) @ (x - p)
    return x


def main():
    rclpy.init()
    n = Kiem()
    mh = cl.MoHinh.tu_goi()
    ten = sorted(mh.gioi_han)
    with open(os.path.join(get_package_share_directory(GOI), 'config', 'khop.json')) as f:
        kj = json.load(f)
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
        """In q do, /tcp_pose, dap an, lech; kiem lech <= LECH_TCP. Tra ve /tcp_pose (m)."""
        n.cho(0.5)
        q, tcp = q_do(), np.array(n.tcp, dtype=float)
        da = dap_an_tcp(kj, q)
        lech = float(np.linalg.norm(tcp - da)) * 1000
        print('SO LIEU %s: q do = %s do  /tcp_pose = %s m  dap an = %s m  lech = %.3f mm'
              % (chu, [round(math.degrees(q[t]), 3) for t in ten], [round(float(v), 5) for v in tcp],
                 [round(float(v), 5) for v in da], lech))
        kiem(lech <= LECH_TCP * 1000, '%s: /tcp_pose trung dap an tu so do STEP (lech %.3f mm <= %.1f mm)'
             % (chu, lech, LECH_TCP * 1000))
        return tcp

    def ve_0(chu):
        n.pub.publish(lenh({t: 0.0 for t in ten}))
        n.cho(CHO_DI)
        xa = max(abs(n.q[t]) for t in ten)
        kiem(xa < VE_0, '%s -> ve 0 duoc, khong ket (xa nhat %.3f do)' % (chu, math.degrees(xa)))

    n.cho(90, lambda: all(t in n.q for t in ten) and n.sim is not None
          and n.tcp is not None and n.pub.get_subscription_count() > 0)
    kiem(all(t in n.q for t in ten) and n.pub.get_subscription_count() > 0 and n.tcp is not None,
         'Gazebo + cong_lenh + /tcp_pose san sang (%d khop)' % len(ten))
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
    kiem(tcp[2] < DUOI_DE, 'D: /tcp_pose z = %.1f mm < %.0f mm (duoi mat de, khong bi chan)'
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
