"""KIEM GIOI HAN +-90 DO (user 02/10/2026, CT3 KHONG co san) tren Gazebo THAT - chay SAU
gazebo.launch.py cua cung goi:

    ros2 run ct3_robot_2 kiem_gioi_han        (~3 phut)

A. 1 khop VUOT +-90 do cung 1 khop trong tam: khop vuot dung DUNG gioi han, khop kia toi dung dich.
B. Moi khop vuot gioi han CUNG CHIEU (+3 rad, roi -3 rad): MOI khop dung DUNG +-90 do (khong con san
   cat giua duong).
C. Gui LAI lenh vuot do 3 lan: tay dung yen o gioi han, Gazebo van chay (/clock tang); roi 1 lenh
   binh thuong toi dung dich (khong ket), ve 0 duoc.
D. 1 lenh TRONG TAM dua dau tay xuong DUOI mat de (z < -50 mm; tu the 'duoi_de' trong config/khop.json)
   -> cong khong sua lenh, tay di HET toi dich, /tcp_pose z < -50 mm.
Moi dong 'SO LIEU' tcp: so /tcp_pose (PosePublisher) voi DAP AN tinh DOC LAP tu so do STEP trong
config/khop.json (truc_mm + tcp_mm) theo goc DO THAT tren /joint_states (khong dung goc lenh): xoay
lan luot tu khop cuoi ve khop dau, x = p_i + R(a_i, q_i)(x - p_i), bat dau x = tcp_mm. Lech phai
<= 0.1 mm - toa do diem cuoi dung so voi base ke ca khi z am. Dap an CHI dung de doi chieu trong node
kiem nay; tcp_gazebo van doc thang plugin, khong qua dong hoc.
In OK/FAIL, thoat 0 neu dat het. Dung chung Kiem/lenh voi kiem_cong_lenh.py.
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

GOI = 'ct3_robot_2'
LECH_TCP = 0.0001                 # m - /tcp_pose so voi dap an tu so do STEP
DUOI_DE = -0.05                   # m - kich ban D: dau tay thap hon mat de it nhat 50 mm


def _rodrigues(a, goc):
    a = np.asarray(a, dtype=float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(goc) * K + (1 - math.cos(goc)) * K @ K


def dap_an_tcp(kj, q):
    """Diem cuoi (m, he base_link) tinh DOC LAP tu so do STEP (khop.json) theo goc q {joint: rad}."""
    x = np.array(kj['tcp_mm'], dtype=float) / 1000.0
    for t in reversed(kj['khop']):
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
    ve_0('A')

    # B + C
    for dau in (1.0, -1.0):
        chu = 'B moi khop = %+.1f rad' % (3.0 * dau)
        q = {t: 3.0 * dau for t in ten}
        du, ghi = gui(q)
        kiem(all(abs(n.q[t] - mh.kep(t, 3.0 * dau)) < SAI_GOC for t in ten),
             '%s: MOI khop dung DUNG %+.0f do (doc %s do)'
             % (chu, 90 * dau, [round(math.degrees(n.q[t]), 2) for t in ten]))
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
    dich = dict(zip(kj['khop'], kj['vi_du']['duoi_de']))
    du, ghi = gui(dich)
    kiem(ghi == [] and list(du.points[0].positions) == [dich[t] for t in ten],
         'D: lenh trong tam dua dau tay duoi mat de -> cong KHONG sua lenh')
    lech = max(abs(n.q[t] - dich[t]) for t in ten)
    kiem(lech < SAI_GOC, 'D: tay di HET toi dich %s (lech %.3f do)' % (kj['vi_du']['duoi_de'], math.degrees(lech)))
    tcp = so_lieu('D duoi mat de')
    kiem(tcp[2] < DUOI_DE, 'D: /tcp_pose z = %.1f mm < %.0f mm (duoi mat de, khong bi chan)'
         % (tcp[2] * 1000, DUOI_DE * 1000))
    ve_0('D')
    print('TAT CA DAT.' if not loi else 'HONG: %s' % loi)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if loi else 0)


if __name__ == '__main__':
    main()
