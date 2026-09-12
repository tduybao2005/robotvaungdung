"""
Hoat hinh canh tay v2 ve so 6 tren mat ban (z = 0). Khop 2 khoa cung nhu robot that.
Chay:  venv/bin/python my_robot_v2_ve_so_6.py
"""
import numpy as np

from dong_hoc_v2 import build_robot, fk
from quy_dao_so_6 import diem_so_6, tao_kich_ban
from my_robot_v2_test import draw_all_joint_frames

KHOA_KHOP_2 = True

robot_ik = build_robot(khoa_khop_2=KHOA_KHOP_2)      # de giai IK (n = 4)
robot_ve = build_robot(khoa_khop_2=False)            # de ve du 5 bien khop (n = 5)

print('Dang giai dong hoc nguoc ...')
ds_q, ha_but, duong_ve = tao_kich_ban(robot_ik, khoa_khop_2=KHOA_KHOP_2)
print(f'Xong: {len(ds_q)} buoc, trong do {ha_but.sum()} buoc ha but.')
print('Goc khop min (do):', np.degrees(ds_q[ha_but].min(0)).round(1))
print('Goc khop max (do):', np.degrees(ds_q[ha_but].max(0)).round(1))

env = robot_ve.plot(np.zeros(5), block=False,
                    options={'robot': {'color': '#9AA0A6', 'linewidth': 4}})
env.ax.set_xlim(-0.4, 0.4)
env.ax.set_ylim(-0.7, 0.2)
env.ax.set_zlim(0.0, 0.6)

P = diem_so_6()                                       # duong tham chieu mau cam
env.ax.plot(P[:, 0], P[:, 1], P[:, 2], color='#FF8C00', linewidth=3, zorder=15)
env.ax.scatter(P[0, 0], P[0, 1], P[0, 2], color='#FF8C00', s=40, zorder=16)

vet_but, = env.ax.plot([], [], [], color='#1A73E8', linewidth=3, zorder=18)
xs, ys, zs = [], [], []
khung = draw_all_joint_frames(env, np.zeros(5))

for q, dang_ve in zip(ds_q, ha_but):
    for a in khung:
        a.remove()
    robot_ve.q = q
    env.step(0.02)
    khung = draw_all_joint_frames(env, q)
    if dang_ve:
        p = fk(q)[:3, 3]                              # vi tri THUC TE cua dau but
        xs.append(p[0]); ys.append(p[1]); zs.append(p[2])
        vet_but.set_data_3d(xs, ys, zs)

print('Da ve xong so 6 va tro ve HOME.')
env.hold()
