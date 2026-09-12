"""
Hien thi canh tay v2 tai tu the q = 0 + 6 khung toa do (J1..J5, khop 6/gripper).
In bang vi tri/truc cua 10 frame de doi chieu voi DHViz (DH.jpg).
Chay:  venv/bin/python my_robot_v2_test.py
"""
import numpy as np

from dong_hoc_v2 import build_robot, joint_frames, fk_all, HANG_VE_FRAME

np.set_printoptions(precision=3, suppress=True)


def draw_frame(ax, T, length=0.08):
    """Ve 1 khung toa do 3 truc (X do, Y xanh la, Z xanh duong) tai frame T."""
    origin = T[:3, 3]
    colors = ('#F84752', '#BADA55', '#54AEFF')
    artists = []
    for axis_i, color in enumerate(colors):
        vec = T[:3, axis_i] * length
        artists.append(ax.quiver(*origin, *vec, color=color, linewidth=2.5, zorder=20))
    return artists


def draw_all_joint_frames(env, q5):
    """Ve khung toa do tai 6 vi tri khop. Tra ve list artists de xoa khi ve lai."""
    artists = []
    for T in joint_frames(q5):
        artists += draw_frame(env.ax, T)
    return artists


if __name__ == '__main__':
    q5 = np.zeros(5)

    print('Frame sau tung hang DH (q = 0):')
    print(' i | vi tri (x,y,z)       | truc z')
    for i, T in enumerate(fk_all(q5), start=1):
        dau = '*' if i in HANG_VE_FRAME else ' '
        print(f'{dau}{i:2d} | {T[:3, 3]} | {T[:3, 2]}')
    print('(* = hang co khop; hang 10 = khop 6 + dau gripper)')

    robot = build_robot(khoa_khop_2=False)          # ve du 5 bien khop de keo thu
    env = robot.plot(q5, block=False,
                     options={'robot': {'color': '#9AA0A6', 'linewidth': 4}})
    env.ax.set_xlim(-0.4, 0.4)
    env.ax.set_ylim(-0.7, 0.2)
    env.ax.set_zlim(0.0, 0.6)
    draw_all_joint_frames(env, q5)
    env.hold()
