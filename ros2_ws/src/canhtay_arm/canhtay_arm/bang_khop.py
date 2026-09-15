"""
BANG CHINH TUNG KHOP (tkinter) + O HIEN TOA DO DIEM CUOI tool0.

Keo slider mot khop -> gui JointTrajectory 1 diem du ca 5 khop toi
/arm_controller/joint_trajectory -> robot trong Gazebo chay that (co vat ly).
O toa do hien VI TRI DO DUOC, khong phai vi tri mong muon: doc /joint_states do
joint_state_broadcaster phat, chay FK giai tich (dong_hoc_v2.fk) roi lay cot dich [:3, 3].
Vi vay khi dang chay, so trong o chay dan toi gia tri moi (do tre cua bo dieu khien).

LUU Y ve so khop: chuoi dong hoc toi tool0 chi co 5 khop joint_1..joint_5.
  - joint_2 KHOA CUNG = 0 (GIOI_HAN[1] = (0, 0)) -> slider de disabled, keo khong duoc.
  - joint_5 la roll quanh chinh truc dung cu -> keo no KHONG doi X/Y/Z (dung vat ly, khong phai loi).
  - joint_6 la gripper, controller rieng, ngoai chuoi toi tool0 -> khong co trong bang nay.

Chay:  ros2 launch canhtay_arm gazebo.launch.py                              # terminal 1
       ros2 run canhtay_arm bang_khop --ros-args -p use_sim_time:=true       # terminal 2
Tham so: thoi_gian (giay de toi goc moi, mac dinh 0.5).
"""
import tkinter as tk

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from canhtay_arm.dong_hoc_v2 import fk, GIOI_HAN, TEN_KHOP
from canhtay_arm.ik_node import tao_trajectory

R2D = 180.0 / np.pi
D2R = np.pi / 180.0
NHIP_MS = 50            # chu ky vong nhip GUI (ms) -> toi da 20 lenh/giay xuong controller


def gioi_han_do(j):
    """Gioi han khop j (0..4) doi tu radian (GIOI_HAN) ra do."""
    lo, hi = GIOI_HAN[j]
    return lo * R2D, hi * R2D


def kep_do(j, goc_do):
    """Kep goc (do) vao trong gioi han cua khop j - dung khi nguoi dung GO so vao o nhap."""
    lo, hi = gioi_han_do(j)
    return float(min(max(float(goc_do), lo), hi))


def chuoi_diem_cuoi(q5):
    """Chuoi hien thi toa do tool0 (m) ung voi 5 goc khop q5 (rad)."""
    p = fk(q5)[:3, 3]
    return f'X = {p[0]:+.4f}      Y = {p[1]:+.4f}      Z = {p[2]:+.4f}      (m)'
