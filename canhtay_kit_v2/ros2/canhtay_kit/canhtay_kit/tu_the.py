"""
Cac TU THE MOC cua canh tay kit (goc khop, don vi DO).

Tach rieng khoi bang_khop.py de test import duoc ma khong can rclpy/tkinter.
"""

# ---------------------------------------------------------------------------
# DIEM BASE - tu the ung voi xung base trong canhtay_moi/robot_that/xung_base.json
#
# Day la moc 0 do cua robot THAT. Tung con so den tu dau:
#
#   khop 1 = -75.53  Hang 3 lo O8 tren tam de chay DOC TRUC Y (do tu CAD, xem
#                    canhtay_moi/script/huong_de.py). Canh tay phai vuong goc voi hang
#                    lo do. Canh tay KHONG phai duong thang qua truc khop 1 (lech ngang
#                    49.5 mm o J2->J3) nen "vuong goc" co 3 dap an: -72.65 (than tay),
#                    -75.53 (MAT PHANG QUAY), -81.44 (tam khop 1 -> dau kim).
#                    User tu mo trong Gazebo ra -76.0 -> chot dap an MAT PHANG QUAY.
#
#   khop 2 = -43.20  Canh tren dung THANG. User do: 1200 -> 2345 us cho dung 90.00 do
#                    tu tu the nam ngang. Chon tu the nay lam base vi momen khop 2 chi
#                    con 0.08 kgf.cm thay vi 6.77 (nhe hon 85 lan) - servo khong con
#                    gong khi ve base. Xem [[nguon-servo-yeu-khop-2]].
#
#   khop 3 = 11.42   User be khuyu 87 do tu vi tri thang (1465 -> 500 us). Con so 87
#                    do la PHAN MEM TINH tu he so doan 11.111 us/do, CHUA do bang thuoc.
#                    Neu he so that giong khop 2 (~12.6) thi luong xoay chi la 76 do,
#                    luc do khop 3 o day = 22.4 chu khong phai 11.42.
#                    Khop 3 dang o SAT DAY tam xung (500 us) - con 0 us du tru.
#
#   khop 4 = -31.37  Giu nguyen, user khong doi xung khop nay (1175 us ca 2 lan).
#   khop 5 = +5.55   Cum kim la co cau PHANG (day chi +-2.8 mm); gia tri nay lam MAT
#                    PHANG do nam ngang nhat (con nghieng 2.42 do - khop 5 mot minh
#                    khong san bang han duoc). User tu mo ra +6.5 -> khop, chot.
#   khop 6 = 0       kim mo.
# ---------------------------------------------------------------------------
# TU 19/09/2026 cac goc tren DA DUOC NUONG THANG VAO URDF (xuat_ros2.GOC_BASE -> <origin rpy>
# cua tung joint), nen q = 0 CHINH LA base. Giu dict nay bang 0 het de moi cho goi BASE van
# chay dung, va de thay ro rang moc da doi.
BASE = {'joint_%d' % i: 0.0 for i in range(1, 7)}

# Tu the DUOI THANG NGANG: doan J2->J3->J4->J5 thang hang va VUONG GOC truc Z khop 1.
# Day la base CU (da bo), giu lai vi no la moc de quy chieu: chinh viec di tu tu the nay
# sang tu the dung cho ra he so 12.722 us/do cua khop 2.
#
# Giai tu chinh hinh hoc CAD, xem canhtay_moi/script/duoi_thang.py: truc khop 2/3/4 song
# song nhau (phap tuyen n = 0.9683, -0.2499, 0) nen J2->J5 la chuoi phang; tai q = 0
# (tu the luu trong file CAD) ba doan nghieng 133.20 / 34.78 / 3.56 do, phai xoay het ve
# 180 do. Khop 1 de 0 vi no chi quyet dinh tay chia ve HUONG NAO.
# Da quy ve goc MOI (tru di goc base cu). Hai so tron la dau hieu phep tru dung:
# khop 2 = 90.00 (ngang cach dung dung 90 do), khop 3 = 87.00 (dung luong be khuyu user do).
# LAT CHIEU 20/09/2026 roi TRA LAI 22/09/2026: khop 1 doi dau (+75.53 -> -75.53 -> +75.53)
# - VAN LA MOT TU THE DO, chi con so doi dau theo quy uoc dang dung. Xem dong_hoc.DAU.
DUOI_THANG = {'joint_1': 75.53, 'joint_2': 90.00, 'joint_3': 87.00,
              'joint_4': 0.0, 'joint_5': -5.55, 'joint_6': 0.0}


# ---------------------------------------------------------------------------
# BO TU THE KIEM - dung de doi chieu Gazebo voi robot that.
#
# NGUON DUY NHAT: bang trong canhtay_moi/robot_that/doi_chieu.md sinh ra tu chinh danh
# sach nay, va nut "Tu the kiem" tren bang Gazebo cung chay tu day. Sua o day thi sinh
# lai phieu bang:
#     python3 -m canhtay_kit.doi_chieu > canhtay_moi/robot_that/doi_chieu.md
#
# Chon tu the theo nguyen tac TACH BIEN: bon tu the giua chi doi DUNG MOT khop, nen neu
# ket qua lech thi biet ngay khop nao co loi. Tu the cuoi doi ca bon de bat loi tich luy.
# Moi tu the deu nam trong tam THAT cua khop (test_tu_the_kiem_nam_trong_tam_that chan).
# Khop 5, 6 co dinh nen khong co mat.
TU_THE_KIEM = [
    ('base - lam moc',                  {'joint_1': 0.0,  'joint_2': 0.0,   'joint_3': 0.0,  'joint_4': 0.0}),
    ('chi khop 1: +30',                 {'joint_1': 30.0, 'joint_2': 0.0,   'joint_3': 0.0,  'joint_4': 0.0}),
    ('chi khop 1: -30',                 {'joint_1': -30.0, 'joint_2': 0.0,  'joint_3': 0.0,  'joint_4': 0.0}),
    ('chi khop 3: +30 (nang cang duoi)', {'joint_1': 0.0, 'joint_2': 0.0,   'joint_3': 30.0, 'joint_4': 0.0}),
    ('chi khop 4: -30 (ngua kim len)',  {'joint_1': 0.0,  'joint_2': 0.0,   'joint_3': 0.0,  'joint_4': -30.0}),
    ('phoi hop ca bon khop',            {'joint_1': 20.0, 'joint_2': -15.0, 'joint_3': 40.0, 'joint_4': -20.0}),
]
