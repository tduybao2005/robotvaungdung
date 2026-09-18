"""
Cac TU THE MOC cua canh tay kit (goc khop, don vi DO).

Tach rieng khoi bang_khop.py de test import duoc ma khong can rclpy/tkinter.
"""

# ---------------------------------------------------------------------------
# DIEM BASE - tu the ung voi xung base trong canhtay_moi/robot_that/xung_base.json
#
# Day la moc 0 do cua robot THAT. Tung con so den tu dau:
#
#   khop 1 = -81.44  Hang 3 lo O8 tren tam de chay DOC TRUC Y (do tu CAD, xem
#                    canhtay_moi/script/huong_de.py). Canh tay phai vuong goc voi hang
#                    lo do, tuc chia theo truc X. Canh tay KHONG phai duong thang qua
#                    truc khop 1 (lech ngang 49.5 mm o J2->J3) nen "vuong goc" co 3 dap
#                    an; lay dap an can theo duong TAM KHOP 1 -> DAU KIM vi no khop voi
#                    uoc luong "-8x do" cua user va dau kim roi dung len truc X.
#                    CHUA DUOC USER XAC NHAN DUT KHOAT.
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
#   khop 5 = 0       CHUA CHOT - user se tu chinh trong Gazebo.
#   khop 6 = 0       kim mo.
# ---------------------------------------------------------------------------
BASE = {'joint_1': -81.44, 'joint_2': -43.20, 'joint_3': 11.42,
        'joint_4': -31.37, 'joint_5': 0.0, 'joint_6': 0.0}

# Tu the DUOI THANG NGANG: doan J2->J3->J4->J5 thang hang va VUONG GOC truc Z khop 1.
# Day la base CU (da bo), giu lai vi no la moc de quy chieu: chinh viec di tu tu the nay
# sang tu the dung cho ra he so 12.722 us/do cua khop 2.
#
# Giai tu chinh hinh hoc CAD, xem canhtay_moi/script/duoi_thang.py: truc khop 2/3/4 song
# song nhau (phap tuyen n = 0.9683, -0.2499, 0) nen J2->J5 la chuoi phang; tai q = 0
# (tu the luu trong file CAD) ba doan nghieng 133.20 / 34.78 / 3.56 do, phai xoay het ve
# 180 do. Khop 1 de 0 vi no chi quyet dinh tay chia ve HUONG NAO.
DUOI_THANG = {'joint_1': 0.0, 'joint_2': 46.80, 'joint_3': 98.42,
              'joint_4': -31.37, 'joint_5': 0.0, 'joint_6': 0.0}
