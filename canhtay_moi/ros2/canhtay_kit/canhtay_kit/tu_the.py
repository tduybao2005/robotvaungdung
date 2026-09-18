"""
Cac TU THE MOC cua canh tay kit (goc khop, don vi DO).

Tach rieng khoi bang_khop.py de test import duoc ma khong can rclpy/tkinter.
"""

# Tu the DUOI THANG NGANG: doan J2->J3->J4->J5 thang hang va VUONG GOC truc Z khop 1.
#
# KHONG phai so uoc luong - giai tu chinh hinh hoc CAD, xem canhtay_moi/script/duoi_thang.py.
# Truc khop 2/3/4 song song nhau (phap tuyen n = 0.9683, -0.2499, 0) nen J2->J5 la chuoi
# phang; tai q = 0 (tu the luu trong file CAD) ba doan nghieng 133.20 / 34.78 / 3.56 do,
# phai xoay het ve 180 do.
#
# VI SAO CAN: file CAD luu o mot tu the GAP bat ky, con robot THAT tai diem base (xung base
# ban vua do) lai dang duoi thang ngang. Hai moc lech nhau -> phai biet do lech nay moi quy
# xung ra goc dung. Khop 1 de 0 vi no chi quyet dinh tay chia ve HUONG NAO, chua chot.
DUOI_THANG = {'joint_1': 0.0, 'joint_2': 46.80, 'joint_3': 98.42,
              'joint_4': -31.37, 'joint_5': 0.0, 'joint_6': 0.0}
