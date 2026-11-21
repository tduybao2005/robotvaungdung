"""
Xuat MOT BAN SAO cua canhtay.FCStd, xoay ca 6 khop ve dung TU THE BASE (q=0 cua URDF) -
de xem trong FreeCAD cho giong voi RViz/Gazebo. KHONG dung sua canhtay.FCStd goc.

Cach lam: doc canhtay.FCStd nguyen ban (tu the CAD goc, nha san xuat luu san), do TRUC
CA 6 KHOP MOT LAN DUY NHAT tren tu the goc (KHONG dung lai sau), roi xoay THEO CHIEU
NGUOC - tu khop 6 ve khop 1: voi moi i = 6..1, xoay TOAN BO cac mon tu link_i tro di
(link_i, link_{i+1}, ..., link_6) quanh truc NGUYEN BAN cua khop i (do luc dau, chua
xoay gi) dung goc GOC_BASE[i].

Vi sao phai xoay NGUOC (tip -> goc) va dung truc GOC (khong do lai): chuoi URDF ghep
T_world_link(i) = T_joint1 . T_joint2 ... T_joint_i - moi T_joint_k dung do LECH TUONG
DOI, NATIVE (v_k = goc[link_k] - goc[link_(k-1)], do tren tu the CAD goc). Trien khai ra
thi thay: khop 2 phai xoay TRUOC (quanh truc goc cua no), roi CA CUM DA XOAY DO moi bi
khop 1 xoay tiep theo (quanh truc goc cua khop 1) - dung THU TU NGUOC voi truc tich luy
(kieu "xoay khop 1 truoc roi do lai truc khop 2 sau khi da xoay") se SAI, vi hai cach
ghep phep quay ra hai ma tran KHAC NHAU (R1.R2 != R2.R1 noi chung). Da kiem lai bang so:
xoay xuoi (khop1 truoc, do lai truc) cho goc khop 3 lech toi ~100mm so voi dong_hoc.py;
xoay nguoc (khop 6 truoc, truc goc, khong do lai) khop dung 0.02mm.

Xoay xong moi goi chinh_oc.chinh_oc(doc): dua oc vit ve dung lo (loi co san trong STEP + loi
long den bi xoay theo khau khac oc). Test: kiem_tra_oc.py.

CHAY TU GOC REPO:
    KIT_MAIN=1 freecad.cmd canhtay_moi/script/tu_the_base.py
  -> canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd
"""
import os
import sys

import FreeCAD as App

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIT_MAIN', None))
import xuat_ros2 as xr

FILE_VAO = 'canhtay_moi/mo_hinh/canhtay.FCStd'
FILE_RA = 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd'

# thu tu tu goc ra ngon tay - dung de gom "moi mon tu khop i tro di"
THU_TU_LINK = ['base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6']


def mon_tu_khop(link_mon, i):
    """Danh sach Part::Feature thuoc link_i va moi link phia sau no (i = 1..6)."""
    ra = []
    for link in THU_TU_LINK[i:]:
        ra.extend(link_mon[link])
    return ra


def xoay_quanh_truc(obj, diem, huong, goc_do):
    r = App.Rotation(App.Vector(huong), goc_do)
    obj.Placement = App.Placement(App.Vector(0, 0, 0), r, diem).multiply(obj.Placement)


def xoay_ve_base(doc):
    """Xoay 6 khop cua doc (dang o tu the CAD goc) ve tu the base, sua Placement tai cho."""
    link_mon = xr.chia_link(doc)
    truc = xr.truc_khop(doc)          # do CA 6 KHOP MOT LAN, tren tu the CAD goc - KHONG do lai
    for i in range(6, 0, -1):         # NGUOC: khop 6 truoc, khop 1 sau cung
        p, a = truc['link_%d' % i]
        goc = xr.GOC_BASE[i]
        for o in mon_tu_khop(link_mon, i):
            xoay_quanh_truc(o, p, a, goc)
        doc.recompute()
        print('da xoay khop %d: %+7.2f do  quanh truc goc qua (%7.2f,%7.2f,%7.2f) mm  '
              'huong (%6.3f,%6.3f,%6.3f)'
              % (i, goc, p.x, p.y, p.z, a.x, a.y, a.z))


def main():
    doc = App.openDocument(os.path.abspath(FILE_VAO))
    import chinh_oc as co
    import dong_gripper as dgr
    dgr.dong_kim(doc)          # kim dong - giong het mesh xuat cho Gazebo
    xoay_ve_base(doc)
    bc = co.chinh_oc(doc)      # oc vit ve dung lo, SAU khi xoay (xem chinh_oc.py)
    print('CHINH OC: %s' % bc)
    doc.saveAs(os.path.abspath(FILE_RA))
    print('DA LUU %s (%.1f MB)' % (FILE_RA, os.path.getsize(FILE_RA) / 1048576))
    sys.stdout.flush()


if _CHAY:
    main()
