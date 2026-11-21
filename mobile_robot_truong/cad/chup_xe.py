"""Mo xe_mecanum.FCStd bang GUI, to mau, LUU LAI (mo len co mau), chup 4 anh roi thoat.
CHAY TU GOC REPO:  XE_MAIN=1 DISPLAY=:1 freecad mobile_robot/cad/chup_xe.py   (~20 s)
  -> mobile_robot/cad/anh/{iso,tren,duoi,hong_trai}.png
Anh 'tren' (nhin tu tren): con lan o dinh 4 banh phai tao thanh CHU X - doi chieu xe that de xac
nhan loai_banh. Anh 'duoi': con lan dang cham san.
File luu tu freecad.cmd khong co ViewObject -> phai qua buoc GUI nay thi mo len moi co mau.
"""
import os
import sys

import FreeCAD as App
import FreeCADGui as Gui

GOC = '/home/ncd/learnspaces/robot'
FILE = os.path.join(GOC, 'mobile_robot/cad/xe_mecanum.FCStd')
RA = os.path.join(GOC, 'mobile_robot/cad/anh')
MAU = {'mica': (0.75, 0.88, 1.0), 'ke_L': (0.6, 0.6, 0.62), 'hop_so': (0.85, 0.7, 0.3),
       'motor': (0.75, 0.75, 0.78), 'truc': (0.9, 0.9, 0.9), 'banh': (0.15, 0.15, 0.17),
       'ong_dong': (0.85, 0.65, 0.25), 'lidar': (0.08, 0.08, 0.09)}     # 'mica' gom ca mica_tren_hinh


def to_mau(doc):
    n = 0
    for o in doc.Objects:
        o.ViewObject.Visibility = True
        if o.TypeId != 'Part::Feature':
            continue
        loai = next(k for k in MAU if o.Name.startswith(k))
        o.ViewObject.ShapeColor = MAU[loai]
        if loai == 'mica':
            o.ViewObject.Transparency = 50
        n += 1
    return n


def chup_anh(v, ten):
    Gui.updateGui()
    p = os.path.join(RA, ten + '.png')
    v.saveImage(p, 1400, 1000, 'White')
    print('CHUP %s -> %d KB' % (p, os.path.getsize(p) // 1024))


def chup():
    doc = App.openDocument(FILE)
    v = Gui.activeDocument().activeView()
    v.setAnimationEnabled(False)
    print('TO MAU: %d mon' % to_mau(doc))
    os.makedirs(RA, exist_ok=True)
    # FreeCAD: viewRear = camera ben +y nhin ve -y = thay HONG TRAI cua xe (y = trai)
    for ten, ham in (('iso', v.viewAxonometric), ('tren', v.viewTop), ('duoi', v.viewBottom),
                     ('hong_trai', v.viewRear)):
        ham()
        Gui.SendMsgToActiveView('ViewFit')
        chup_anh(v, ten)
    v.viewAxonometric()
    Gui.SendMsgToActiveView('ViewFit')
    Gui.updateGui()
    doc.save()                      # luu SAU khi co ViewObject -> mo lai co mau
    print('XONG - thoat')
    sys.stdout.flush()
    os._exit(0)                     # getMainWindow().close() treo (canhtay_moi/script/chup_gui.py)


if os.environ.get('XE_MAIN'):
    from PySide import QtCore
    QtCore.QTimer.singleShot(1500, chup)
