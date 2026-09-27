"""Mo canhtay_nhom7_h.FCStd bang GUI, to mau, chup anh, LUU LAI voi camera toan canh roi thoat.
CHAY TU GOC REPO:  NHOM7_MAIN=1 DISPLAY=:1 freecad canhtay_nhom7/script/chup_nhom7_h.py
  -> canhtay_nhom7/anh/h_*.png   (~20 giay, can GUI that vi saveImage doi 3D view)
"""
import os
import sys

import FreeCAD as App
import FreeCADGui as Gui

GOC = '/home/ncd/learnspaces/robot'
os.chdir(GOC)
sys.path.insert(0, os.path.join(GOC, 'canhtay_moi', 'script'))
os.environ.pop('KIT_MAIN', None)
FILE = os.path.join(GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd')
RA = os.path.join(GOC, 'canhtay_nhom7/anh')
H = 'Servo assembly 1-%s/4. intermidiate servo holder- independent-1'
CAN = {
    'h_tay_tren': ['5. mid link servo bracket-2', '3. Angle bracket-2', H % 3, 'Servo assembly 1-3/Servo 3-1'],
    'h_chu_H34': ['5. mid link servo bracket-3', 'H34/5. mid link servo bracket',
                  '1. Disk 1 (edited)-4', '1. Disk 1 (edited)-9'],
    'h_co_tay': [H % 5, H % 6, 'Servo assembly 1-5/Servo 3-1', 'Servo 3-2'],
}


def chup_anh(v, ten):
    Gui.updateGui()
    p = os.path.join(RA, '%s.png' % ten)
    v.saveImage(p, 1500, 1100, 'White')
    print('CHUP %s -> %d KB' % (p, os.path.getsize(p) // 1024))


def chup():
    import dung_kit
    doc = App.openDocument(FILE)
    v = Gui.activeDocument().activeView()
    v.setAnimationEnabled(False)
    print('TO MAU: %d mon' % dung_kit.to_mau(doc))
    for o in doc.Objects:           # thu muc (App::DocumentObjectGroup) tu dung_kit luu Visibility=false
        if o.TypeId == 'App::DocumentObjectGroup':      # tu v1 -> hien lai, khong mon nao bi an khi mo file
            o.ViewObject.Visibility = True
    Gui.updateGui()
    os.makedirs(RA, exist_ok=True)
    for ten, ham in (('h_iso', v.viewAxonometric), ('h_truoc', v.viewFront),
                     ('h_tren', v.viewTop), ('h_phai', v.viewRight)):
        ham()
        Gui.SendMsgToActiveView('ViewFit')
        chup_anh(v, ten)
    for ten, ds in CAN.items():
        Gui.Selection.clearSelection()
        for o in doc.Objects:
            if o.TypeId == 'Part::Feature' and o.Label.split(' | ')[-1] in ds:
                Gui.Selection.addSelection(o)          # to xanh cum can xem
        for hau_to, ham in (('iso', v.viewAxonometric), ('truoc', v.viewFront)):
            ham()
            Gui.SendMsgToActiveView('ViewSelection')
            chup_anh(v, '%s_%s' % (ten, hau_to))
    Gui.Selection.clearSelection()
    v.viewAxonometric()                         # FreeCAD luu CA camera: ve toan canh truoc khi luu
    Gui.SendMsgToActiveView('ViewFit')
    Gui.updateGui()
    doc.save()
    print('XONG - thoat')
    sys.stdout.flush()
    os._exit(0)                     # getMainWindow().close() treo (da do o chup_gui.py)


if os.environ.get('NHOM7_MAIN'):
    from PySide import QtCore
    QtCore.QTimer.singleShot(1500, chup)
