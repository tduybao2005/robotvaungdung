"""Mo canhtay_nhom7.FCStd bang GUI, to mau, LUU LAI (de mo len co mau), chup anh roi thoat.
CHAY TU GOC REPO:  NHOM7_MAIN=1 DISPLAY=:1 freecad canhtay_nhom7/script/chup_nhom7.py
  -> canhtay_nhom7/anh/*.png   (~20 giay, can GUI that vi saveImage doi 3D view)
"""
import os
import sys

import FreeCAD as App
import FreeCADGui as Gui

GOC = '/home/ncd/learnspaces/robot'
os.chdir(GOC)
sys.path.insert(0, os.path.join(GOC, 'canhtay_moi', 'script'))
os.environ.pop('KIT_MAIN', None)
FILE = os.path.join(GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7.FCStd')
FILE_VAO = os.path.join(GOC, 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd')   # chi mo xem, KHONG luu
RA = os.path.join(GOC, 'canhtay_nhom7/anh')
H = 'Servo assembly 1-%s/4. intermidiate servo holder- independent-1'
CO_TAY = [H % 5, H % 6, 'Servo assembly 1-5/Servo 3-1', 'Servo 3-2', '3. Angle bracket-1']
# khop: (holder, bracket, [oc + tan + long den + bac]) - chi hien may mon nay khi chup
TRUC_PHU = {
    2: (H % 2, '5. mid link servo bracket-2', ['pan cross head_am 1-22', 'hex nut style 1_am-13',
                                                'flat washer regular_am-3', 'flat washer narrow_am-2']),
    3: (H % 3, '5. mid link servo bracket-3', ['pan cross head_am 1-53', 'hex nut style 1_am-47',
                                                'flat washer regular_am-4', 'flat washer narrow_am-3']),
}


def chup_anh(v, ten):
    Gui.updateGui()
    p = os.path.join(RA, '%s.png' % ten)
    v.saveImage(p, 1500, 1100, 'White')
    print('CHUP %s -> %d KB' % (p, os.path.getsize(p) // 1024))


def chup_truc_phu(doc, v, hau_to):
    """Chi hien holder + bracket + bo oc truc phu, nhin doc truc X (vuong goc truc khop // Y)."""
    mon = [o for o in doc.Objects if o.TypeId == 'Part::Feature']
    cu = {o.Name: o.ViewObject.Visibility for o in mon}
    for k, (holder, bracket, nho) in TRUC_PHU.items():
        hien = {holder, bracket, *nho}
        Gui.Selection.clearSelection()
        for o in mon:
            t = o.Label.split(' | ')[-1]
            o.ViewObject.Visibility = t in hien
            if t in nho:
                Gui.Selection.addSelection(o)
        v.viewRight()
        Gui.SendMsgToActiveView('ViewSelection')
        Gui.Selection.clearSelection()
        chup_anh(v, 'truc_phu_khop%d_%s' % (k, hau_to))
    for o in mon:
        o.ViewObject.Visibility = cu[o.Name]


def chup():
    import dung_kit
    doc = App.openDocument(FILE)
    v = Gui.activeDocument().activeView()
    v.setAnimationEnabled(False)
    print('TO MAU: %d mon' % dung_kit.to_mau(doc))
    Gui.updateGui()
    doc.save()                      # luu SAU khi co ViewObject -> mo lai khong trang man hinh
    os.makedirs(RA, exist_ok=True)
    for ten, ham in (('iso', v.viewAxonometric), ('truoc', v.viewFront),
                     ('tren', v.viewTop), ('phai', v.viewRight)):
        ham()
        Gui.SendMsgToActiveView('ViewFit')
        chup_anh(v, ten)
    Gui.Selection.clearSelection()
    for o in doc.Objects:
        if o.TypeId == 'Part::Feature' and o.Label.split(' | ')[-1] in CO_TAY:
            Gui.Selection.addSelection(o)       # to xanh cum co tay cho de nhin
    for hau_to, ham in (('iso', v.viewAxonometric), ('truoc', v.viewFront)):
        ham()
        Gui.SendMsgToActiveView('ViewSelection')
        chup_anh(v, 'co_tay_' + hau_to)
    Gui.Selection.clearSelection()
    chup_truc_phu(doc, v, 'moi')
    v.viewAxonometric()                         # FreeCAD luu CA camera: dung de can canh 23 mm lai
    Gui.SendMsgToActiveView('ViewFit')
    Gui.updateGui()
    doc.save()
    goc = App.openDocument(FILE_VAO)            # ban cu de so sanh - dong lai KHONG luu
    v2 = Gui.getDocument(goc.Name).activeView()
    v2.setAnimationEnabled(False)
    dung_kit.to_mau(goc)
    chup_truc_phu(goc, v2, 'cu')
    App.closeDocument(goc.Name)
    print('XONG - thoat')
    sys.stdout.flush()
    os._exit(0)                     # getMainWindow().close() treo (da do o chup_gui.py)


if os.environ.get('NHOM7_MAIN'):
    from PySide import QtCore
    QtCore.QTimer.singleShot(1500, chup)
