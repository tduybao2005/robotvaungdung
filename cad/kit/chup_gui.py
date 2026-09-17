"""
Mo FreeCAD GUI, dung lai ban lap kit, chup anh 4 goc nhin roi thoat.
CHAY: KIT_MAIN=1 DISPLAY=:1 freecad cad/kit/chup_gui.py
  -> canhtay/ban_ve_kit/gui_*.png
Can GUI that (khong phai freecad.cmd) vi saveImage yeu cau co 3D view.
"""
import os
import sys

import FreeCAD as App
import FreeCADGui as Gui

GOC = '/home/ncd/learnspaces/robot'
RA = os.path.join(GOC, 'canhtay/ban_ve_kit')
os.chdir(GOC)
sys.path.insert(0, os.path.join(GOC, 'cad', 'kit'))


def chup():
    os.environ['KIT_MAIN'] = '1'
    import lap_kit
    lap_kit.main()
    doc = App.getDocument('kit_canhtay')
    Gui.activeDocument().activeView().setAnimationEnabled(False)
    for o in doc.Objects:
        if o.TypeId == 'Part::Feature' and o.ViewObject:
            o.ViewObject.Visibility = True
    Gui.updateGui()
    v = Gui.activeDocument().activeView()
    for ten, ham in (('iso', v.viewAxonometric), ('truoc', v.viewFront),
                     ('tren', v.viewTop), ('phai', v.viewRight)):
        ham()
        Gui.SendMsgToActiveView('ViewFit')
        Gui.updateGui()
        p = os.path.join(RA, 'gui_%s.png' % ten)
        v.saveImage(p, 1500, 1100, 'White')
        print('CHUP %s -> %d KB' % (p, os.path.getsize(p) // 1024))
    from PySide import QtCore
    QtCore.QTimer.singleShot(300, Gui.getMainWindow().close)


if os.environ.get('KIT_MAIN'):
    from PySide import QtCore
    QtCore.QTimer.singleShot(1500, chup)
