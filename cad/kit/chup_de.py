"""Chup can canh cum de + khop 1 (an het phan tren z > 95 mm).
CHAY: KIT_MAIN=1 DISPLAY=:1 freecad cad/kit/chup_de.py               -> de_khop1_*.png
      KIT_MAIN=1 KIT_XOAY_KHOP1=1 DISPLAY=:1 freecad cad/kit/chup_de.py -> de_khop1_xoay_*.png
"""
import os, sys
import FreeCAD as App, FreeCADGui as Gui

GOC = '/home/ncd/learnspaces/robot'
RA = os.path.join(GOC, 'canhtay/ban_ve_kit')
os.chdir(GOC)
sys.path.insert(0, os.path.join(GOC, 'cad', 'kit'))


def chup():
    import dung_kit
    xoay = bool(os.environ.get('KIT_XOAY_KHOP1'))
    goc = float(os.environ.get('KIT_GOC_KHOP1', -90))
    doc = dung_kit.dung_tai_lieu(xoay_khop_1=xoay, goc=goc)[0]
    dung_kit.to_mau(doc)
    dau = ('de_khop1_xoay%+.0f_' % goc) if xoay else 'de_khop1_'
    n = 0
    for o in doc.Objects:
        if o.TypeId != 'Part::Feature' or not o.ViewObject:
            continue
        hien = o.Shape.BoundBox.ZMin < 95           # chi giu cum de + khop 1
        o.ViewObject.Visibility = hien
        n += hien
    print('HIEN %d mon' % n)
    Gui.updateGui()
    v = Gui.activeDocument().activeView()
    v.setAnimationEnabled(False)
    for ten, ham in (('iso', v.viewAxonometric), ('truoc', v.viewFront),
                     ('tren', v.viewTop), ('phai', v.viewRight)):
        ham()
        Gui.SendMsgToActiveView('ViewFit')
        Gui.updateGui()
        v.saveImage(os.path.join(RA, dau + '%s.png' % ten), 1400, 1000, 'White')
    sys.stdout.flush()
    os._exit(0)


if os.environ.get('KIT_MAIN'):
    from PySide import QtCore
    QtCore.QTimer.singleShot(1500, chup)
