"""Mo canhtay_tu_the_base.FCStd bang GUI, to mau, chup can canh cac cho oc da chinh, LUU LAI.
tu_the_base.py chay bang freecad.cmd nen file ra KHONG co GuiDocument.xml (mau, an/hien) -
mo len toan mau xam. Script nay luu lai kem phan GUI, camera toan canh.
CHAY TU GOC REPO (sau tu_the_base.py, truoc xuat_goi_freecad.py):
    KIT_MAIN=1 DISPLAY=:1 freecad canhtay_moi/script/chup_tu_the_base.py
  -> canhtay_moi/ban_ve/oc_*.png   (~30 giay, can GUI that vi saveImage doi 3D view)
"""
import os
import sys

import FreeCAD as App
import FreeCADGui as Gui

GOC = '/home/ncd/learnspaces/robot'
os.chdir(GOC)
sys.path.insert(0, os.path.join(GOC, 'canhtay_moi', 'script'))
_CHAY = bool(os.environ.pop('KIT_MAIN', None))
FILE = os.path.join(GOC, 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd')
RA = os.path.join(GOC, 'canhtay_moi/ban_ve')
# cum can xem: (mon dung khung nhin, nhin doc truc mon dau tien tu PHIA mon cuoi cung)
# (2 tru do kim bi tai servo che, chup khong thay gi - kiem bang test)
CAN = {
    'oc_vong_bi_khop2': ['pan cross head_am 1-22', 'flat washer regular_am-3', 'flat washer narrow_am-2'],
    'oc_vong_bi_khop3': ['pan cross head_am 1-53', 'flat washer regular_am-4', 'flat washer narrow_am-3'],
    'oc_vong_bi_khop4': ['pan cross head_am 1-54', 'flat washer regular_am-5', 'flat washer narrow_am-4'],
    'oc_horn_khop6': ['1. Disk 1 (edited)-11', 'pan cross head_am-73', 'pan cross head_am-71'],
}


def chup_anh(v, ten):
    Gui.updateGui()
    p = os.path.join(RA, '%s.png' % ten)
    v.saveImage(p, 1200, 900, 'White')
    print('CHUP %s -> %d KB' % (p, os.path.getsize(p) // 1024))


def nhin_doc_truc(v, o, phia):
    """Camera nhin THANG doc truc chinh cua mon o, dung ve PHIA mon `phia` (vd phia vong bi,
    khong thi nhin nham tu phia horn). Camera Coin nhin theo -Z cuc bo -> quay Z cuc bo ve a."""
    import chinh_oc as co
    _, a = co.truc_mon(o.Shape)
    if (phia.Shape.BoundBox.Center - o.Shape.BoundBox.Center).dot(a) < 0:
        a = a * -1
    v.setCameraOrientation(App.Rotation(App.Vector(0, 0, 1), a).Q)


def chup():
    import chinh_oc as co
    import dung_kit
    doc = App.openDocument(FILE)
    v = Gui.activeDocument().activeView()
    v.setAnimationEnabled(False)
    print('TO MAU: %d mon' % dung_kit.to_mau(doc))
    for o in doc.Objects:           # thu muc tu dung_kit luu Visibility=false -> hien lai
        if o.TypeId == 'App::DocumentObjectGroup':
            o.ViewObject.Visibility = True
    t = co.bang_mon(doc)
    os.makedirs(RA, exist_ok=True)
    for ten, ds in CAN.items():
        Gui.Selection.clearSelection()
        for d in ds:
            Gui.Selection.addSelection(t[d])
        nhin_doc_truc(v, t[ds[0]], t[ds[-1]])
        Gui.SendMsgToActiveView('ViewSelection')
        Gui.Selection.clearSelection()          # chup mau that, khong to xanh
        chup_anh(v, ten)
    v.viewAxonometric()                         # FreeCAD luu CA camera: ve toan canh truoc khi luu
    Gui.SendMsgToActiveView('ViewFit')
    Gui.updateGui()
    doc.save()
    print('XONG - thoat')
    sys.stdout.flush()
    os._exit(0)                     # getMainWindow().close() treo (da do o chup_gui.py)


if _CHAY:
    from PySide import QtCore
    QtCore.QTimer.singleShot(1500, chup)
