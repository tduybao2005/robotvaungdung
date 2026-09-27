"""Xuat canhtay_nhom7_h.FCStd ra STEP cho ban dung CAD khac.
CHAY TU GOC REPO:  NHOM7_MAIN=1 freecad.cmd canhtay_nhom7/script/xuat_step_nhom7.py"""
import os
import sys

import FreeCAD as App
import Import

GOC = '/home/ncd/learnspaces/robot'
VAO = os.path.join(GOC, 'canhtay_nhom7/mo_hinh/canhtay_nhom7_h.FCStd')
RA = os.path.join(GOC, 'canhtay_nhom7/goi_gui_ban/freecad/canhtay_nhom7_h.step')

if os.environ.pop('NHOM7_MAIN', None):
    doc = App.openDocument(VAO)
    os.makedirs(os.path.dirname(RA), exist_ok=True)
    Import.export([o for o in doc.Objects if o.TypeId == 'Part::Feature'], RA)
    print('DA LUU %s (%.1f MB)' % (RA, os.path.getsize(RA) / 1048576))
    sys.stdout.flush()
