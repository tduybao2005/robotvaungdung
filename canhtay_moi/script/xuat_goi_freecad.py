"""Chep mo_hinh/canhtay_tu_the_base.FCStd vao goi gui ban + xuat STEP cho ban dung CAD khac.
Chay SAU tu_the_base.py.
CHAY TU GOC REPO:  KIT_MAIN=1 freecad.cmd canhtay_moi/script/xuat_goi_freecad.py"""
import os
import shutil
import sys

import FreeCAD as App
import Import

GOC = '/home/ncd/learnspaces/robot'
VAO = os.path.join(GOC, 'canhtay_moi/mo_hinh/canhtay_tu_the_base.FCStd')
RA = os.path.join(GOC, 'canhtay_moi/goi_gui_ban/freecad/canhtay_tu_the_base')

if os.environ.pop('KIT_MAIN', None):
    shutil.copyfile(VAO, RA + '.FCStd')
    doc = App.openDocument(VAO)
    Import.export([o for o in doc.Objects if o.TypeId == 'Part::Feature'], RA + '.step')
    for duoi in ('.FCStd', '.step'):
        print('DA LUU %s%s (%.1f MB)' % (RA, duoi, os.path.getsize(RA + duoi) / 1048576))
    sys.stdout.flush()
