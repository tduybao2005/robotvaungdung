"""
Quy dao ve so 6 kieu LED 7 doan (net lien: TR -> TL -> ML -> BL -> BR -> MR -> ML)
tren mat phang ve, dat trong tam voi cua canh tay v2 (tay nam ngang doc -Y).
DH v4 (J5 thap hon J4 25 mm, tool0 = tam ma kep cach J5 141.75): trong gioi han khop,
vung voi toi tren mat phang ve (z = Z_VE) con vanh hep -> hinh 6 0.10 x 0.10, tam (0, -0.39).
Noi suy / kich ban / cac hinh khac: xem quy_dao.py.
"""
import numpy as np

from canhtay_arm.quy_dao import Z_VE


def diem_so_6(tam=(0.0, -0.39), w=0.10, h=0.10, z=Z_VE):
    """7 diem goc cua so 6. tam = (x, y) tam hinh; w ngang theo X; h cao theo Y."""
    x0, y0 = tam[0] - w / 2, tam[1] - h / 2
    BL = (x0,     y0)
    BR = (x0 + w, y0)
    ML = (x0,     y0 + h / 2)
    MR = (x0 + w, y0 + h / 2)
    TL = (x0,     y0 + h)
    TR = (x0 + w, y0 + h)
    net_ve = [TR, TL, ML, BL, BR, MR, ML]
    return np.array([(x, y, z) for x, y in net_ve])
