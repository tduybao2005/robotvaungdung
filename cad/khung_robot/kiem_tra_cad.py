"""
Kiem tra CAD khung robot. CHAY TU GOC REPO:  freecad.cmd cad/khung_robot/kiem_tra_cad.py
Ket thuc bang os._exit(0) neu dat, os._exit(1) neu that bai (FreeCADCmd khong truyen ma loi cua sys.exit).
Phai flush stdout/stderr truoc os._exit, neu khong se mat output (stdout bi buffer trong freecad.cmd).
"""
import os
import sys
import math
import traceback

sys.path.insert(0, os.path.join(os.getcwd(), 'cad', 'khung_robot'))
import FreeCAD as App
import Part
import thong_so as ts


def gan(a, b, tol=1e-6):
    return abs(a - b) <= tol


def gan_v(v, xyz, tol=1e-6):
    return all(abs(a - b) <= tol for a, b in zip((v.x, v.y, v.z), xyz))


def so_lo(shape, r, tol=1e-3):
    """Dem mat tru co ban kinh r (moi lo xuyen = 1 mat tru; mat tru bi chia doi -> dem 0.5 moi mat)."""
    n = 0
    for f in shape.Faces:
        if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - r) < tol:
            n += 1
    return n


def test_thong_so_trung_xacro():
    assert gan(ts.Z_DE, 154.5) and gan(ts.Z_MICA, 149.5)
    assert gan(ts.NUA_KHE_5, 24.5) and gan(ts.NUA_KHE_6, 20.5)
    assert gan(ts.Z_SERVO_6, 150.0)
    # rot() dung quy uoc URDF: rpy=(0,-pi/2,0) dua z -> -x
    z_moi = ts.rot(0, -ts.PI2, 0).multVec(App.Vector(0, 0, 1))
    assert gan_v(z_moi, (-1, 0, 0))
    # dat() = placement URDF: (pi,-pi/2,0) dua x -> +z, z -> +x (servo 2)
    R = ts.rot(math.pi, -ts.PI2, 0)
    assert gan_v(R.multVec(App.Vector(1, 0, 0)), (0, 0, 1))
    assert gan_v(R.multVec(App.Vector(0, 0, 1)), (1, 0, 0))


def chay_tat_ca():
    ok = True
    for ten, ham in sorted(globals().items()):
        if ten.startswith('test_') and callable(ham):
            try:
                ham()
                print('OK   ', ten)
            except Exception:
                ok = False
                print('FAIL ', ten)
                traceback.print_exc()
    print('TAT CA TEST DAT.' if ok else 'CO TEST THAT BAI.')
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0 if ok else 1)


chay_tat_ca()
