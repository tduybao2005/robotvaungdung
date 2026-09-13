"""Thong so khung co khi (mm). Trung 1-1 voi property trong ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro (x1000)."""
import math
import FreeCAD as App

# Servo LD-25MG
SV_DAI, SV_RONG, SV_CAO, SV_LECH = 40.0, 20.0, 40.5, 10.0
TAI_DAI, TAI_DAY, TAI_Z = 8.0, 2.5, 6.0
BOSS_R, BOSS_H = 6.0, 3.0
HORN_R, HORN_H = 10.0, 3.5
BAC_DAN_R = 8.0
# Bracket nhom den
TAM_DAY, TAM_RONG = 2.0, 30.0
NUA_KHE_4 = 22.5
NUA_KHE_5 = NUA_KHE_4 + TAM_DAY
NUA_KHE_6 = NUA_KHE_4 - TAM_DAY
LO_R = 1.6            # lo vit M3
LO_TAM_R = 1.75       # lo tam horn
LO_HORN_BK = 8.0      # 4 lo horn nam tren ban kinh 8
OC_DAU_R, OC_DAU_H, OC_THAN_R, OC_THAN_H = 2.75, 2.0, 1.5, 6.0
# De
COT_CANH, MICA_DAY, DE_CANH, DE_DAY = 20.0, 5.0, 120.0, 3.0
Z_DE = 200.0 - SV_CAO - TAM_DAY - DE_DAY      # 154.5: mat tren mica = day tam de
Z_MICA = Z_DE - MICA_DAY                      # 149.5
# Gripper
KIM_LUI, KIM_CACH, BANH_RANG_H = 50.0, 13.0, 4.0
NGON_DAY, NGON_GOC_DAI, NGON_NGON_DAI = 6.0, 25.5, 21.0
NGON_GOC_RAD = math.atan2(5.0, 25.0)
BUT_R, BUT_DAI, NGOI_DAI = 4.0, 134.0, 6.0
Z_SERVO_6 = 200.0 - KIM_LUI                   # 150: truc servo 6 cach khop 5 doc dung cu
X_MAT_SERVO_6 = 15.0                          # mat truc ra servo 6 nam duoi but 15 mm

PI2 = math.pi / 2


def rot(r=0.0, p=0.0, y=0.0):
    """rpy (rad, quy uoc URDF: Rz(y).Ry(p).Rx(r)) -> App.Rotation. App.Rotation(yaw, pitch, roll) nhan DO."""
    return App.Rotation(math.degrees(y), math.degrees(p), math.degrees(r))


def dat(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    """xyz (mm) + rpy (rad) -> App.Placement, giong <origin xyz rpy> cua URDF."""
    return App.Placement(App.Vector(*xyz), rot(*rpy))
