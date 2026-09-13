"""Thong so khung co khi v4 (mm). Trung 1-1 voi property trong ros2_ws/src/canhtay_arm/urdf/canhtay_khung.xacro (x1000)."""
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
LO_R = 1.6            # lo vit M3
LO_TAM_R = 1.75       # lo tam horn
LO_HORN_BK = 8.0      # 4 lo horn nam tren ban kinh 8
OC_DAU_R, OC_DAU_H, OC_THAN_R, OC_THAN_H = 2.75, 2.0, 1.5, 6.0
# De
COT_CANH, MICA_DAY, DE_CANH, DE_DAY = 20.0, 5.0, 120.0, 3.0
Z_DE = 200.0 - SV_CAO - TAM_DAY - DE_DAY      # 154.5: mat tren mica = day tam de
Z_MICA = Z_DE - MICA_DAY                      # 149.5
# Khoang cach DH v4
D2 = HORN_H + TAM_DAY + SV_RONG / 2            # 15.5: horn 1 + tam ngang + nua than servo 2 nam ngang
A7 = (TAM_RONG + SV_RONG) / 2                  # 25: khop 5 THAP hon khop 4 (a7 doc x7 = -Z);
                                               #     mat tren than servo 5 ngang mep duoi canh U rong
# Cup bracket & U rong
NUA_KHE_RONG = SV_CAO / 2 + HORN_H + TAM_DAY / 2          # 24.75: canh U rong ap ngoai horn
NAP_X = SV_CAO / 2 - TAI_Z + TAI_DAY / 2 + TAM_DAY / 2    # 16.5: nap cup_2 nam tren tai servo 2
LUNG_X = -SV_CAO / 2 - TAM_DAY / 2                        # -21.25: lung cup ap mat sau servo
U_NAP_X = -LUNG_X                                         # 21.25: nap U cup DOI XUNG voi lung (2 chu U bang nhau)
COI_CAO = U_NAP_X - NAP_X                                 # 4.75: coi dem giua tai servo con va nap U cup
CUP_RONG, CUP_DAI = 24.0, SV_DAI + 2 * TAI_DAI            # 24 (chi con cup_2), 56
BAC_DAN_H = 3.0
U6_DAI = 20.0
X_MAT_SERVO_5 = U6_DAI + 2 * TAM_DAY + TAI_Z + TAI_DAY / 2    # 31.25 (= 50% cua 62.5 cu): tai servo 5 ap mat truoc tam treo
Z_HORN_5 = X_MAT_SERVO_5
X_TREO_5 = U6_DAI + 1.5 * TAM_DAY                             # 23: tam tam treo servo 5 (x -24..-22)
TREO_CAO = TAM_RONG / 2 + A7 + SV_RONG / 2 + TAM_DAY          # 52: cao tam treo (y -37..15)
# Gripper (frame G: goc giua 2 banh rang, x = huong ra ma kep, z = len). BO BUT -> tool0 = TAM MA KEP.
KIM_TAI = 27.0                                 # tai gap de kim lui 27 mm sau goc G (ap mat horn 5)
KIM_LUI, KIM_CAO, KIM_CACH, BANH_RANG_H = 80.0, 9.0, 13.0, 4.0
TAY_DAI, TAY_GOC = 30.0, math.radians(25.0)
THEO_DX, THEO_DY = -6.0, 15.0
NGON_DAI, NGON_GOC = 58.0, math.radians(18.0)
P1X, P1Y = TAY_DAI * math.cos(TAY_GOC), TAY_DAI * math.sin(TAY_GOC)      # 27.189, 12.679
MA_DX = KIM_LUI - P1X                          # 52.8108: tam ma kep tu P1 -> tool0 = trung diem 2 ma kep
MA_DY = NGON_DAI * math.sin(NGON_GOC)          # 17.923
MA_X, MA_Y, MA_Z = 12.0, 7.5, 14.0
D10 = Z_HORN_5 + HORN_H + KIM_TAI + KIM_LUI    # 141.75: hang 10 DH (khop 5 -> tam ma kep)

PI2 = math.pi / 2


def rot(r=0.0, p=0.0, y=0.0):
    """rpy (rad, quy uoc URDF: Rz(y).Ry(p).Rx(r)) -> App.Rotation. App.Rotation(yaw, pitch, roll) nhan DO."""
    return App.Rotation(math.degrees(y), math.degrees(p), math.degrees(r))


def dat(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    """xyz (mm) + rpy (rad) -> App.Placement, giong <origin xyz rpy> cua URDF."""
    return App.Placement(App.Vector(*xyz), rot(*rpy))
