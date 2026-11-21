#!/usr/bin/env python3
"""Sinh ban Pi truong mobile_robot_truong tu ban nha: chep y duc, chi doi GPIO banh (day note.md) + CHO_PHEP cua
dong_bo_pi.py. Chay lai duoc bat cu luc nao neu ban nha co sua; khong --delete nen giu ban do quet o truong.
Nguon khac voi mau cu thi dung, chua chep gi, khong sinh ra ban sai chan.

    ./tao_ban_truong.py
"""
import os
import subprocess
import sys

GOC = os.path.dirname(os.path.realpath(__file__))
DICH = os.path.join(os.path.dirname(GOC), 'mobile_robot_truong')
BO_QUA = ('/ros2/build', '/ros2/install', '/ros2/log', '__pycache__', '.pytest_cache', '/a.md', '/.claude')
BIEN_MOI_TRUONG_WS = ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'PYTHONPATH')

KHOI_CU = '''in1_a = PWMLED(13)   # cau H sau in2   - banh 1 truoc-trai (phi > 0)
in1_b = PWMLED(12)   # cau H sau in1   - banh 1 truoc-trai

in2_a = PWMLED(26)   # cau H sau in4   - banh 2 truoc-phai
in2_b = PWMLED(16)   # cau H sau in3   - banh 2 truoc-phai (phi > 0)

in3_a = PWMLED(24)   # cau H truoc in1 - banh 3 sau-phai
in3_b = PWMLED(23)   # cau H truoc in2 - banh 3 sau-phai (phi > 0)

in4_a = PWMLED(27)   # cau H truoc in3 - banh 4 sau-trai (phi > 0)
in4_b = PWMLED(17)   # cau H truoc in4 - banh 4 sau-trai
'''
KHOI_MOI = '''XE7 = socket.gethostname() == 'rospi2'   # xe1 (rospi) / xe7 (rospi2) dao chan banh 1 va 3
in1_a = PWMLED(17 if XE7 else 27)
in1_b = PWMLED(27 if XE7 else 17)
in2_a = PWMLED(6)
in2_b = PWMLED(5)
in3_a = PWMLED(24 if XE7 else 23)
in3_b = PWMLED(23 if XE7 else 24)
in4_a = PWMLED(16)
in4_b = PWMLED(26)
'''
CHU_THICH_CAU_H = (' User thu motor 17/10/2026: cau H SAU chay 2 banh TRUOC, cau H TRUOC chay 2 banh SAU.',
                   ' Cau H TRUOC chay 2 banh TRUOC, cau H SAU chay 2 banh SAU (note.md).')
CHU_THICH_CHIEU = ('''    # Chieu theo lan thu motor 17/10/2026: GPIO 12 -> truoc-trai lui, 26 -> truoc-phai tien, 24 -> sau-phai tien,
    # 17 -> sau-trai lui -> phi > 0 chay GPIO 13, 16, 23, 27 (lenh tien: 13, 26, 24, 27 = ca 4 banh tien).
''', '''    # Chieu do tung banh 27/10/2026 (xe7 03/11/2026). xe1: phi > 0 chay GPIO 27, 5, 24, 16, lenh tien 27, 6, 23, 16.
    # xe7: phi > 0 chay GPIO 17, 5, 23, 16, lenh tien 17, 6, 24, 16 = ca 4 banh tien.
''')
TEST_CHAN = ('''# (chan phi > 0, chan phi < 0) cua banh 1..4. User thu motor 17/10/2026: cau H SAU chay 2 banh TRUOC, cau H TRUOC
# chay 2 banh SAU; GPIO 24 -> sau-phai tien, 17 -> sau-trai lui, 26 -> truoc-phai tien, 12 -> truoc-trai lui
CHAN_DUONG_AM = [(13, 12), (16, 26), (23, 24), (27, 17)]
TEN_CHAN = (('in1_a', 13), ('in1_b', 12), ('in2_a', 26), ('in2_b', 16),     # in1..in4 = banh 1..4 (nhu Gazebo)
            ('in3_a', 24), ('in3_b', 23), ('in4_a', 27), ('in4_b', 17))
''', '''# (chan phi > 0, chan phi < 0) cua banh 1..4, chan xe1 (may test khong phai rospi2). Do tung banh 27/10/2026:
# chan TIEN 27, 6, 23, 16; chan LUI 17, 5, 24, 26
CHAN_DUONG_AM = [(27, 17), (5, 6), (24, 23), (16, 26)]
TEN_CHAN = (('in1_a', 27), ('in1_b', 17), ('in2_a', 6), ('in2_b', 5),       # in1..in4 = banh 1..4 (nhu Gazebo)
            ('in3_a', 23), ('in3_b', 24), ('in4_a', 16), ('in4_b', 26))
''')
TEST_CAP = ('    CAP = {12: 13, 13: 12, 16: 26, 26: 16, 24: 23, 23: 24, 27: 17, 17: 27}\n',
            '    CAP = {27: 17, 17: 27, 6: 5, 5: 6, 23: 24, 24: 23, 16: 26, 26: 16}\n')
DOC_DAU = 'Cầu H **sau** chạy 2 bánh **trước**'
DOC_CUOI = 'Lệnh tiến [+, −, −, +] chạy GPIO 13, 26, 24, 27:\ncả 4 bánh tiến.'
DOC_MOI = '''Cầu H **trước** chạy 2 bánh **trước**, cầu H **sau** chạy 2 bánh **sau** (`note.md`, đo từng bánh 27/10/2026, xe7
03/11/2026). xe1 (`rospi`) và xe7 (`rospi2`) cùng dây nhưng bánh 1, 3 ngược chiều, sửa trong code theo hostname:

| Cầu H | Chân | GPIO | Bánh | xe1: lên thì | xe7: lên thì |
|---|---|---|---|---|---|
| trước | in1 | 17 | 1 trước-trái | lùi | tiến |
| trước | in2 | 27 | 1 trước-trái | tiến | lùi |
| trước | in3 | 5 | 2 trước-phải | lùi | lùi |
| trước | in4 | 6 | 2 trước-phải | tiến | tiến |
| sau | in1 | 23 | 3 sau-phải | tiến | lùi |
| sau | in2 | 24 | 3 sau-phải | lùi | tiến |
| sau | in3 | 16 | 4 sau-trái | tiến | tiến |
| sau | in4 | 26 | 4 sau-trái | lùi | lùi |

Thứ tự bánh như Gazebo. φ > 0 = bánh quay ngược kim đồng hồ khi nhìn từ ngoài vào bánh (bánh trái tiến, bánh phải
lùi). xe1: φ > 0 chạy GPIO 27, 5, 24, 16; φ < 0 chạy 17, 6, 23, 26; lệnh tiến [+, −, −, +] chạy 27, 6, 23, 16.
xe7: φ > 0 chạy GPIO 17, 5, 23, 16; φ < 0 chạy 27, 6, 24, 26; lệnh tiến chạy 17, 6, 24, 16. Cả 4 bánh tiến.
GPIO 5, 6 tự kéo lên lúc boot, nên cắm 12V sau khi node đã chạy.'''


def _thay(nguon, cu, moi):
    if nguon.count(cu) != 1:
        raise ValueError('khong thay dung mot doan: %r' % cu[:70])
    return nguon.replace(cu, moi)


def doi_chan(nguon):
    """Thay khoi 8 dong in?_? = PWMLED(...) bang khoi xe1 / xe7; khac khoi cu thi raise."""
    return _thay(_thay(nguon, KHOI_CU, KHOI_MOI), 'import time\n', 'import socket\nimport time\n')


def _ma_pi(nguon):
    return _thay(_thay(doi_chan(nguon), *CHU_THICH_CAU_H), *CHU_THICH_CHIEU)


def _test_xe_that(nguon):
    return _thay(_thay(nguon, *TEST_CHAN), *TEST_CAP)


def _doc_xe_that(nguon):
    if nguon.count(DOC_DAU) != 1 or nguon.count(DOC_CUOI) != 1:
        raise ValueError('docs/xe_that.md muc 2 khong con nhu mau')
    return nguon[:nguon.index(DOC_DAU)] + DOC_MOI + nguon[nguon.index(DOC_CUOI) + len(DOC_CUOI):]


def _dong_bo(nguon):
    return _thay(nguon, "CHO_PHEP = ('nha',)\n", "CHO_PHEP = ('xe1', 'xe7')\n")


DOI = {'ros2/xe_that/xe_that/nut_xe_that.py': _ma_pi, 'ros2/xe_that/test.py': _ma_pi,
       'ros2/xe_that/test/test_xe_that.py': _test_xe_that, 'docs/xe_that.md': _doc_xe_that, 'dong_bo_pi.py': _dong_bo}


def main():
    if GOC == DICH:
        sys.exit('chay tu ban nha mobile_robot')
    moi = {}
    for ten, ham in DOI.items():                                # loi thi dung truoc khi chep
        with open(os.path.join(GOC, ten)) as f:
            moi[ten] = ham(f.read())

    subprocess.run(['rsync', '-a', *['--exclude=' + x for x in BO_QUA], GOC + '/', DICH + '/'], check=True)
    for ten, noi_dung in moi.items():
        with open(os.path.join(DICH, ten), 'w') as f:
            f.write(noi_dung)
    print('da chep vao', DICH)

    # bo workspace ban nha khoi moi truong: ban truong chi noi voi /opt/ros
    env = {k: v for k, v in os.environ.items() if k not in BIEN_MOI_TRUONG_WS}
    subprocess.run('source /opt/ros/jazzy/setup.bash && colcon build --symlink-install', shell=True,
                   executable='/bin/bash', cwd=os.path.join(DICH, 'ros2'), env=env, check=True)


if __name__ == '__main__':
    main()
