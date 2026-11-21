"""So 2 phien: A = canhtay_kit GOC (domain 77), B = canhtay_kit_v2 (domain 87). In bang + DAT/HONG."""
import json
import os
import sys

d = sys.argv[1]
A, B = (json.load(open(os.path.join(d, 'kq_%s.json' % k))) for k in 'AB')
loi = []


def kiem(dat, chu):
    print('  %s %s' % ('OK  ' if dat else 'FAIL', chu))
    if not dat:
        loi.append(chu)


kiem(A['topic'] == B['topic'], 'topic list -t giong het (%d topic)' % len(A['topic']))
kiem(A['khung'] == B['khung'], 'ten frame TF giong het (%d frame)' % len(A['khung']))
kiem(A['so_pose'] == B['so_pose'], 'PoseArray /model/canhtay_kit/pose cung %s phan tu' % A['so_pose'])
print('%-40s %10s %10s %10s %10s' % ('lenh', 'A pos mm', 'B pos mm', 'B huong', 'B tcp_pose'))
for a, b in zip(A['tu_the'], B['tu_the']):
    print('%-40s %10.4f %10.4f %10.4f %10.6f' % (a['lenh'], a['loi_vi_tri_mm'], b['loi_vi_tri_mm'],
                                                  b['loi_huong_do'], b['loi_tcp_pose_mm']))
    kiem(b['dung_yen'], 'B dung yen tai %s' % b['lenh'])
    kiem(b['loi_vi_tri_mm'] <= 0.01, 'B: poses[0] lech dong hoc goc %.4f mm <= 0.01' % b['loi_vi_tri_mm'])
    kiem(b['loi_tcp_pose_mm'] <= 1e-6, 'B: /tcp_pose trung DH %.2e mm' % b['loi_tcp_pose_mm'])
    kiem(b['loi_huong_do'] <= a['loi_huong_do'] + 0.1,
         'B: huong tcp lech %.3f do (goc lech %.3f do)' % (b['loi_huong_do'], a['loi_huong_do']))
json.dump({'loi': loi, 'A': A, 'B': B}, open(os.path.join(d, 'so_sanh.json'), 'w'), indent=1)
print('TAT CA DAT.' if not loi else 'HONG: %s' % loi)
sys.exit(1 if loi else 0)
