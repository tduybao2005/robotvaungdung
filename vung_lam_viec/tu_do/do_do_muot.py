"""Do ms/khung khi xoay: matplotlib cu (vung_lam_viec/hinh/xem_3d.py) vs VTK moi. Ghi du_lieu/do_muot.json.
Chay: python3 ~/learnspaces/robot/vung_lam_viec/tu_do/do_do_muot.py"""
import importlib.util
import json
import os
import sys
import time

os.environ['MPLBACKEND'] = 'Agg'                      # chi do thoi gian ve, khong mo cua so
THU_MUC = os.path.dirname(os.path.abspath(__file__))
HINH = os.path.join(os.path.dirname(THU_MUC), 'hinh')
sys.path.insert(0, THU_MUC)
import tinh      # noqa: E402
import xem_3d    # noqa: E402  (ban VTK, cung thu muc nay - KHONG them hinh/ vao sys.path: trung ten xem_3d)

sp = importlib.util.spec_from_file_location('mpl_cu', os.path.join(HINH, 'xem_3d.py'))
cu = importlib.util.module_from_spec(sp)
sp.loader.exec_module(cu)


def do_mpl(f, so_khung=10):
    o, tt = cu.doc(f)
    fig, n = cu.mo_cua_so(1, o, tt)
    ax = fig.axes[0]
    fig.canvas.draw()
    t = time.perf_counter()
    for k in range(so_khung):
        ax.view_init(elev=22, azim=-60 + 6 * (k + 1))
        fig.canvas.draw()
    return (time.perf_counter() - t) / so_khung * 1000.0, n


kq = {}
for f, ten in (('domain1_canhtay_moi_3d.npz', 'canhtay_moi'), ('domain2_canhtay_nhom7_3d.npz', 'canhtay_nhom7')):
    ms, n = do_mpl(os.path.join(HINH, f))
    kq['matplotlib_' + ten] = {'ms_khung': ms, 'so_diem': n}
for ten, _ in tinh.CANH_TAY:
    ms, n = xem_3d.do_toc_do(tinh.doc(os.path.join(THU_MUC, 'du_lieu', ten + '.npz')))
    kq['vtk_' + ten] = {'ms_khung': ms, 'so_tam_giac': n}
for k, v in kq.items():
    print('%-28s %8.1f ms/khung  (%s)' % (k, v['ms_khung'], {a: b for a, b in v.items() if a != 'ms_khung'}))
json.dump(kq, open(os.path.join(THU_MUC, 'du_lieu', 'do_muot.json'), 'w'), indent=1)
