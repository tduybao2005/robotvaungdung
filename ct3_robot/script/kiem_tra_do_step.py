"""
Test FreeCAD cho do_step_ct3.py (do lai tu STEP, KHONG ghi file). CHAY TU GOC REPO (~1 phut):
    KIEM_CT3=1 freecad.cmd ct3_robot/script/kiem_tra_do_step.py 2>&1 | grep -E "ok$|FAIL|ERROR|^TEST|Ran |xception"
So ky vong do 02/10/2026 - plan docs/superpowers/plans/2026-10-02-ct3-robot-gui-thay.md muc 'Da do'.
"""
import os
import sys
import unittest

import FreeCAD as App

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_CHAY = bool(os.environ.pop('KIEM_CT3', None))
import do_step_ct3 as ds

V = App.Vector
MD5 = {1: '1dbf28d2bb3688770b87aa7776e20c08', 2: '85614a0e60351d1511364edb51cdb655'}
# khop: ({toa do KHONG doc truc: gia tri mm}, huong da chuan quy uoc)
TRUC = {
    1: {1: ({'x': -0.5349, 'y': -1.2510}, (0, 0, 1)), 2: ({'x': 10.0899, 'z': 92.3971}, (0, 1, 0)),
        3: ({'x': 10.1137, 'z': 170.1834}, (0, 1, 0)), 4: ({'x': 10.1137, 'z': 272.1834}, (0, 1, 0)),
        5: ({'x': 37.4079, 'y': 15.3116}, (0, 0, 1)),
        # khop 6 (them 02/10/2026, tach Link_5 -> link_5 + link_6): so do that, horn khop 6 lech 0.000 mm
        6: ({'y': 2.2398, 'z': 343.3698}, (-1, 0, 0))},
    2: {1: ({'x': -100.0, 'y': 0.0}, (0, 0, 1)), 2: ({'x': -32.2, 'y': 0.0}, (0, 0, 1)),
        3: ({'x': -32.2, 'z': 206.4}, (0, -1, 0)), 4: ({'x': 123.3132, 'z': 251.1215}, (0, -1, 0))},
}
TCP = {1: (33.7329, 18.0113, 428.5443), 2: (258.3132, -16.0, 251.1215)}
SO_MON = {1: {'base_link': 12, 'link_1': 11, 'link_2': 15, 'link_3': 5, 'link_4': 23, 'link_5': 17, 'link_6': 7},
          2: {'base_link': 1, 'link_1': 1, 'link_2': 1, 'link_3': 1, 'link_4': 1}}
# kiem cheo cach tim truc (rang servo + Placement TOAN CUC): dia horn o link con nam tren truc,
# 2 cang chu U co lo o bi r = 4 dung truc
DIA_HORN = {1: '1. Disk-1.step', 2: '1. Disk 1 (edited)-1.step', 3: '1. Disk 1 (edited)-4.step',
            4: 'khop 4 (co tay 1) _ 1. Disk 1 (edited)-9.step', 5: '1. Disk 1 (edited)-10.step',
            6: '1. Disk 1 (edited)-11.step'}
LO_O_BI = {3: '5. mid link servo bracket-3.step', 4: 'khop 4 (co tay 1) _ H34_5. mid link servo bracket.step'}


class KiemDoStep(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bao = {so: ds.do_robot(so, ghi=False) for so in (1, 2)}
        cls.doc1 = ds.nap(1)

    @classmethod
    def tearDownClass(cls):
        App.closeDocument(cls.doc1.Name)

    def _khop(self, so, i):
        k = self.bao[so]['khop'][i - 1]
        return V(*k['diem_mm']), V(*k['huong'])

    def test_step_khong_bi_sua(self):
        for so in (1, 2):
            self.assertEqual(ds.md5(os.path.join(ds.GOC, ds.ROBOT[so]['step'])), MD5[so])
            self.assertEqual(self.bao[so]['step_md5'], MD5[so])

    def test_link_dung_khoi_step_moi_khoi_thuoc_dung_1_link(self):
        for so in (1, 2):
            self.assertEqual({l: len(v) for l, v in self.bao[so]['mon'].items()}, SO_MON[so])
            tat_ca = [n for v in self.bao[so]['mon'].values() for n in v]
            self.assertEqual(len(tat_ca), len(set(tat_ca)))
        dac = [o for o in self.doc1.Objects if o.TypeId == 'Part::Feature' and o.Shape.Solids]
        self.assertEqual(len(dac), sum(SO_MON[1].values()))

    def test_truc_khop_dung_so_do(self):
        for so, ds_truc in TRUC.items():
            self.assertEqual(len(self.bao[so]['khop']), len(ds_truc))
            for i, (toa_do, huong) in ds_truc.items():
                p, a = self._khop(so, i)
                for c, v in toa_do.items():
                    self.assertAlmostEqual(getattr(p, c), v, delta=0.01, msg=(so, i, c))
                self.assertLess((a - V(*huong)).Length, 1e-3, (so, i))

    def test_dia_horn_va_lo_o_bi_nam_tren_truc_robot_1(self):
        F = {o.Label: o for o in self.doc1.Objects if o.TypeId == 'Part::Feature'}
        for i, ten in DIA_HORN.items():
            p, a = self._khop(1, i)
            c = V(ds.toan_cuc(F[ten]).Solids[0].CenterOfMass)
            self.assertLess(ds.kc_truc(p, a, c), 0.01, ten)
        for i, ten in LO_O_BI.items():
            p, a = self._khop(1, i)
            lo = [c for r, c, b in ds._truc_tru(ds.toan_cuc(F[ten]))
                  if abs(r - 4.0) < 0.01 and abs(abs(b.dot(a)) - 1) < 1e-4 and ds.kc_truc(p, a, c) < 0.01]
            self.assertGreaterEqual(len(lo), 2, ten)

    def test_tcp(self):
        for so, t in TCP.items():
            self.assertLess((V(*self.bao[so]['tcp_mm']) - V(*t)).Length, 0.01, so)

    def test_khoi_luong_va_quan_tinh(self):
        m1 = sum(v['khoi_luong_kg'] for v in self.bao[1]['quan_tinh'].values())
        m2 = sum(v['khoi_luong_kg'] for v in self.bao[2]['quan_tinh'].values())
        self.assertTrue(0.495 < m1 < 0.515, m1)
        self.assertAlmostEqual(m2, 0.7409, delta=0.001)
        for so in (1, 2):
            for l, q in self.bao[so]['quan_tinh'].items():
                I = q['I_kg_m2']
                for r in range(3):
                    for k in range(3):
                        self.assertAlmostEqual(I[r][k], I[k][r], delta=1e-12)
                a, b, c = I[0][0], I[1][1], I[2][2]
                self.assertTrue(a > 0 and b > 0 and c > 0 and a + b >= c and b + c >= a and a + c >= b, (so, l))

    def test_chuan_huong(self):
        with self.assertRaises(RuntimeError):
            ds.chuan_huong(V(1, 0, 1).normalize(), (0, 0, 1))
        self.assertLess((ds.chuan_huong(V(0, -1, 0), (0, 1, 0)) - V(0, 1, 0)).Length, 1e-12)

    def test_stl_da_ghi(self):
        for so in (1, 2):
            for l in self.bao[so]['link']:
                p = os.path.join(ds.SRC, ds.ROBOT[so]['goi'], 'meshes', l + '.stl')
                self.assertGreater(os.path.getsize(p), 84 + 50 * 4, p)


if _CHAY:
    kq = unittest.TextTestRunner(stream=sys.stdout, verbosity=2).run(
        unittest.defaultTestLoader.loadTestsFromTestCase(KiemDoStep))
    print('TEST %s' % ('DAT' if kq.wasSuccessful() else 'HONG'))
    sys.stdout.flush()
