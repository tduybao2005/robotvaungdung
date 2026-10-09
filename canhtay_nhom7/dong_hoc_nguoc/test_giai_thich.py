"""GIAI_THICH_DONG_HOC_NGUOC.md phai DUNG voi code (07/10/2026):
  (1) moi lien ket [`ten`](tep#Ln) tro toi dong co `ten`;
  (2) moi khoi trich ```python tep#La-Lb``` (hoac yaml) giong HET dong a..b cua tep;
  (3) moi vi du >>> chay ra dung ket qua ghi trong file (doctest ca file: cac khoi pycon noi tiep nhu 1 phien);
  (4) LaTeX khong vo; 4 hinh duoc nhung co that va ve_hinh_giai_thich.py ve lai duoc.
Doi code ma quen sua file .md -> test do."""
import doctest
import os
import re

import dong_hoc_nguoc as dh

THU_MUC = os.path.dirname(os.path.abspath(__file__))
MD = os.path.join(THU_MUC, 'GIAI_THICH_DONG_HOC_NGUOC.md')
HINH = ['h1_tu_the_tay.png', 'h2_duong_but_nut.png', 'h3_manh_102.png', 'h4_van_toc_khop.png']
LIEN_KET = re.compile(r'\[`([A-Za-z_][\w.]*)(?:\(\))?`\]\(([\w./-]+\.(?:py|yaml|xacro))#L(\d+)\)')
TRICH = re.compile(r'^```(?:python|yaml) ([\w./-]+)#L(\d+)-L(\d+)\n(.*?)^```$', re.M | re.S)
ANH = re.compile(r'!\[[^\]]*\]\(([\w./-]+\.png)\)')


def _doc():
    with open(MD, encoding='utf-8') as f:
        return f.read()


def _dong(tep):
    with open(os.path.join(THU_MUC, tep), encoding='utf-8') as f:
        return f.read().splitlines()


def test_lien_ket_tro_dung_dong_code():
    lk = LIEN_KET.findall(_doc())
    assert len(lk) >= 76
    for ten, tep, so in lk:
        dong = _dong(tep)
        assert ten.split('.')[-1] in dong[int(so) - 1], '[%s](%s#L%s) -> %r' % (ten, tep, so, dong[int(so) - 1])


def test_trich_code_giong_het_nguon():
    kh = TRICH.findall(_doc())
    assert len(kh) >= 19
    for tep, a, b, than in kh:
        assert than.rstrip('\n').split('\n') == _dong(tep)[int(a) - 1:int(b)], '%s#L%s-L%s' % (tep, a, b)


def test_vi_du_trong_file_chay_ra_dung_so():
    kq = doctest.testfile(MD, module_relative=False, optionflags=doctest.NORMALIZE_WHITESPACE, encoding='utf-8')
    assert kq.failed == 0 and kq.attempted >= 134


def test_latex_khong_vo_va_hinh_co_that():
    doc = _doc()
    assert doc.count('$$') % 2 == 0
    assert not [d for d in doc.splitlines() if d.startswith('|') and '$' in d]   # $ trong bang de vo
    anh = ANH.findall(doc)
    assert [os.path.basename(a) for a in anh] == HINH
    for a in anh:
        assert os.path.getsize(os.path.join(THU_MUC, a)) > 20000


def test_ve_hinh_ve_lai_du_4_hinh(tmp_path):
    import ve_hinh_giai_thich as vh
    ra = vh.ve_tat_ca(dh.lap_quy_dao(), str(tmp_path))
    assert [os.path.basename(f) for f in ra] == HINH == vh.TEN
    assert all(os.path.getsize(f) > 20000 for f in ra)
