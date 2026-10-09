"""GIAI_IK_TUNG_BUOC.md phai DUNG voi code: moi vi du >>> chay ra dung so ghi trong file (doctest ca file, cac khoi
pycon noi tiep nhu 1 phien), LaTeX khong vo. Doi bang DH / goc but / IK ma quen sua file .md -> test do."""
import doctest
import os

MD = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'GIAI_IK_TUNG_BUOC.md')


def _doc():
    with open(MD, encoding='utf-8') as f:
        return f.read()


def test_vi_du_trong_file_chay_ra_dung_so():
    kq = doctest.testfile(MD, module_relative=False, optionflags=doctest.NORMALIZE_WHITESPACE, encoding='utf-8')
    assert kq.failed == 0 and kq.attempted >= 37


def test_latex_khong_vo():
    doc = _doc()
    assert doc.count('$$') % 2 == 0
    assert not [d for d in doc.splitlines() if d.startswith('|') and '$' in d]   # $ trong bang de vo


def test_co_ma_tran_cuoi_va_4_phuong_trinh():
    doc = _doc()
    for chu in ('{}^{0}T_{7} = {}^{0}T_{4}\\;{}^{4}T_{7}', '| (1) | pₓ = x', '| (4) | φ = θ₂ + θ₃ + θ₄ = 151°',
                'r_{33} = 0.999444\\,s_\\varphi', 'p_z = 92.597 - 77.7865\\,s_2'):
        assert chu in doc, chu
