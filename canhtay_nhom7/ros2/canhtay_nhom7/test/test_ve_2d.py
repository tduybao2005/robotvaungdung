"""ve_2d.py: diem [x, y, z] mm; |z| <= nguong (mac dinh 10 mm) la dang viet (to theo z tren trang),
z < -nguong xuyen qua, z > +nguong nhac but; Luot moi xoa het; trang web.
User chot 06/10/2026: sai so tong 2 cm (+-10 mm), nhieu mau theo z; xoa = chi xoa (khong luu)."""
import concurrent.futures as cf
import json
import socket
import urllib.error
import urllib.request

import pytest
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from canhtay_nhom7 import ve_2d as v

T, C, D = v.TREN, v.CHAM, v.DUOI


def _bang(**kw):
    return v.BangVe(nguong_z_mm=10.0, **kw)


def _muc(b):
    return [b.muc(p[2]) for p in b.diem]


def test_phan_loai_3_muc():
    b = _bang()
    assert [b.muc(z) for z in (0.0, 9.9, 10.0, -10.0)] == [C] * 4         # trong dai, ke ca bien
    assert b.muc(10.1) == T and b.muc(50.0) == T
    assert b.muc(-10.1) == D and b.muc(-80.0) == D
    for x, z in ((0.10, 0.0), (0.11, 0.0099), (0.12, 0.0101), (0.13, -0.0101)):
        assert b.them(x, 0.0, z)
    assert b.diem == [[100.0, 0.0, 0.0], [110.0, 0.0, 9.9], [120.0, 0.0, 10.1], [130.0, 0.0, -10.1]]
    assert _muc(b) == [C, C, T, D]


def test_so_net_dem_doan_trong_dai():
    b = _bang()
    for x, z in ((0, 0), (1, 4), (2, 20), (10, -6), (11, 0), (12, -20), (20, 9)):
        b.them(x * 0.001, 0.0, z * 0.001)
    assert _muc(b) == [C, C, T, C, C, D, C]
    assert b.so_net == 3                         # nhac but va xuyen qua deu ngat net; lech trong dai thi khong


def test_bo_diem_qua_sat_nhung_giu_khi_doi_muc_hoac_doi_z():
    b = _bang()
    assert b.them(0.0, 0.0, 0.0)
    assert not b.them(0.0001, 0.0, 0.0)          # xy 0.1 mm < BUOC_MM, cung z: bo
    assert b.them(0.0003, 0.0, 0.0)              # xy 0.3 mm
    assert not b.them(0.0003, 0.0, 0.0003)       # trong dai, z doi 0.3 mm < BUOC_Z_MM: bo
    assert b.them(0.0003, 0.0, 0.0008)           # trong dai, z doi 0.8 mm: giu (mau doi)
    assert b.them(0.0003, 0.0, 0.015)            # len qua +10: doi muc -> giu
    assert not b.them(0.0003, 0.0, 0.030)        # nhac but cao them, cung xy: bo (ngoai dai khong xet z)
    assert len(b.diem) == 4


def test_nan_inf_bo_va_khong_doi_con_tro():
    b = _bang()
    b.them(0.0, 0.0, 0.0)
    for xau in (float('nan'), float('inf'), -float('inf')):
        assert not b.them(xau, 0.0, 0.0)
        assert not b.them(0.0, 0.0, xau)
    assert len(b.diem) == 1 and b.hien_tai == [0.0, 0.0, 0.0]


def test_con_tro_luon_cap_nhat():
    b = _bang()
    b.them(0.2, 0.1, 0.05)
    assert b.hien_tai == [200.0, 100.0, 50.0] and b.diem == [[200.0, 100.0, 50.0]]


def test_z_thap_nhat_ke_ca_diem_bi_loc():
    b = _bang()
    b.them(0.0, 0.0, -0.005)
    b.them(0.0, 0.0, -0.0052)                    # trong dai, cung xy, z doi 0.2 mm -> bi loc
    assert len(b.diem) == 1 and b.lay('', 0)['z_thap_nhat'] == -5.2
    b.them(0.0, 0.0, -0.015)
    b.them(0.0, 0.0, -0.020)                     # xuyen qua, cung xy -> bi loc
    assert len(b.diem) == 2 and b.lay('', 0)['z_thap_nhat'] == -20.0
    b.xoa()
    assert b.lay('', 0)['z_thap_nhat'] is None


def test_xoa_bo_het_va_doi_phien():
    b = _bang()
    b.them(0.0, 0.0, 0.0)
    b.them(0.001, 0.0, 0.0)
    p = b.phien
    p2 = b.xoa()
    assert p2 != p and p2 == b.phien and b.diem == [] and b.so_net == 0 and b.luot == 2
    b.them(0.001, 0.0, 0.0)          # dang cham mat luc xoa -> net 1 cua luot moi
    assert b.diem == [[1.0, 0.0, 0.0]] and b.so_net == 1


def test_lay_tung_phan_va_lay_lai_tu_dau_khi_phien_doi():
    b = _bang()
    for i in range(5):
        b.them(i * 0.001, 0.0, 0.0)
    d = b.lay('', 0)
    assert d['tu'] == 0 and len(d['diem']) == 5 and d['tong'] == 5
    p = d['phien']
    b.them(0.006, 0.0, 0.0)
    d = b.lay(p, 5)
    assert d['tu'] == 5 and d['diem'] == [[6.0, 0.0, 0.0]]
    assert b.lay(p, 99)['diem'] == []           # tu qua lon -> kep, khong loi
    b.xoa()
    d = b.lay(p, 6)                             # trang con giu phien cu
    assert d['phien'] != p and d['tu'] == 0 and d['diem'] == []


def test_node_khoi_dong_lai_trang_cu_lay_lai_tu_dau():
    a, b = _bang(), _bang()                     # 2 lan chay node, deu dang luot 1
    a.them(0.0, 0.0, 0.0)
    for i in range(3):
        b.them(i * 0.001, 0.0, 0.0)
    assert a.phien != b.phien
    assert len(b.lay(a.phien, 1)['diem']) == 3


def test_day_thi_ngung_ghi_va_bao():
    b = _bang(toi_da=3)
    for i in range(5):
        b.them(i * 0.001, 0.0, 0.0)
    d = b.lay('', 0)
    assert d['tong'] == 3 and d['day']
    b.xoa()
    assert b.them(0.0, 0.0, 0.0) and not b.lay('', 0)['day']


# ---- may chu web ----
def _cong_trong():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    c = s.getsockname()[1]
    s.close()
    return c


def _get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return r.status, r.headers.get('Content-Type'), r.read()


def _post(url):
    yc = urllib.request.Request(url, data=b'', method='POST')
    with urllib.request.urlopen(yc, timeout=5) as r:
        return json.loads(r.read())


@pytest.fixture
def web():
    b = _bang()
    may = v.tao_may_chu(b, 0, 'thu_ten')
    yield b, 'http://127.0.0.1:%d' % may.server_address[1]
    may.shutdown()
    may.server_close()


def test_trang_chu_co_ten_nut_thang_mau_va_o_nhac_but(web):
    _, goc = web
    ma, kieu, than = _get(goc + '/')
    t = than.decode('utf-8')
    assert ma == 200 and kieu.startswith('text/html')
    for can in ('thu_ten', 'id="nut_xoa"', 'id="hien_nhac"', 'id="thang_mau"', 'du_lieu'):
        assert can in t, can
    assert '@TEN@' not in t
    assert '@TAM_VOI@' not in t and 'TAM_VOI = 400;' in t


def test_trang_co_tam_voi_va_nut_xem():
    b = _bang()
    may = v.tao_may_chu(b, 0, 'x', tam_voi_mm=345.0)
    try:
        t = _get('http://127.0.0.1:%d/' % may.server_address[1])[2].decode('utf-8')
    finally:
        may.shutdown()
        may.server_close()
    assert 'TAM_VOI = 345;' in t and '@TAM_VOI@' not in t
    for can in ('id="toan_mat"', 'id="vua_net"', 'id="phong_to"', 'id="thu_nho"', 'id="chuot"'):
        assert can in t, can


def test_du_lieu_json_tung_phan(web):
    b, goc = web
    b.them(0.0, 0.0, 0.0)
    b.them(0.001, 0.0, -0.004)
    d = json.loads(_get(goc + '/du_lieu?phien=&tu=0')[2])
    assert d['diem'] == [[0.0, 0.0, 0.0], [1.0, 0.0, -4.0]]
    assert d['nguong_z_mm'] == 10.0 and d['z_thap_nhat'] == -4.0 and d['so_net'] == 1
    d2 = json.loads(_get(goc + '/du_lieu?phien=%s&tu=2' % d['phien'])[2])
    assert d2['diem'] == []
    assert json.loads(_get(goc + '/du_lieu?tu=abc')[2])['tu'] == 0      # tham so xau khong sap


def test_post_xoa_lam_luot_moi(web):
    b, goc = web
    b.them(0.0, 0.0, 0.0)
    p = _post(goc + '/xoa')['phien']
    assert p == b.phien and b.diem == [] and b.luot == 2


def test_get_xoa_khong_xoa(web):
    """Trinh duyet doan truoc / bot quet link chi GET -> khong duoc xoa net cua nguoi dang viet."""
    b, goc = web
    b.them(0.0, 0.0, 0.0)
    with pytest.raises(urllib.error.HTTPError) as e:
        _get(goc + '/xoa')
    assert e.value.code == 405 and len(b.diem) == 1


def test_duong_la_404(web):
    with pytest.raises(urllib.error.HTTPError) as e:
        _get(web[1] + '/khong_co')
    assert e.value.code == 404


def test_nhieu_nguoi_xem_cung_luc(web):
    b, goc = web
    for i in range(200):
        b.them(i * 0.001, 0.0, 0.0)
    with cf.ThreadPoolExecutor(8) as ex:
        kq = list(ex.map(lambda _: json.loads(_get(goc + '/du_lieu?phien=&tu=0')[2])['tong'], range(32)))
    assert kq == [200] * 32


# ---- node ROS ----
@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def _ps(x, y, z, khung='base_link'):
    m = PointStamped()
    m.header.frame_id = khung
    m.point.x, m.point.y, m.point.z = x, y, z
    return m


def test_node_nhan_tcp_pose_va_xoa_qua_service(ros):
    c = _cong_trong()
    n = v.Ve2D(parameter_overrides=[Parameter('cong', value=c), Parameter('ten', value='thu'),
                                    Parameter('tam_voi_mm', value=345)])     # so nguyen van nhan
    try:
        assert n.bang.nguong == 10.0
        n._nhan(_ps(0.1, 0.0, 0.0))
        n._nhan(_ps(0.2, 0.0, 0.0, khung='khac'))         # ban tin la tren LAN chung: bo
        assert n.bang.diem == [[100.0, 0.0, 0.0]]
        trang = _get('http://127.0.0.1:%d/' % c)[2].decode('utf-8')
        assert 'thu' in trang and 'TAM_VOI = 345;' in trang
        tl = n._xoa(Trigger.Request(), Trigger.Response())
        assert tl.success and n.bang.diem == [] and n.bang.luot == 2
    finally:
        n.destroy_node()


def test_cong_bi_chiem_van_chay_khong_sap(ros):
    s = socket.socket()
    s.bind(('0.0.0.0', 0))
    s.listen()
    try:
        n = v.Ve2D(parameter_overrides=[Parameter('cong', value=s.getsockname()[1]),
                                        Parameter('nguong_z_mm', value=2)])   # so nguyen van nhan
        try:
            assert n.may is None and n.bang.nguong == 2.0 and n.bang.muc(2.5) == T
            n._nhan(_ps(0.0, 0.0, 0.0015))
            assert n.bang.diem == [[0.0, 0.0, 1.5]]
        finally:
            n.destroy_node()
    finally:
        s.close()


def test_cong_mac_dinh_theo_domain(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '2')
    assert v.cong_mac_dinh() == 8002
    monkeypatch.setenv('ROS_DOMAIN_ID', '1')
    assert v.cong_mac_dinh() == 8001
    monkeypatch.delenv('ROS_DOMAIN_ID')
    assert v.cong_mac_dinh() == 8000
