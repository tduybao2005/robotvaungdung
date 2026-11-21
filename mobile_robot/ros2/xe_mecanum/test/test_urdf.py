"""URDF xe mecanum khop thong_so.yaml + hinh_hoc. Can colcon build (xacro dung $(find xe_mecanum))."""
import os
import xml.etree.ElementTree as ET

import pytest
import xacro

from xe_mecanum import hinh_hoc as hh

TS = hh.doc()
KHOP = ['khop_banh_%d' % i for i in range(1, 5)]


def _share():
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')


def _urdf(gz=False, ten='xe1'):
    f = os.path.join(_share(), 'urdf', 'xe.urdf.xacro')
    return ET.fromstring(xacro.process_file(
        f, mappings={'use_gazebo': 'true' if gz else 'false', 'ten': ten}).toxml())


def _so(s):
    return [float(v) for v in s.split()]


def test_4_khop_banh_lien_tuc_dung_tam_va_truc():
    j = {e.get('name'): e for e in _urdf().findall('joint')}
    assert sorted(k for k, e in j.items() if e.get('type') != 'fixed') == KHOP
    for so in hh.BANH:
        e = j['khop_banh_%d' % so]
        assert e.get('type') == 'continuous'
        assert e.find('parent').get('link') == 'base_link'
        assert e.find('child').get('link') == 'banh_%d' % so
        assert _so(e.find('origin').get('xyz')) == pytest.approx([v / 1000 for v in hh.tam_banh(TS, so)])
        assert _so(e.find('axis').get('xyz')) == pytest.approx(hh.truc_khop(so))


def test_banh_dung_mesh_loai_va_va_cham_cau():
    links = {e.get('name'): e for e in _urdf().findall('link')}
    for so in hh.BANH:
        l = links['banh_%d' % so]
        assert l.find('visual/geometry/mesh').get('filename').endswith('banh_%s.stl' % hh.loai(TS, so))
        assert float(l.find('collision/geometry/sphere').get('radius')) == pytest.approx(0.024)


def test_ma_sat_banh_theo_loai():
    gz = {e.get('reference'): e for e in _urdf().findall('gazebo') if e.get('reference')}
    for so in hh.BANH:
        e = gz['banh_%d' % so]
        assert float(e.find('mu1').text) == 1.0 and float(e.find('mu2').text) == 0.0
        assert tuple(_so(e.find('fdir1').text)) == hh.fdir1(hh.loai(TS, so))


def test_khoi_luong_tong_gom_tang_tren_va_quan_tinh_duong():
    tong = 0.0
    for l in _urdf().findall('link'):
        i = l.find('inertial')
        if i is None:                                       # khung quet lidar: chi la frame, khong khoi luong
            assert l.get('name') == 'lidar_quet'
            continue
        tong += float(i.find('mass').get('value'))
        q = i.find('inertia')
        for k in ('ixx', 'iyy', 'izz'):
            assert float(q.get(k)) > 0, (l.get('name'), k)
    assert tong == pytest.approx(hh.tong_khoi_luong_kg(TS))


def test_va_cham_than_la_hop_mica():
    b = {e.get('name'): e for e in _urdf().findall('link')}['base_link']
    assert _so(b.find('collision/geometry/box').get('size')) == pytest.approx([0.177, 0.1285, 0.005])
    assert _so(b.find('collision/origin').get('xyz')) == pytest.approx([0, 0, 0.0465])



def _links():
    return {e.get('name'): e for e in _urdf().findall('link')}


def test_tang_tren_la_2_link_gan_cung_vao_than():
    # kich_thuoc.md 20/10/2026: goc link = hinh_hoc (mica_tren: tam mat tren; lidar: tam mat day)
    j = {e.get('name'): e for e in _urdf().findall('joint')}
    for ten, goc in (('mica_tren', hh.goc_mica_tren(TS)), ('lidar', hh.goc_lidar(TS))):
        e = j['khop_' + ten]
        assert e.get('type') == 'fixed'
        assert e.find('parent').get('link') == 'base_link' and e.find('child').get('link') == ten
        assert _so(e.find('origin').get('xyz')) == pytest.approx([v / 1000 for v in goc])


def test_khung_quet_lidar_gan_vao_lidar_khong_khoi_luong():
    # frame cua LaserScan (Gazebo va xe that): <ten>/lidar_quet, goc = hinh_hoc.goc_mat_quet trong base_link
    j = {e.get('name'): e for e in _urdf().findall('joint')}
    e = j['khop_lidar_quet']
    assert e.get('type') == 'fixed'
    assert e.find('parent').get('link') == 'lidar' and e.find('child').get('link') == 'lidar_quet'
    goc = [a + b for a, b in zip(_so(j['khop_lidar'].find('origin').get('xyz')), _so(e.find('origin').get('xyz')))]
    assert goc == pytest.approx([v / 1000 for v in hh.goc_mat_quet(TS)])
    assert _links()['lidar_quet'].find('inertial') is None


def test_tang_tren_dung_mesh_freecad():
    l = _links()
    ten = {k: [v.find('geometry/mesh').get('filename').rsplit('/', 1)[1] for v in l[k].findall('visual')]
           for k in ('mica_tren', 'lidar')}
    assert ten == {'mica_tren': ['mica_tren.stl', 'ong_dong.stl'], 'lidar': ['lidar.stl']}


def test_va_cham_tang_tren_hop_mica_4_tru_ong_va_hop_lidar():
    l = _links()
    mt = l['mica_tren'].findall('collision')
    assert len(mt) == 5
    assert _so(mt[0].find('geometry/box').get('size')) == pytest.approx([0.135, 0.0915, 0.005])
    assert _so(mt[0].find('origin').get('xyz')) == pytest.approx([0, 0, -0.0025])
    tam = [tuple(_so(c.find('origin').get('xyz'))) for c in mt[1:]]
    assert tam == [pytest.approx((x / 1000, y / 1000, -0.026)) for x, y in hh.tam_ong_dong(TS).values()]
    for c in mt[1:]:      # ong luc giac 5 mm ~ tru ban kinh 2.5 mm, dai 49 -> 91 mm
        t = c.find('geometry/cylinder')
        assert float(t.get('radius')) == pytest.approx(0.0025) and float(t.get('length')) == pytest.approx(0.042)
    li = l['lidar'].findall('collision')
    assert len(li) == 1
    assert _so(li[0].find('geometry/box').get('size')) == pytest.approx([0.053, 0.053, 0.042])
    assert _so(li[0].find('origin').get('xyz')) == pytest.approx([0, 0, 0.021])


def test_trong_tam_tang_tren():
    l = _links()
    m_mt, m_li = hh.khoi_luong_tang_tren_kg(TS)
    m_mica, m_ong = TS['khoi_luong_g']['mica_tren'] / 1000, TS['khoi_luong_g']['moi_ong_dong'] / 1000
    # mica tren: tam o z -2.5 mm duoi goc link; ong dong: giua 49 -> 91 mm = -26 mm
    assert float(l['mica_tren'].find('inertial/mass').get('value')) == pytest.approx(m_mt)
    assert _so(l['mica_tren'].find('inertial/origin').get('xyz')) == pytest.approx(
        [0, 0, (m_mica * -0.0025 + 4 * m_ong * -0.026) / m_mt])
    assert float(l['lidar'].find('inertial/mass').get('value')) == pytest.approx(m_li)
    assert _so(l['lidar'].find('inertial/origin').get('xyz')) == pytest.approx([0, 0, 0.021])

def test_mesh_da_xuat_tu_freecad():
    for ten in ('base_link', 'banh_A', 'banh_B', 'mica_tren', 'ong_dong', 'lidar'):
        assert os.path.getsize(os.path.join(_share(), 'meshes', ten + '.stl')) > 1000, ten


def test_plugin_gazebo_moi_xe_rieng():
    r = _urdf(gz=True, ten='xe9')
    assert r.find('ros2_control') is None
    pl = list(r.iter('plugin'))
    # motor DC: Gazebo chi nhan MO-MEN (ApplyJointForce), KHONG ep toc do (JointController khoa cung banh)
    jf = [p.find('joint_name').text for p in pl if p.get('filename') == 'gz-sim-apply-joint-force-system']
    assert jf == KHOP
    assert not [p for p in pl if p.get('filename') == 'gz-sim-joint-controller-system']
    # MOT file model cho moi ten xe (sinh bang lenh co san cua ros_gz_sim, ten dat bang entity_name):
    # topic plugin de MAC DINH -> Gazebo tu gan ten model: /world/<w>/model/<ten>/joint_state, /model/<ten>/odometry
    js = next(p for p in pl if p.get('filename') == 'gz-sim-joint-state-publisher-system')
    assert js.find('topic') is None
    od = next(p for p in pl if p.get('filename') == 'gz-sim-odometry-publisher-system')
    assert od.find('odom_topic') is None and od.find('odom_frame') is None
    # TF cua odometry mac dinh cung la /model/<ten>/pose = topic cua PosePublisher -> dua ra topic rieng khong dung
    assert od.find('tf_topic').text == '/xe_mecanum/tf_odometry_khong_dung'


def test_urdf_khong_gan_ten_xe():
    s = xacro.process_file(os.path.join(_share(), 'urdf', 'xe.urdf.xacro'), mappings={'use_gazebo': 'true'}).toxml()
    assert 'xe9' not in ET.tostring(_urdf(gz=True, ten='xe9'), encoding='unicode')
    assert '$(arg' not in s and 'ten' not in [a.get('name') for a in ET.fromstring(s).iter('arg')]


def test_khop_banh_kieu_motor_dc():
    # tau = tau_ket * u - b * phi_dot: giam chan b = back-EMF, chay khong tai thi phi_dot = u * phi_toi_da
    tau, pm = hh.momen_ket_n_m(TS), hh.phi_toi_da_rad_s(TS)
    assert hh.giam_chan_khop(TS) == pytest.approx(tau / pm)
    j = {e.get('name'): e for e in _urdf().findall('joint')}
    for k in KHOP:
        assert float(j[k].find('limit').get('effort')) == pytest.approx(tau)
        assert float(j[k].find('dynamics').get('damping')) == pytest.approx(tau / pm)
        assert float(j[k].find('dynamics').get('friction')) == 0.0


def test_khong_con_tam_xe():
    # user 17/10/2026: bo tam xe; toa do doc ve = Pose cua model (bam xe1 tren Entity Tree)
    r = _urdf(gz=True)
    assert [l.get('name') for l in r.findall('link')] == (
        ['base_link'] + ['banh_%d' % i for i in range(1, 5)] + ['mica_tren', 'lidar', 'lidar_quet'])
    assert not [e for e in r.findall('gazebo') if e.get('reference') == 'khop_tam_xe']


def test_plugin_pose_publisher_chi_phat_pose_model():
    pl = list(_urdf(gz=True, ten='xe9').iter('plugin'))
    pp = next(p for p in pl if p.get('filename') == 'gz-sim-pose-publisher-system')
    # MODEL so voi world = dung so Gazebo hien khi bam xe; khong can pose link (link so voi model, dung yen)
    assert {k: pp.find(k).text for k in ('publish_link_pose', 'publish_model_pose', 'use_pose_vector_msg')} == {
        'publish_link_pose': 'false', 'publish_model_pose': 'true', 'use_pose_vector_msg': 'true'}
