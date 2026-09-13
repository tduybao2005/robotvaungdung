"""
Kiem tra khung co khi (visual/collision) cua canh tay - khong dung toi dong hoc.
Chay: canhtay/venv/bin/python -m pytest src/canhtay_arm/test/test_khung.py -v
"""
import os
import subprocess
import xml.etree.ElementTree as ET_xml

import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory

XACRO_FILE = os.path.join(get_package_share_directory('canhtay_arm'), 'urdf', 'canhtay.urdf.xacro')

# link phai co hinh (visual + collision + khoi luong). link_2/3/7/8 la frame DH trung gian, khong hinh.
LINK_CO_HINH = ['base_link', 'link_1', 'link_4', 'link_5', 'link_6', 'link_9', 'tool0', 'finger_link', 'finger_link_2',
                'ct_servo_1', 'ct_servo_2', 'ct_servo_3', 'ct_servo_4', 'ct_servo_5', 'ct_servo_6',
                'ct_u_1_canh_1', 'ct_u_4a_canh_1', 'ct_u_4b_nap', 'ct_u_4b_lung', 'ct_khung_4',
                'ct_u_5a_canh_2', 'ct_khung_5', 'ct_u_6a_canh_1']

# tam cac khoi tai q = 0, toa do the gioi (muc "Bo tri da tinh" trong plan khung v3)
TAM_MONG_DOI = {
    ('ct_servo_1', 'than'):      (-0.010, 0.0, 0.17975),
    ('base_link', 'de_vuong'):   (0.0, 0.0, 0.156),
    ('base_link', 'mica'):       (0.0, 0.03, 0.152),
    ('link_1', 'tam_ngang_1'):   (-0.002375, 0.010, 0.2045),
    ('link_1', 'cup_2_lung'):    (-0.02125, 0.010, 0.2175),
    ('link_1', 'cup_2_nap'):     (0.0165, 0.010, 0.2175),
    ('ct_servo_2', 'than'):      (0.0, 0.010, 0.2155),
    ('link_4', 'horn_2'):        (0.022, 0.0, 0.2155),
    ('link_4', 'bac_dan_2'):     (-0.02725, 0.0, 0.2155),
    ('ct_u_4a_canh_1', 'tam'):   (0.02475, -0.049, 0.2155),
    ('ct_khung_4', 'u_a_day'):   (0.0, -0.099, 0.2155),
    ('ct_khung_4', 'u_b_day'):   (-0.002375, -0.101, 0.2155),
    ('ct_u_4b_nap', 'tam'):      (0.0165, -0.160, 0.2155),
    ('ct_u_4b_lung', 'tam'):     (-0.02125, -0.151, 0.2155),
    ('ct_servo_3', 'than'):      (0.0, -0.190, 0.2155),
    ('link_5', 'bac_dan_3'):     (-0.02725, -0.200, 0.2155),
    ('ct_u_5a_canh_1', 'tam'):   (0.02475, -0.249, 0.2155),
    ('ct_servo_4', 'than'):      (0.0, -0.390, 0.2155),
    ('link_6', 'bac_dan_4'):     (-0.02725, -0.400, 0.2155),
    ('ct_u_6a_canh_1', 'tam'):   (0.02475, -0.410, 0.2155),
    ('link_6', 'u_6a_day'):      (0.0, -0.421, 0.2155),
    ('link_6', 'tam_ngang_5'):   (-0.010, -0.440875, 0.2065),
    ('link_6', 'cup_5_nap'):     (-0.010, -0.45875, 0.2175),
    ('ct_servo_5', 'than'):      (-0.010, -0.44225, 0.2175),
    ('link_9', 'horn_5'):        (0.0, -0.46425, 0.2175),
    ('tool0', 'ngoi_but'):       (0.0, -0.597, 0.2175),
    ('finger_link', 'dot_ngon'): (0.0065, -0.5855, 0.2175),
    ('finger_link_2', 'dot_ngon'): (-0.0065, -0.5855, 0.2175),
}


def _urdf_root(use_gazebo='false'):
    urdf = subprocess.check_output(['xacro', XACRO_FILE, f'use_gazebo:={use_gazebo}']).decode()
    return ET_xml.fromstring(urdf)


def _rpy2R(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _T_origin(el):
    """Ma tran 4x4 tu the <origin> con cua el (joint hoac visual). Khong co origin -> don vi."""
    T = np.eye(4)
    o = el.find('origin')
    if o is not None:
        xyz = [float(v) for v in (o.get('xyz') or '0 0 0').split()]
        rpy = [float(v) for v in (o.get('rpy') or '0 0 0').split()]
        T[:3, :3] = _rpy2R(*rpy)
        T[:3, 3] = xyz
    return T


def _pose_link(root, q5, q6=0.0):
    """Tu the the gioi cua moi link. q5 = goc joint_1..joint_5, q6 = goc joint_6. Joint cha luon xuat hien truoc con trong file."""
    goc = {f'joint_{i + 1}': q5[i] for i in range(5)}
    goc['joint_6'] = q6
    pose = {'world': np.eye(4)}
    for j in root.findall('joint'):
        T = pose[j.find('parent').get('link')] @ _T_origin(j)
        if j.get('type') == 'revolute':
            ax = np.array([float(v) for v in j.find('axis').get('xyz').split()])
            m = j.find('mimic')
            if m is not None:      # joint mimic: goc = multiplier * goc_khop_goc + offset
                th = float(m.get('multiplier', '1')) * goc[m.get('joint')] + float(m.get('offset', '0'))
            else:
                th = goc[j.get('name')]
            # Rodrigues quanh truc ax
            K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
            R = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
            Tq = np.eye(4)
            Tq[:3, :3] = R
            T = T @ Tq
        pose[j.find('child').get('link')] = T
    return pose


def _tam_visual(root, q5, q6=0.0):
    """{(link, ten_visual): (tam, lo, hi)} - tam va hop bao (theo truc the gioi) cua tung visual."""
    pose = _pose_link(root, q5, q6)
    kq = {}
    for l in root.findall('link'):
        for v in l.findall('visual'):
            Tv = pose[l.get('name')] @ _T_origin(v)
            g = v.find('geometry')[0]
            if g.tag == 'box':
                nua = np.array([float(s) for s in g.get('size').split()]) / 2
            elif g.tag == 'cylinder':
                r, h = float(g.get('radius')), float(g.get('length'))
                nua = np.array([r, r, h / 2])
            else:
                nua = np.zeros(3)
            ext = np.abs(Tv[:3, :3]) @ nua
            kq[(l.get('name'), v.get('name'))] = (Tv[:3, 3], Tv[:3, 3] - ext, Tv[:3, 3] + ext)
    return kq


def test_check_urdf_hop_le(tmp_path):
    f = tmp_path / 'canhtay.urdf'
    f.write_text(subprocess.check_output(['xacro', XACRO_FILE]).decode())
    out = subprocess.run(['check_urdf', str(f)], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    assert 'Successfully Parsed XML' in out.stdout


def test_gz_sdf_chuyen_doi_duoc(tmp_path):
    f = tmp_path / 'canhtay.urdf'
    f.write_text(subprocess.check_output(['xacro', XACRO_FILE]).decode())
    out = subprocess.run(['gz', 'sdf', '-p', str(f)], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    assert "<model name='canhtay'>" in out.stdout


def test_xacro_use_gazebo_true_chay_duoc():
    root = _urdf_root('true')
    assert root.find('ros2_control') is not None


@pytest.mark.parametrize('link', LINK_CO_HINH)
def test_link_co_visual_collision_khoi_luong(link):
    root = _urdf_root()
    l = root.find(f"link[@name='{link}']")
    assert l is not None
    assert len(l.findall('visual')) >= 1, f'{link} khong co visual'
    assert len(l.findall('collision')) >= 1, f'{link} khong co collision'
    assert float(l.find('inertial/mass').get('value')) > 0
    for v in l.findall('visual'):
        assert v.get('name'), f'{link}: visual chua dat ten'


def test_khong_co_khoi_nao_duoi_mat_ban():
    root = _urdf_root()
    for (link, ten), (tam, lo, hi) in _tam_visual(root, np.zeros(5)).items():
        assert lo[2] >= -1e-6, f'{link}/{ten} chui duoi mat ban: z_min = {lo[2]}'


def test_vi_tri_khoi_tai_home():
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    for khoa, p in TAM_MONG_DOI.items():
        assert khoa in tam, f'thieu visual {khoa}'
        assert np.allclose(tam[khoa][0], p, atol=1e-3), (khoa, tam[khoa][0], p)


CHUOI_DH = ['world_fixed', 'joint_1', 'fix_2', 'fix_3', 'joint_2', 'joint_3', 'joint_4',
            'fix_7', 'fix_8', 'joint_5', 'fix_10', 'joint_6', 'joint_6_guong']


def test_joint_khong_doi_so_voi_bang_dh():
    """Cay khop DH van y nguyen; moi joint them vao chi duoc la joint fixed chi tiet ct_*_fix."""
    root = _urdf_root()
    ten = [j.get('name') for j in root.findall('joint')]
    assert [t for t in ten if not t.startswith('ct_')] == CHUOI_DH
    for j in root.findall('joint'):
        if j.get('name').startswith('ct_'):
            assert j.get('type') == 'fixed'
            assert j.get('name').endswith('_fix')
            assert j.find('child').get('link') == j.get('name')[:-4]     # ct_x_fix -> link ct_x


def test_joint_6_tren_truc_servo_6_va_ngoi_but_tai_tool0():
    root = _urdf_root()
    j6 = root.find("joint[@name='joint_6']")
    assert [float(v) for v in j6.find('origin').get('xyz').split()] == [0.0, 0.013, -0.05]
    assert j6.find('axis').get('xyz').split() == ['-1', '0', '0']
    pose = _pose_link(root, np.zeros(5))
    tam = _tam_visual(root, np.zeros(5))
    # ban le kim (goc finger_link) nam tren truc servo 6 (tam boss) - cung x, y the gioi
    assert np.allclose(pose['finger_link'][:2, 3], tam[('ct_servo_6', 'boss')][0][:2], atol=1e-6)
    # dau ngoi but van la goc tool0 = (0, -0.6, 0.2); dau ngon ket thuc truoc ngoi 4 mm
    assert np.allclose(tam[('tool0', 'ngoi_but')][1][1], -0.600, atol=1e-6)
    assert tam[('finger_link', 'dot_ngon')][1][1] > -0.600 + 0.003


def test_gripper_2_ngon_mo_doi_xung():
    root = _urdf_root()
    dong = _tam_visual(root, np.zeros(5), q6=0.0)
    mo = _tam_visual(root, np.zeros(5), q6=np.radians(57))
    a0, b0 = dong[('finger_link', 'dot_ngon')][0], dong[('finger_link_2', 'dot_ngon')][0]
    a1, b1 = mo[('finger_link', 'dot_ngon')][0], mo[('finger_link_2', 'dot_ngon')][0]
    assert abs(a0[0] - 0.0065) < 1e-6 and abs(b0[0] + 0.0065) < 1e-6      # dong: 2 dot ngon ke sat but (r 4 mm)
    assert a1[0] > 0.035 and b1[0] < -0.035                                # mo 57 do: xoe ra >= 3.5 cm moi ben
    assert abs(a1[0] + b1[0]) < 1e-6 and abs(a1[1] - b1[1]) < 1e-6        # doi xung qua mat phang x = 0
    assert abs(a1[2] - a0[2]) < 1e-6                                       # quay quanh truc Z, khong doi do cao


def test_mimic_joint_khai_bao_dung():
    root = _urdf_root('true')
    jg = root.find("joint[@name='joint_6_guong']")
    m = jg.find('mimic')
    assert m.get('joint') == 'joint_6' and float(m.get('multiplier')) == -1.0
    # trong ros2_control: mimic joint chi co state interface (ros2_control cam command interface)
    rc = root.find("ros2_control/joint[@name='joint_6_guong']")
    assert rc is not None and rc.find('command_interface') is None
    assert {s.get('name') for s in rc.findall('state_interface')} == {'position', 'velocity'}


def test_world_ban_ve_hop_le_va_duoc_cai():
    world = os.path.join(get_package_share_directory('canhtay_arm'), 'worlds', 'ban_ve.sdf')
    assert os.path.exists(world), 'setup.py chua cai worlds/*.sdf'
    out = subprocess.run(['gz', 'sdf', '-k', world], capture_output=True, text=True)
    assert out.returncode == 0 and 'Valid' in out.stdout, out.stdout + out.stderr
    root = ET_xml.parse(world).getroot()
    assert root.find('world').get('name') == 'ban_ve'
    mat_ban = root.find("world/model[@name='ban_ve']/link[@name='mat_ban']")
    assert mat_ban is not None
    kich = [float(v) for v in mat_ban.find('visual/geometry/box/size').text.split()]
    z_link = float(mat_ban.find('pose').text.split()[2])
    assert abs(z_link + kich[2] / 2) < 1e-9          # mat tren cua ban dung tai z = 0


def test_gazebo_launch_dung_world_ban_ve():
    launch_file = os.path.join(get_package_share_directory('canhtay_arm'), 'launch', 'gazebo.launch.py')
    assert 'ban_ve.sdf' in open(launch_file).read()
    assert 'empty.sdf' not in open(launch_file).read()


def test_h_bracket_hai_u_bat_day_vao_nhau():
    """link_4, link_5 = U rong (2 canh + day) + U cup (nap + lung + day); 2 day ap nhau tai giua link; 4 oc noi."""
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    for so, y0 in ((4, 0.0), (5, -0.2)):
        a = tam[(f'ct_khung_{so}', 'u_a_day')]
        b = tam[(f'ct_khung_{so}', 'u_b_day')]
        assert abs(a[0][1] - (y0 - 0.099)) < 1e-6 and abs(b[0][1] - (y0 - 0.101)) < 1e-6
        assert abs(a[1][1] - b[2][1]) < 1e-9                       # mat -Y cua day U rong = mat +Y cua day U cup
        assert {v for (l, v) in tam if l == f'ct_khung_{so}'} >= {'u_a_day', 'u_b_day', 'oc_day_1', 'oc_day_2', 'oc_day_3', 'oc_day_4'}
        # canh U rong (+-24.75) om NGOAI nap (16.5) va lung (-21.25) cua cup link cha o khop con
        assert tam[(f'ct_u_{so}a_canh_1', 'tam')][1][0] > 0.0237 and tam[(f'ct_u_{so}a_canh_2', 'tam')][2][0] < -0.0237
    # link_1 khong con canh dung; link_6 khong con canh dai / tam kep
    ten_link = {l.get('name') for l in root.findall('link')}
    assert not ({'ct_u_1_canh_3', 'ct_u_1_canh_4', 'ct_u_6_canh_1', 'ct_u_6_canh_2', 'ct_u_9_canh_1'} & ten_link)
    ten_visual = [v.get('name') for l in root.findall('link') for v in l.findall('visual')]
    assert not any(t.startswith('kep_servo_5') for t in ten_visual)


def test_bac_dan_trang_lo_ngoai_canh():
    """Bac dan khop 2/3/4: mau trang, nam ngoai canh U rong phia doi dien horn (X < -25.75), co dau oc."""
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    for link, so in (('link_4', 2), ('link_5', 3), ('link_6', 4)):
        v = root.find(f"link[@name='{link}']/visual[@name='bac_dan_{so}']")
        assert v.find('material').get('name') == 'trang'
        assert tam[(link, f'bac_dan_{so}')][2][0] <= -0.02575 + 1e-9      # mat trong bac dan = mat ngoai canh
        assert (link, f'oc_bd_{so}') in tam


def test_servo_2_va_5_nam_ngang_trong_cup():
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    # servo 2: than dai doc Y (hop bao Y dai 40), rong 20 theo Z, truc ra doc X; nam giua lung va nap
    lo, hi = tam[('ct_servo_2', 'than')][1], tam[('ct_servo_2', 'than')][2]
    assert abs((hi - lo)[1] - 0.040) < 1e-6 and abs((hi - lo)[2] - 0.020) < 1e-6 and abs((hi - lo)[0] - 0.0405) < 1e-6
    assert tam[('link_1', 'cup_2_lung')][2][0] <= lo[0] + 1e-9 and tam[('link_1', 'cup_2_nap')][1][0] < hi[0]
    # servo 5: than dai doc X, rong 20 theo Z, truc ra doc -Y; day than cao hon day than servo 4 dung 1 tam (2 mm)
    lo5, hi5 = tam[('ct_servo_5', 'than')][1], tam[('ct_servo_5', 'than')][2]
    lo4 = tam[('ct_servo_4', 'than')][1]
    assert abs((hi5 - lo5)[0] - 0.040) < 1e-6 and abs((hi5 - lo5)[2] - 0.020) < 1e-6
    assert abs(lo5[2] - lo4[2] - 0.002) < 1e-9
    assert abs(tam[('link_6', 'tam_ngang_5')][2][2] - lo5[2]) < 1e-9        # tam ngang do ngay duoi than servo 5
    assert abs(hi5[1] - tam[('link_6', 'u_6a_day')][1][1]) < 1e-9            # mat sau than servo 5 (Y = -0.422) ap day U rong


def test_servo_co_tai_boss_oc():
    root = _urdf_root()
    for i in range(1, 7):
        l = root.find(f"link[@name='ct_servo_{i}']")
        assert l is not None, f'thieu ct_servo_{i}'
        ten = {v.get('name') for v in l.findall('visual')}
        assert {'than', 'tai_1', 'tai_2', 'boss', 'oc_1', 'oc_2'} <= ten
        assert len(l.findall('collision')) == 1          # chi than co collision


def test_canh_co_dau_bo_tron_va_oc():
    root = _urdf_root()
    l = root.find("link[@name='ct_u_4a_canh_1']")
    assert {v.get('name') for v in l.findall('visual')} == {'tam', 'dau_1', 'oc_1'}      # khong bo dau cuoi (vao day U)
    assert len(l.findall('collision')) == 1              # chi tam co collision
    # canh U rong cua link_5 va link_4 cung +-24.75 (deu om ngoai cup cua link cha)
    tam = _tam_visual(root, np.zeros(5))
    assert tam[('ct_u_5a_canh_1', 'tam')][0][0] == pytest.approx(tam[('ct_u_4a_canh_1', 'tam')][0][0])
