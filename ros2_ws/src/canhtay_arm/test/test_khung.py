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
LINK_CO_HINH = ['base_link', 'link_1', 'link_4', 'link_5', 'link_6', 'link_9', 'tool0', 'finger_link',
                'ct_servo_1', 'ct_servo_2', 'ct_servo_3', 'ct_servo_4', 'ct_servo_5',
                'ct_u_1_canh_1', 'ct_u_1_canh_3', 'ct_u_4_canh_1', 'ct_u_5_canh_2', 'ct_u_6_canh_1']

# tam cac khoi tai q = 0, toa do the gioi (bang trong plan khung chi tiet)
TAM_MONG_DOI = {
    ('ct_servo_1', 'than'):     (-0.010, 0.0, 0.17975),
    ('base_link', 'de_vuong'):  (0.0, 0.0, 0.156),
    ('base_link', 'mica'):      (0.0, 0.03, 0.152),
    ('ct_servo_2', 'than'):     (0.0, 0.0, 0.290),
    ('ct_u_1_canh_3', 'tam'):   (0.0, 0.011, 0.25025),
    ('link_4', 'horn_2'):       (0.022, 0.0, 0.300),
    ('ct_servo_3', 'than'):     (0.0, -0.190, 0.300),
    ('ct_u_4_canh_1', 'tam'):   (0.0225, -0.100, 0.300),
    ('ct_u_5_canh_1', 'tam'):   (0.0245, -0.300, 0.300),
    ('ct_servo_4', 'than'):     (0.0, -0.390, 0.300),
    ('ct_u_6_canh_2', 'tam'):   (-0.0205, -0.400, 0.244),
    ('ct_servo_5', 'than'):     (0.0, -0.37975, 0.210),
    # phan co tay/gripper cu (Task 2 thay)
    ('link_9', 'than_servo_6'): (0.0, -0.590, 0.16775),
    ('tool0', 'ngoi_but'):      (0.0, -0.597, 0.200),
    ('finger_link', 'ngon_dong'): (-0.007, -0.5675, 0.200),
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
            'fix_7', 'fix_8', 'joint_5', 'fix_10', 'joint_6']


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


def test_ngoi_but_la_diem_thap_nhat_cua_dung_cu_khi_chuc_xuong():
    """Dau ngoi but trung goc tool0 (dau dung cu cua bang DH), ngoi nho qua dau ngon 5 mm."""
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    ngoi_tam, ngoi_lo, ngoi_hi = tam[('tool0', 'ngoi_but')]
    assert np.allclose(ngoi_lo[1], -0.600, atol=1e-6)          # dau ngoi = y -0.6 = goc tool0
    ngon_tam, ngon_lo, ngon_hi = tam[('tool0', 'ngon_co_dinh')]
    assert ngon_lo[1] > ngoi_lo[1] + 0.004                       # ngon ket thuc truoc dau ngoi


def test_gripper_mo_ra_khi_joint_6_tang():
    """Quay joint_6 = 57 do: ngon dong xoay quanh truc Z the gioi, ra xa ngon co dinh (huong -X)."""
    root = _urdf_root()
    x_dong = _tam_visual(root, np.zeros(5), q6=0.0)[('finger_link', 'ngon_dong')][0]
    x_mo = _tam_visual(root, np.zeros(5), q6=np.radians(57))[('finger_link', 'ngon_dong')][0]
    assert abs(x_dong[0] - (-0.007)) < 1e-6
    assert x_mo[0] < -0.025                                      # tam ngon dich ra xa hon 1.8 cm
    assert abs(x_mo[2] - x_dong[2]) < 1e-6                       # khong doi do cao (quay quanh Z)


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


def test_u_bracket_chi_co_2_canh_khong_co_day():
    root = _urdf_root()
    for u, so in (('u_1', 4), ('u_4', 2), ('u_5', 2), ('u_6', 2)):
        canh = [l.get('name') for l in root.findall('link') if l.get('name').startswith(f'ct_{u}_canh_')]
        assert len(canh) == so, (u, canh)
    ten_visual = [v.get('name') for l in root.findall('link') for v in l.findall('visual')]
    assert not any(t.startswith(('u_4_day', 'u_5_day', 'u_6_day')) for t in ten_visual)


def test_servo_co_tai_boss_oc():
    root = _urdf_root()
    for i in range(1, 6):
        l = root.find(f"link[@name='ct_servo_{i}']")
        assert l is not None, f'thieu ct_servo_{i}'
        ten = {v.get('name') for v in l.findall('visual')}
        assert {'than', 'tai_1', 'tai_2', 'boss', 'oc_1', 'oc_2'} <= ten
        assert len(l.findall('collision')) == 1          # chi than co collision


def test_canh_co_dau_bo_tron_va_oc():
    root = _urdf_root()
    l = root.find("link[@name='ct_u_4_canh_1']")
    assert {v.get('name') for v in l.findall('visual')} == {'tam', 'dau_1', 'oc_1', 'dau_2', 'oc_2'}
    assert len(l.findall('collision')) == 1              # chi tam co collision
    # canh link_5 om ngoai canh link_4 (khong trung mat, khong nhap nhay)
    tam = _tam_visual(root, np.zeros(5))
    assert tam[('ct_u_5_canh_1', 'tam')][0][0] > tam[('ct_u_4_canh_1', 'tam')][0][0] + 0.0019
