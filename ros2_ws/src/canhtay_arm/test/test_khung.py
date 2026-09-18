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
LINK_CO_HINH = ['base_link', 'link_1', 'link_6', 'tool0', 'finger_link', 'finger_link_2',
                'ct_tho_go', 'ct_horn_1', 'ct_horn_2', 'ct_horn_5',
                'ct_servo_1', 'ct_servo_2', 'ct_servo_3', 'ct_servo_4', 'ct_servo_5', 'ct_servo_6',
                'ct_u_1_canh_1', 'ct_u_4a_canh_1', 'ct_u_4b_nap', 'ct_u_4b_lung', 'ct_khung_4',
                'ct_u_5a_canh_2', 'ct_khung_5', 'ct_u_6a_canh_1',
                'ngon_link_1', 'ngon_link_2', 'thanh_link_1', 'thanh_link_2']

# Hang so DH dung trong cac test hinh hoc duoi day - PHAI TRUNG canhtay.urdf.xacro.
# Da cap nhat 18/09/2026 theo so do TRUC TIEP tu CAD (canhtay_moi/script/do_bang_dh.py):
#   a3 21.0 -> 10.81 | a_dot_23 104.0 -> 101.99 | a_dot_34 98.0 -> 130.51
#   (a7 CAD do 0 nhung GIU 24 - xem ghi chu trong canhtay.urdf.xacro)
A3, A23, A34, A7 = 0.01081, 0.10199, 0.13051, 0.024

# tam cac khoi tai q = 0, toa do the gioi (muc "Bo tri da tinh" trong plan khung v3)
TAM_MONG_DOI = {
    ('ct_servo_1', 'than'):                            (-0, -0.01, 0.05695),
    ('base_link', 'de_vuong'):                         (0, 0, 0.0332),
    ('ct_tho_go', 'tho_go'):                           (0, 0, -0.02),
    ('link_1', 'tam_ngang_1'):                         (0.00303, 0.01, 0.0817),
    ('link_1', 'cup_2_lung'):                          (-0.01044, 0.01, 0.0947),
    ('link_1', 'cup_2_nap'):                           (0.02731, 0.01, 0.0947),
    ('ct_servo_2', 'than'):                            (0.01081, 0.01, 0.0927),
    ('ct_horn_2', 'horn_2'):                           (0.03281, -0, 0.0927),
    ('ct_bac_dan_2', 'bac_dan_2'):                     (-0.01849, 0, 0.0927),
    ('ct_u_4a_canh_1', 'tam'):                         (0.03761, -0.024498, 0.0927),
    ('ct_khung_4', 'u_a_day'):                         (0.01081, -0.049995, 0.0927),
    ('ct_khung_4', 'u_b_day'):                         (0.01081, -0.051995, 0.0927),
    ('ct_u_4b_nap', 'tam'):                            (0.03761, -0.077492, 0.0927),
    ('ct_u_4b_lung', 'tam'):                           (-0.01599, -0.077492, 0.0927),
    ('ct_servo_3', 'than'):                            (0.01081, -0.09199, 0.0927),
    ('ct_bac_dan_3', 'bac_dan_3'):                     (-0.01849, -0.10199, 0.0927),
    ('ct_u_5a_canh_1', 'tam'):                         (0.03761, -0.133618, 0.0927),
    ('ct_servo_4', 'than'):                            (0.01081, -0.2225, 0.0927),
    ('ct_bac_dan_4', 'bac_dan_4'):                     (-0.01849, -0.2325, 0.0927),
    ('ct_u_6a_canh_1', 'tam'):                         (0.03761, -0.2425, 0.0927),
    ('link_6', 'u_6a_day'):                            (0.01081, -0.2535, 0.0927),
    ('link_6', 'treo_5'):                              (0.00081, -0.2555, 0.08095),
    ('ct_servo_5', 'than'):                            (0.00081, -0.2435, 0.0687),
    ('ct_horn_5', 'horn_5'):                           (0.01081, -0.2655, 0.0687),
    ('tool0', 'de_kim'):                               (0.01081, -0.317375, 0.0587),
    ('tool0', 'tai_kim'):                              (0.01081, -0.26825, 0.0627),
    ('tool0', 'chan_kim'):                             (0.02381, -0.288875, 0.0457),
    ('ct_servo_6', 'than'):                            (0.02381, -0.3305, 0.03395),
    ('ct_servo_6', 'boss'):                            (0.02381, -0.3205, 0.0557),
    ('finger_link', 'banh_rang'):                      (0.02381, -0.3205, 0.0617),
    ('finger_link', 'tay_quay'):                       (0.030149, -0.334095, 0.0617),
    ('thanh_link_1', 'thanh'):                         (0.045149, -0.328095, 0.0647),
    ('ngon_link_1', 'ma_kep'):                         (0.018566, -0.4005, 0.0687),
    ('ngon_link_2', 'ma_kep'):                         (0.003054, -0.4005, 0.0687),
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


def test_khong_co_khoi_nao_duoi_day_thot():
    """Khong khoi nao chui xuong duoi DAY thot go (z = -tho_day = -0.040)."""
    root = _urdf_root()
    for (link, ten), (tam, lo, hi) in _tam_visual(root, np.zeros(5)).items():
        assert lo[2] >= -0.040 - 1e-6, f'{link}/{ten} chui duoi day thot: z_min = {lo[2]}'


def test_tay_khong_cham_mat_thot_tai_home():
    """Truoc 18/09/2026 test nay ghim he qua NGUOC LAI (kim dung mat thot, phai ke them 130 mm).
    Sau khi lay d1 tu CAD (45.5 -> 77.2 mm, vi kit co 2 tam nhom chu U cao 29 mm lam chan de)
    thi tay DU CAO: diem thap nhat cua phan tay o z = +0.0137, khong con dung thot nua."""
    root = _urdf_root()
    khong_de = ('chan_de', 'de_vuong', 'oc_de')
    thap = {f'{link}/{ten}': lo[2] for (link, ten), (tam, lo, hi) in _tam_visual(root, np.zeros(5)).items()
            if link != 'ct_tho_go' and not ten.startswith(khong_de)}
    z_min = min(thap.values())
    assert z_min > 0, f'phan tay chui xuong duoi mat thot, z_min = {z_min}'
    assert abs(z_min - 0.0137) < 0.002, (z_min, min(thap, key=thap.get))


def test_vi_tri_khoi_tai_home():
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    for khoa, p in TAM_MONG_DOI.items():
        assert khoa in tam, f'thieu visual {khoa}'
        assert np.allclose(tam[khoa][0], p, atol=1e-3), (khoa, tam[khoa][0], p)


CHUOI_DH = ['world_fixed', 'joint_1', 'fix_2', 'fix_3', 'joint_2', 'joint_3', 'joint_4',
            'fix_7', 'fix_8', 'joint_5', 'fix_10', 'joint_6', 'joint_6_guong',
            'joint_ngon_1', 'joint_thanh_1', 'joint_ngon_2', 'joint_thanh_2']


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


def test_joint_6_tren_truc_servo_6_va_tool0_tai_tam_ma_kep():
    root = _urdf_root()
    j6 = root.find("joint[@name='joint_6']")
    assert np.allclose([float(v) for v in j6.find('origin').get('xyz').split()], [0.009, 0.013, -0.080])
    assert j6.find('axis').get('xyz').split() == ['-1', '0', '0']
    pose = _pose_link(root, np.zeros(5))
    tam = _tam_visual(root, np.zeros(5))
    # ban le kim (goc finger_link = B1) nam tren truc servo 6 (tam boss) - cung x, y the gioi
    assert np.allclose(pose['finger_link'][:2, 3], tam[('ct_servo_6', 'boss')][0][:2], atol=1e-6)
    # tool0 = TRUNG DIEM 2 ma kep khi q6 = 0
    a, b = tam[('ngon_link_1', 'ma_kep')][0], tam[('ngon_link_2', 'ma_kep')][0]
    assert np.allclose((a + b) / 2, pose['tool0'][:3, 3], atol=1e-9)
    # khong con but trong mo hinh
    ten_visual = [v.get('name') for l in root.findall('link') for v in l.findall('visual')]
    assert 'but' not in ten_visual and 'ngoi_but' not in ten_visual
    # tai gap: mat +Y ap mat horn 5 tai Y = -0.23675, phu tron horn (Z 0.027..0.047)
    lo, hi = tam[('tool0', 'tai_kim')][1], tam[('tool0', 'tai_kim')][2]
    assert abs(hi[1] + 0.26725) < 1e-6 and lo[2] < 0.0587 and hi[2] > 0.0787
    assert abs(tam[('ct_horn_5', 'horn_5')][1][1] - (-0.26725)) < 1e-6


def test_gripper_hinh_binh_hanh_ma_kep_song_song():
    root = _urdf_root()
    R_tool = _pose_link(root, np.zeros(5))['tool0'][:3, :3]
    for q6 in (0.0, np.radians(30), np.radians(57)):
        pose = _pose_link(root, np.zeros(5), q6=q6)
        tam = _tam_visual(root, np.zeros(5), q6=q6)
        for l in ('ngon_link_1', 'ngon_link_2'):
            assert np.allclose(pose[l][:3, :3], R_tool, atol=1e-9), (l, q6)     # thanh ngon giu nguyen huong
        a, b = tam[('ngon_link_1', 'ma_kep')][0], tam[('ngon_link_2', 'ma_kep')][0]
        assert abs(a[0] + b[0] - 2 * A3) < 1e-9 and abs(a[1] - b[1]) < 1e-9 and abs(a[2] - 0.0687) < 1e-9
        # P2 tinh tu 2 phia phai trung (X, Y): dau xa thanh theo == chot P2 tren thanh ngon
        for so in (1, 2):
            c1, c2 = tam[(f'thanh_link_{so}', 'chot_p2_theo')][0], tam[(f'ngon_link_{so}', 'chot_p2')][0]
            assert np.allclose(c1[:2], c2[:2], atol=1e-6), (so, q6)
    dong = _tam_visual(root, np.zeros(5), q6=0.0)[('ngon_link_1', 'ma_kep')]
    mo = _tam_visual(root, np.zeros(5), q6=np.radians(57))[('ngon_link_1', 'ma_kep')]
    assert abs(dong[1][0] - 0.014816) < 1e-4                                   # dong: 2 ma kep cach nhau 8 mm
    # mo 57 do: P1' = B1 + 30(cos82, sin82) = (4.175, 42.708) G; ma kep tam = P1' + (52.811, -17.923) = (56.986, 24.785) G
    # -> the gioi X = 0.024785 + A3; Y suy tu A23 + A34 (da cap nhat theo CAD 18/09/2026)
    assert abs(mo[0][0] - (0.024785 + A3)) < 1e-5 and abs(mo[0][1] + 0.377486) < 1e-5


def test_mimic_joint_khai_bao_dung():
    root = _urdf_root('true')
    mong = {'joint_6_guong': -1.0, 'joint_ngon_1': -1.0, 'joint_thanh_1': 1.0, 'joint_ngon_2': 1.0, 'joint_thanh_2': -1.0}
    for ten, mul in mong.items():
        m = root.find(f"joint[@name='{ten}']/mimic")
        assert m is not None and m.get('joint') == 'joint_6' and float(m.get('multiplier')) == mul, ten
        # trong ros2_control: mimic joint chi co state interface (ros2_control cam command interface)
        rc = root.find(f"ros2_control/joint[@name='{ten}']")
        assert rc is not None and rc.find('command_interface') is None
        assert {s.get('name') for s in rc.findall('state_interface')} == {'position', 'velocity'}
    assert root.find("joint[@name='joint_ngon_1']/parent").get('link') == 'finger_link'
    assert root.find("joint[@name='joint_thanh_1']/parent").get('link') == 'tool0'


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
    assert abs(z_link + kich[2] / 2 + 0.040) < 1e-9   # mat ban = day thot go


def test_gazebo_launch_dung_world_ban_ve():
    launch_file = os.path.join(get_package_share_directory('canhtay_arm'), 'launch', 'gazebo.launch.py')
    assert 'ban_ve.sdf' in open(launch_file).read()
    assert 'empty.sdf' not in open(launch_file).read()


def test_h_bracket_hai_u_bat_day_vao_nhau():
    """link_4, link_5 = U rong (2 canh + day) + U cup (nap + lung + day); 2 day ap nhau tai giua link; 4 oc noi."""
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    for so, y0 in ((4, 0.0), (5, -A23)):
        a = tam[(f'ct_khung_{so}', 'u_a_day')]
        b = tam[(f'ct_khung_{so}', 'u_b_day')]
        dai = A23 if so == 4 else A34
        assert abs(a[0][1] - (y0 - dai/2 + 0.001)) < 1e-6 and abs(b[0][1] - (y0 - dai/2 - 0.001)) < 1e-6
        assert abs(a[1][1] - b[2][1]) < 1e-9                       # mat -Y cua day U rong = mat +Y cua day U cup
        assert {v for (l, v) in tam if l == f'ct_khung_{so}'} >= {'u_a_day', 'u_b_day', 'oc_day_1', 'oc_day_2', 'oc_day_3', 'oc_day_4'}
        # canh U rong (+-24.75) om NGOAI nap (16.5) va lung (-21.25) cua cup link cha o khop con
        assert tam[(f'ct_u_{so}a_canh_1', 'tam')][1][0] > A3 + 0.0257 and tam[(f'ct_u_{so}a_canh_2', 'tam')][2][0] < A3 - 0.0257
    # link_1 khong con canh dung; link_6 khong con canh dai / tam kep
    ten_link = {l.get('name') for l in root.findall('link')}
    assert not ({'ct_u_1_canh_3', 'ct_u_1_canh_4', 'ct_u_6_canh_1', 'ct_u_6_canh_2', 'ct_u_9_canh_1'} & ten_link)
    ten_visual = [v.get('name') for l in root.findall('link') for v in l.findall('visual')]
    assert not any(t.startswith('kep_servo_5') for t in ten_visual)


def test_hai_chu_u_bang_nhau():
    """U rong va U cup cua H-bracket: cung ban 30, cung chieu dai, cung dau bo tron, cup doi xung."""
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    for so in (4, 5):
        rong, nap, lung = (tam[(f'ct_u_{so}a_canh_1', 'tam')], tam[(f'ct_u_{so}b_nap', 'tam')],
                           tam[(f'ct_u_{so}b_lung', 'tam')])
        for u in (nap, lung):
            assert np.allclose(u[2] - u[1], rong[2] - rong[1], atol=1e-9)     # cung ban 30 + cung dai
        # 2 chu U BANG CA DO SAU: nap/lung U cup cach mat phang tay (x = a3) dung 0.02475,
        # bang voi nua khe canh U rong -> 2 chu U y het nhau
        assert abs(nap[0][0] - (A3 + 0.0268)) < 1e-9 and abs(lung[0][0] - (A3 - 0.0268)) < 1e-9
        # 2 tam cup deu co dau bo tron + oc o dau xa
        for ten in (f'ct_u_{so}b_nap', f'ct_u_{so}b_lung'):
            v = {x.get('name') for x in root.find(f"link[@name='{ten}']").findall('visual')}
            assert {'tam', 'dau_2', 'oc_2'} <= v, (ten, v)
        # HE QUA cua viec lam 2 chu U BANG DO SAU: canh U rong cua link CON khong con om
        # duoc ngoai nap cup cua link CHA - hai chi tiet chong nhau 2 mm moi ben
        # (mat trong canh U rong 23.75 < mat ngoai nap cup 25.75). Day la danh doi da chap nhan
        # khi chon "2 chu U bang nhau"; can kiem lai tren robot that xem thuc te chung long vao
        # nhau kieu gi. Khoa lai con so de khong ai vo tinh lam no te hon.
        assert abs(rong[1][0] - (A3 + 0.0258)) < 1e-9
        assert abs(nap[2][0] - (A3 + 0.0278)) < 1e-9
        # 2 coi dem duoi nap
        assert {(f'ct_khung_{so}', 'coi_1'), (f'ct_khung_{so}', 'coi_2')} <= set(tam)


def test_bac_dan_trang_lo_ngoai_canh():
    """Bac dan khop 2/3/4: mau trang, nam ngoai canh U rong phia doi dien horn (X < -25.75), co dau oc."""
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    for so in (2, 3, 4):
        link = f'ct_bac_dan_{so}'
        v = root.find(f"link[@name='{link}']/visual[@name='bac_dan_{so}']")
        assert v.find('material').get('name') == 'trang'
        assert tam[(link, f'bac_dan_{so}')][2][0] <= A3 - 0.0278 + 1e-9      # mat trong bac dan = mat ngoai canh
        assert (link, f'oc_bac_dan_{so}') in tam


def test_servo_2_trong_cup_va_servo_5_treo_duoi_servo_4():
    root = _urdf_root()
    tam = _tam_visual(root, np.zeros(5))
    # servo 2: than dai doc Y (hop bao Y dai 40), rong 20 theo Z, truc ra doc X; nam giua lung va nap
    lo, hi = tam[('ct_servo_2', 'than')][1], tam[('ct_servo_2', 'than')][2]
    assert abs((hi - lo)[1] - 0.040) < 1e-6 and abs((hi - lo)[2] - 0.020) < 1e-6 and abs((hi - lo)[0] - 0.0405) < 1e-6
    assert tam[('link_1', 'cup_2_lung')][2][0] <= lo[0] + 1e-9 and tam[('link_1', 'cup_2_nap')][1][0] < hi[0]
    # servo 5: than dai doc X, rong 20 theo Z, truc ra doc -Y
    lo5, hi5 = tam[('ct_servo_5', 'than')][1], tam[('ct_servo_5', 'than')][2]
    lo4, hi4 = tam[('ct_servo_4', 'than')][1], tam[('ct_servo_4', 'than')][2]
    assert abs((hi5 - lo5)[0] - 0.040) < 1e-6 and abs((hi5 - lo5)[2] - 0.020) < 1e-6
    assert hi5[2] <= lo4[2] + 1e-9                                  # dinh servo 5 khong cao hon day servo 4
    assert min(hi5[1], hi4[1]) - max(lo5[1], lo4[1]) > 0.015        # chong nhau theo Y
    # tai servo 5 ap mat truoc tam treo; mat truoc tam treo tai Y = -0.424
    assert abs(tam[('link_6', 'treo_5')][1][1] - (-0.2565)) < 1e-9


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


def test_display_launch_co_rviz_config():
    """display.launch.py phai nap rviz config cua goi (Fixed Frame = world + display RobotModel),
    khong thi rviz2 mo bang config mac dinh (Fixed Frame = map, chi co Grid) -> man hinh xam trong."""
    import yaml
    launch_file = os.path.join(get_package_share_directory('canhtay_arm'), 'launch', 'display.launch.py')
    assert 'canhtay.rviz' in open(launch_file).read()
    cfg_file = os.path.join(get_package_share_directory('canhtay_arm'), 'rviz', 'canhtay.rviz')
    assert os.path.exists(cfg_file), 'setup.py chua cai rviz/*.rviz'
    cfg = yaml.safe_load(open(cfg_file))
    vm = cfg['Visualization Manager']
    assert vm['Global Options']['Fixed Frame'] == 'world'
    lop = [d['Class'] for d in vm['Displays']]
    assert 'rviz_default_plugins/RobotModel' in lop, lop
    rm = next(d for d in vm['Displays'] if d['Class'] == 'rviz_default_plugins/RobotModel')
    assert rm['Enabled'] is True and rm['Description Topic']['Value'] == '/robot_description'


def test_moi_visual_co_rgba_ghi_thang():
    """urdfdom (RViz dung) chi tra ten -> mau cho visual DAU TIEN cua moi link; cac visual sau giu material
    rong nen RViz to xam trang mac dinh. Vi vay MOI <visual> phai co <color rgba> ghi thang trong <material>."""
    RGBA = {'den': '0.12 0.12 0.12 1', 'den_nham': '0.20 0.20 0.20 1', 'bac': '0.80 0.80 0.82 1',
            'trang': '0.92 0.92 0.92 1', 'go': '0.72 0.52 0.30 1'}
    root = _urdf_root()
    n = 0
    for l in root.findall('link'):
        for v in l.findall('visual'):
            m = v.find('material')
            assert m is not None, f'{l.get("name")}/{v.get("name")}: khong co material'
            c = m.find('color')
            assert c is not None, f'{l.get("name")}/{v.get("name")} ({m.get("name")}): thieu <color> inline'
            assert c.get('rgba') == RGBA[m.get('name')], (l.get('name'), v.get('name'), m.get('name'))
            n += 1
    assert n > 150, n


# Link chi chua chi tiet SANG MAU (moi link 1 mau duy nhat) - cac link con lai phai bat dau bang mau khung
LINK_SANG_MAU = {'ct_tho_go'} | {f'ct_horn_{i}' for i in range(1, 7)} | {f'ct_bac_dan_{i}' for i in (2, 3, 4)}


def test_visual_dau_tien_moi_link_la_mau_khung():
    """RViz2 to MOI visual cua mot link bang material cua visual DAU TIEN cua link do (da kiem bang anh chup
    RViz: 3 khoi den/trang/do trong 1 link deu ra mau cua khoi dau tien). Vi vay:
      - link chi tiet sang mau (horn, bac dan, thot go) phai co DUNG 1 mau;
      - moi link con lai phai co visual dau tien mang mau khung (den / den_nham), neu khong ca cum
        bracket nhom se bi to sang mau - dung loi 'khung nhom bi trang' o ban truoc."""
    root = _urdf_root()
    for l in root.findall('link'):
        vs = l.findall('visual')
        if not vs:
            continue
        mau = [v.find('material').get('name') for v in vs]
        if l.get('name') in LINK_SANG_MAU:
            assert len(set(mau)) == 1, (l.get('name'), sorted(set(mau)))
        else:
            assert mau[0] in ('den', 'den_nham'), (l.get('name'), vs[0].get('name'), mau[0])
