"""Test cap repo cho CT3. CHAY TU GOC REPO (can ROS 2 da source vi co test nap cong_lenh):
    source /opt/ros/jazzy/setup.bash && python3 -m pytest ct3_robot/test -q
"""
import hashlib
import importlib
import json
import math
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
import zipfile

import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'script'))
import tao_goi as tg

MD5_STEP = {'CT3_Robot/CT3_Robot_1.STEP': '1dbf28d2bb3688770b87aa7776e20c08',
            'CT3_Robot/CT3_Robot_2.STEP': '85614a0e60351d1511364edb51cdb655'}


def _md5(p):
    with open(p, 'rb') as f:
        return hashlib.md5(f.read()).hexdigest()


def _doc(p):
    with open(p, encoding='utf-8') as f:
        return f.read()


# ---------------- Task 2: goi ROS 2 ----------------

def test_step_goc_khong_bi_sua():
    for rel, m in MD5_STEP.items():
        assert _md5(os.path.join(tg.GOC, rel)) == m, rel
    assert sorted(os.listdir(os.path.join(tg.GOC, 'CT3_Robot'))) == ['CT3_Robot_1.STEP', 'CT3_Robot_2.STEP']


def test_do_dac_dung_so_khop_va_link():
    for goi, n in (('ct3_robot_1', 6), ('ct3_robot_2', 4)):
        do = tg.doc_do(goi)
        assert do['link'] == ['base_link'] + ['link_%d' % i for i in range(1, n + 1)]
        assert [k['ten'] for k in do['khop']] == ['joint_%d' % i for i in range(1, n + 1)]
        assert do['step_md5'] == MD5_STEP[do['step']]


def _do_gia():
    qt = {'khoi_luong_kg': 0.1, 'tam_khoi_mm': [0, 0, 10], 'I_kg_m2': [[1e-5, 0, 0], [0, 1e-5, 0], [0, 0, 1e-5]]}
    return {'goi': 'gia', 'step': 'CT3_Robot/x.STEP', 'step_md5': 'x', 'link': ['base_link', 'link_1', 'link_2'],
            'khop': [dict(ten='joint_1', cha='base_link', con='link_1', diem_mm=[0, 0, 50], huong=[0, 0, 1]),
                     dict(ten='joint_2', cha='link_1', con='link_2', diem_mm=[10, 0, 80], huong=[0, -1, 0])],
            'tcp_mm': [110, 0, 80], 'tcp_link': 'link_2',
            'quan_tinh': {l: qt for l in ('base_link', 'link_1', 'link_2')}, 'bbox_mm': {}, 'do_lech_mm': 0.3}


def test_sinh_urdf_tinh_tien_pm90_tcp_khong_lump():
    r = ET.fromstring(tg.sinh_urdf(_do_gia()))
    j = {e.get('name'): e for e in r.findall('joint')}
    assert j['joint_1'].find('origin').get('xyz') == '0.000000 0.000000 0.050000'
    assert j['joint_2'].find('origin').get('xyz') == '0.010000 0.000000 0.030000'
    assert all(j[t].find('origin').get('rpy') == '0 0 0' for t in ('joint_1', 'joint_2'))
    assert j['joint_2'].find('axis').get('xyz') == '0.000000 -1.000000 0.000000'
    for t in ('joint_1', 'joint_2'):
        lim = j[t].find('limit')
        assert (lim.get('lower'), lim.get('upper')) == ('-1.570796', '1.570796')
    tj = j['tcp_joint']
    assert tj.get('type') == 'revolute' and tj.find('parent').get('link') == 'link_2'
    assert tj.find('origin').get('xyz') == '0.100000 0.000000 0.000000'
    assert (tj.find('limit').get('lower'), tj.find('limit').get('upper')) == ('0', '0')


def test_sinh_ros2_control_va_controllers_du_khop():
    d = _do_gia()
    rc = tg.sinh_ros2_control(d)
    assert rc.count('<command_interface name="position"/>') == 2
    assert '$(find gia)/config/controllers.yaml' in rc
    p = yaml.safe_load(tg.sinh_controllers(d))['arm_controller']['ros__parameters']
    assert p['joints'] == ['joint_1', 'joint_2'] and p['allow_partial_joints_goal'] is False


def test_goi_ros2_trung_noi_dung_sinh_lai():
    for goi in tg.GOI:
        for rel, noi_dung in list(tg.file_sinh(tg.doc_do(goi)).items()) + list(tg.file_khuon(goi).items()):
            assert _doc(os.path.join(tg.SRC, goi, rel)) == noi_dung, (goi, rel)


TEN_GOI_NHOM7 = re.compile(r"(from|import) canhtay_nhom7|'canhtay_nhom7'|/model/canhtay_nhom7|canhtay_nhom7/tcp"
                           r"|canhtay_nhom7::|package://canhtay_nhom7|find canhtay_nhom7|(run|launch) canhtay_nhom7")


def test_khuon_khong_con_ten_goi_nhom7():
    """Khuon chi duoc NHAC nguon goc nhom7 trong chu thich, khong duoc dung ten goi/topic cua nhom7."""
    for thu_muc, _, tep in os.walk(tg.KHUON_ROS2):
        for t in tep:
            if not t.endswith('.pyc'):
                assert not TEN_GOI_NHOM7.search(_doc(os.path.join(thu_muc, t))), t


def test_cong_lenh_ct3_giong_nhau_2_goi_va_khong_chan_san():
    """Cong lenh CT3 (phat trien tu nhom7, 02/10/2026 bo han chan san theo user): 2 goi cung 1 ban
    tu khuon; khong con hang/ham chan san; ghi ro nguon goc nhom7 + ly do o dau file."""
    for t in ('cong_lenh.py', 'kiem_cong_lenh.py', 'kiem_gioi_han.py'):
        khuon = _doc(os.path.join(tg.KHUON_ROS2, '@GOI@', t))
        for g in tg.GOI:
            assert _doc(os.path.join(tg.SRC, g, g, t)) == khuon.replace('@GOI@', g), (g, t)
    nguon = _doc(os.path.join(tg.KHUON_ROS2, '@GOI@', 'cong_lenh.py'))
    for cam in ('BIEN_SAN', 'DUNG_SAI_SAN', 'khoang_ho', 'doc_vat_can', 'phan_an_toan', 'ban_ve.sdf', 'BAN SAO Y HET'):
        assert cam not in nguon, cam
    assert 'PHAT TRIEN TU cong lenh canhtay_nhom7' in nguon and '02/10/2026' in nguon
    assert not os.path.exists(os.path.join(tg.KHUON_ROS2, '@GOI@', 'kiem_gioi_han_san.py'))


def _mo_hinh(goi):
    """cong_lenh + MoHinh cua goi, nap tu src (chua can colcon build)."""
    import xacro
    sys.path.insert(0, os.path.join(tg.SRC, goi))
    cl = importlib.import_module(goi + '.cong_lenh')
    d = os.path.join(tg.SRC, goi)
    return cl, cl.MoHinh(xacro.process_file(os.path.join(d, 'urdf', 'canhtay.urdf.xacro')).toxml())


def _lenh(ten, goc):
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    m = JointTrajectory()
    m.joint_names = list(ten)
    d = JointTrajectoryPoint()
    d.positions = [float(x) for x in goc]
    d.time_from_start = Duration(sec=2)
    m.points = [d]
    return m


def test_vi_du_trong_tai_lieu_dung_hanh_vi_cong_lenh():
    """Khong co san: lenh vi du VA tu the dua dau tay duoi mat de deu di NGUYEN qua cong; lenh vuot
    gioi han bi kep dung +-90 do."""
    for goi in tg.GOI:
        cl, mh = _mo_hinh(goi)
        khop = sorted(mh.gioi_han)
        for ten in ('lenh', 'duoi_de'):
            ra, ghi = cl.loc_lenh(mh, _lenh(khop, tg.VI_DU[goi][ten]))
            assert ghi == [] and list(ra.points[0].positions) == tg.VI_DU[goi][ten], (goi, ten)
        ra, ghi = cl.loc_lenh(mh, _lenh(khop, [3.0] * len(khop)))
        assert list(ra.points[0].positions) == pytest.approx([1.570796] * len(khop), abs=1e-6), goi


def test_lenh_vi_du_cli():
    assert tg.lenh_vi_du('ct3_robot_2') == ('{joint_names: [joint_1, joint_2, joint_3, joint_4], points: '
                                            '[{positions: [0.3, 0.2, 0.3, -0.3], time_from_start: {sec: 2}}]}')
    assert tg.lenh_vi_du('ct3_robot_1', ve_0=True) == ('{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6], '
                                                     'points: [{positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2}}]}')
    assert tg.VI_DU['ct3_robot_1']['lenh'][4:] == [0.0, 0.0] == tg.VI_DU['ct3_robot_1']['duoi_de'][4:]   # khop 5/6 luon 0


# ---------------- Task 3: script cho thay ----------------

def test_mo_cho_ban_y_het_ket_noi_tu_xa():
    with open(os.path.join(tg.GOC, 'ket_noi_tu_xa', 'mo_cho_ban.sh'), 'rb') as a, \
            open(os.path.join(tg.THAY, 'mo_cho_ban.sh'), 'rb') as b:
        assert a.read() == b.read()


def test_host_cai_dat_chay_duoc_dung_cu_phap_va_id_mac_dinh():
    for t in ('host.sh', 'cai_dat.sh'):
        p = os.path.join(tg.THAY, t)
        assert os.access(p, os.X_OK), t
        assert subprocess.run(['bash', '-n', p]).returncode == 0, t
    s = _doc(os.path.join(tg.THAY, 'host.sh'))
    assert 'ID=${ID_ROBOT_1:-%d}' % tg.DOMAIN['ct3_robot_1'] in s
    assert 'ID=${ID_ROBOT_2:-%d}' % tg.DOMAIN['ct3_robot_2'] in s
    assert 'flock' in s and 'unset RMW_IMPLEMENTATION' in s


# ---- Task 3 (them 02-03/10/2026): host.sh tu cai, 2 terminal chi cai 1 lan, chay bang bash khi
# mat bit x, may khong phai Ubuntu 24.04 thi bao ro, headless:=true/false. KHONG cai that: moi lan
# goi trinh cai la script gia (CT3_CAI_DAT), ROS gia (CT3_ROS_DIR), os-release gia (CT3_OS_RELEASE).

HOST = os.path.join(tg.THAY, 'host.sh')
CAI_DAT = os.path.join(tg.THAY, 'cai_dat.sh')


def _goi_can():
    return re.search(r'GOI_CAN="([^"]+)"', _doc(HOST)).group(1).split()


def _viet(p, chu, mode=0o644):
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(chu)
    os.chmod(p, mode)
    return p


def _gia(tmp, ma='noble', ten='Ubuntu 24.04.3 LTS', ngu=2):
    """(env, file dem): ROS gia CHUA cai o <tmp>/ros/jazzy; trinh cai gia (KHONG bit x) ghi tham so
    vao file dem, ngu `ngu` s roi tao du ROS gia; sudo gia tren PATH ghi lai neu bi goi."""
    ros, dem = os.path.join(tmp, 'ros', 'jazzy'), os.path.join(tmp, 'dem.txt')
    tao = ' '.join('"%s/share/%s"' % (ros, g) for g in _goi_can())
    cai = _viet(os.path.join(tmp, 'cai_gia.sh'),
                'echo "$*" >> "%s"\nsleep %d\nmkdir -p %s\n: > "%s/setup.bash"\n' % (dem, ngu, tao, ros))
    _viet(os.path.join(tmp, 'bin', 'sudo'), '#!/bin/sh\necho SUDO "$@" >> "%s.sudo"\nexit 1\n' % dem, 0o755)
    env = dict(os.environ, CT3_ROS_DIR=ros, CT3_CAI_DAT=cai, CT3_KHOA_CAI=os.path.join(tmp, 'khoa_cai'),
               CT3_OS_RELEASE=_viet(os.path.join(tmp, 'os-release'),
                                    'PRETTY_NAME="%s"\nVERSION_CODENAME=%s\n' % (ten, ma)),
               CT3_ROS_GOC=os.path.join(tmp, 'ros'),
               PATH=os.path.join(tmp, 'bin') + os.pathsep + os.environ['PATH'])
    return env, dem


def _chay(lenh, env):
    p = subprocess.run(lenh, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=120)
    return p.returncode, p.stdout


def test_host_thieu_ros_tu_cai_dung_1_lan_khi_2_terminal_song_song(tmp_path):
    env, dem = _gia(str(tmp_path))
    ps = [subprocess.Popen(['bash', HOST, 'cai'], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
          for _ in range(2)]
    ra = [p.communicate(timeout=120)[0] for p in ps]
    assert [p.returncode for p in ps] == [0, 0], ra
    assert _doc(dem).splitlines() == ['--chi-cai'], ra                  # dung 1 lan, chi cai khong build
    assert sum('tu cai bang cai_dat.sh' in r for r in ra) == 1, ra
    assert all('ROS 2 Jazzy + goi can: DU' in r for r in ra), ra
    assert not os.path.exists(dem + '.sudo')


def test_host_chay_bang_bash_khi_mat_bit_x_duong_dan_co_dau_cach(tmp_path):
    thu = os.path.join(str(tmp_path), 'Tải về', 'goi gui thay')
    for t in ('host.sh', 'cai_dat.sh', 'mo_cho_ban.sh'):
        _viet(os.path.join(thu, t), _doc(os.path.join(tg.THAY, t)))      # 0o644: mat bit x
    env, dem = _gia(str(tmp_path), ngu=0)
    rc, ra = _chay(['bash', os.path.join(thu, 'host.sh'), 'cai'], env)
    assert rc == 0 and 'DU' in ra and _doc(dem).splitlines() == ['--chi-cai'], ra
    assert 'bash "$CAI" --chi-cai' in _doc(HOST) and 'bash "$GOC/host.sh" build' in _doc(CAI_DAT)
    for t in (HOST, CAI_DAT):
        assert not re.search(r'(^|[\s;(])(\./|"\$GOC/)[\w.]+\.sh', re.sub(r'(bash|source) "\$GOC/[\w.]+\.sh"', '', _doc(t)), re.M), t


def test_may_khong_phai_ubuntu_2404_bao_ro_khong_cai_gi(tmp_path):
    env, dem = _gia(str(tmp_path), ma='jammy', ten='Ubuntu 22.04.5 LTS')
    os.makedirs(os.path.join(str(tmp_path), 'ros', 'humble'))
    for lenh in (['bash', HOST, 'cai'], ['bash', HOST, '1'], ['bash', CAI_DAT, '--chi-cai'], ['bash', CAI_DAT]):
        rc, ra = _chay(lenh, env)
        assert rc != 0, (lenh, ra)
        assert 'May dang la Ubuntu 22.04.5 LTS, ROS co san: humble' in ra, (lenh, ra)
        assert 'ROS 2 Jazzy + Gazebo Harmonic (Ubuntu 24.04)' in ra and 'Gazebo Fortress' in ra, (lenh, ra)
        assert 'bao lai nguoi gui goi' in ra, (lenh, ra)
    assert not os.path.exists(dem) and not os.path.exists(dem + '.sudo')   # khong cai gi, khong sudo


def test_host_headless_true_false_chuyen_dung_vao_launch():
    env = dict(os.environ, CT3_IN_LENH='1')
    for so, goi in (('1', 'ct3_robot_1'), ('2', 'ct3_robot_2')):
        for them, che_do in ((['headless:=true'], 'Che do: headless - KHONG cua so Gazebo (headless:=true)'),
                             (['headless:=false'], 'Che do: GUI - co cua so Gazebo (headless:=false)'),
                             ([], 'Che do: GUI - co cua so Gazebo (headless:=false, mac dinh)')):
            rc, ra = _chay(['bash', HOST, so] + them, env)
            assert rc == 0 and che_do in ra, ra
            assert ra.splitlines()[-1].strip() == ' '.join(['ros2 launch', goi, 'gazebo.launch.py'] + them), ra
    rc, ra = _chay(['bash', HOST, '1', 'headless:=yes'], env)
    assert rc != 0 and 'true hoac false' in ra


# ---------------- Task 5: goi sinh vien ----------------
DUOI_CHO_PHEP = ('.md', '.msg', '.xml')
DS_FILE_SV = ['README.md', 'CAI_DAT.md', 'command_check_topic.md', 'gazebo_ros2/TOPIC_DIEU_KHIEN.md',
              'gazebo_ros2/topic/README.md', 'gazebo_ros2/topic/TOPIC_DIEU_KHIEN.md',
              'gazebo_ros2/topic/GOC_KHOP.md', 'gazebo_ros2/topic/CHUNG_MINH_TOPIC.md',
              'gazebo_ros2/topic/package.xml']


def _khop_json(goi):
    with open(os.path.join(tg.SRC, goi, 'config', 'khop.json')) as f:
        return json.load(f)


def _tep(goc):
    return sorted(os.path.relpath(os.path.join(a, t), goc) for a, _, ts in os.walk(goc) for t in ts)


def _so_cam(goi):
    """(m, mm) - so hinh hoc noi bo KHONG duoc lo: goc moi link so voi link cha + tcp so voi link
    cuoi (m, la so tren /tf va trong URDF), diem tren truc khop (mm). Lo ra la dung lai duoc dong hoc."""
    k = _khop_json(goi)
    goc = {'base_link': [0.0, 0.0, 0.0]}
    cam_m, cam_mm = [], []
    for t in k['khop']:
        cha, con = k['khop_cha_con'][t]
        p = k['truc_mm'][t][:3]
        goc[con] = p
        cam_m += [(a - b) / 1000.0 for a, b in zip(p, goc[cha]) if abs(a - b) >= 5]
        cam_mm += [v for v in p if abs(v) >= 5]
    cam_m += [(a - b) / 1000.0 for a, b in zip(k['tcp_mm'], goc[k['tcp_link']]) if abs(a - b) >= 5]
    return cam_m, cam_mm, k['tcp_mm']


def _lo(chu, goi):
    """So dau tien trong `chu` trung so hinh hoc noi bo (bo qua toa do diem cuoi - duoc phep)."""
    cam_m, cam_mm, tcp = _so_cam(goi)
    for s in re.findall(r'-?\d+\.\d{3,}', chu):
        f = float(s)
        if any(abs(f - v) < 5e-3 or abs(f - v / 1000.0) < 5e-6 for v in tcp):
            continue
        if any(abs(f - v) < 5e-6 for v in cam_m) or any(abs(f - v) < 5e-3 for v in cam_mm):
            return s
    return None


BANG_DH = re.compile(r'^\|.*(\balpha\b|α|θ|\btheta\b|\ba_i\b|\bd_i\b).*\|', re.M | re.I)


def test_goi_sinh_vien_du_file_chi_co_loai_cho_phep():
    for goi in tg.GOI:
        goc = os.path.join(tg.SINH_VIEN, goi)
        tep = _tep(goc)
        step = 'cad/' + os.path.basename(_khop_json(goi)['step'])
        assert set(DS_FILE_SV + [step]) <= set(tep), goi
        # 13 file .msg = dung so file trong nguon canhtay_nhom7 (plan goc ghi nham 12)
        assert [t[len('gazebo_ros2/topic/msg/'):] for t in tep if t.startswith('gazebo_ros2/topic/msg/')] == _tep(tg.NGUON_MSG)
        assert len(_tep(tg.NGUON_MSG)) == 13
        assert all(t == step or t.endswith(DUOI_CHO_PHEP) for t in tep), [t for t in tep if not t.endswith(DUOI_CHO_PHEP)]


def test_goi_sinh_vien_step_y_het_goc():
    for goi in tg.GOI:
        rel = _khop_json(goi)['step']
        assert _md5(os.path.join(tg.SINH_VIEN, goi, 'cad', os.path.basename(rel))) == MD5_STEP[rel]


def test_goi_sinh_vien_khong_lo_hinh_hoc():
    for goi in tg.GOI:
        for t in _tep(os.path.join(tg.SINH_VIEN, goi)):
            if t.endswith('.md'):
                chu = _doc(os.path.join(tg.SINH_VIEN, goi, t))
                assert _lo(chu, goi) is None, (goi, t, _lo(chu, goi))
                assert not BANG_DH.search(chu), (goi, t)
                assert '{{' not in chu and 'khop.json' not in chu and 'truc_mm' not in chu, (goi, t)


def test_goi_sinh_vien_so_lieu_trung_khop_json():
    for goi in tg.GOI:
        k, goc = _khop_json(goi), os.path.join(tg.SINH_VIEN, goi)
        gk = _doc(os.path.join(goc, 'gazebo_ros2/topic/GOC_KHOP.md'))
        for t in k['khop']:
            assert '| %s | -90.0° | 90.0° |' % t in gk, (goi, t)
        assert 'joint_%d' % (len(k['khop']) + 1) not in gk
        assert 'export ROS_DOMAIN_ID=%d' % tg.DOMAIN[goi] in _doc(os.path.join(goc, 'README.md'))
        td = _doc(os.path.join(goc, 'gazebo_ros2/TOPIC_DIEU_KHIEN.md'))
        assert '/model/%s/pose' % goi in td and td == _doc(os.path.join(goc, 'gazebo_ros2/topic/TOPIC_DIEU_KHIEN.md'))
        cm = _doc(os.path.join(goc, 'gazebo_ros2/topic/CHUNG_MINH_TOPIC.md'))
        x, y, z = (float(re.search(r'\b%s: (-?[\d.e-]+)' % c, cm).group(1)) for c in 'xyz')
        assert math.dist((x, y, z), [v / 1000.0 for v in k['tcp_mm']]) < 0.002, goi


def test_chung_minh_that_deu_dat():
    for goi in tg.GOI:
        for t in ('06_kiem_gazebo.txt', '07_kiem_gioi_han.txt', '08_kiem_cong_lenh.txt'):
            chu = _doc(os.path.join(tg.CM, goi, t))
            assert 'TAT CA DAT.' in chu and 'FAIL' not in chu, (goi, t)
        gh = _doc(os.path.join(tg.CM, goi, '07_kiem_gioi_han.txt'))
        assert 'SO LIEU D duoi mat de' in gh and 'dap an' in gh       # D: dau tay duoi mat de, so voi dap an STEP


def test_zip_sinh_vien_trung_thu_muc():
    for goi in tg.GOI:
        with zipfile.ZipFile(os.path.join(tg.SINH_VIEN, goi + '.zip')) as z:
            ten = sorted(n for n in z.namelist() if not n.endswith('/'))
        assert ten == sorted(goi + '/' + t for t in _tep(os.path.join(tg.SINH_VIEN, goi)))


# ---------------- Task 6: tai lieu thay + zip ----------------
DOC_THAY = ['README.md', 'HOST_2_TERMINAL.md', 'TONG_QUAN.md', 'CAI_DAT.md', 'KET_NOI_MANG.md', 'command_check_topic.md']


def test_tai_lieu_thay_khong_lo_hinh_hoc():
    for t in DOC_THAY:
        chu = _doc(os.path.join(tg.THAY, t))
        for goi in tg.GOI:
            assert _lo(chu, goi) is None, (t, goi, _lo(chu, goi))
        assert not BANG_DH.search(chu) and 'truc_mm' not in chu, t


def test_tai_lieu_thay_id_va_file_gui_dung():
    r = _doc(os.path.join(tg.THAY, 'README.md'))
    for goi, id_ in tg.DOMAIN.items():
        assert 'gui_sinh_vien/%s.zip' % goi in r and 'export ROS_DOMAIN_ID=%d' % id_ in r, goi
    assert 'bash host.sh 1' in r and 'bash host.sh 2' in r and 'bash cai_dat.sh' in r
    assert 'HOST_2_TERMINAL.md' in r.split('\n## ')[0]                  # dau README tro toi file 2 lenh


def test_host_2_terminal_du_lenh_gui_headless_va_khong_con_dot_slash():
    h = _doc(os.path.join(tg.THAY, 'HOST_2_TERMINAL.md'))
    for so in ('1', '2'):
        for them in ('', ' headless:=false', ' headless:=true'):
            assert 'bash host.sh %s%s' % (so, them) in h, (so, them)
    assert 'echo $ROS_DISTRO; lsb_release -ds' in h and 'Humble' in h and 'Fortress' in h
    for goi, id_ in tg.DOMAIN.items():
        assert 'gui_sinh_vien/%s.zip' % goi in h and str(id_) in h, goi
    for t in DOC_THAY:
        assert not re.search(r'(^|[\s`(])\./(host|cai_dat)\.sh', _doc(os.path.join(tg.THAY, t))), t


def test_duong_dan_trong_tai_lieu_ton_tai():
    """Moi `thu_muc/file.md|.sh|.zip|.STEP` (co dau /) trong backtick phai co that: tinh tu thu muc
    cua file, hoac goc goi; tai lieu thay duoc tinh them tu goc goi sinh vien robot 1 (mo ta mau)."""
    sv1 = os.path.join(tg.SINH_VIEN, 'ct3_robot_1')
    goc_ds = [((tg.THAY, sv1), os.path.join(tg.THAY, t)) for t in DOC_THAY]
    for goi in tg.GOI:
        g = os.path.join(tg.SINH_VIEN, goi)
        goc_ds += [((g,), os.path.join(g, t)) for t in _tep(g) if t.endswith('.md')]
    for goc, f in goc_ds:
        for p in re.findall(r'`([A-Za-z0-9_.-]+/[A-Za-z0-9_./-]*\.(?:md|sh|zip|STEP))`', _doc(f)):
            co = [os.path.dirname(f)] + list(goc)
            assert any(os.path.exists(os.path.join(c, p)) for c in co), (f, p)


def test_zip_thay_du_va_sach():
    with zipfile.ZipFile(os.path.join(tg.CT3, 'goi_gui_thay.zip')) as z:
        tt = {i.filename: i for i in z.infolist()}
    for t in DOC_THAY + ['host.sh', 'cai_dat.sh', 'mo_cho_ban.sh', 'gui_sinh_vien/ct3_robot_1.zip',
                         'gui_sinh_vien/ct3_robot_2.zip']:
        assert 'goi_gui_thay/' + t in tt, t
    for t in ('host.sh', 'cai_dat.sh'):
        assert (tt['goi_gui_thay/' + t].external_attr >> 16) & 0o111, t
    assert not [n for n in tt if re.search(r'/(build|install|log|__pycache__)/', n)]
    src = ['goi_gui_thay/ros2_ws/src/' + t for t in _tep(tg.SRC) if '__pycache__' not in t and not t.endswith('.pyc')]
    assert set(src) <= set(tt)
