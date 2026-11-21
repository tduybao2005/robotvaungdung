"""
Tu so do STEP (ct3_robot/do_dac/<goi>.json, do do_step_ct3.py sinh) -> 2 goi ROS 2, goi gui sinh
vien, zip gui thay. Python thuan (khong can FreeCAD). CHAY TU GOC REPO:

    python3 ct3_robot/script/tao_goi.py ros2                      # sinh URDF/ros2_control/controllers/khop.json + chep khuon
    python3 ct3_robot/script/tao_goi.py lenh_vi_du <goi> [ve_0]   # chuoi YAML cho 'ros2 topic pub'
    python3 ct3_robot/script/tao_goi.py sinh_vien                 # gui_sinh_vien/<goi>/ + <goi>.zip
    python3 ct3_robot/script/tao_goi.py thay                      # ct3_robot/goi_gui_thay.zip

Khong co bang DH o dau ca: moi joint = 1 phep tinh tien + 1 truc do tren STEP, q = 0 = dang STEP.
"""
import json
import math
import os
import re
import shutil
import sys
import zipfile

GOC = '/home/ncd/learnspaces/robot'
CT3 = os.path.join(GOC, 'ct3_robot')
THAY = os.path.join(CT3, 'goi_gui_thay')
SRC = os.path.join(THAY, 'ros2_ws', 'src')
KHUON_ROS2 = os.path.join(CT3, 'khuon_ros2')
GOI = ['ct3_robot_1', 'ct3_robot_2']
DOMAIN = {'ct3_robot_1': 3, 'ct3_robot_2': 4}
NUA_PI = math.radians(90.0)
# lenh vi du (tai lieu + config/khop.json 'vi_du'). CT3 KHONG co san (user 02/10/2026): ca hai di
# NGUYEN qua cong. 'duoi_de' = tu the TRONG TAM dua dau tay xuong duoi mat de (tinh tu URDF 02/10/2026:
# robot 1 tcp z = -71.5 mm, robot 2 z = -80.2 mm) - kiem_gioi_han kich ban D + test_urdf ghim z < -50 mm.
# Robot 1: 6 khop, joint_5 / joint_6 quy uoc luon gui 0.0 (giong canhtay_moi / canhtay_nhom7).
VI_DU = {'ct3_robot_1': dict(lenh=[0.3, 0.2, -0.3, -0.5, 0.0, 0.0], duoi_de=[0.0, 1.3, 1.3, 1.3, 0.0, 0.0]),
         'ct3_robot_2': dict(lenh=[0.3, 0.2, 0.3, -0.3], duoi_de=[0.0, 0.0, -1.5, 0.0])}
MAU = [(0.55, 0.57, 0.60), (0.78, 0.80, 0.83), (0.90, 0.45, 0.10)]     # de xam; link bac / cam xen ke
MACRO_THAN = [
    '  <xacro:macro name="than" params="ten mau_r mau_g mau_b m cx cy cz ixx ixy ixz iyy iyz izz">',
    '    <link name="${ten}">',
    '      <visual>',
    '        <geometry><mesh filename="${mesh}/${ten}.stl" scale="0.001 0.001 0.001"/></geometry>',
    '        <material name="mau_${ten}"><color rgba="${mau_r} ${mau_g} ${mau_b} 1"/></material>',
    '      </visual>',
    '      <collision>',
    '        <geometry><mesh filename="${mesh}/${ten}.stl" scale="0.001 0.001 0.001"/></geometry>',
    '      </collision>',
    '      <inertial>',
    '        <mass value="${m}"/><origin xyz="${cx} ${cy} ${cz}"/>',
    '        <inertia ixx="${ixx}" ixy="${ixy}" ixz="${ixz}" iyy="${iyy}" iyz="${iyz}" izz="${izz}"/>',
    '      </inertial>',
    '    </link>',
    '  </xacro:macro>', '']


def doc_do(goi):
    with open(os.path.join(CT3, 'do_dac', goi + '.json'), encoding='utf-8') as f:
        return json.load(f)


def _goc_link(do):
    g = {'base_link': [0.0, 0.0, 0.0]}
    for k in do['khop']:
        g[k['con']] = k['diem_mm']
    return g


def _m(a, b):
    """(a - b) mm -> m, 3 thanh phan."""
    return tuple((a[i] - b[i]) / 1000.0 for i in range(3))


def sinh_urdf(do):
    goi, goc = do['goi'], _goc_link(do)
    d = ['<?xml version="1.0"?>', '<!--',
         '  %s - SINH TU DONG boi ct3_robot/script/tao_goi.py tu %s (chi doc, md5 %s).'
         % (goi, do['step'], do['step_md5']),
         '  DUNG SUA TAY. Moi link = dung 1 khoi trong STEP; goc link nam tren truc khop dan dong no,',
         '  truc song song he STEP -> moi joint chi la 1 phep TINH TIEN (rpy = 0), q = 0 = dang trong STEP.',
         '  Khong co bang DH. Gioi han moi khop +-90 do.', '-->',
         '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="%s">' % goi, '',
         '  <xacro:arg name="use_gazebo" default="false"/>',
         '  <xacro:property name="mesh" value="package://%s/meshes"/>' % goi, ''] + MACRO_THAN
    d += ['  <link name="world"/>',
          '  <joint name="world_fixed" type="fixed"><parent link="world"/><child link="base_link"/></joint>', '']
    for i, link in enumerate(do['link']):
        r, g, b = MAU[0] if i == 0 else MAU[1 + (i - 1) % 2]
        q = do['quan_tinh'][link]
        c = _m(q['tam_khoi_mm'], goc[link])
        I = q['I_kg_m2']
        d.append('  <xacro:than ten="%s" mau_r="%g" mau_g="%g" mau_b="%g" m="%.6f" cx="%.6f" cy="%.6f" cz="%.6f"'
                 ' ixx="%.9f" ixy="%.9f" ixz="%.9f" iyy="%.9f" iyz="%.9f" izz="%.9f"/>'
                 % (link, r, g, b, q['khoi_luong_kg'], c[0], c[1], c[2],
                    I[0][0], I[0][1], I[0][2], I[1][1], I[1][2], I[2][2]))
    d.append('')
    for k in do['khop']:
        d += ['  <!-- %s: %s -> %s -->' % (k['ten'], k['cha'], k['con']),
              '  <joint name="%s" type="revolute">' % k['ten'],
              '    <parent link="%s"/><child link="%s"/>' % (k['cha'], k['con']),
              '    <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>' % _m(k['diem_mm'], goc[k['cha']]),
              '    <axis xyz="%.6f %.6f %.6f"/>' % tuple(k['huong']),
              '    <limit lower="%.6f" upper="%.6f" effort="5" velocity="2"/>' % (-NUA_PI, NUA_PI),
              '  </joint>', '']
    d += ['  <!-- diem cuoi (do_step_ct3: tcp_mm). revolute 0..0 chu khong fixed: fixed bi Gazebo gop',
          '       (lump) vao link cha, PosePublisher khong thay link tcp. -->',
          '  <link name="tcp">',
          '    <visual><geometry><sphere radius="0.006"/></geometry>',
          '      <material name="do_tcp"><color rgba="1 0 0 1"/></material></visual>',
          '    <inertial><mass value="0.000001"/>',
          '      <inertia ixx="1e-12" ixy="0" ixz="0" iyy="1e-12" iyz="0" izz="1e-12"/></inertial>',
          '  </link>',
          '  <joint name="tcp_joint" type="revolute">',
          '    <parent link="%s"/><child link="tcp"/>' % do['tcp_link'],
          '    <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>' % _m(do['tcp_mm'], goc[do['tcp_link']]),
          '    <axis xyz="0 0 1"/><limit lower="0" upper="0" effort="0" velocity="0"/>',
          '  </joint>', '',
          '  <xacro:if value="$(arg use_gazebo)">',
          '    <xacro:include filename="$(find %s)/urdf/ros2_control.xacro"/>' % goi,
          '    <xacro:include filename="$(find %s)/urdf/tcp_gazebo.xacro"/>' % goi,
          '  </xacro:if>', '</robot>']
    return '\n'.join(d) + '\n'


def sinh_ros2_control(do):
    d = ['<?xml version="1.0"?>',
         '<!-- SINH TU DONG boi ct3_robot/script/tao_goi.py. MOI khop co command_interface position',
         '     (bo di thi Gazebo khong giu, khop troi theo trong luc - canhtay_moi 23/09/2026). -->',
         '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
         '  <ros2_control name="GazeboSimSystem" type="system">',
         '    <hardware>', '      <plugin>gz_ros2_control/GazeboSimSystem</plugin>', '    </hardware>']
    for k in do['khop']:
        d += ['    <joint name="%s">' % k['ten'],
              '      <command_interface name="position"/>',
              '      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>',
              '      <state_interface name="velocity"/>',
              '    </joint>']
    d += ['  </ros2_control>', '', '  <gazebo>',
          '    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">',
          '      <parameters>$(find %s)/config/controllers.yaml</parameters>' % do['goi'],
          '    </plugin>', '  </gazebo>', '</robot>']
    return '\n'.join(d) + '\n'


def sinh_controllers(do):
    return ('# SINH TU DONG boi ct3_robot/script/tao_goi.py - dung sua tay.\n'
            '# gain: gz_ros2_control dieu khien vi tri bang P ra van toc; tu ~3 tro len mat on dinh\n'
            '# (do o canhtay_moi). Giu 1.0.\n'
            'gz_ros_control:\n  ros__parameters:\n    position_proportional_gain: 1.0\n\n'
            'controller_manager:\n  ros__parameters:\n    update_rate: 100\n'
            '    joint_state_broadcaster:\n      type: joint_state_broadcaster/JointStateBroadcaster\n'
            '    arm_controller:\n      type: joint_trajectory_controller/JointTrajectoryController\n\n'
            '# MOI lenh phai neu du ten moi khop; allow_partial_joints_goal=false: thieu ten bi TU CHOI ca lenh.\n'
            'arm_controller:\n  ros__parameters:\n'
            '    joints: [%s]\n' % ', '.join(k['ten'] for k in do['khop']) +
            '    command_interfaces: [position]\n    state_interfaces: [position, velocity]\n'
            '    allow_partial_joints_goal: false\n    open_loop_control: false\n'
            '    constraints:\n      goal_time: 0.0\n      stopped_velocity_tolerance: 0.05\n')


def sinh_khop_json(do):
    return {
        'goi': do['goi'], 'step': do['step'], 'step_md5': do['step_md5'],
        'khop': [k['ten'] for k in do['khop']],
        'khop_cha_con': {k['ten']: [k['cha'], k['con']] for k in do['khop']},
        'truc_mm': {k['ten']: k['diem_mm'] + k['huong'] for k in do['khop']},
        'gioi_han_do': {k['ten']: [-90.0, 90.0] for k in do['khop']},
        'tcp_mm': do['tcp_mm'], 'tcp_link': do['tcp_link'],
        'khoi_luong_kg': {l: v['khoi_luong_kg'] for l, v in do['quan_tinh'].items()},
        'bbox_step_mm': do['bbox_mm'], 'do_lech_mm': do['do_lech_mm'],
        'vi_du': VI_DU.get(do['goi']),
    }


def file_sinh(do):
    return {os.path.join('urdf', 'canhtay.urdf.xacro'): sinh_urdf(do),
            os.path.join('urdf', 'ros2_control.xacro'): sinh_ros2_control(do),
            os.path.join('config', 'controllers.yaml'): sinh_controllers(do),
            os.path.join('config', 'khop.json'): json.dumps(sinh_khop_json(do), indent=2) + '\n'}


def file_khuon(goi):
    """khuon_ros2/ doi @GOI@ (ca ten file). Cong lenh (cong_lenh.py, kiem_cong_lenh.py) cung nam trong
    khuon: phat trien tu nhom7 ngay 02/10/2026 (bo han chan san - CT3 khong co san), KHONG con chep
    tu canhtay_nhom7."""
    ra = {}
    for thu_muc, con, tep in os.walk(KHUON_ROS2):
        con[:] = [c for c in con if c != '__pycache__']
        for t in tep:
            if t.endswith('.pyc'):
                continue
            p = os.path.join(thu_muc, t)
            with open(p, encoding='utf-8') as f:
                ra[os.path.relpath(p, KHUON_ROS2).replace('@GOI@', goi)] = f.read().replace('@GOI@', goi)
    return ra


def tao_goi_ros2():
    for goi in GOI:
        tep = dict(file_khuon(goi))
        tep.update(file_sinh(doc_do(goi)))
        for rel, noi_dung in tep.items():
            p = os.path.join(SRC, goi, rel)
            os.makedirs(os.path.dirname(p), exist_ok=True)
            with open(p, 'w', encoding='utf-8') as f:
                f.write(noi_dung)
        print('DA GHI %s: %d file (+ meshes/ tu do_step_ct3.py)' % (os.path.join(SRC, goi), len(tep)))


def lenh_vi_du(goi, ve_0=False):
    q = VI_DU[goi]['lenh']
    q = [0.0] * len(q) if ve_0 else q
    return '{joint_names: [%s], points: [{positions: [%s], time_from_start: {sec: 2}}]}' % (
        ', '.join('joint_%d' % i for i in range(1, len(q) + 1)), ', '.join('%.1f' % v for v in q))


# ---------------- goi gui sinh vien ----------------
SINH_VIEN = os.path.join(THAY, 'gui_sinh_vien')
KHUON_BAN = os.path.join(CT3, 'khuon_gui_ban')
NGUON_MSG = os.path.join(GOC, 'canhtay_nhom7', 'goi_gui_ban', 'gazebo_ros2', 'topic', 'msg')
CM = os.path.join(CT3, 'do_dac', 'chung_minh')
BO_TRI = [('README.md', 'README.md'), ('CAI_DAT.md', 'CAI_DAT.md'),
          ('command_check_topic.md', 'command_check_topic.md'),
          ('TOPIC_DIEU_KHIEN.md', 'gazebo_ros2/TOPIC_DIEU_KHIEN.md'),
          ('TOPIC_DIEU_KHIEN.md', 'gazebo_ros2/topic/TOPIC_DIEU_KHIEN.md'),
          ('topic_README.md', 'gazebo_ros2/topic/README.md'),
          ('GOC_KHOP.md', 'gazebo_ros2/topic/GOC_KHOP.md'),
          ('CHUNG_MINH_TOPIC.md', 'gazebo_ros2/topic/CHUNG_MINH_TOPIC.md'),
          ('package.xml', 'gazebo_ros2/topic/package.xml')]
# Mo ta bang loi cho tung robot - KHONG ghi so truc / chieu dai khau (giau dong hoc).
ROBOT_DOC = {
    'ct3_robot_1': dict(
        TEN='CT3_Robot_1', MO_TA='cánh tay servo 6 khớp (joint_5, joint_6 khoá cố định tại 0°: luôn gửi 0.0), kìm ở khâu cuối',
        TCP_LA='điểm giữa đoạn hai ngón kìm chạm nhau',
        GOC_TOA_DO='Gốc (0, 0, 0) của file STEP: ở **mặt dưới** tấm đế (mặt đặt xuống sàn, z = 0), '
                   'gần như ngay dưới trục khớp 1 (đúng như trong file STEP). Trục Z thẳng đứng lên trên.',
        DANG_BASE='Mọi khớp = 0 đúng ở dáng lưu trong file STEP: tay trên và cẳng tay **thẳng đứng**, kìm chĩa lên.',
        HUONG_TRUC='**Chỗ đứng để nhìn:** ở dáng base, **servo kìm** (hộp đen nằm ngang ngay dưới hai ngón kìm '
                   'ở đỉnh tay) chìa hẳn ra một phía của cột cánh tay. Đứng ở phía servo kìm, nhìn thẳng vào cột:\n\n'
                   '- **joint_1**: chỉ lên trên. Góc dương = nhìn từ trên xuống thấy tay quay ngược chiều kim đồng hồ.\n'
                   '- **joint_2, joint_3, joint_4**: nằm ngang, chỉ sang **tay phải** của bạn. Góc dương = phần tay '
                   'phía trên khớp đó **ngả về phía bạn** (về phía servo kìm).\n'
                   '- **joint_5**: dọc cẳng tay, chỉ lên trên (hướng ra đầu kìm). Góc dương = nhìn từ trên xuống '
                   'thấy kìm quay ngược chiều kim đồng hồ.\n'
                   '- **joint_6** (trục servo kìm): nằm ngang, chỉ **ra xa bạn** (từ servo kìm vào phía cột). Góc '
                   'dương = nhìn từ chỗ bạn đứng thấy cụm kìm (đĩa servo, bánh răng, hai ngón) quay cùng chiều kim '
                   'đồng hồ.\n'
                   '- **joint_5, joint_6: khoá cố định tại 0° (luôn gửi 0.0)**, giống cánh tay của nhóm. Lệnh vẫn '
                   'phải có đủ 6 tên; gửi khác 0 thì khớp vẫn quay.'),
    'ct3_robot_2': dict(
        TEN='CT3_Robot_2', MO_TA='cánh tay 4 khớp, mũi nhọn ở khâu cuối',
        TCP_LA='đỉnh mũi nhọn của khâu cuối',
        GOC_TOA_DO='Gốc (0, 0, 0) của file STEP: tâm lỗ tròn nhỏ (Ø10) xuyên tấm đế ở **đầu đế phía mũi nhọn**, '
                   'tại **mặt dưới** tấm đế (z = 0). Trục Z thẳng đứng lên trên; trục X dọc theo đế, hướng về phía '
                   'mũi nhọn ở dáng base.',
        DANG_BASE='Mọi khớp = 0 đúng ở dáng lưu trong file STEP: khâu 1 nằm ngang trên đế, cột (khâu 2) thẳng '
                  'đứng, khâu 3 (thanh cong) và khâu 4 (mũi nhọn) vươn ngang về phía +X.',
        HUONG_TRUC='**Chỗ đứng để nhìn:** ở dáng base, đứng ở phía **mũi nhọn**, nhìn ngược về cột:\n\n'
                   '- **joint_1**: chỉ lên trên, đi qua chốt nối đế với khâu 1 (đầu đế phía xa bạn). Góc dương = '
                   'nhìn từ trên xuống thấy tay quay ngược chiều kim đồng hồ.\n'
                   '- **joint_2**: chỉ lên trên, dọc cột đứng (khâu 2). Góc dương: như joint_1.\n'
                   '- **joint_3, joint_4**: nằm ngang, chỉ sang **tay trái** của bạn. Góc dương = phần tay phía '
                   'sau khớp đó **nâng lên** (mũi nhọn đi lên).'),
}


def dien(mau, gia_tri):
    def thay(m):
        if m.group(1) not in gia_tri:
            raise KeyError('mau can khoa {{%s}}' % m.group(1))
        return str(gia_tri[m.group(1)])
    return re.sub(r'\{\{([A-Z0-9_]+)\}\}', thay, mau)


def _cm(goi, ten):
    with open(os.path.join(CM, goi, ten), encoding='utf-8') as f:
        return f.read().rstrip()


def _yaml_dau(chu):
    import yaml
    return yaml.safe_load(chu.split('\n---')[0])


def _yaml(d):
    import yaml
    return yaml.safe_dump(d, sort_keys=False, allow_unicode=True).rstrip()


def _cm_joint_states(goi, ten):
    d = _yaml_dau(_cm(goi, ten))
    return _yaml({'header': d['header'], 'name': d['name'], 'position': d['position']}) + '\n(velocity, effort - luoc)'


def _cm_model_pose(goi):
    d = _yaml_dau(_cm(goi, '03_model_pose.txt'))
    tcp = [t for t in d['transforms'] if t['child_frame_id'].endswith('/tcp')]
    khac = [t['child_frame_id'] for t in d['transforms'] if not t['child_frame_id'].endswith('/tcp')]
    return _yaml({'transforms': tcp}) + '\n- ... %d phan tu khac (chi ghi ten): %s' % (len(khac), ', '.join(khac))


def _cm_tf(goi):
    d = _yaml_dau(_cm(goi, '04_tf.txt'))
    return '\n'.join('%s → %s' % (t['header']['frame_id'], t['child_frame_id']) for t in d['transforms'])


def _ds(v):
    return '[%s]' % ', '.join('%.1f' % x for x in v)


def gia_tri(goi):
    with open(os.path.join(SRC, goi, 'config', 'khop.json')) as f:
        k = json.load(f)
    khop, r = k['khop'], ROBOT_DOC[goi]
    g = dict(r)
    g.update(
        GOI=goi, STEP=os.path.basename(k['step']), DOMAIN=DOMAIN[goi], SO_KHOP=len(khop),
        DS_KHOP=', '.join('`%s`' % t for t in khop), DS_KHOP_TRAN=', '.join(khop),
        DS_KHOP_YAML='[%s]' % ', '.join(khop), VI_DU_VI_TRI=_ds(VI_DU[goi]['lenh']),
        VE_0=_ds([0.0] * len(khop)), VUOT_GIOI_HAN=_ds([3.0] * len(khop)),
        VI_DU_DUOI_DE=_ds(VI_DU[goi]['duoi_de']),
        BANG_GIOI_HAN='\n'.join('| %s | %.1f° | %.1f° |' % (t, *k['gioi_han_do'][t]) for t in khop),
        TCP_MM='(%.3f, %.3f, %.3f)' % tuple(k['tcp_mm']),
        TCP_M='x ≈ %.5f, y ≈ %.5f, z ≈ %.5f' % tuple(v / 1000.0 for v in k['tcp_mm']),
        NGAY_CHUNG_MINH=_cm(goi, 'ngay.txt'), CM_TYPE=_cm(goi, '00_topic_type.txt'),
        CM_JOINT_STATES=_cm_joint_states(goi, '01_joint_states.txt'), CM_TCP=_cm(goi, '02_tcp_pose.txt'),
        CM_MODEL_POSE=_cm_model_pose(goi), CM_TF=_cm_tf(goi),
        CM_LENH_JOINT_STATES=_cm_joint_states(goi, '05_lenh_joint_states.txt'),
        CM_LENH_TCP=_cm(goi, '05_lenh_tcp.txt'), CM_KIEM_GAZEBO=_cm(goi, '06_kiem_gazebo.txt'),
        CM_KIEM_GIOI_HAN=_cm(goi, '07_kiem_gioi_han.txt'),
        CM_KIEM_CONG_LENH=_cm(goi, '08_kiem_cong_lenh.txt'))
    return g


def nen(thu_muc, file_zip, ten_goc):
    """Nen thu_muc thanh file_zip, moi muc nam duoi ten_goc/. Giu quyen chay (.sh). Bo build/install/log."""
    bo = {'__pycache__', '.pytest_cache', 'build', 'install', 'log'}
    with zipfile.ZipFile(file_zip, 'w', zipfile.ZIP_DEFLATED) as z:
        for a, con, tep in os.walk(thu_muc):
            con[:] = sorted(c for c in con if c not in bo)
            for t in sorted(tep):
                p = os.path.join(a, t)
                if t.endswith('.pyc') or os.path.abspath(p) == os.path.abspath(file_zip):
                    continue
                z.write(p, os.path.join(ten_goc, os.path.relpath(p, thu_muc)))


def tao_sinh_vien():
    for goi in GOI:
        dich, g = os.path.join(SINH_VIEN, goi), gia_tri(goi)
        if os.path.isdir(dich):
            shutil.rmtree(dich)
        for mau, ra in BO_TRI:
            with open(os.path.join(KHUON_BAN, mau), encoding='utf-8') as f:
                noi_dung = dien(f.read(), g)
            p = os.path.join(dich, ra)
            os.makedirs(os.path.dirname(p), exist_ok=True)
            with open(p, 'w', encoding='utf-8') as f:
                f.write(noi_dung)
        os.makedirs(os.path.join(dich, 'cad'))
        shutil.copyfile(os.path.join(GOC, 'CT3_Robot', g['STEP']), os.path.join(dich, 'cad', g['STEP']))
        shutil.copytree(NGUON_MSG, os.path.join(dich, 'gazebo_ros2', 'topic', 'msg'))
        nen(dich, os.path.join(SINH_VIEN, goi + '.zip'), goi)
        print('DA GHI %s + %s.zip' % (dich, goi))


def tao_zip_thay():
    for goi in GOI:
        if not os.path.isfile(os.path.join(SINH_VIEN, goi + '.zip')):
            raise RuntimeError('chua co %s.zip - chay "tao_goi.py sinh_vien" truoc' % goi)
    ra = os.path.join(CT3, 'goi_gui_thay.zip')
    nen(THAY, ra, 'goi_gui_thay')
    print('DA GHI %s (%.1f MB)' % (ra, os.path.getsize(ra) / 1048576.0))


LENH = {
    'ros2': lambda a: tao_goi_ros2(),
    'lenh_vi_du': lambda a: print(lenh_vi_du(a[0], a[1:] == ['ve_0'])),
    'sinh_vien': lambda a: tao_sinh_vien(),
    'thay': lambda a: tao_zip_thay(),
}


def main(argv):
    if not argv or argv[0] not in LENH:
        print(__doc__)
        return 1
    LENH[argv[0]](argv[1:])
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
