"""kiem_dich: dich dat bang nut 2D Goal Pose tren RViz (/goal_pose) duoc kiem lai nhu app_xe (app_tinh.KiemDich):
Nav2 bao toi -> cho toa do on dinh -> lech qua nguong thi gui lai, toi da SO_LAN_GUI_LAI lan. Dich do app gui
(khong qua /goal_pose) thi khong dung toi."""
import importlib.util
import os

import pytest
import yaml

from xe_mecanum.app_tinh import CHO_ON_DINH_S, SAI_XY_M, SO_LAN_GUI_LAI
from xe_mecanum.kiem_dich import TheoDoiDich

DANG_CHAY, TOI, HUY, HONG = 2, 4, 5, 6        # action_msgs/GoalStatus EXECUTING, SUCCEEDED, CANCELED, ABORTED
DICH = (1.0, 2.0, 0.0)
DUNG = [1.0, 2.0, 0.0]
LECH = [1.0 + 3 * SAI_XY_M, 2.0, 0.0]
GOI = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..')


def _toi(td, ds, ma, t_nhan, t_xong):
    """Goal ma (nhan luc t_nhan) chay roi toi dich luc t_xong; ds = cac goal cu van con trong status."""
    td.trang_thai(ds + [(ma, t_nhan, DANG_CHAY)], t_nhan)
    td.trang_thai(ds + [(ma, t_nhan, TOI)], t_xong)
    return ds + [(ma, t_nhan, TOI)]


def _xet_sau_on_dinh(td, toa_do, t_xong):
    t = t_xong + CHO_ON_DINH_S + 0.1
    assert td.xet(toa_do, t_xong + 0.2, t) is None             # toa do con tre: cho
    return td.xet(toa_do, t, t)


def test_toi_dung_thi_khong_gui_lai():
    td = TheoDoiDich()
    td.dich_rviz(DICH, 10.0)
    _toi(td, [], b'a', 10.01, 20.0)
    assert _xet_sau_on_dinh(td, DUNG, 20.0) is None
    assert td.xet(LECH, 30.0, 30.0) is None                    # da xong: khong xet lai


def test_lech_thi_gui_lai_toi_da_2_lan():
    td = TheoDoiDich()
    td.dich_rviz(DICH, 10.0)
    ds = _toi(td, [], b'a', 10.01, 20.0)
    t, gui = 20.0, 0
    for lan in range(SO_LAN_GUI_LAI + 1):
        kq = _xet_sau_on_dinh(td, LECH, t)
        if kq is None:
            break
        assert kq == pytest.approx(DICH)
        gui += 1
        ma = b'lai%d' % lan
        td.gui_lai(ma)
        t_nhan = t + CHO_ON_DINH_S + 0.15
        t += 10.0
        ds = _toi(td, ds, ma, t_nhan, t)
    assert gui == SO_LAN_GUI_LAI


def test_status_toi_truoc_goal_pose_van_bam():
    # bt_navigator nhan /goal_pose va bao status truoc khi kiem_dich nhan cung /goal_pose
    td = TheoDoiDich()
    td.trang_thai([(b'a', 10.01, DANG_CHAY)], 10.02)
    td.dich_rviz(DICH, 10.0)
    td.trang_thai([(b'a', 10.01, TOI)], 20.0)
    assert _xet_sau_on_dinh(td, LECH, 20.0) == pytest.approx(DICH)


@pytest.mark.parametrize('ket_thuc', [HUY, HONG])
def test_huy_hoac_that_bai_thi_thoi(ket_thuc):
    td = TheoDoiDich()
    td.dich_rviz(DICH, 10.0)
    td.trang_thai([(b'a', 10.01, DANG_CHAY)], 10.02)
    td.trang_thai([(b'a', 10.01, ket_thuc)], 15.0)
    td.trang_thai([(b'a', 10.01, TOI)], 16.0)                 # (khong the xay ra) van khong bam nua
    for t in (17.0, 18.5, 30.0):
        assert td.xet(LECH, t, t) is None


def test_dich_cua_app_khong_bam():
    # app_xe gui thang action (khong qua /goal_pose): kiem_dich khong biet dich -> khong gui lai
    td = TheoDoiDich()
    td.trang_thai([(b'app', 10.01, DANG_CHAY)], 10.02)
    td.trang_thai([(b'app', 10.01, TOI)], 20.0)
    for t in (20.5, 21.5, 25.0):
        assert td.xet(LECH, t, t) is None


def test_goal_cu_da_xong_khong_bi_nham():
    td = TheoDoiDich()
    cu = [(b'cu', 5.0, TOI)]
    td.trang_thai(cu, 9.0)
    td.dich_rviz(DICH, 10.0)                                  # goal cu (nhan truoc dich) khong phai dich nay
    for t in (11.0, 12.5):
        assert td.xet(LECH, t, t) is None
    _toi(td, cu, b'a', 10.01, 20.0)
    assert _xet_sau_on_dinh(td, LECH, 20.0) == pytest.approx(DICH)


def test_dich_rviz_moi_thay_dich_cu():
    td = TheoDoiDich()
    td.dich_rviz(DICH, 10.0)
    ds = [(b'a', 10.01, DANG_CHAY)]
    td.trang_thai(ds, 10.02)
    td.dich_rviz((0.5, 0.5, 1.0), 12.0)
    ds = [(b'a', 10.01, HONG)]                                # Nav2: dich moi de dich cu
    ds = _toi(td, ds, b'b', 12.01, 20.0)
    assert _xet_sau_on_dinh(td, LECH, 20.0) == pytest.approx((0.5, 0.5, 1.0))


def _share():
    from ament_index_python.packages import get_package_share_directory
    try:
        return get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')


def test_dan_duong_co_kiem_dich():
    from launch import LaunchContext
    f = os.path.join(_share(), 'launch', 'dan_duong.launch.py')
    spec = importlib.util.spec_from_file_location('dan_duong_launch', f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    m.nav2_theo_xe = lambda *a, **k: os.devnull               # khong ghi file tam cua Nav2
    c = LaunchContext()
    c.launch_configurations.update(ten='xe_kiem', ban_do=os.path.join(_share(), 'ban_do', 'phong_lop.yaml'), x='',
                                   y='', yaw='', sim='false', rviz='false', nav2_xe_that='')
    ds = m._tao(c)
    kd = [n for n in ds if getattr(n, 'node_executable', None) == 'kiem_dich']
    assert len(kd) == 1 and kd[0].node_package == 'xe_mecanum'
    ns = kd[0]._Node__node_namespace
    assert (ns if isinstance(ns, str) else ''.join(t.perform(c) for t in ns)) == 'xe_kiem'
    ts = kd[0]._Node__parameters[0]
    ts = {''.join(x.perform(c) for x in k): v for k, v in ts.items()}
    # launch_ros giu chuoi duoi dang yaml ('xe_kiem\n...\n')
    assert yaml.safe_load(''.join(x.perform(c) for x in ts['ten'])) == 'xe_kiem' and ts['use_sim_time'] is False


def test_rviz_dung_2d_goal_pose():
    # 2D Goal Pose phai phat /goal_pose (kiem_dich nghe duoc); GoalTool cua Nav2 gui thang action, kiem_dich khong thay
    with open(os.path.join(GOI, 'rviz', 'xe.rviz')) as f:
        r = yaml.safe_load(f)
    cong_cu = r['Visualization Manager']['Tools']
    lop = [c['Class'] for c in cong_cu]
    assert 'nav2_rviz_plugins/GoalTool' not in lop
    dat = [c for c in cong_cu if c['Class'] == 'rviz_default_plugins/SetGoal']
    assert len(dat) == 1 and dat[0]['Topic']['Value'] == '/goal_pose'
    assert dat[0]['Topic']['Reliability Policy'] == 'Reliable' and dat[0]['Topic']['Depth'] == 5
    assert any(p['Class'] == 'nav2_rviz_plugins/Navigation 2' for p in r['Panels'])


def test_bao_doi_muc_log_khong_chet():
    # xe7 08/11/2026: getattr(logger, muc)(...) cung MOT dong code luc info luc warn -> rclpy ValueError
    # 'Logger severity cannot be changed between calls' -> node kiem_dich chet sau dich dau tien
    import types
    import rclpy
    from xe_mecanum.kiem_dich import KiemDichNode
    ctx = rclpy.Context()
    ctx.init(domain_id=213)
    try:
        n = rclpy.create_node('thu_bao', context=ctx)
        gia = types.SimpleNamespace(theo=types.SimpleNamespace(bao='a'), get_logger=n.get_logger)
        for muc in ('info', 'warn', 'info', 'warn'):
            gia.theo.bao = 'bao %s' % muc
            KiemDichNode._bao(gia, muc)
            assert gia.theo.bao is None
        n.destroy_node()
    finally:
        ctx.shutdown()
