"""Node quan_ly_xe (chay cung the gioi tren MAY HOST): thay model xe moi trong Gazebo -> bat node ROS cua xe,
model bi xoa -> tat. Xe sinh/xoa bang lenh co san cua ros_gz_sim. Phan thuan. Can source ROS."""
import subprocess
import sys
import time

from xe_mecanum.quan_ly_xe import dung_nhom, la_xe_mecanum, ten_model, thay_doi, tim_ten_the_gioi


def test_ten_model_tu_gz_model_list():
    ra = '\nRequesting state for world [kho]...\n\nAvailable models:\n    - san\n    - vat_can\n    - xe1\n'
    assert ten_model(ra) == {'san', 'vat_can', 'xe1'}
    assert ten_model('No models in world [kho]\n') == set()


def test_gz_model_list_qua_han_la_khong_biet_chu_khong_phai_het_xe():
    # ~7 % lan goi, gz model --list qua han ma VAN exit 0, khong in danh sach (do 20/10/2026). Tin do la "khong con
    # xe nao" thi quan_ly_xe tat het node ROS cua moi xe roi 2 s sau bat lai: mat lenh, lidar ngat, pose_xe bat lai
    # TF that -> gay cay TF cua SLAM / Nav2 (gap 20/10/2026). Phai tra None = bo qua lan kiem nay.
    assert ten_model('\nService call to [/gazebo/worlds] timed out\n'
                     'Command failed when trying to get the world name of the running simulation.\n') is None
    assert ten_model('Requesting state for world [kho]...\nService call to [/world/kho/state] timed out\n') is None
    assert ten_model('') is None


def test_la_xe_mecanum_khi_co_du_4_khop_banh():
    co = 'Model: [12]\n  - Name: xe1\n' + ''.join('  - Joint [%d]\n    - Name: khop_banh_%d\n' % (i, i)
                                              for i in range(1, 5))
    assert la_xe_mecanum(co)
    assert not la_xe_mecanum('Model: [5]\n  - Name: vat_can\n  - Link [6]\n')
    # qua han (khong in Model:) -> None = hoi lai lan sau, KHONG ghi nho 'khong phai xe' mai mai
    assert la_xe_mecanum('Service call to [/world/kho/state] timed out\n') is None


def test_thay_doi_bat_xe_moi_tat_xe_mat():
    # dang noi {xe1, xe2}; Gazebo con {san, xe2, xe3} -> bat xe3 (neu la xe), tat xe1
    bat, tat = thay_doi({'xe1', 'xe2'}, {'san', 'xe2', 'xe3'}, da_biet_khong_phai_xe={'san'})
    assert (bat, tat) == ({'xe3'}, {'xe1'})


def test_tim_ten_the_gioi_tu_danh_sach_service():
    ds = ['/gazebo/resource_paths/get', '/world/kho_hang/create', '/world/kho_hang/remove', '/world/kho_hang/state']
    assert tim_ten_the_gioi(ds) == 'kho_hang'
    assert tim_ten_the_gioi(['/gazebo/worlds']) is None


def test_dung_nhom_song_song_ca_nhom_lo_sigint():
    lenh = [['sleep', '30'], ['bash', '-c', 'trap "" INT; sleep 30'], ['bash', '-c', 'trap "" INT; sleep 30']]
    ps = [subprocess.Popen(c, start_new_session=True) for c in lenh]
    time.sleep(0.3)
    t0 = time.monotonic()
    dung_nhom(ps, cho=1.0)
    assert time.monotonic() - t0 < 1.8
    for p in ps:
        assert p.wait(timeout=1) is not None


def _con_song(pid):
    try:
        with open('/proc/%d/stat' % pid) as f:
            return f.read().split(')')[-1].split()[0] != 'Z'
    except (FileNotFoundError, ProcessLookupError):
        return False


def test_node_xe_tu_dung_khi_quan_ly_xe_chet():
    # quan_ly_xe chet dot ngot (SIGKILL) van khong de node xe mo coi: tien trinh xe nhan SIGINT theo cha
    ma = ('import subprocess; from xe_mecanum.quan_ly_xe import _chet_theo_cha; '
          'p = subprocess.Popen(["sleep", "30"], preexec_fn=_chet_theo_cha, start_new_session=True); '
          'print(p.pid, flush=True)')
    pid = int(subprocess.run([sys.executable, '-c', ma], capture_output=True, text=True, check=True).stdout)
    het = time.monotonic() + 3
    while _con_song(pid) and time.monotonic() < het:
        time.sleep(0.05)
    assert not _con_song(pid)
