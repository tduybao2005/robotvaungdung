"""Danh sach xe sinh san (config/doi_xe.yaml) + kiem ten/vi tri. Can source ROS."""
import math
import os

from xe_mecanum.sinh_xe import doc_doi_xe, kiem_doi_xe

DOI_XE = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'doi_xe.yaml')


def test_doi_xe_mac_dinh_3_xe_hop_le_co_xe_xoay():
    ds = doc_doi_xe(DOI_XE)
    assert [x['ten'] for x in ds] == ['robot1', 'robot2', 'robot3']
    # kiem_gazebo can it nhat 1 xe da xoay de bat loi R(theta)
    assert any(abs(math.sin(x['theta'])) > 0.9 for x in ds)


def test_kiem_doi_xe_bat_loi():
    ok = {'ten': 'robot1', 'x': 0.0, 'y': 0.0, 'theta': 0.0}
    assert kiem_doi_xe([ok]) == []
    assert any('trung' in s for s in kiem_doi_xe([ok, dict(ok, y=1.0)]))
    assert any('robot-2' in s for s in kiem_doi_xe([ok, dict(ok, ten='robot-2', y=1.0)]))
    assert any('cach' in s for s in kiem_doi_xe([ok, dict(ok, ten='robot2', y=0.3)]))
