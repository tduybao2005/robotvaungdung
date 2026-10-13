"""URDF -> SDF + gz:expressed_in. Can colcon build ($(find xe_mecanum)) va sdformat14."""
import os
import xml.etree.ElementTree as ET

import pytest
import xacro

from xe_mecanum import hinh_hoc as hh
from xe_mecanum.sdf_gazebo import GZ_NS, urdf_sang_sdf

TS = hh.doc()
EXPR = '{%s}expressed_in' % GZ_NS


def _urdf(ten='robot1'):
    from ament_index_python.packages import get_package_share_directory
    try:
        pkg = get_package_share_directory('xe_mecanum')
    except Exception:
        pytest.skip('chua colcon build xe_mecanum')
    return xacro.process_file(os.path.join(pkg, 'urdf', 'xe_mecanum.urdf.xacro'),
                              mappings={'use_gazebo': 'true', 'ten': ten}).toxml()


def _links(sdf):
    return {l.get('name'): l for l in ET.fromstring(sdf).find('model').findall('link')}


def test_fdir1_banh_gan_expressed_in_base_link():
    links = _links(urdf_sang_sdf(_urdf()))
    for so in hh.BANH:
        ode = links['banh_%d' % so].find('collision/surface/friction/ode')
        f = ode.find('fdir1')
        assert f.get(EXPR) == 'base_link', so
        assert tuple(float(v) for v in f.text.split()) == hh.fdir1(hh.loai(TS, so))
        assert float(ode.find('mu').text) == 1.0 and float(ode.find('mu2').text) == 0.0


def test_tien_to_gz_nguyen_van():
    # Gazebo tim dung chuoi "gz:expressed_in" - ElementTree ma dat tien to ns0 la mat tac dung
    sdf = urdf_sang_sdf(_urdf())
    assert sdf.count('gz:expressed_in="base_link"') == 4
    assert 'xmlns:gz="%s"' % GZ_NS in sdf and 'ns0:' not in sdf


def test_khong_dung_vao_base_link():
    for f in _links(urdf_sang_sdf(_urdf()))['base_link'].iter('fdir1'):
        assert f.get(EXPR) is None


def test_doi_chung_giu_nguyen_fdir1():
    links = _links(urdf_sang_sdf(_urdf(), ma_sat_theo_than=False))
    assert links['banh_1'].find('collision/surface/friction/ode/fdir1').get(EXPR) is None


def test_sdf_doc_lai_duoc_va_giu_plugin_khop_mesh():
    import sdformat14
    sdf = urdf_sang_sdf(_urdf())
    sdformat14.Root().load_sdf_string(sdf)          # SDF hong -> nem exception
    m = ET.fromstring(sdf).find('model')
    ten = [p.get('filename') for p in m.findall('plugin')]
    assert ten.count('gz-sim-joint-controller-system') == 4
    assert 'gz-sim-joint-state-publisher-system' in ten and 'gz-sim-odometry-publisher-system' in ten
    assert sorted(j.get('name') for j in m.findall('joint')) == ['khop_banh_%d' % i for i in range(1, 5)]
    uri = [u.text for u in m.iter('uri')]
    assert any(u.endswith('xe_mecanum/meshes/banh_A.stl') for u in uri), uri
