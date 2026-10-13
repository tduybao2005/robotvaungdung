"""URDF -> SDF de spawn vao Gazebo, gan gz:expressed_in="base_link" cho fdir1 cua 4 banh.

Vi sao: URDF chi chuyen duoc <fdir1> kieu cu (tag <gazebo reference>), va Gazebo hieu huong do theo
he cua chinh va cham BANH -> banh quay thi huong ma sat quay theo, xe khong chay kieu mecanum.
Thuoc tinh gz:expressed_in (rieng cua Gazebo, KHONG co trong chuan SDF nen URDF khong khai duoc) giu
huong theo than xe - mau chinh thuc: gz-sim8/worlds/mecanum_drive.sdf (fdir1 gz:expressed_in="chassis").
Kiem 13/10/2026: sdformat14 giu fdir1 trong <collision> cua banh, va ghi ca <fdir1>0 0 0</fdir1> mac
dinh cho base_link -> chi va va cham cua link banh_*.
"""
import xml.etree.ElementTree as ET

import sdformat14

GZ_NS = 'http://gazebosim.org/schema'
KHUNG = 'base_link'
# bat buoc: thieu dong nay ElementTree dat tien to 'ns0' -> Gazebo khong nhan ra gz:expressed_in
ET.register_namespace('gz', GZ_NS)


def urdf_sang_sdf(urdf, ma_sat_theo_than=True):
    """Chuoi URDF -> chuoi SDF. ma_sat_theo_than=False: giu nguyen fdir1 theo he banh - CHI de chay
    DOI CHUNG (sinh_xe.launch.py ma_sat_theo_than:=false), xe se chay sai."""
    goc = sdformat14.Root()
    goc.load_sdf_string(urdf)
    sdf = goc.to_string()
    if not ma_sat_theo_than:
        return sdf
    cay = ET.fromstring(sdf)
    model = cay.find('model')
    if model is None:
        raise RuntimeError('sdformat khong chuyen duoc URDF thanh <model>')
    n = 0
    for link in model.findall('link'):
        if link.get('name', '').startswith('banh_'):
            for f in link.findall('collision/surface/friction/ode/fdir1'):
                f.set('{%s}expressed_in' % GZ_NS, KHUNG)
                n += 1
    if n != 4:
        raise RuntimeError('can dung 4 fdir1 cua banh_1..4, thay %d' % n)
    return ET.tostring(cay, encoding='unicode')
