import os
from glob import glob
from setuptools import setup

package_name = 'xe_mecanum'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro') + glob('urdf/*.sdf')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.stl')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'ban_do'), glob('ban_do/*')),
    ],
    install_requires=['setuptools'],
    # colcon chi chay pytest khi setup.py khai pytest la phu thuoc test (xem canhtay_nhom7/setup.py)
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='ncd',
    maintainer_email='tranduybao7605.work@gmail.com',
    description='Xe mecanum 4 banh - URDF, dong hoc Swedish, Gazebo the gioi + nhieu xe.',
    license='MIT',
    entry_points={'console_scripts': ['nut_xe = xe_mecanum.nut_xe:main',
                                      'kiem_gazebo = xe_mecanum.kiem_gazebo:main',
                                      'quan_ly_xe = xe_mecanum.quan_ly_xe:main',
                                      'pose_xe = xe_mecanum.pose_xe:main',
                                      'cau_phi_d = xe_mecanum.cau_phi_d:main',
                                      'lidar_xe = xe_mecanum.lidar_xe:main',
                                      'doi_xung = xe_mecanum.doi_xung:main',
                                      'tu_dinh_vi = xe_mecanum.tu_dinh_vi:main',
                                      'toa_do_xe = xe_mecanum.toa_do_xe:main',
                                      'app_xe = xe_mecanum.app_xe:main',
                                      'kiem_dich = xe_mecanum.kiem_dich:main',
                                      'chon_diem = xe_mecanum.chon_diem:main']},
)
