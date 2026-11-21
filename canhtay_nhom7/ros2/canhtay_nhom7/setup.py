import os
from glob import glob
from setuptools import setup

package_name = 'canhtay_nhom7'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.stl')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.json')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    # colcon chi chay pytest khi setup.py khai bao pytest la phu thuoc test (test_depend trong
    # package.xml KHONG du) - thieu dong nay colcon test chay unittest: 'NO TESTS RAN', exit 5.
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='ncd',
    maintainer_email='tranduybao7605.work@gmail.com',
    description='Canh tay nhom7 - URDF, Gazebo, toa do diem cuoi tu plugin Gazebo.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'tcp_gazebo = canhtay_nhom7.tcp_gazebo:main',
            'kiem_gazebo = canhtay_nhom7.kiem_gazebo:main',
            'cong_lenh = canhtay_nhom7.cong_lenh:main',
            'kiem_cong_lenh = canhtay_nhom7.kiem_cong_lenh:main',
            'kiem_gioi_han = canhtay_nhom7.kiem_gioi_han:main',
            've_2d = canhtay_nhom7.ve_2d:main',
            'kiem_ve_2d = canhtay_nhom7.kiem_ve_2d:main',
        ],
    },
)
