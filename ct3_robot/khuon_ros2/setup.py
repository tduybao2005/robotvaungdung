import os
from glob import glob
from setuptools import setup

package_name = '@GOI@'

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
    # colcon chi chay pytest khi setup.py khai bao pytest la phu thuoc test (bay canhtay_nhom7 #5)
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='ncd',
    maintainer_email='tranduybao7605.work@gmail.com',
    description='Canh tay CT3 @GOI@ - URDF tu STEP, Gazebo, cong lenh, toa do diem cuoi tu plugin Gazebo.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'tcp_gazebo = @GOI@.tcp_gazebo:main',
            'cong_lenh = @GOI@.cong_lenh:main',
            'kiem_gazebo = @GOI@.kiem_gazebo:main',
            'kiem_cong_lenh = @GOI@.kiem_cong_lenh:main',
            'kiem_gioi_han = @GOI@.kiem_gioi_han:main',
        ],
    },
)
