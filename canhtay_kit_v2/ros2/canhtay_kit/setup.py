import os
from glob import glob
from setuptools import setup

package_name = 'canhtay_kit'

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
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ncd',
    maintainer_email='tranduybao7605.work@gmail.com',
    description='Canh tay 6 DOF dung tu file CAD that cua kit.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bang_khop = canhtay_kit.bang_khop:main',
            'tcp_pose = canhtay_kit.tcp_pose:main',
            'cong_lenh = canhtay_kit.cong_lenh:main',
            'kiem_cong_lenh = canhtay_kit.kiem_cong_lenh:main',
            'kiem_gioi_han = canhtay_kit.kiem_gioi_han:main',
            've_2d = canhtay_kit.ve_2d:main',
            'kiem_ve_2d = canhtay_kit.kiem_ve_2d:main',
        ],
    },
)
