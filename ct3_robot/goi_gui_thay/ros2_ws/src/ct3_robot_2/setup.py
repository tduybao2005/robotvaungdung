import os
from glob import glob
from setuptools import setup

package_name = 'ct3_robot_2'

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
    description='Canh tay CT3 ct3_robot_2 - URDF tu STEP, Gazebo, cong lenh, toa do diem cuoi tu plugin Gazebo.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'tcp_gazebo = ct3_robot_2.tcp_gazebo:main',
            'cong_lenh = ct3_robot_2.cong_lenh:main',
            'kiem_gazebo = ct3_robot_2.kiem_gazebo:main',
            'kiem_cong_lenh = ct3_robot_2.kiem_cong_lenh:main',
            'kiem_gioi_han = ct3_robot_2.kiem_gioi_han:main',
        ],
    },
)
