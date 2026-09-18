import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'canhtay_arm'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'meshes', 'kit'), glob('meshes/kit/*.stl')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ncd',
    maintainer_email='ncongduy.enerteam@gmail.com',
    description='Canh tay 6 khop v2: URDF theo Modified DH, Gazebo + ros2_control, node FK/IK',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bang_khop = canhtay_arm.bang_khop:main',
            'fk_node = canhtay_arm.fk_node:main',
            'ik_node = canhtay_arm.ik_node:main',
            've_hinh = canhtay_arm.ve_hinh:main',
        ],
    },
)
