import os
from glob import glob
from setuptools import setup

package_name = 'xe_that'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.xml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='ncd',
    maintainer_email='tranduybao7605.work@gmail.com',
    description='Xe mecanum that: Pi 4 + L298N, cung giao dien topic voi mo phong xe_mecanum.',
    license='MIT',
    entry_points={'console_scripts': ['nut_xe_that = xe_that.nut_xe_that:main',
                                       'loc_lidar = xe_that.loc_lidar:main']},
)
