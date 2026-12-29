from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'piper_pbvs_ctrl'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.py')),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'PyYAML'],
    tests_require=['pytest'],
    zip_safe=False,
    maintainer='cc',
    maintainer_email='cc@example.com',
    description='PBVS pin-in-hole alignment controller for AgileX PiPER',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pbvs_live_bridge = piper_pbvs_ctrl.live_bridge:main',
            'pbvs_live_track = piper_pbvs_ctrl.live_track:main',
            'pbvs_live_vision = piper_pbvs_ctrl.live_vision:main',
            'pbvs_handeye_calib = piper_pbvs_ctrl.handeye_calib:main',
            'pbvs_node = piper_pbvs_ctrl.pbvs_node:main',
            'sim_plant_node = piper_pbvs_ctrl.sim_plant_node:main',
            'aruco_target_node = piper_pbvs_ctrl.aruco_target_node:main',
        ],
    },
)
