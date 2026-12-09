from setuptools import find_packages, setup

import os
from glob import glob

package_name = 'px4_flight_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'scripts'),
            glob(os.path.join('scripts', '*.sh'))
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pi Thanacha Choopojcharoen',
    maintainer_email='thanachachoo@gmail.com',
    description=(
        'PX4 Offboard flight-mode manager: arming, takeoff/landing '
        'sequencing, and the FMU offboard-command interface for the '
        'modular flight control stack.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'flight_manager = px4_flight_manager.flight_manager_node:main',
            'baro_hover = px4_flight_manager.baro_hover_node:main',
            'arm_disarm = px4_flight_manager.arm_disarm_node:main',
            'position_hover = px4_flight_manager.position_hover_node:main',
            'mocap_to_px4 = px4_flight_manager.mocap_to_px4_node:main',
        ],
    },
)
