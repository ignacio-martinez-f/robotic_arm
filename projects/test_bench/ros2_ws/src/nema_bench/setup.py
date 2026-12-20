# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

from setuptools import find_packages, setup
from glob import glob

package_name = 'nema_bench'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf',   glob('urdf/*.urdf')),
        ('share/' + package_name + '/rviz',   glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ignacio-martinez',
    maintainer_email='you@example.com',
    description='NEMA23 single-motor test bench: ROS2 control nodes for the digital twin',
    license='PolyForm-Noncommercial-1.0.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'nema_gui     = nema_bench.nema_gui_node:main',
            'xephyr_resize = nema_bench.xephyr_resize:main',
            'motion_controller = nema_bench.motion_controller_node:main',
            'input_router     = nema_bench.input_router_node:main',
            'system_watchdog  = nema_bench.system_watchdog_node:main',
            'system_config    = nema_bench.system_config_node:main',
        ],
    },
)
