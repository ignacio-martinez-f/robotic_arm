from setuptools import find_packages, setup
from glob import glob

package_name = 'my_robot_controller_v2'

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
    description='NEMA23 digital twin V2 — refactor con services/actions',
    license='TODO: License declaration',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'nema_gui     = my_robot_controller_v2.nema_gui_node:main',
            'xephyr_resize = my_robot_controller_v2.xephyr_resize:main',
            'motion_controller = my_robot_controller_v2.motion_controller_node:main',
            'input_router     = my_robot_controller_v2.input_router_node:main',
            'system_watchdog  = my_robot_controller_v2.system_watchdog_node:main',
            'system_config    = my_robot_controller_v2.system_config_node:main',
        ],
    },
)
