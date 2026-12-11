import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ridgeback_navigation'

setup(
    name=package_name,
    version='0.0.0',

    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.xml')
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='rokey',
    maintainer_email='gy00014@naver.com',

    description='Ridgeback Multi-Robot Navigation System',
    license='Apache-2.0',

    extras_require={
        'test': ['pytest'],
    },

    entry_points={
        'console_scripts': [
            'r01_precision = ridgeback_navigation.r01_precision:main',
            'pitch_monitor_node = ridgeback_navigation.pitch_monitor_node:main',
            'sensor_monitor_node = ridgeback_navigation.sensor_monitor_node:main',
            'path_share_node = ridgeback_navigation.path_share_node:main',
            'navigation_test_node = ridgeback_navigation.navigation_test_node:main',
            'robot_state_node = ridgeback_navigation.robot_state_node:main',
        ],
    },
)
