from setuptools import setup
from glob import glob
import os

package_name = 'urc_gps_nav_bringup'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
        ['launch/bringup_gps_nav.launch.py','launch/mission_bringup_timer.launch.py']),
        (os.path.join('share', package_name, 'config'),['config/nav2_gps_params.yaml']),
        # BT XML 설치 (핵심)
        (os.path.join('share', package_name, 'behavior_trees'),glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mingu02-jj',
    maintainer_email='mingu3830@gmail.com',
    description='Nav2 bringup for GPS goals (lat/lon) with RL EKF localization.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gps_goal_sender = urc_gps_nav_bringup.gps_goal_sender:main',
        ],
    },
)
