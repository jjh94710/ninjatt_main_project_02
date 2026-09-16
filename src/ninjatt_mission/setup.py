import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ninjatt_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ninjatt',
    maintainer_email='jjh94710@gmail.com',
    description='순찰 상태 머신, 소화기 제자리 판정, 점검 리포트',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_manager = ninjatt_mission.mission_manager_node:main',
            'inspector = ninjatt_mission.inspector_node:main',
            'facility_inspector = ninjatt_mission.facility_inspector_node:main',
            'point_teacher = ninjatt_mission.point_teacher_node:main',
            'waypoint_recorder = ninjatt_mission.waypoint_recorder:main',
            'waypoint_goto = ninjatt_mission.waypoint_goto:main',
        ],
    },
)
