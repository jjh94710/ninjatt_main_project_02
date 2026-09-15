import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ninjatt_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # (os.path.join('share', package_name, 'models'), glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ninjatt',
    maintainer_email='jjh94710@gmail.com',
    description='YOLO 검출 + Depth/TF 기반 3D 좌표 추정',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'yolo_detector = ninjatt_vision.yolo_detector_node:main',
            'dataset_capture = ninjatt_vision.dataset_capture:main',
            'split_dataset = ninjatt_vision.split_dataset:main',
            # 'elevator_exit_tf = ninjatt_vision.elevator_exit_tf_node:main',
        ],
    },
)
