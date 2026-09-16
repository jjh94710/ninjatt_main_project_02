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
        # models/ 에는 파일만 설치한다. 하위 폴더(예: SavedModel 디렉터리)가 섞이면
        # data_files 가 폴더를 파일로 복사하려다 빌드가 실패한다.
        # 이 줄이 빠지면 vision.launch.py 기본 모델(ninjatt_yolo11n.engine)도 설치되지 않는다.
        (os.path.join('share', package_name, 'models'),
         [f for f in glob('models/*') if os.path.isfile(f)]),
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
            'elevator_exit_detector = ninjatt_vision.elevator_exit_detector_node:main',
            # 'elevator_exit_tf = ninjatt_vision.elevator_exit_tf_node:main',
        ],
    },
)
