import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ninjatt_audio'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'sounds'), glob('sounds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ninjatt',
    maintainer_email='jjh94710@gmail.com',
    description='음성 안내 / 효과음 재생',
    license='Apache-2.0',
    entry_points={'console_scripts': ['audio = ninjatt_audio.audio_node:main']},
)
