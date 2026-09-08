import os

from setuptools import find_packages, setup

package_name = 'ninjatt_utils'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ninjatt',
    maintainer_email='jjh94710@gmail.com',
    description='경로/로그 공통 함수',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
