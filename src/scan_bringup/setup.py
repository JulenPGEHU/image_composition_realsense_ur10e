from glob import glob

from setuptools import find_packages, setup

package_name = 'scan_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Carpetas que se instalan en share/scan_bringup (los launch las buscan ahí)
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/data', glob('data/*.p[cl][dy]')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jpagalday',
    maintainer_email='jpagalday001@ikasle.ehu.eus',
    description='Launch del escaneo, poses, calibración hand-eye y cámara falsa',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
