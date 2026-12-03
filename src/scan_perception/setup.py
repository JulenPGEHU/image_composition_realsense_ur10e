from setuptools import find_packages, setup

package_name = 'scan_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jpagalday',
    maintainer_email='jpagalday001@ikasle.ehu.eus',
    description='Captura de nubes en base_link (con TF) y fusión de varias capturas',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'cloud_acquisition = scan_perception.cloud_acquisition_node:main',
            'cloud_fusion = scan_perception.cloud_fusion_node:main',
        ],
    },
)
