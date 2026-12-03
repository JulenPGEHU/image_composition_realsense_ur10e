from setuptools import find_packages, setup

package_name = 'scan_orchestrator'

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
    description='Recorre las poses de escaneo con MoveIt y pide una captura en cada una',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'scan_orchestrator = scan_orchestrator.orchestrator_node:main',
            'operator_console = scan_orchestrator.operator_console:main',
        ],
    },
)
