from glob import glob

from setuptools import find_packages, setup

package_name = 'asv_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Apon',
    maintainer_email='arkoach01@gmail.com',
    description='DP controller (F-01, /control/dp_controller) and actuator gate (T-203, /control/actuator_gate).',
    license='TBD',
    entry_points={'console_scripts': [
        'dp_controller = asv_control.ros.dp_controller_node:main',
        'actuator_gate = asv_control.ros.actuator_gate_node:main',
        'gate = asv_control.ros.gate_cli:main',
    ]},
)
