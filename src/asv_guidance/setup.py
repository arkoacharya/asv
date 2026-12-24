from glob import glob

from setuptools import find_packages, setup

package_name = 'asv_guidance'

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
    description='Reference generator: position hold, path following with automatic heading lock (T-407, F-41); task CLI.',
    license='TBD',
    entry_points={'console_scripts': ['reference_generator = asv_guidance.ros.reference_generator_node:main', 'task = asv_guidance.ros.task_cli:main',
                                      'auto_hold = asv_guidance.ros.auto_hold_node:main']},
)
