import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'asv_console'


def tree(src, dst):
    """data_files entries for every file under src, keeping the folder layout under dst."""
    out = []
    for root, _, files in os.walk(src):
        if files:
            out.append((os.path.join(dst, os.path.relpath(root, src)), [os.path.join(root, f) for f in files]))
    return out


setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['web/*.*', 'web/views/*.js', 'web/widgets/*.js']},
    include_package_data=True,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ] + tree('asv_console/web', 'share/' + package_name + '/web'),
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=False,
    maintainer='Apon',
    maintainer_email='arkoach01@gmail.com',
    description='Operator console in any browser: camera, detections, chart, navigation, missions, '
                'parameters, processes, recording; with a control lease and the competition run lock.',
    license='TBD',
    entry_points={
        'console_scripts': [
            'console = asv_console.ros.console_node:main',
            'console_sim = asv_console.sim_main:main',
        ],
    },
)
