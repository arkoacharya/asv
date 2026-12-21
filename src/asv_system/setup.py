from glob import glob

from setuptools import find_packages, setup

package_name = 'asv_system'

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
    description='Feature manager (on-demand features by lease), FeatureNode base, health and events.',
    license='TBD',
    entry_points={
        'console_scripts': [
            'feature_manager = asv_system.ros.feature_manager_node:main',
            'features = asv_system.ros.features_cli:main',
            'demo_feature = asv_system.ros.demo_feature:main',
        ],
    },
)
