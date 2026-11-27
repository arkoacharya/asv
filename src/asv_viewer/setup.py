from setuptools import find_packages, setup

package_name = 'asv_viewer'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Apon',
    maintainer_email='arkoach01@gmail.com',
    description='Live viewer in any browser: colour, depth readout under the cursor, camera health.',
    license='TBD',
    entry_points={
        'console_scripts': [
            'web_viewer = asv_viewer.ros.web_viewer_node:main',
        ],
    },
)
