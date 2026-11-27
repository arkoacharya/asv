from glob import glob

from setuptools import setup

package_name = "oak_tools"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Apon",
    maintainer_email="arkoach01@gmail.com",
    description="OAK-D LR probe, monitor, horizon-aware exposure and simulator",
    license="Apache-2.0",
    tests_require=["pytest"],
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "oak_probe = oak_tools.probe:main",
            "camera_monitor = oak_tools.camera_monitor:main",
            "horizon_ae = oak_tools.horizon_ae:main",
            "fake_oak = oak_tools.fake_oak:main",
        ],
    },
)
