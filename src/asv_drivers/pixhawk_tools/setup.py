from setuptools import setup

package_name = "pixhawk_tools"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name, package_name + ".core", package_name + ".ros"],
    package_data={package_name: ["control_switch.lua"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Apon",
    maintainer_email="arkoach01@gmail.com",
    description="Pixhawk link probe, monitor and simulator (T-105)",
    license="Apache-2.0",
    tests_require=["pytest"],
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "pixhawk_probe = pixhawk_tools.probe:main",
            "pixhawk_monitor = pixhawk_tools.ros.monitor_node:main",
            "pixhawk_sim = pixhawk_tools.sim:main",
            "pixhawk_relay = pixhawk_tools.relay:main",
            "control_switch = pixhawk_tools.control_switch:main",
        ],
    },
)
