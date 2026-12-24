"""Position and heading: source selection, fallback, and the one solution everything reads (T-301).

    ros2 launch asv_bringup localization.launch.py        # next to vn200.launch.py / um982.launch.py
    ros2 topic echo /localization/navigation --once       # which sensor is in use, and why

boat.launch.py includes it. The simulated stack (sim.launch.py) does not: there the boat
simulator publishes the same topics.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    boat = os.path.join(get_package_share_directory("asv_bringup"), "config", "boat")
    return LaunchDescription([
        DeclareLaunchArgument("navigation_params", default_value=os.path.join(boat, "navigation.yaml")),
        DeclareLaunchArgument("extrinsics", default_value=os.path.join(boat, "extrinsics.yaml")),
        Node(package="asv_localization", executable="navigation", name="navigation", namespace="localization",
             output="screen", respawn=True, respawn_delay=1.0,
             parameters=[LaunchConfiguration("navigation_params"), {"extrinsics_file": LaunchConfiguration("extrinsics")}]),
    ])
