"""Control and guidance feature nodes (F-01 Hold-Fast, T-407 + F-41 heading lock), idle.

    ros2 launch asv_bringup control.launch.py               # boat: shadow mode (config/boat/control.yaml)
    ros2 launch asv_bringup control.launch.py sim:=true     # + the boat simulator (config/sim/control.yaml)

The nodes come up unconfigured; the feature manager configures them at boot and activates
them only while a task holds `hold_fast` / `guidance` (D-022). Try it:
    ros2 run asv_guidance task hold --duration 30
    ros2 run asv_guidance task path --square 20
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    sim = LaunchConfiguration("sim").perform(context).lower() in ("1", "true", "yes")
    cfg = os.path.join(get_package_share_directory("asv_bringup"), "config", "sim" if sim else "boat", "control.yaml")
    out = [
        Node(package="asv_control", executable="dp_controller", name="dp_controller", namespace="control",
             output="screen", parameters=[cfg], respawn=True, respawn_delay=2.0),
        Node(package="asv_guidance", executable="reference_generator", name="reference_generator",
             namespace="guidance", output="screen", parameters=[cfg], respawn=True, respawn_delay=2.0),
    ]
    if sim:
        out.append(Node(package="asv_sim", executable="boat_sim", name="boat", namespace="sim", output="screen",
                        parameters=[cfg]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false"),
        OpaqueFunction(function=_nodes),
    ])
