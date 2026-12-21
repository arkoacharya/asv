"""The feature manager (asv_system, D-022), and optionally the demo features.

    ros2 launch asv_bringup system.launch.py                       # profile bench
    ros2 launch asv_bringup system.launch.py profile:=boat         # proven-only (C-007)
    ros2 launch asv_bringup system.launch.py profile:=sim demo:=true
    ros2 run asv_system features status                            # what runs, and why
    ros2 run asv_system features hold demo_consumer                # a task holding a feature

Feature nodes themselves are started by the launch file of their layer, idle (configured or
unconfigured); the manager activates them only while a task holds a lease on them.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    registry = os.path.join(get_package_share_directory("asv_bringup"), "config", "features.yaml")
    demo = IfCondition(LaunchConfiguration("demo"))
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="bench", description="boat | bench | sim"),
        DeclareLaunchArgument("registry", default_value=registry),
        DeclareLaunchArgument("demo", default_value="false", description="start the two demo features"),
        Node(package="asv_system", executable="feature_manager", name="feature_manager", namespace="system",
             output="screen", respawn=True, respawn_delay=2.0,
             parameters=[{"profile": LaunchConfiguration("profile"),
                          "registry_file": LaunchConfiguration("registry")}]),
        Node(package="asv_system", executable="demo_feature", name="sensor", namespace="demo",
             output="screen", parameters=[{"role": "sensor"}], condition=demo),
        Node(package="asv_system", executable="demo_feature", name="consumer", namespace="demo",
             output="screen", parameters=[{"role": "consumer"}], condition=demo),
    ])
