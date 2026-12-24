"""Pixhawk link + actuator gate, nothing else needed: bench tests of driving (T-203, T-208).

    ros2 launch asv_bringup gate.launch.py
    ros2 run asv_control gate status            # in a second terminal; then engage and nudge

Starts MAVROS, the control nodes (the controller stays in shadow) and the feature manager in
profile bench. No sensors: the manager reports them as missing, which is fine here.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    d = os.path.join(get_package_share_directory("asv_bringup"), "launch")

    def inc(name, **args):
        return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(d, name)),
                                                     launch_arguments=args.items())], scoped=True)      # E-034

    return LaunchDescription([
        DeclareLaunchArgument("fcu_url", default_value="", description="override the Pixhawk URL (SITL: tcp://127.0.0.1:5760)"),
        inc("mavros.launch.py", fcu_url=LaunchConfiguration("fcu_url")),
        inc("control.launch.py", sim="false", auto_hold="false"),
        inc("system.launch.py", profile="bench"),
    ])
