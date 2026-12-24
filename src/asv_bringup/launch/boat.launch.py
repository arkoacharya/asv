"""Everything for a run on the real boat.

    ros2 launch asv_bringup boat.launch.py                 # sensors, position + heading, feature manager (boat), console
    ros2 launch asv_bringup boat.launch.py pixhawk:=true   # + MAVROS link

Proven-only (C-007) is enforced twice: this file starts drivers and the operator tools, and
the feature manager (profile boat) activates nothing below bench-verified, whatever a mission
asks for (D-022). Layer launch files with feature nodes are added here as each layer exists;
their nodes start idle and run only while a task holds them.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    d = os.path.join(get_package_share_directory("asv_bringup"), "launch")

    def inc(name, cond=None, **args):
        # scoped: an included file's arguments (the sensors' "port" and "params") must not leak
        # into the next include; they did, and the console got port /dev/asv/vn200 (E-034)
        return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(d, name)),
                                                     launch_arguments=args.items())],
                           scoped=True, condition=cond)

    return LaunchDescription([
        DeclareLaunchArgument("pixhawk", default_value="false"),
        DeclareLaunchArgument("console", default_value="true"),
        DeclareLaunchArgument("profile", default_value="boat"),
        inc("sensors.launch.py", sim="false", pixhawk=LaunchConfiguration("pixhawk")),
        inc("localization.launch.py"),
        inc("control.launch.py", sim="false"),
        inc("system.launch.py", profile=LaunchConfiguration("profile")),
        inc("console.launch.py", IfCondition(LaunchConfiguration("console"))),
    ])
