"""The same graph as boat.launch.py, on simulators (no hardware).

    ros2 launch asv_bringup sim.launch.py
    ros2 launch asv_bringup sim.launch.py demo:=true console:=false

Sensor simulators speak the real protocols (driver pattern); the feature manager runs with
profile sim (implemented or better may run). The 3-DOF boat simulator (F-30) joins here.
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
        DeclareLaunchArgument("console", default_value="true"),
        DeclareLaunchArgument("demo", default_value="false"),
        DeclareLaunchArgument("pixhawk", default_value="false"),
        inc("sensors.launch.py", sim="true", pixhawk=LaunchConfiguration("pixhawk")),
        inc("control.launch.py", sim="true"),
        inc("system.launch.py", profile="sim", demo=LaunchConfiguration("demo")),
        inc("console.launch.py", IfCondition(LaunchConfiguration("console"))),
    ])
