"""Control and guidance feature nodes (F-01 Hold-Fast, T-407 + F-41 heading lock), idle.

    ros2 launch asv_bringup control.launch.py               # boat: shadow mode (config/boat/control.yaml)
    ros2 launch asv_bringup control.launch.py sim:=true     # + the boat simulator (config/sim/control.yaml)

On the boat `/control/actuator_gate` (T-203) starts too: the only writer of /mavros/rc/override.
The nodes come up unconfigured; the feature manager configures them at boot and activates
them only while a task holds `hold_fast` / `guidance` (D-022). `/guidance/auto_hold` (T-412) is
a boot feature that takes station_keep itself whenever the boat should be still and no task moves
it (on in sim, off on the boat while the controller is in shadow). Try it:
    ros2 run asv_guidance task hold --duration 30
    ros2 run asv_guidance task path --square 20
    ros2 run asv_guidance task auto-hold status | on | off

Argument auto_hold:=true|false overrides the config's `enabled`.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    sim = LaunchConfiguration("sim").perform(context).lower() in ("1", "true", "yes")
    auto = LaunchConfiguration("auto_hold").perform(context).lower()
    cfg = os.path.join(get_package_share_directory("asv_bringup"), "config", "sim" if sim else "boat", "control.yaml")
    out = [
        Node(package="asv_control", executable="dp_controller", name="dp_controller", namespace="control",
             output="screen", parameters=[cfg], respawn=True, respawn_delay=2.0),
        Node(package="asv_guidance", executable="reference_generator", name="reference_generator",
             namespace="guidance", output="screen", parameters=[cfg], respawn=True, respawn_delay=2.0),
        Node(package="asv_guidance", executable="auto_hold", name="auto_hold", namespace="guidance",
             output="screen", respawn=True, respawn_delay=2.0,
             parameters=[cfg] + ([{"enabled": auto in ("1", "true", "yes")}] if auto in ("1", "true", "yes", "0", "false", "no") else [])),
    ]
    if not sim:      # in sim the boat simulator takes /control/command itself
        out.append(Node(package="asv_control", executable="actuator_gate", name="actuator_gate", namespace="control",
                        output="screen", parameters=[cfg], respawn=True, respawn_delay=1.0))
    if sim:
        out.append(Node(package="asv_sim", executable="boat_sim", name="boat", namespace="sim", output="screen",
                        parameters=[cfg]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("auto_hold", default_value="", description="true|false: override auto-hold's enabled"),
        OpaqueFunction(function=_nodes),
    ])
