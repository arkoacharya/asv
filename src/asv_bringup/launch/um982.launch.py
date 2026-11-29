"""Bring up the UM982: robot description and driver.

    ros2 launch asv_bringup um982.launch.py                 # hardware on /dev/asv/um982
    ros2 launch asv_bringup um982.launch.py sim:=true       # fake UM982, no hardware needed

The driver runs as its own process (um982_node) and is respawned if it dies: at 10 Hz it gains
nothing from sharing a container, and a crash elsewhere cannot take the heading with it
(docs/sensors/um982.md, "Process").

The baseline length for the heading check comes from extrinsics.yaml (distance between
gnss_main and gnss_aux), and only once those two entries are measured.
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIM_PORT = "/tmp/um982_sim"


def baseline(ext):
    """(length in metres, measured?) of the ANT1 -> ANT2 baseline from extrinsics.yaml."""
    a, b = ext["gnss_main"]["xyz"], ext["gnss_aux"]["xyz"]
    length = math.sqrt(sum((b[i] - a[i]) ** 2 for i in range(3)))
    measured = all(ext[k].get("measured", ext.get("measured", False)) for k in ("gnss_main", "gnss_aux"))
    return length, measured


def launch_setup(context):
    sim = LaunchConfiguration("sim").perform(context).lower() == "true"
    params = LaunchConfiguration("params").perform(context)
    ext_path = LaunchConfiguration("extrinsics").perform(context)
    port = SIM_PORT if sim else LaunchConfiguration("port").perform(context)

    with open(ext_path) as f:
        ext = yaml.safe_load(f)
    for key in ("gnss_main", "gnss_aux"):
        if key not in ext:
            raise RuntimeError("%s is missing '%s' (the UM982 antenna positions)" % (ext_path, key))
    length, measured = baseline(ext)

    actions = []
    overrides = {"port": port}
    if measured or sim:
        overrides["baseline_m"] = float(length)
        actions.append(LogInfo(msg="UM982 baseline %.3f m from %s%s" % (
            length, os.path.basename(ext_path), "" if measured else " (placeholder, simulation)")))
    else:
        actions.append(LogInfo(msg="UM982: gnss_main/gnss_aux not measured in %s: heading will not be valid "
                                   "until they are (C-005)" % os.path.basename(ext_path)))

    if sim:
        sim_script = os.path.join(get_package_prefix("um982_driver"), "lib", "um982_driver", "um982_sim.py")
        actions.append(ExecuteProcess(
            cmd=["python3", sim_script, "--link", SIM_PORT, "--baseline", "%.4f" % length, "--quiet"],
            name="um982_sim", output="screen"))

    if LaunchConfiguration("description").perform(context).lower() == "true":
        xacro_file = os.path.join(get_package_share_directory("asv_description"), "urdf", "asv.urdf.xacro")
        actions.append(Node(
            package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(
                Command(["xacro ", xacro_file, " extrinsics:=", ext_path]), value_type=str)}],
            output="screen"))

    driver = Node(package="um982_driver", executable="um982_node", name="um982", namespace="um982",
                  parameters=[params, overrides], respawn=True, respawn_delay=2.0, output="screen")
    actions.append(TimerAction(period=1.0, actions=[driver]) if sim else driver)
    return actions


def generate_launch_description():
    bringup = get_package_share_directory("asv_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false", description="Use the fake UM982"),
        DeclareLaunchArgument("port", default_value="/dev/asv/um982", description="Serial device"),
        DeclareLaunchArgument("description", default_value="true",
                              description="Start robot_state_publisher (false when another launch file does)"),
        DeclareLaunchArgument("params", default_value=os.path.join(bringup, "config", "boat", "um982.yaml")),
        DeclareLaunchArgument("extrinsics",
                              default_value=os.path.join(bringup, "config", "boat", "extrinsics.yaml")),
        OpaqueFunction(function=launch_setup),
    ])
