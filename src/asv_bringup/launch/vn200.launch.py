"""Bring up the VN-200: robot description, driver and attitude_tf.

    ros2 launch asv_bringup vn200.launch.py                 # hardware on /dev/asv/vn200
    ros2 launch asv_bringup vn200.launch.py sim:=true       # fake VN-200, no hardware needed
    ros2 launch asv_bringup vn200.launch.py rviz:=true      # watch the hull roll and pitch

The driver and attitude_tf share one component container ("drivers" process in the
architecture) with intra-process communication, so 200 Hz IMU messages are handed over
without serialisation.
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

SIM_PORT = "/tmp/vn200_sim"


def rpy_to_matrix(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll): columns are the child axes expressed in the parent."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def antenna_offset_frd(ext):
    """Vector from the VN-200 to its GNSS antenna in the VN-200's own x-fwd/y-right/z-down axes.

    vn200_link is published FLU-aligned with the sensor's x-axis, so its FRD axes are
    (x, -y, -z) of vn200_link.
    """
    p_vn = ext["vn200_link"]["xyz"]
    p_ant = ext["vn200_gnss"]["xyz"]
    r = rpy_to_matrix(*ext["vn200_link"]["rpy"])
    d = [p_ant[i] - p_vn[i] for i in range(3)]
    d_flu = [sum(r[j][i] * d[j] for j in range(3)) for i in range(3)]  # R^T d
    return [float(d_flu[0]), float(-d_flu[1]), float(-d_flu[2])]


def launch_setup(context):
    sim = LaunchConfiguration("sim").perform(context).lower() == "true"
    rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"
    params = LaunchConfiguration("params").perform(context)
    ext_path = LaunchConfiguration("extrinsics").perform(context)
    port = SIM_PORT if sim else LaunchConfiguration("port").perform(context)

    with open(ext_path) as f:
        ext = yaml.safe_load(f)
    for key in ("vn200_link", "vn200_gnss"):
        if key not in ext:
            raise RuntimeError("%s is missing '%s'" % (ext_path, key))

    overrides = {"port": port}
    if ext.get("measured", False):
        overrides["gnss_antenna.manage"] = True
        overrides["gnss_antenna.offset_frd"] = antenna_offset_frd(ext)

    xacro_file = os.path.join(get_package_share_directory("asv_description"), "urdf", "asv.urdf.xacro")
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " extrinsics:=", ext_path]), value_type=str)

    actions = []
    if sim:
        sim_script = os.path.join(get_package_prefix("vn200_driver"), "lib", "vn200_driver", "vn200_sim.py")
        actions.append(ExecuteProcess(
            cmd=["python3", sim_script, "--link", SIM_PORT, "--quiet"], name="vn200_sim", output="screen"))

    if LaunchConfiguration("description").perform(context).lower() == "true":
        actions.append(Node(
            package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
            parameters=[{"robot_description": robot_description}], output="screen"))

    container = ComposableNodeContainer(
        name="drivers", namespace="", package="rclcpp_components", executable="component_container",
        composable_node_descriptions=[
            ComposableNode(
                package="vn200_driver", plugin="asv::Vn200Driver", name="vn200", namespace="vn200",
                parameters=[params, overrides], extra_arguments=[{"use_intra_process_comms": True}]),
            ComposableNode(
                package="attitude_tf", plugin="asv::AttitudeTf", name="attitude_tf",
                parameters=[params], extra_arguments=[{"use_intra_process_comms": True}]),
        ],
        output="screen")
    # In simulation give the fake device a moment to create its port.
    actions.append(TimerAction(period=1.0, actions=[container]) if sim else container)

    if rviz:
        rviz_cfg = os.path.join(get_package_share_directory("asv_bringup"), "rviz", "vn200.rviz")
        actions.append(Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg], output="log"))
    return actions


def generate_launch_description():
    bringup = get_package_share_directory("asv_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false", description="Use the fake VN-200"),
        DeclareLaunchArgument("rviz", default_value="false", description="Start RViz"),
        DeclareLaunchArgument("port", default_value="/dev/asv/vn200", description="Serial device"),
        DeclareLaunchArgument("description", default_value="true",
                              description="Start robot_state_publisher (false when another launch file does)"),
        DeclareLaunchArgument("params", default_value=os.path.join(bringup, "config", "boat", "vn200.yaml")),
        DeclareLaunchArgument("extrinsics",
                              default_value=os.path.join(bringup, "config", "boat", "extrinsics.yaml")),
        OpaqueFunction(function=launch_setup),
    ])
