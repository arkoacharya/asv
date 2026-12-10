"""All integrated sensors with one robot description.

    ros2 launch asv_bringup sensors.launch.py                 # hardware
    ros2 launch asv_bringup sensors.launch.py sim:=true rviz:=true
    ros2 launch asv_bringup sensors.launch.py pixhawk:=true    # + MAVROS link (mavros.launch.py)

In simulation the VN-200 simulator's wave motion drives attitude_tf, so the fake camera's
horizon (and horizon_ae's exposure band) rock with the same waves the IMU reports.
Sensors are added here as they are integrated (Mid-360 next). The Pixhawk link is opt-in
(pixhawk:=true) until it is bench-verified: with sim:=true it needs pymavlink for pixhawk_sim.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = get_package_share_directory("asv_bringup")
    launch_dir = os.path.join(bringup, "launch")
    xacro_file = os.path.join(get_package_share_directory("asv_description"), "urdf", "asv.urdf.xacro")
    sim = LaunchConfiguration("sim")
    extrinsics = LaunchConfiguration("extrinsics")

    def include(name, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments=dict(args, sim=sim, extrinsics=extrinsics, description="false").items())

    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("extrinsics", default_value=os.path.join(bringup, "config", "boat", "extrinsics.yaml")),
        DeclareLaunchArgument("pixhawk", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(
                 Command(["xacro ", xacro_file, " extrinsics:=", extrinsics]), value_type=str)}],
             output="screen"),
        include("vn200.launch.py"),
        include("um982.launch.py"),
        include("oak.launch.py", sim_attitude="external", rviz=LaunchConfiguration("rviz")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "mavros.launch.py")),
            launch_arguments={"sim": sim}.items(), condition=IfCondition(LaunchConfiguration("pixhawk"))),
    ])
