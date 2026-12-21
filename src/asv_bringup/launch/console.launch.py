"""The operator console (asv_console, T-112): http://<jetson-ip>:8090 in any browser.

    ros2 launch asv_bringup console.launch.py                    # on the boat, with the stack
    ros2 launch asv_bringup console.launch.py decoder:=true      # + a decoder node for OTHER tools; the
                                                                 # console decodes the camera's H.265 itself
    ros2 launch asv_bringup console.launch.py competition:=true  # start in competition mode

It only watches the ROS graph and calls services and the mission action when the operator
holds control; it never drives the thrusters. Start it early: it can start the rest of the
stack from its System view (asv_console/config/processes.yaml). The console's own simulator
(no ROS, no hardware) is `ros2 run asv_console console_sim`.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("asv_console"), "config", "console.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=cfg),
        DeclareLaunchArgument("port", default_value="8090"),
        DeclareLaunchArgument("competition", default_value="false"),
        DeclareLaunchArgument("decoder", default_value="false",
                              description="Also run an image_transport decoder node (for other tools; the console decodes the camera's H.265 itself)"),
        Node(package="asv_console", executable="console", name="console", output="screen",
             parameters=[LaunchConfiguration("params"),
                         {"port": ParameterValue(LaunchConfiguration("port"), value_type=int),
                          "competition_mode": ParameterValue(LaunchConfiguration("competition"), value_type=bool)}],
             respawn=True, respawn_delay=2.0),
        Node(package="image_transport", executable="republish", name="oak_rgb_decoder", output="log",
             condition=IfCondition(LaunchConfiguration("decoder")),
             parameters=[{"in_transport": "ffmpeg", "out_transport": "raw"}],
             remappings=[("in", "/oak/rgb/image_raw"), ("out", "/oak/rgb/image_decoded")]),
    ])
