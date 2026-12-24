"""Bring up the OAK-D LR: Luxonis driver, health monitor, horizon-aware exposure.

    ros2 launch asv_bringup oak.launch.py                    # camera on USB (or PoE, see oak.yaml)
    ros2 launch asv_bringup oak.launch.py sim:=true rviz:=true   # fake camera, rocking on its own
    ros2 launch asv_bringup oak.launch.py rgb:=raw           # raw colour instead of H.265
    ros2 launch asv_bringup oak.launch.py viewer:=true       # + live viewer: http://<jetson-ip>:8080
    ros2 launch asv_bringup sensors.launch.py sim:=true      # with the VN-200 (sim) driving the attitude

Process layout. The driver runs in its own process through component_runner (one
component, multi-threaded executor) and is respawned if it dies. A respawned generic
component container would come back empty, and reloading it from launch races with DDS
discovery of the dead process; component_runner creates the component in main(), so a
respawn always restores it. The LiDAR pipeline gets its own process, so a camera fault
cannot take the LiDAR down. The colour stream is H.265 (~100 kB a frame), so consumers in
other processes cost little; if raw colour is ever needed by the detector, the detector
joins this process as a second component (zero-copy).
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ("true", "1", "yes")


def launch_setup(context):
    sim = _true(context, "sim")
    params = LaunchConfiguration("params").perform(context)
    ext_path = LaunchConfiguration("extrinsics").perform(context)
    rgb_mode = LaunchConfiguration("rgb").perform(context).lower()
    device_id = LaunchConfiguration("device_id").perform(context)
    if rgb_mode not in ("h265", "raw"):
        raise RuntimeError("rgb:=%s: use h265 or raw" % rgb_mode)

    with open(ext_path) as f:
        ext = yaml.safe_load(f)
    if "oak_link" not in ext:
        raise RuntimeError(
            "%s has no 'oak_link' entry. Add the camera's mounting (see "
            "docs/sensors/oak_d_lr.md, step 3) so the URDF has its frames." % ext_path)

    actions = []
    if _true(context, "description"):
        xacro_file = os.path.join(get_package_share_directory("asv_description"), "urdf", "asv.urdf.xacro")
        actions.append(Node(
            package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(
                Command(["xacro ", xacro_file, " extrinsics:=", ext_path]), value_type=str)}],
            output="screen"))

    monitor_overrides = {}
    if sim:
        internal = LaunchConfiguration("sim_attitude").perform(context).lower() == "internal"
        actions.append(Node(
            package="oak_tools", executable="fake_oak", name="oak", output="screen",
            parameters=[{"publish_attitude": internal}]))
        # fake_oak has no restart of its own: the monitor is its only recovery, so it acts sooner
        monitor_overrides = {"expected_hz": [10.0, 5.0], "startup_grace_s": 15.0, "restart_after_s": 10.0}
    else:
        overrides = {}
        if device_id:
            overrides["driver.i_device_id"] = device_id
        remaps = []
        if rgb_mode == "raw":
            overrides.update({"rgb.i_low_bandwidth": False, "rgb.i_publish_compressed": False})
        else:
            # The driver names its encoded topic ".../compressed" even for H.265 packets;
            # image_transport's ffmpeg plugin expects ".../ffmpeg", and "compressed" means JPEG.
            remaps = [("/oak/rgb/image_raw/compressed", "/oak/rgb/image_raw/ffmpeg")]
        # Telemetry off: the boat is offline and nothing should try the network at runtime.
        actions.append(SetEnvironmentVariable("DEPTHAI_TELEMETRY", "0"))
        # One recovery path (D-027): after a camera crash depthai would spend 10 s trying to
        # reconnect to a device that is rebooting anyway, while the driver and camera_monitor
        # start their own restarts. 0 = no reconnect: the device closes at once and the driver's
        # own restart (i_restart_on_diagnostics_error) reopens it when it is back.
        actions.append(SetEnvironmentVariable("DEPTHAI_RECONNECT_TIMEOUT", "0"))
        actions.append(Node(
            package="component_runner", executable="component_runner", name="oak", output="screen",
            arguments=["depthai_ros_driver_v3", "depthai_ros_driver::Driver"],
            parameters=[params, overrides], remappings=remaps,
            respawn=True, respawn_delay=3.0))

    if _true(context, "monitor"):
        actions.append(Node(
            package="oak_tools", executable="camera_monitor", name="oak_monitor", output="screen",
            parameters=[params, monitor_overrides]))
    if _true(context, "horizon_ae"):
        actions.append(Node(
            package="oak_tools", executable="horizon_ae", name="oak_horizon_ae", output="screen",
            parameters=[params]))

    rviz, viewer = _true(context, "rviz"), _true(context, "viewer")
    decoded = not sim and rgb_mode == "h265"
    if decoded and (rviz or viewer):
        # H.265 -> raw for viewing. With rviz only, run this launch on the laptop so the decode
        # happens there; the web viewer decodes on the Jetson (software, ~1 core) and sends
        # only small JPEGs to the browser.
        actions.append(Node(
            package="image_transport", executable="republish", name="oak_rgb_decoder",
            parameters=[{"in_transport": "ffmpeg", "out_transport": "raw"}],
            remappings=[("in", "/oak/rgb/image_raw"), ("out", "/oak/rgb/image_decoded")]))
    if viewer:
        actions.append(Node(
            package="asv_viewer", executable="web_viewer", name="web_viewer", output="screen",
            parameters=[{"colour_topic": "/oak/rgb/image_decoded" if decoded else "/oak/rgb/image_raw",
                         "port": int(LaunchConfiguration("viewer_port").perform(context))}]))
    if rviz:
        rviz_cfg = os.path.join(get_package_share_directory("asv_bringup"), "rviz", "oak.rviz")
        actions.append(Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg], output="log"))
    return actions


def generate_launch_description():
    bringup = get_package_share_directory("asv_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false", description="Use fake_oak instead of the camera"),
        DeclareLaunchArgument("rviz", default_value="false", description="Start RViz"),
        DeclareLaunchArgument("rgb", default_value="h265", description="h265 (encoded on the camera) or raw"),
        DeclareLaunchArgument("viewer", default_value="false",
                              description="Start the browser viewer (asv_viewer) on viewer_port"),
        DeclareLaunchArgument("viewer_port", default_value="8080"),
        DeclareLaunchArgument("device_id", default_value="", description="Pin one camera (oak_probe --list)"),
        DeclareLaunchArgument("description", default_value="true",
                              description="Start robot_state_publisher (false when another launch file does)"),
        DeclareLaunchArgument("monitor", default_value="true", description="Start camera_monitor"),
        DeclareLaunchArgument("horizon_ae", default_value="true", description="Start horizon_ae"),
        DeclareLaunchArgument("sim_attitude", default_value="internal",
                              description="sim only: 'internal' = fake_oak rocks the hull itself; "
                                          "'external' = attitude comes from the VN-200 stack"),
        DeclareLaunchArgument("params", default_value=os.path.join(bringup, "config", "boat", "oak.yaml")),
        DeclareLaunchArgument("extrinsics", default_value=os.path.join(bringup, "config", "boat", "extrinsics.yaml")),
        OpaqueFunction(function=launch_setup),
    ])
