"""console: the operator console on the boat. One process: a ROS 2 node that only watches
(plus parameter, mission and camera service calls), and the console's HTTP server.

    ros2 launch asv_bringup console.launch.py          # then open http://<jetson-ip>:8090
    ros2 run asv_console console --ros-args --params-file .../console.yaml

Nothing to install on the laptop or phone: any browser on the boat's network. The node never
publishes to an actuator topic (only the actuator gate writes /mavros/rc/override,
conventions section 8); it can call services, the mission action and the hold action (a
station_keep lease as holder `console`, T-413), each passing the console's authority rules
(lease, run lock) first. Its one publisher is /sim/push, created only on a simulated boat.
The Vehicle panel (T-414) talks MAVLink to the Pixhawk itself (pixhawk_tools.autopilot, the
MAVROS tools endpoint): parameters, reboot and ArduPilot's motor test (C-023).
"""
import os
import shutil
import signal

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from ..core.app import App
from ..core.server import ConsoleServer
from ..sim_main import default_paths, web_dir
from .ros_backend import RosBackend

TOPICS = {
    'imu': '/vn200/imu', 'mag': '/vn200/mag', 'imu_status': '/vn200/status',
    'fix': '/um982/fix', 'velocity': '/um982/velocity', 'heading': '/um982/heading', 'gnss_status': '/um982/status',
    'camera_status': '/oak/status', 'camera_info': '/oak/rgb/camera_info',
    'colour': '/oak/rgb/image_decoded', 'depth': '/oak/stereo/image_raw',
    'colour_encoded': '/oak/rgb/image_raw/ffmpeg',      # the camera's H.265 packets (video recording)
    'detections': '/perception/detections',
    'mavros_state': '/mavros/state', 'battery': '/mavros/battery',
    'mission_status': '/mission/status', 'mission_action': '/mission/run',
    'mission_abort': '/mission/abort', 'mission_release': '/mission/release_run_start',
    'telemetry_json': '/console/telemetry',
    # Hold view (T-413): watched, plus the hold action, the auto-hold switch and (sim only) the push
    'odom': '/odometry/local', 'guidance_status': '/guidance/status', 'control_status': '/control/status',
    'control_command': '/control/command', 'auto_hold_status': '/guidance/auto_hold/status',
    'features': '/system/features', 'events': '/system/events', 'hold_action': '/guidance/hold',
    'auto_hold_enable': '/guidance/auto_hold/enable', 'sim_push': '/sim/push',
}


class ConsoleNode(Node):

    def __init__(self):
        super().__init__('console')
        paths = default_paths()
        c, b = paths['console_cfg'], paths['bringup_cfg']

        def p(name, default, desc):
            return self.declare_parameter(name, default, ParameterDescriptor(description=desc, read_only=True)).value

        self.cfg = {
            'title': p('title', 'ASV console', 'Browser tab title'),
            'boat_name': p('boat_name', 'ASV', 'Shown top left'),
            'host': p('host', '0.0.0.0', 'Address to listen on'),
            'port': p('port', 8090, 'HTTP port (the bench viewer uses 8080)'),
            'max_fps': p('max_fps', 10.0, 'Camera stream rate cap per browser view'),
            'jpeg_quality': p('jpeg_quality', 72, 'JPEG quality of camera views'),
            'lease_s': p('lease_s', 10.0, 'Control lease: lost this long after the operator page stops renewing'),
            'competition_mode': p('competition_mode', False, 'Start in competition mode (no commands during a run)'),
            'data_dir': p('data_dir', '~/asv_data/console', 'Audit log, saved profiles, snapshots, run files'),
            'bag_dir': p('bag_dir', '~/asv_data/bags', 'Where recordings go'),
            'record_min_free_gb': p('record_min_free_gb', 5.0, 'Refuse to record with less free disk'),
            'video_dir': p('video_dir', '~/asv_data/videos', 'Where camera videos go'),
            'video_max_s': p('video_max_s', 1800.0, 'Longest video, s'),
            'video_min_free_gb': p('video_min_free_gb', 2.0, 'Refuse a video with less free disk'),
            'video_width': p('video_width', 1280, 'Width of re-encoded videos (raw camera mode)'),
            'video_fps': p('video_fps', 15.0, 'Rate of re-encoded videos (raw camera mode)'),
            'ffmpeg': p('ffmpeg', 'ffmpeg', 'ffmpeg program (makes .mp4; encodes in raw mode)'),
            'mission_dirs': p('mission_dirs', [os.path.join(b, 'missions')], 'Mission files'),
            'tree_dirs': p('tree_dirs', [paths['trees']], 'Behaviour trees (asv_mission/trees)'),
            'course_dirs': p('course_dirs', [os.path.join(b, 'course')], 'Course files'),
            'panels_file': p('panels_file', os.path.join(c, 'panels.yaml'), 'Curated parameter panels'),
            'profiles_file': p('profiles_file', os.path.join(c, 'profiles.yaml'), 'Stock profiles (read-only)'),
            'processes_file': p('processes_file', os.path.join(c, 'processes.yaml'), 'What the console may start'),
            'record_presets_file': p('record_presets_file', os.path.join(c, 'record_presets.yaml'), 'Recording presets'),
            'protected_param_nodes': p('protected_param_nodes', ['/control/actuator_gate', '/safety/supervisor', '/safety/collision_guard', '/safety/geofence'],
                                       'Nodes whose parameters the console never sets'),
            'camera_node': p('camera_node', '/oak', 'Camera driver node (restart, panels)'),
            'depth_range_m': p('depth_range_m', [0.5, 30.0], 'Depth colour scale'),
            'hold_max_s': p('hold_max_s', 900.0, 'A hold started from the console ends after this at the latest, s'),
            'features_file': p('features_file', os.path.join(b, 'features.yaml'), 'Feature registry (which features move the boat)'),
            'vehicle_dir': p('vehicle_dir', '', 'Vehicle mappings (T-414); empty = ~/asv_data/vehicle (asv_common.vehicle)'),
            'autopilot_url': p('autopilot_url', 'auto', 'Vehicle panel link: auto (MAVROS tools endpoint, else USB) or a pymavlink URL'),
            'spin_default_pct': p('spin_default_pct', 10.0, 'Spin test throttle offered, percent'),
            'spin_max_pct': p('spin_max_pct', 20.0, 'Spin test throttle allowed at most, percent (C-023)'),
            'spin_default_s': p('spin_default_s', 2.0, 'Spin test time offered, s'),
            'spin_max_s': p('spin_max_s', 5.0, 'Spin test time allowed at most, s (the Pixhawk ends it by itself)'),
        }
        self.topics = {k: p('topics.' + k, v, f'Topic for {k}') for k, v in TOPICS.items()}
        srv = (p('camera_stop_service', 'stop_driver', 'Driver service (relative to camera_node)'),
               p('camera_start_service', 'start_driver', 'Driver service'))
        fallbacks = p('colour_fallbacks', ['/oak/rgb/image_raw'],
                      'Colour topics tried after topics.colour when it sends no frames (raw camera mode)')
        decode = {'ffmpeg': shutil.which(str(self.cfg['ffmpeg'])) if p('decode_h265', True,
                  "Show the camera's own H.265 by decoding it here when no decoded or raw images exist") else None,
                  'width': p('decode_width', 1280, 'Width of the picture decoded from H.265'),
                  'fps': p('decode_fps', 15.0, 'Rate of the picture decoded from H.265')}
        self.backend = RosBackend(self, self.topics, srv, fallbacks, decode)
        web = web_dir()
        self.app = App(self.cfg, self.backend, web)
        self.server = ConsoleServer(self.app, web, self.cfg['host'], int(self.cfg['port']))

    def start(self):
        self.app.start()
        self.server.start()
        self.get_logger().info(f'operator console on http://<this machine>:{self.server.port}')

    def shutdown(self):
        self.server.stop()
        self.app.stop()


def _sigterm(signum, frame):
    # systemd and `ros2 launch` stop with SIGTERM: leave through the same cleanup as Ctrl-C, so
    # a running recording is stopped and its MCAP and console.json are closed properly
    raise KeyboardInterrupt


def main(args=None):
    rclpy.init(args=args)
    signal.signal(signal.SIGTERM, _sigterm)
    node = ConsoleNode()
    node.start()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
