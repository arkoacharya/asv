"""Bring up the Pixhawk link: MAVROS + pixhawk_monitor (T-105).

    ros2 launch asv_bringup mavros.launch.py                    # link.type in ardupilot_link.yaml (usb now, C-020)
    ros2 launch asv_bringup mavros.launch.py link:=eth          # Ethernet
    ros2 launch asv_bringup mavros.launch.py link:=serial       # TELEM2 on a Jetson UART
    ros2 launch asv_bringup mavros.launch.py sim:=true          # simulated Pixhawk, no hardware
    ros2 launch asv_bringup mavros.launch.py gcs_url:=udp://@192.168.1.20:14550   # + laptop QGC

Addresses and ports come from config/boat/ardupilot_link.yaml (the same file the probe
checks the Pixhawk against), so the two cannot drift apart. MAVROS binds to the Jetson's
boat-network address, not 0.0.0.0: a MAVROS UDP endpoint without a fixed peer follows the
LAST sender, so a stray packet from Wi-Fi to port 14550 would steer our RC overrides away
from the Pixhawk (docs/sensors/pixhawk.md, "Pitfalls").

MAVROS runs in its own process and is respawned; the monitor never sits on the control path.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    sim = lc('sim').lower() == 'true'
    with open(lc('link_config')) as f:
        cfg = yaml.safe_load(f)
    net, link_cfg = cfg['network'], cfg.get('link', {}) or {}
    link = lc('link') or link_cfg.get('type', 'eth')
    usb_device = lc('usb_device') or link_cfg.get('usb_device', '/dev/asv/pixhawk')
    serial_device = lc('serial_device') or link_cfg.get('serial_device', '/dev/ttyTHS1')
    serial_baud = lc('serial_baud') or str(link_cfg.get('serial_baud', 921600))
    tools_port = int(link_cfg.get('mavros_tools_port', 14561))
    relay_arg = lc('relay')
    use_relay = (relay_arg.lower() == 'true') if relay_arg else bool(link_cfg.get('relay', True))
    relay_port = int(link_cfg.get('relay_port', 14555))
    mavros_local = int(link_cfg.get('mavros_local_port', 14556))
    actions = []
    relay_cmd = None

    fcu_url = lc('fcu_url')
    if not fcu_url:
        if sim:
            fcu_url = 'udp://127.0.0.1:%d@' % net['mavros_port']
        elif link == 'eth':
            fcu_url = 'udp://%s:%d@' % (net['jetson_ip'], net['mavros_port'])
        elif link in ('usb', 'serial'):
            device, baud = (usb_device, '115200') if link == 'usb' else (serial_device, serial_baud)
            if use_relay:
                # pixhawk_relay owns the tty and reopens it at once after a re-enumeration (E-030);
                # MAVROS sees a UDP endpoint with a fixed peer that never disappears.
                fcu_url = 'udp://127.0.0.1:%d@127.0.0.1:%d' % (mavros_local, relay_port)
                relay_cmd = ['ros2', 'run', 'pixhawk_tools', 'pixhawk_relay', '--device', device, '--baud', baud,
                             '--relay-port', str(relay_port), '--mavros-port', str(mavros_local)]
            else:
                # USB CDC ignores the baud rate; MAVROS needs one in the URL.
                fcu_url = '%s:%s' % (device, baud)
        else:
            raise RuntimeError("link must be eth, usb or serial, not '%s'" % link)

    # Tools endpoint: on a serial or USB link only one process may read the tty, so the probe
    # reaches the Pixhawk through MAVROS's GCS endpoint on localhost instead (C-020). On
    # Ethernet the Pixhawk's own tools port (NET_P2) is used and this endpoint is harmless.
    gcs_url = lc('gcs_url')
    if not gcs_url and lc('tools_endpoint').lower() == 'true':
        gcs_url = 'udp://127.0.0.1:%d@' % tools_port
    actions.append(LogInfo(msg='Pixhawk link: %s (%s%s); GCS endpoint: %s' % (
        fcu_url, 'simulated' if sim else link, ' via pixhawk_relay' if relay_cmd else '', gcs_url or 'none')))
    if relay_cmd:
        actions.append(ExecuteProcess(cmd=relay_cmd, name='pixhawk_relay', output='screen',
                                      respawn=True, respawn_delay=1.0))

    if sim:
        # the simulated Pixhawk carries the boat's vehicle mapping (T-414): the active one the
        # console's Vehicle view applied, else the repo's design default
        vehicle = []
        try:
            from asv_common import vehicle as V
            path = V.active_path() if os.path.exists(V.active_path()) else V.repo_default_path()
            vehicle = ['--vehicle', path] if path else []
        except ImportError:
            pass
        actions.append(ExecuteProcess(
            cmd=['ros2', 'run', 'pixhawk_tools', 'pixhawk_sim', '--preset', 'linked', '--loopback',
                 '--jetson-ip', '127.0.0.1', '--rc', 'ok', '--gps', '--quiet'] + vehicle,
            name='pixhawk_sim', output='screen'))

    mavros = Node(package='mavros', executable='mavros_node', output='screen',
                  respawn=True, respawn_delay=2.0,
                  parameters=[lc('mavros_params'), {'fcu_url': fcu_url, 'gcs_url': gcs_url}])
    monitor = Node(package='pixhawk_tools', executable='pixhawk_monitor', name='pixhawk_monitor',
                   parameters=[lc('monitor_params')], respawn=True, respawn_delay=2.0, output='screen')
    nodes = [mavros] + ([monitor] if lc('monitor').lower() == 'true' else [])
    actions += [TimerAction(period=1.5, actions=nodes)] if sim else nodes
    return actions


def generate_launch_description():
    boat = os.path.join(get_package_share_directory('asv_bringup'), 'config', 'boat')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('link', default_value='', description="eth | usb | serial; '' = link.type in link_config"),
        DeclareLaunchArgument('fcu_url', default_value='', description='override the URL built from link'),
        DeclareLaunchArgument('gcs_url', default_value='',
                              description='bench: forward to a laptop GCS (replaces the tools endpoint)'),
        DeclareLaunchArgument('tools_endpoint', default_value='true',
                              description='MAVROS GCS endpoint on 127.0.0.1:mavros_tools_port for pixhawk_probe'),
        DeclareLaunchArgument('relay', default_value='',
                              description="usb/serial: pixhawk_relay between the tty and MAVROS; '' = link.relay"),
        DeclareLaunchArgument('usb_device', default_value='', description="'' = link.usb_device"),
        DeclareLaunchArgument('serial_device', default_value='', description="'' = link.serial_device"),
        DeclareLaunchArgument('serial_baud', default_value='', description="'' = link.serial_baud"),
        DeclareLaunchArgument('monitor', default_value='true'),
        DeclareLaunchArgument('link_config', default_value=os.path.join(boat, 'ardupilot_link.yaml')),
        DeclareLaunchArgument('mavros_params', default_value=os.path.join(boat, 'mavros.yaml')),
        DeclareLaunchArgument('monitor_params', default_value=os.path.join(boat, 'pixhawk.yaml')),
        OpaqueFunction(function=launch_setup),
    ])
