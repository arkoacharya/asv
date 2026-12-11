"""Bring up the Pixhawk link: MAVROS + pixhawk_monitor (T-105).

    ros2 launch asv_bringup mavros.launch.py                    # Ethernet (boat default)
    ros2 launch asv_bringup mavros.launch.py link:=usb          # USB cable (bench)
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
    link = lc('link')
    with open(lc('link_config')) as f:
        net = yaml.safe_load(f)['network']
    actions = []

    fcu_url = lc('fcu_url')
    if not fcu_url:
        if sim:
            fcu_url = 'udp://127.0.0.1:%d@' % net['mavros_port']
        elif link == 'eth':
            fcu_url = 'udp://%s:%d@' % (net['jetson_ip'], net['mavros_port'])
        elif link == 'usb':
            fcu_url = '%s:115200' % lc('usb_device')
        elif link == 'serial':
            fcu_url = '%s:%s' % (lc('serial_device'), lc('serial_baud'))
        else:
            raise RuntimeError("link must be eth, usb or serial, not '%s'" % link)
    actions.append(LogInfo(msg='Pixhawk link: %s (%s)' % (fcu_url, 'simulated' if sim else link)))

    if sim:
        actions.append(ExecuteProcess(
            cmd=['ros2', 'run', 'pixhawk_tools', 'pixhawk_sim', '--preset', 'linked', '--loopback',
                 '--jetson-ip', '127.0.0.1', '--rc', 'ok', '--gps', '--quiet'],
            name='pixhawk_sim', output='screen'))

    mavros = Node(package='mavros', executable='mavros_node', output='screen',
                  respawn=True, respawn_delay=2.0,
                  parameters=[lc('mavros_params'), {'fcu_url': fcu_url, 'gcs_url': lc('gcs_url')}])
    monitor = Node(package='pixhawk_tools', executable='pixhawk_monitor', name='pixhawk_monitor',
                   parameters=[lc('monitor_params')], respawn=True, respawn_delay=2.0, output='screen')
    nodes = [mavros] + ([monitor] if lc('monitor').lower() == 'true' else [])
    actions += [TimerAction(period=1.5, actions=nodes)] if sim else nodes
    return actions


def generate_launch_description():
    boat = os.path.join(get_package_share_directory('asv_bringup'), 'config', 'boat')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('link', default_value='eth', description='eth | usb | serial'),
        DeclareLaunchArgument('fcu_url', default_value='', description='override the URL built from link'),
        DeclareLaunchArgument('gcs_url', default_value='', description='bench only: forward to a laptop GCS'),
        DeclareLaunchArgument('usb_device', default_value='/dev/asv/pixhawk'),
        DeclareLaunchArgument('serial_device', default_value='/dev/ttyTHS1'),
        DeclareLaunchArgument('serial_baud', default_value='921600'),
        DeclareLaunchArgument('monitor', default_value='true'),
        DeclareLaunchArgument('link_config', default_value=os.path.join(boat, 'ardupilot_link.yaml')),
        DeclareLaunchArgument('mavros_params', default_value=os.path.join(boat, 'mavros.yaml')),
        DeclareLaunchArgument('monitor_params', default_value=os.path.join(boat, 'pixhawk.yaml')),
        OpaqueFunction(function=launch_setup),
    ])
