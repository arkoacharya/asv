#!/usr/bin/env python3
"""One-shot health check of the OAK-D LR *through ROS*, while the camera launch is running.

    source install/setup.bash
    python3 scripts/oak_ros_check.py              # 10 s
    python3 scripts/oak_ros_check.py --seconds 20

For every camera topic it prints the rate, the age (arrival minus capture stamp, p50/p95) and,
for depth, the share of valid pixels; then the CPU use of each camera process. The probe tests
the camera without ROS; this tests the same streams after the driver, decoder and viewer, so
the two together locate any slowdown (E-007, E-009).
"""
import argparse
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

try:
    from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
except ImportError:  # decoder package not installed
    FFMPEGPacket = None

TOPICS = [
    ('/oak/rgb/camera_info', CameraInfo, 30.0),
    ('/oak/rgb/image_raw', Image, 30.0),
    ('/oak/rgb/image_raw/ffmpeg', FFMPEGPacket, 30.0),
    ('/oak/rgb/image_decoded', Image, 30.0),
    ('/oak/stereo/camera_info', CameraInfo, 10.0),
    ('/oak/stereo/image_raw', Image, 10.0),
]
PROCESSES = ('component_runner', 'fake_oak', 'republish', 'web_viewer', 'camera_monitor', 'horizon_ae',
             'robot_state_publisher')


class Probe(Node):

    def __init__(self):
        super().__init__('oak_ros_check')
        self.stats = {}
        for topic, typ, hz in TOPICS:
            if typ is None:
                continue
            self.stats[topic] = {'arrivals': [], 'ages': [], 'valid': [], 'hz': hz, 'size': ''}
            self.create_subscription(typ, topic, self._cb(topic), qos_profile_sensor_data)

    def _cb(self, topic):
        def cb(msg):
            now = self.get_clock().now().nanoseconds
            s = self.stats[topic]
            s['arrivals'].append(time.monotonic())
            if hasattr(msg, 'width') and hasattr(msg, 'height'):
                s['size'] = '%dx%d' % (msg.width, msg.height)
            stamp = getattr(msg, 'header', None)
            if stamp is not None:
                st = stamp.stamp.sec * 1_000_000_000 + stamp.stamp.nanosec
                if st > 0:
                    s['ages'].append((now - st) / 1e6)
            if topic.endswith('stereo/image_raw') and msg.encoding.upper() == '16UC1':
                d = np.frombuffer(bytes(msg.data), '<u2')
                s['valid'].append(100.0 * np.count_nonzero(d) / max(1, d.size))
        return cb


def cpu_times():
    out = {}
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % pid, 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='replace')
            with open('/proc/%s/stat' % pid) as f:
                fields = f.read().rsplit(')', 1)[1].split()
        except OSError:
            continue
        for name in PROCESSES:
            if name in cmd and 'oak_ros_check' not in cmd:
                out[pid] = (name, int(fields[11]) + int(fields[12]))
                break
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=10.0)
    a = ap.parse_args()
    rclpy.init()
    node = Probe()
    tick = os.sysconf('SC_CLK_TCK')
    c0, t0 = cpu_times(), time.monotonic()
    while time.monotonic() - t0 < a.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    c1, dt = cpu_times(), time.monotonic() - t0

    print('\n== Topics over %.0f s' % dt)
    print('%-28s %8s %8s %10s %10s %8s %10s' % ('topic', 'rate', 'expect', 'age p50', 'age p95', 'valid', 'size'))
    for topic, s in node.stats.items():
        n = len(s['arrivals'])
        rate = (n - 1) / (s['arrivals'][-1] - s['arrivals'][0]) if n > 1 else 0.0
        p50 = '%.0f ms' % np.percentile(s['ages'], 50) if s['ages'] else '-'
        p95 = '%.0f ms' % np.percentile(s['ages'], 95) if s['ages'] else '-'
        valid = '%.0f %%' % np.mean(s['valid']) if s['valid'] else '-'
        flag = '' if n and rate >= 0.8 * s['hz'] else '  <-- low' if n else '  (none)'
        print('%-28s %6.1f Hz %6.0f %10s %10s %8s %10s%s' % (topic, rate, s['hz'], p50, p95, valid, s['size'], flag))

    print('\n== CPU (100 %% = one core; %d cores)' % os.cpu_count())
    for pid, (name, t) in sorted(c1.items(), key=lambda x: x[1][0]):
        if pid in c0:
            print('%-24s pid %-7s %5.0f %%' % (name, pid, 100.0 * (t - c0[pid][1]) / tick / dt))
    try:
        load = os.getloadavg()
        print('load average %.1f %.1f %.1f' % load)
    except OSError:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
