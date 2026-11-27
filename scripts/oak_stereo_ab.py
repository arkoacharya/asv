#!/usr/bin/env python3
"""A/B test of stereo settings in the ROS driver: which one makes depth slow? (E-010)

    cd ~/asv && source install/setup.bash
    python3 scripts/oak_stereo_ab.py                 # all variants, ~45 s each
    python3 scripts/oak_stereo_ab.py --only baseline,no_post

For each variant it writes a copy of config/boat/oak.yaml with a few stereo parameters changed,
starts `oak.launch.py` with it (camera only: no monitor, no exposure node, no viewer), waits for
the pipeline, measures /oak/stereo/image_raw for --seconds (rate, age p50/p95, valid pixels),
stops the launch and moves on. Nothing in the repo is modified. Close any other camera program
(probe, launch, viewer) first: only one process can own the camera.

Reading the table: a variant whose depth comes out at ~10 Hz with an age around 200 ms or less
removes the bottleneck; the age column shows the queue (rate x age ~ frames waiting).
"""
import argparse
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

# name -> stereo parameter overrides (applied on top of config/boat/oak.yaml)
VARIANTS = [
    ('baseline', {}),
    ('fps5', {'i_fps': 5.0}),
    ('no_decimation', {'i_enable_decimation_filter': False}),
    ('disp64', {'i_disparity_width': 'DISPARITY_64'}),
    ('no_post', {'i_enable_decimation_filter': False, 'i_enable_speckle_filter': False,
                 'i_enable_threshold_filter': False, 'i_enable_brightness_filter': False}),
    ('no_distortion_corr', {'i_enable_distortion_correction': False}),
    ('no_lr_check', {'i_lr_check': False}),
    ('no_subpixel', {'i_subpixel': False}),
    ('preset_fast_accuracy', {'i_depth_preset': 'FAST_ACCURACY'}),
]


class DepthMeter(Node):

    def __init__(self):
        super().__init__('oak_stereo_ab')
        self.reset()
        self.create_subscription(Image, '/oak/stereo/image_raw', self.cb, qos_profile_sensor_data)

    def reset(self):
        self.arrivals, self.ages, self.valid = [], [], []

    def cb(self, msg):
        now = self.get_clock().now().nanoseconds
        st = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        self.arrivals.append(time.monotonic())
        self.ages.append((now - st) / 1e6)
        if msg.encoding.upper() == '16UC1':
            d = np.frombuffer(bytes(msg.data), '<u2')
            self.valid.append(100.0 * np.count_nonzero(d) / max(1, d.size))

    def summary(self):
        n = len(self.arrivals)
        rate = (n - 1) / (self.arrivals[-1] - self.arrivals[0]) if n > 1 else 0.0
        if not self.ages:
            return rate, float('nan'), float('nan'), float('nan')
        return (rate, float(np.percentile(self.ages, 50)), float(np.percentile(self.ages, 95)),
                float(np.mean(self.valid)) if self.valid else float('nan'))


def spin_for(node, seconds):
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.1)


def write_params(base, overrides, path):
    cfg = yaml.safe_load(open(base))
    stereo = cfg['/**/oak']['ros__parameters']['stereo']
    stereo.update(overrides)
    with open(path, 'w') as f:
        yaml.safe_dump(cfg, f)


def stop(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=12.0, help='measurement per variant')
    ap.add_argument('--warmup', type=float, default=25.0, help='camera boot + pipeline')
    ap.add_argument('--only', default='', help='comma-separated variant names')
    ap.add_argument('--sim', action='store_true', help='test this script with fake_oak (no camera)')
    a = ap.parse_args()
    base = os.path.join(get_package_share_directory('asv_bringup'), 'config', 'boat', 'oak.yaml')
    variants = [v for v in VARIANTS if not a.only or v[0] in a.only.split(',')]

    rclpy.init()
    meter = DepthMeter()
    rows = []
    tmp = tempfile.mkdtemp(prefix='oak_ab_')
    for name, overrides in variants:
        path = os.path.join(tmp, name + '.yaml')
        write_params(base, overrides, path)
        log = open(os.path.join(tmp, name + '.log'), 'w')
        print('[%s] %s ...' % (name, overrides or 'current config'), flush=True)
        proc = subprocess.Popen(
            ['ros2', 'launch', 'asv_bringup', 'oak.launch.py', 'params:=' + path,
             'monitor:=false', 'horizon_ae:=false'] + (['sim:=true'] if a.sim else []),
            stdout=log, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        try:
            spin_for(meter, a.warmup)
            meter.reset()
            spin_for(meter, a.seconds)
            rate, p50, p95, valid = meter.summary()
            log.flush()
            # judged before we stop it ourselves (our SIGINT also prints "process has died")
            died = 'process has died' in open(os.path.join(tmp, name + '.log')).read()
        finally:
            stop(proc)
            log.close()
        rows.append((name, rate, p50, p95, valid, died))
        print('    depth %.1f Hz, age p50 %.0f ms, p95 %.0f ms, valid %.0f %%%s' % (
            rate, p50, p95, valid, '  (driver crashed: see log)' if died else ''), flush=True)
        time.sleep(4.0)  # let the camera reset before the next variant

    print('\n== Depth through the ROS driver (logs and configs in %s)' % tmp)
    print('%-22s %8s %10s %10s %8s' % ('variant', 'rate', 'age p50', 'age p95', 'valid'))
    for name, rate, p50, p95, valid, died in rows:
        print('%-22s %5.1f Hz %7.0f ms %7.0f ms %6.0f %%%s' % (name, rate, p50, p95, valid,
                                                              '  CRASHED' if died else ''))
    meter.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
